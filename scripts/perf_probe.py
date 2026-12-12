"""실행 중인 통합 실행 옆에서 돌리는 부하 기록기(#747 영상 부하 줄이기 1단계).

남이 띄운 프로세스는 /proc을 읽기만 한다(신호·우선순위 변경 없음). 정해진 간격(기본 60 s)마다 한 줄씩 남긴다.

- Gazebo /stats 실시간 배율(RTF): 간격 안 평균·최소·표본 수(`gz topic -e -t /stats`를 자식으로 띄워 읽음)
- 시스템 부하(/proc/loadavg)·남은 메모리(MemAvailable)·스왑 사용량
- 프로세스별 %CPU·RSS: %CPU 상위 N개 + 지정 이름 목록(gz 서버·gz 화면·parameter_bridge·display_relay·run_pipeline·
  A 인식 자식·lift·Nav2 묶음, --watch로 더함)
- gz 서버 스레드별 %CPU 상위

    python3 scripts/perf_probe.py --condition base --out logs/perf/base         # Ctrl-C까지
    python3 scripts/perf_probe.py --condition lazy --duration-s 1200 --interval-s 60 --out logs/perf/lazy

출력(--out 앞부분 경로에 붙임): <out>.jsonl(간격마다 기록 한 줄), <out>_processes.csv(프로세스 행),
<out>_summary.json(끝 요약: 구간별 평균, 남은 메모리 기울기 GB/분, 프로세스별 RSS 증가량 상위).
같은 장면을 조건만 바꿔 비교하도록 --condition 이름(base·cam15·lazy·nogui 등)을 모든 기록에 남긴다.
gz topic은 실행과 같은 GZ_PARTITION 셸에서 띄워야 /stats를 받는다. 표준 라이브러리만 쓴다.
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import os
import re
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path

# (이름표, cmdline 정규식). cmdline은 인자를 빈칸으로 이은 글. 먼저 맞는 이름표 하나만 붙인다
DEFAULT_WATCH = (
    ("gz_server", r"(^|/)eyetoarm_gz_server(\s|$)|\bgz\s+sim\b.*\s-s(\s|$)"),
    ("gz_gui", r"\bgz\s+sim\b.*\s-g(\s|$)"),
    ("parameter_bridge", r"(^|/)parameter_bridge(\s|$)"),
    ("display_relay", r"(^|/)display_relay(\s|$)"),
    ("ai_child", r"eyetoarm\.vision\.ai_process_child"),
    ("run_pipeline", r"run_pipeline(_supervisor)?\.py"),
    ("lift", r"(^|/)lift(\s|$)"),
    ("nav2", r"(^|/)(controller_server|planner_server|bt_navigator|amcl|map_server|behavior_server|smoother_server|"
             r"velocity_smoother|collision_monitor|waypoint_follower|lifecycle_manager|docking_server|route_server|"
             r"costmap_filter_info_server)(\s|$)"),
)
GZ_SERVER_LABEL = "gz_server"
RTF_LINE = re.compile(r"^\s*real_time_factor:\s*([-+0-9.eE]+)\s*$")
GIB_KB = 1024 * 1024


# ── /proc 글 해석(순수 함수) ──────────────────────────────────────────────

def parse_proc_stat(text):
    """/proc/<pid>/stat(또는 task/<tid>/stat) 한 줄 → (이름, utime+stime 틱).

    이름은 괄호 안이고 빈칸·괄호를 품을 수 있으므로 마지막 ')'로 자른다. 그 뒤 필드에서 utime은 12번째, stime은 13번째
    (0부터, 상태 필드가 0번)다.
    """
    left, right = text.index("("), text.rindex(")")
    name = text[left + 1:right]
    fields = text[right + 2:].split()
    return name, int(fields[11]) + int(fields[12])


def parse_status_rss_kb(text):
    """/proc/<pid>/status의 VmRSS(kB). 커널 스레드처럼 줄이 없으면 None."""
    for line in text.splitlines():
        if line.startswith("VmRSS:"):
            return int(line.split()[1])
    return None


def parse_meminfo(text):
    """/proc/meminfo → {키: kB}."""
    values = {}
    for line in text.splitlines():
        key, _, rest = line.partition(":")
        parts = rest.split()
        if parts and parts[0].isdigit():
            values[key] = int(parts[0])
    return values


def parse_loadavg(text):
    """/proc/loadavg → (1분, 5분, 15분) 부하."""
    one, five, fifteen = text.split()[:3]
    return float(one), float(five), float(fifteen)


def parse_rtf(line):
    """gz topic /stats 출력 한 줄에서 real_time_factor 값. 그 줄이 아니면 None."""
    match = RTF_LINE.match(line)
    return float(match.group(1)) if match else None


def compile_watch(pairs):
    """[(이름표, 정규식 글)] → [(이름표, 컴파일된 정규식)]. 정규식이 틀리면 ValueError."""
    compiled = []
    for label, pattern in pairs:
        try:
            compiled.append((label, re.compile(pattern)))
        except re.error as exc:
            raise ValueError(f"watch {label} 정규식 오류: {exc}") from exc
    return compiled


def parse_watch_arg(text):
    """--watch 인자 '이름표=정규식' → (이름표, 정규식 글)."""
    label, sep, pattern = text.partition("=")
    if not sep or not label.strip() or not pattern:
        raise ValueError(f"--watch는 이름표=정규식 꼴이어야 함: {text!r}")
    return label.strip(), pattern


def match_label(cmdline, watch):
    """cmdline 글에 처음 맞는 이름표, 없으면 None."""
    for label, regex in watch:
        if regex.search(cmdline):
            return label
    return None


def cpu_percent(prev_ticks, cur_ticks, elapsed_s, clk_tck):
    """두 시점 사이 CPU 틱 차이 → %CPU(코어 하나 = 100). 시간이 0 이하면 0."""
    if elapsed_s <= 0:
        return 0.0
    return max(0, cur_ticks - prev_ticks) / clk_tck / elapsed_s * 100.0


# ── 표본 수집 ──────────────────────────────────────────────────────────────

@dataclass
class ProcSample:
    """프로세스(또는 스레드) 한 개의 간격 표본."""
    pid: int
    name: str
    label: str | None
    cpu_pct: float
    rss_mb: float | None
    cmdline: str = ""


def _read(path):
    """작은 /proc 파일을 글로 읽는다."""
    with open(path, encoding="utf-8", errors="replace") as handle:
        return handle.read()


class ProcSampler:
    """/proc을 읽어 직전 표본 대비 %CPU와 지금 RSS를 낸다. 수집 스레드 하나만 쓴다.

    읽는 사이 끝난 프로세스나 권한 없는 프로세스는 그 간격에서만 빠진다(기록할 값이 없을 뿐 결과를 바꾸지 않음).
    """

    def __init__(self, watch, proc_root=Path("/proc"), clk_tck=None, clock=time.monotonic, exclude_pids=()):
        self.watch = watch
        self.root = Path(proc_root)
        self.clk_tck = clk_tck or os.sysconf("SC_CLK_TCK")
        self.clock = clock
        self.exclude = set(exclude_pids)
        self._prev = {}          # pid → (틱, 시각)
        self._prev_threads = {}  # tid → (틱, 시각)

    def _pids(self, base):
        """base 아래 숫자 이름 폴더(pid·tid)."""
        try:
            return [int(entry.name) for entry in base.iterdir() if entry.name.isdigit()]
        except FileNotFoundError:   # 스레드 목록을 읽는 사이 프로세스가 끝났다
            return []

    def sample(self):
        """모든 프로세스 표본 목록(처음 본 프로세스는 %CPU 0)."""
        now = self.clock()
        current, samples = {}, []

        for pid in self._pids(self.root):
            if pid in self.exclude:
                continue
            base = self.root / str(pid)
            try:
                name, ticks = parse_proc_stat(_read(base / "stat"))
                rss_kb = parse_status_rss_kb(_read(base / "status"))
                cmdline = _read(base / "cmdline").replace("\0", " ").strip()
            except (FileNotFoundError, ProcessLookupError, PermissionError, ValueError, IndexError):
                continue   # 끝났거나 못 읽는 프로세스: 이번 간격만 빠진다

            current[pid] = (ticks, now)
            prev = self._prev.get(pid)
            cpu = cpu_percent(prev[0], ticks, now - prev[1], self.clk_tck) if prev else 0.0
            samples.append(ProcSample(pid, name, match_label(cmdline, self.watch), cpu,
                                      None if rss_kb is None else rss_kb / 1024.0, cmdline))

        self._prev = current
        return samples

    def thread_sample(self, pid):
        """프로세스 한 개의 스레드별 표본(RSS 없음). pid가 바뀌면 이전 스레드 기록은 버린다."""
        now = self.clock()
        current, samples = {}, []

        for tid in self._pids(self.root / str(pid) / "task"):
            try:
                name, ticks = parse_proc_stat(_read(self.root / str(pid) / "task" / str(tid) / "stat"))
            except (FileNotFoundError, ProcessLookupError, PermissionError, ValueError, IndexError):
                continue   # 끝난 스레드: 이번 간격만 빠진다

            current[tid] = (ticks, now)
            prev = self._prev_threads.get(tid)
            cpu = cpu_percent(prev[0], ticks, now - prev[1], self.clk_tck) if prev else 0.0
            samples.append(ProcSample(tid, name, None, cpu, None))

        self._prev_threads = current
        return samples


def system_sample(proc_root=Path("/proc")):
    """부하·메모리 표본 사전."""
    load1, load5, load15 = parse_loadavg(_read(Path(proc_root) / "loadavg"))
    mem = parse_meminfo(_read(Path(proc_root) / "meminfo"))
    swap_used_kb = mem.get("SwapTotal", 0) - mem.get("SwapFree", 0)
    return {"load1": load1, "load5": load5, "load15": load15,
            "mem_available_gb": round(mem.get("MemAvailable", 0) / GIB_KB, 3),
            "mem_total_gb": round(mem.get("MemTotal", 0) / GIB_KB, 3),
            "swap_used_gb": round(swap_used_kb / GIB_KB, 3)}


class RtfCollector:
    """RTF 값을 모아 간격마다 (평균, 최소, 표본 수)로 내준다. 읽기 스레드가 add, 수집 스레드가 take를 부른다."""

    def __init__(self):
        self._lock = threading.Lock()
        self._values = []

    def add_line(self, line):
        """gz topic 출력 한 줄을 받아 RTF 줄이면 모은다."""
        value = parse_rtf(line)
        if value is not None:
            with self._lock:
                self._values.append(value)

    def take(self):
        """지금까지 모은 값의 (평균, 최소, 표본 수)를 내고 비운다. 값이 없으면 (None, None, 0)."""
        with self._lock:
            values, self._values = self._values, []
        if not values:
            return None, None, 0
        return round(sum(values) / len(values), 4), round(min(values), 4), len(values)


def start_rtf_reader(collector, topic):
    """`gz topic -e -t <topic>`을 띄우고 출력 줄을 collector에 넣는 스레드를 시작한다. (자식 Popen)을 돌려준다."""
    proc = subprocess.Popen(["gz", "topic", "-e", "-t", topic], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                            stdin=subprocess.DEVNULL, text=True, bufsize=1)

    def pump():
        """자식 출력이 끝날 때까지 줄을 넘긴다."""
        for line in proc.stdout:
            collector.add_line(line)

    threading.Thread(target=pump, name="perf-probe-rtf", daemon=True).start()
    return proc


def stop_child(proc, timeout_s=3.0):
    """기록기가 띄운 자식만 끝낸다(SIGTERM → 기다림 → SIGKILL)."""
    if proc is None or proc.poll() is not None:
        return
    proc.terminate()
    try:
        proc.wait(timeout=timeout_s)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=timeout_s)


# ── 기록 만들기·요약(순수 함수) ─────────────────────────────────────────────

def label_totals(samples):
    """이름표별 %CPU 합·RSS 합·pid 목록."""
    totals = {}
    for sample in samples:
        if sample.label is None:
            continue
        entry = totals.setdefault(sample.label, {"cpu_pct": 0.0, "rss_mb": 0.0, "pids": []})
        entry["cpu_pct"] = round(entry["cpu_pct"] + sample.cpu_pct, 2)
        entry["rss_mb"] = round(entry["rss_mb"] + (sample.rss_mb or 0.0), 1)
        entry["pids"].append(sample.pid)
    return totals


def pick_rows(samples, top_n):
    """기록할 프로세스 행: %CPU 상위 top_n개 + 이름표가 붙은 모든 프로세스(중복 없이, %CPU 내림차순)."""
    ranked = sorted(samples, key=lambda s: s.cpu_pct, reverse=True)
    chosen = {s.pid: s for s in ranked[:top_n]}
    chosen.update({s.pid: s for s in samples if s.label is not None})
    return sorted(chosen.values(), key=lambda s: s.cpu_pct, reverse=True)


def gz_server_pid(samples):
    """gz 서버 이름표가 붙은 프로세스 가운데 RSS가 가장 큰 것의 pid(없으면 None)."""
    servers = [s for s in samples if s.label == GZ_SERVER_LABEL]
    if not servers:
        return None
    return max(servers, key=lambda s: s.rss_mb or 0.0).pid


def build_record(*, condition, t_s, interval_s, rtf, system, samples, threads, top_n, threads_top, wall=None):
    """간격 한 번의 기록 사전(JSONL 한 줄)."""
    rtf_mean, rtf_min, rtf_count = rtf
    rows = pick_rows(samples, top_n)
    return {
        "wall": wall or dt.datetime.now().isoformat(timespec="seconds"),
        "condition": condition, "t_s": round(t_s, 1), "interval_s": round(interval_s, 1),
        "rtf_mean": rtf_mean, "rtf_min": rtf_min, "rtf_samples": rtf_count,
        **system,
        "labels": label_totals(samples),
        "processes": [{"pid": s.pid, "name": s.name, "label": s.label, "cpu_pct": round(s.cpu_pct, 2),
                       "rss_mb": None if s.rss_mb is None else round(s.rss_mb, 1)} for s in rows],
        "gz_threads": [{"tid": s.pid, "name": s.name, "cpu_pct": round(s.cpu_pct, 2)}
                       for s in sorted(threads, key=lambda s: s.cpu_pct, reverse=True)[:threads_top]],
    }


class RssTracker:
    """pid별 처음·마지막 RSS를 기억해 증가량 상위를 낸다(메모리 감소 원인 찾기용). 수집 스레드만 쓴다."""

    def __init__(self):
        self._seen = {}   # pid → {name, label, first_mb, first_t, last_mb, last_t}

    def add(self, t_s, samples):
        """한 간격의 표본을 반영한다(RSS 없는 프로세스는 건너뜀)."""
        for sample in samples:
            if sample.rss_mb is None:
                continue
            entry = self._seen.get(sample.pid)
            if entry is None or entry["name"] != sample.name:   # 새 pid이거나 pid가 재사용됐다
                self._seen[sample.pid] = {"name": sample.name, "label": sample.label, "first_mb": sample.rss_mb,
                                          "first_t": t_s, "last_mb": sample.rss_mb, "last_t": t_s}
            else:
                entry.update(last_mb=sample.rss_mb, last_t=t_s)

    def top_growth(self, n):
        """RSS 증가량(MB) 상위 n개 목록."""
        rows = [{"pid": pid, "name": e["name"], "label": e["label"],
                 "first_mb": round(e["first_mb"], 1), "last_mb": round(e["last_mb"], 1),
                 "growth_mb": round(e["last_mb"] - e["first_mb"], 1),
                 "span_min": round((e["last_t"] - e["first_t"]) / 60.0, 2)}
                for pid, e in self._seen.items()]
        return sorted(rows, key=lambda r: r["growth_mb"], reverse=True)[:n]


def slope_per_min(points):
    """[(t_s, 값)] 최소제곱 기울기(값/분). 점이 둘 미만이거나 시간이 모두 같으면 None."""
    if len(points) < 2:
        return None

    xs = [t / 60.0 for t, _ in points]
    ys = [v for _, v in points]
    mean_x, mean_y = sum(xs) / len(xs), sum(ys) / len(ys)
    denom = sum((x - mean_x) ** 2 for x in xs)
    if denom == 0:
        return None

    return sum((x - mean_x) * (y - mean_y) for x, y in zip(xs, ys)) / denom


def _mean(values):
    """None을 뺀 평균(값이 없으면 None)."""
    values = [v for v in values if v is not None]
    return round(sum(values) / len(values), 4) if values else None


def summarize(records, segment_min=5.0, rss_growth=None):
    """기록 목록 → 끝 요약 사전.

    구간별(segment_min 분, 시작 기준) RTF 평균(표본 수 가중)·최소, 부하·남은 메모리 평균, 이름표별 %CPU·RSS 평균,
    전체 남은 메모리 기울기(GB/분, 음수면 메모리가 줄고 있음)를 낸다.
    """
    if not records:
        return {"records": 0, "segments": [], "mem_available_slope_gb_per_min": None,
                "rss_growth_top": rss_growth or []}

    segments = {}
    for record in records:
        segments.setdefault(int(record["t_s"] // (segment_min * 60.0)), []).append(record)

    out = []
    for index in sorted(segments):
        group = segments[index]
        weighted = [(r["rtf_mean"], r["rtf_samples"]) for r in group if r.get("rtf_mean") is not None]
        total = sum(n for _, n in weighted)
        labels = sorted({label for r in group for label in r["labels"]})
        out.append({
            "segment": index, "start_min": index * segment_min, "records": len(group),
            "rtf_mean": round(sum(v * n for v, n in weighted) / total, 4) if total else None,
            "rtf_min": min((r["rtf_min"] for r in group if r.get("rtf_min") is not None), default=None),
            "load1": _mean(r["load1"] for r in group),
            "mem_available_gb": _mean(r["mem_available_gb"] for r in group),
            "labels": {label: {"cpu_pct": _mean(r["labels"].get(label, {}).get("cpu_pct") for r in group),
                               "rss_mb": _mean(r["labels"].get(label, {}).get("rss_mb") for r in group)}
                       for label in labels},
        })

    slope = slope_per_min([(r["t_s"], r["mem_available_gb"]) for r in records])
    return {"condition": records[0]["condition"], "records": len(records),
            "duration_min": round(records[-1]["t_s"] / 60.0, 2), "segment_min": segment_min, "segments": out,
            "mem_available_slope_gb_per_min": None if slope is None else round(slope, 4),
            "rss_growth_top": rss_growth or []}


# ── 실행 ──────────────────────────────────────────────────────────────────

def build_parser():
    """명령줄 인자."""
    parser = argparse.ArgumentParser(description="통합 실행 옆 부하 기록기(#747)")
    parser.add_argument("--condition", required=True, help="비교 조건 이름(base·cam15·lazy·nogui 등), 모든 기록에 남김")
    parser.add_argument("--out", required=True, help="출력 앞부분 경로(예: logs/perf/base → base.jsonl 등)")
    parser.add_argument("--interval-s", type=float, default=60.0, help="기록 간격(s, 기본 60)")
    parser.add_argument("--duration-s", type=float, default=0.0, help="이 시간 뒤 끝냄(0 = Ctrl-C까지)")
    parser.add_argument("--top", type=int, default=10, help="기록할 %%CPU 상위 프로세스 수(이름표 붙은 것은 따로 늘 기록)")
    parser.add_argument("--threads-top", type=int, default=8, help="기록할 gz 서버 스레드 수")
    parser.add_argument("--watch", action="append", default=[], help="추가 이름표=정규식(cmdline에 맞춤), 여러 번 가능")
    parser.add_argument("--stats-topic", default="/stats", help="Gazebo 통계 토픽(기본 /stats)")
    parser.add_argument("--no-rtf", action="store_true", help="gz topic을 띄우지 않음(RTF 칸은 비움)")
    parser.add_argument("--segment-min", type=float, default=5.0, help="요약 구간 길이(분)")
    parser.add_argument("--rss-top", type=int, default=10, help="요약에 남길 RSS 증가량 상위 수")
    return parser


def _validate(parser, args):
    """인자 범위 검사(틀리면 parser.error로 끝냄)."""
    if not args.interval_s > 0:
        parser.error("--interval-s must be > 0")
    if args.duration_s < 0:
        parser.error("--duration-s must be >= 0")
    if args.top < 0 or args.threads_top < 0 or args.rss_top < 0:
        parser.error("--top/--threads-top/--rss-top must be >= 0")
    if not args.segment_min > 0:
        parser.error("--segment-min must be > 0")
    try:
        return compile_watch(list(DEFAULT_WATCH) + [parse_watch_arg(text) for text in args.watch])
    except ValueError as exc:
        parser.error(str(exc))


def main(argv=None):
    """간격마다 기록하고 끝나면 요약을 쓴다."""
    parser = build_parser()
    args = parser.parse_args(argv)
    watch = _validate(parser, args)

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    jsonl_path = out.with_name(out.name + ".jsonl")
    csv_path = out.with_name(out.name + "_processes.csv")
    summary_path = out.with_name(out.name + "_summary.json")

    # 1. RTF 읽기 자식(기록기 자신과 이 자식은 프로세스 표본에서 뺀다)
    collector = RtfCollector()
    rtf_proc = None if args.no_rtf else start_rtf_reader(collector, args.stats_topic)
    exclude = {os.getpid()} | ({rtf_proc.pid} if rtf_proc is not None else set())
    sampler = ProcSampler(watch, exclude_pids=exclude)
    rss = RssTracker()
    records = []

    # 2. 기준 표본(첫 %CPU 계산용)
    start = time.monotonic()
    previous = start
    baseline = sampler.sample()
    server_pid = gz_server_pid(baseline)
    if server_pid is not None:
        sampler.thread_sample(server_pid)
    collector.take()
    print(f"[perf_probe] 조건={args.condition} 간격={args.interval_s}s gz 서버 pid={server_pid} → {jsonl_path}",
          flush=True)

    # 3. 간격마다 기록
    try:
        with open(jsonl_path, "a", encoding="utf-8") as jsonl, open(csv_path, "a", newline="", encoding="utf-8") as rows:
            writer = csv.writer(rows)
            if rows.tell() == 0:
                writer.writerow(["wall", "condition", "t_s", "pid", "name", "label", "cpu_pct", "rss_mb"])

            tick = 0
            while True:
                # 기록 시각은 시작 기준 간격의 배수로 잡는다(표본에 걸린 시간만큼 밀리지 않게)
                tick += 1
                if args.duration_s and tick * args.interval_s > args.duration_s + 1e-6:
                    break
                time.sleep(max(0.0, start + tick * args.interval_s - time.monotonic()))

                now = time.monotonic()
                samples = sampler.sample()
                pid = gz_server_pid(samples)
                if pid != server_pid:   # gz 서버가 새로 뜨거나 바뀌면 스레드 기준을 다시 잡는다
                    server_pid = pid
                    if pid is not None:
                        sampler.thread_sample(pid)
                threads = sampler.thread_sample(pid) if pid is not None else []

                record = build_record(condition=args.condition, t_s=now - start, interval_s=now - previous,
                                      rtf=collector.take(), system=system_sample(), samples=samples, threads=threads,
                                      top_n=args.top, threads_top=args.threads_top)
                previous = now
                records.append(record)
                rss.add(record["t_s"], samples)

                jsonl.write(json.dumps(record, ensure_ascii=False) + "\n")
                jsonl.flush()
                for row in record["processes"]:
                    writer.writerow([record["wall"], args.condition, record["t_s"], row["pid"], row["name"],
                                     row["label"] or "", row["cpu_pct"], row["rss_mb"]])
                rows.flush()
                print(f"[perf_probe] t={record['t_s']:.0f}s rtf={record['rtf_mean']} min={record['rtf_min']} "
                      f"load1={record['load1']} mem_avail={record['mem_available_gb']}GB", flush=True)
    except KeyboardInterrupt:
        print("[perf_probe] 중단 신호, 요약을 씀", flush=True)
    finally:
        stop_child(rtf_proc)

    # 4. 끝 요약
    summary = summarize(records, args.segment_min, rss.top_growth(args.rss_top))
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({k: summary[k] for k in ("records", "mem_available_slope_gb_per_min")}, ensure_ascii=False),
          flush=True)
    print(f"[perf_probe] 요약 → {summary_path}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
