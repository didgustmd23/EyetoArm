"""scripts/perf_probe.py 단위시험(#747): 가짜 /proc 글·폴더로 해석·표본·요약 계산을 확인한다(ROS·Gazebo 없음)."""
import importlib.util
import json
import sys
from pathlib import Path

import pytest

_ROOT = Path(__file__).resolve().parents[2]


def _load():
    """기록기 모듈을 파일 경로로 불러 돌려준다."""
    spec = importlib.util.spec_from_file_location("perf_probe_under_test", _ROOT / "scripts" / "perf_probe.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


probe = _load()


def _stat(pid, name, utime, stime, state="S"):
    """/proc/<pid>/stat 한 줄 대역(utime·stime은 0부터 센 상태 뒤 11·12번째)."""
    after = [state] + ["0"] * 10 + [str(utime), str(stime)] + ["0"] * 30
    return f"{pid} ({name}) " + " ".join(after) + "\n"


class FakeProc:
    """tmp_path 아래 가짜 /proc 폴더."""

    def __init__(self, root: Path) -> None:
        self.root = root
        (root / "loadavg").write_text("2.50 1.75 1.00 3/900 12345\n")
        (root / "meminfo").write_text("MemTotal:       16777216 kB\nMemAvailable:    8388608 kB\n"
                                      "SwapTotal:       2097152 kB\nSwapFree:        1048576 kB\n")

    def process(self, pid, name, ticks, rss_kb, cmdline, threads=None):
        """프로세스 하나(그리고 스레드)를 쓴다. ticks는 utime(stime 0)."""
        base = self.root / str(pid)
        base.mkdir(exist_ok=True)
        (base / "stat").write_text(_stat(pid, name, ticks, 0))
        status = "Name:\t%s\n" % name + ("" if rss_kb is None else f"VmRSS:\t{rss_kb} kB\n")
        (base / "status").write_text(status)
        (base / "cmdline").write_text("\0".join(cmdline) + "\0")
        for tid, (tname, tticks) in (threads or {}).items():
            task = base / "task" / str(tid)
            task.mkdir(parents=True, exist_ok=True)
            (task / "stat").write_text(_stat(tid, tname, tticks, 0))


class Clock:
    """단조 시계 대역."""

    def __init__(self) -> None:
        self.t = 0.0

    def __call__(self) -> float:
        return self.t


def _watch():
    """기본 이름표 목록(컴파일)."""
    return probe.compile_watch(probe.DEFAULT_WATCH)


def test_parse_proc_stat_handles_spaces_and_parens_in_name():
    """이름에 빈칸·괄호가 있어도 마지막 ')'로 잘라 utime+stime을 읽는다."""
    assert probe.parse_proc_stat(_stat(7, "gz (sim) x", 120, 30)) == ("gz (sim) x", 150)


def test_parse_status_meminfo_loadavg_and_rtf():
    """VmRSS·meminfo·loadavg·RTF 줄을 읽고, 해당 줄이 없으면 None이다."""
    assert probe.parse_status_rss_kb("Name:\tx\nVmRSS:\t  2048 kB\n") == 2048
    assert probe.parse_status_rss_kb("Name:\tkthreadd\n") is None
    assert probe.parse_meminfo("MemAvailable:  100 kB\nHugePages_Total:   0\n")["MemAvailable"] == 100
    assert probe.parse_loadavg("0.5 0.25 0.1 1/2 3\n") == (0.5, 0.25, 0.1)
    assert probe.parse_rtf("real_time_factor: 0.9875\n") == 0.9875
    assert probe.parse_rtf("  real_time_factor: 1e-3") == 0.001
    assert probe.parse_rtf("sim_time {") is None


def test_default_watch_labels_match_stack_processes():
    """기본 이름표가 통합 실행 프로세스 명령줄에 맞고 엉뚱한 것에는 붙지 않는다."""
    watch = _watch()
    cases = {
        "/x/lib/ur5e_moveit_config/eyetoarm_gz_server world.sdf gz-physics": "gz_server",
        "ruby /usr/bin/gz sim -s -r world.sdf": "gz_server",
        "ruby /usr/bin/gz sim -g --force-version 8": "gz_gui",
        "/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge /clock@x --ros-args": "parameter_bridge",
        "/x/lib/robot_server_package/display_relay --aux-cameras on-demand": "display_relay",
        "/venv/bin/python -m eyetoarm.vision.ai_process_child --fd 5": "ai_child",
        "python3 scripts/run_pipeline.py --source ros": "run_pipeline",
        "/x/lib/eyetoarm_amr/lift --ros-args -r __ns:=/amr1": "lift",
        "/opt/ros/jazzy/lib/nav2_controller/controller_server --ros-args": "nav2",
        "/opt/ros/jazzy/lib/nav2_amcl/amcl --ros-args": "nav2",
    }
    for cmdline, label in cases.items():
        assert probe.match_label(cmdline, watch) == label, cmdline

    for other in ("bash", "python3 lifter_tool.py", "gz topic -e -t /stats", "code --server"):
        assert probe.match_label(other, watch) is None, other


def test_watch_argument_parsing_and_bad_regex():
    """--watch는 이름표=정규식 꼴만 받고, 틀린 정규식은 ValueError다."""
    assert probe.parse_watch_arg("mosq=mosquitto") == ("mosq", "mosquitto")
    for bad in ("nolabel", "=x", "x="):
        with pytest.raises(ValueError):
            probe.parse_watch_arg(bad)
    with pytest.raises(ValueError):
        probe.compile_watch([("bad", "(")])


def test_cpu_percent_from_tick_delta():
    """틱 차이·간격·CLK_TCK로 %CPU(코어 하나 100)를 내고, 간격 0이나 틱 역행은 0이다."""
    assert probe.cpu_percent(100, 400, 2.0, 100) == pytest.approx(150.0)
    assert probe.cpu_percent(100, 400, 0.0, 100) == 0.0
    assert probe.cpu_percent(400, 100, 1.0, 100) == 0.0


def test_sampler_cpu_rss_labels_and_threads(tmp_path):
    """두 번 표본: 처음은 %CPU 0, 다음은 틱 차이로 계산하고 RSS·이름표·제외 pid·스레드 %CPU가 맞다."""
    fake = FakeProc(tmp_path)
    fake.process(10, "eyetoarm_gz_ser", 1000, 2_097_152, ["/x/eyetoarm_gz_server", "w.sdf"],
                 threads={10: ("eyetoarm_gz_ser", 500), 11: ("Physics", 300)})
    fake.process(20, "display_relay", 50, 102_400, ["/x/display_relay"])
    fake.process(30, "python3", 5, 10_240, ["python3", "scripts/perf_probe.py"])
    fake.process(2, "kthreadd", 0, None, [])
    clock = Clock()
    sampler = probe.ProcSampler(_watch(), proc_root=tmp_path, clk_tck=100, clock=clock, exclude_pids={30})

    first = {s.pid: s for s in sampler.sample()}
    sampler.thread_sample(10)
    assert set(first) == {10, 20, 2}
    assert all(s.cpu_pct == 0.0 for s in first.values())
    assert first[10].label == "gz_server" and first[10].rss_mb == pytest.approx(2048.0)
    assert first[2].rss_mb is None

    clock.t = 10.0
    fake.process(10, "eyetoarm_gz_ser", 2500, 2_150_400, ["/x/eyetoarm_gz_server", "w.sdf"],
                 threads={10: ("eyetoarm_gz_ser", 600), 11: ("Physics", 1200)})
    fake.process(20, "display_relay", 150, 102_400, ["/x/display_relay"])
    second = {s.pid: s for s in sampler.sample()}
    threads = {s.pid: s for s in sampler.thread_sample(10)}

    assert second[10].cpu_pct == pytest.approx(150.0)
    assert second[20].cpu_pct == pytest.approx(10.0)
    assert threads[11].name == "Physics" and threads[11].cpu_pct == pytest.approx(90.0)
    assert threads[10].cpu_pct == pytest.approx(10.0)


def test_sampler_skips_process_that_vanishes_mid_read(tmp_path):
    """stat만 있고 status·cmdline이 없는(읽는 사이 끝난) 프로세스는 그 간격에서 빠진다."""
    fake = FakeProc(tmp_path)
    fake.process(10, "ok", 1, 1024, ["ok"])
    (tmp_path / "11").mkdir()
    (tmp_path / "11" / "stat").write_text(_stat(11, "gone", 1, 0))

    samples = probe.ProcSampler(_watch(), proc_root=tmp_path, clk_tck=100, clock=Clock()).sample()

    assert [s.pid for s in samples] == [10]
    assert probe.ProcSampler(_watch(), proc_root=tmp_path, clk_tck=100).thread_sample(99) == []


def test_system_sample_reads_load_and_memory(tmp_path):
    """부하·남은 메모리·전체 메모리·스왑 사용량을 GB로 낸다."""
    system = probe.system_sample(FakeProc(tmp_path).root)

    assert system == {"load1": 2.5, "load5": 1.75, "load15": 1.0, "mem_available_gb": 8.0, "mem_total_gb": 16.0,
                      "swap_used_gb": 1.0}


def test_rtf_collector_mean_min_and_reset():
    """RTF 줄만 모아 평균·최소·표본 수를 내고 비우며, 값이 없으면 (None, None, 0)이다."""
    collector = probe.RtfCollector()
    for line in ("sim_time {", "real_time_factor: 1.0", "real_time_factor: 0.5", "real_time_factor: 0.9"):
        collector.add_line(line)

    assert collector.take() == (0.8, 0.5, 3)
    assert collector.take() == (None, None, 0)


def test_build_record_keeps_top_and_all_labelled_processes():
    """기록은 %CPU 상위 N개와 이름표가 붙은 프로세스를 모두 담고, 이름표별 합과 스레드 상위를 낸다."""
    samples = [probe.ProcSample(1, "busy", None, 90.0, 10.0), probe.ProcSample(2, "gz", "gz_server", 80.0, 2000.0),
               probe.ProcSample(3, "relay", "display_relay", 1.0, 100.0),
               probe.ProcSample(4, "b1", "parameter_bridge", 5.0, 50.0),
               probe.ProcSample(5, "b2", "parameter_bridge", 6.0, 60.0), probe.ProcSample(6, "idle", None, 0.5, 1.0)]
    threads = [probe.ProcSample(10, "a", None, 5.0, None), probe.ProcSample(11, "b", None, 50.0, None)]

    record = probe.build_record(condition="base", t_s=60.0, interval_s=60.0, rtf=(0.9, 0.8, 300),
                                system={"load1": 1.0, "mem_available_gb": 4.0}, samples=samples, threads=threads,
                                top_n=1, threads_top=1, wall="2026-12-12T10:00:00")

    assert [p["pid"] for p in record["processes"]] == [1, 2, 5, 4, 3]
    assert record["labels"]["parameter_bridge"] == {"cpu_pct": 11.0, "rss_mb": 110.0, "pids": [4, 5]}
    assert record["gz_threads"] == [{"tid": 11, "name": "b", "cpu_pct": 50.0}]
    assert (record["condition"], record["rtf_mean"], record["rtf_samples"]) == ("base", 0.9, 300)
    assert probe.gz_server_pid(samples) == 2
    assert probe.gz_server_pid(samples[:1]) is None
    json.dumps(record)   # JSONL로 쓸 수 있어야 한다


def test_rss_tracker_growth_and_pid_reuse():
    """pid별 처음→마지막 RSS 증가량 상위를 내고, 같은 pid라도 이름이 바뀌면 새 프로세스로 본다."""
    tracker = probe.RssTracker()
    tracker.add(0.0, [probe.ProcSample(1, "gz", "gz_server", 0, 1000.0), probe.ProcSample(2, "x", None, 0, 50.0)])
    tracker.add(600.0, [probe.ProcSample(1, "gz", "gz_server", 0, 1600.0), probe.ProcSample(2, "x", None, 0, 40.0)])
    tracker.add(900.0, [probe.ProcSample(2, "new", None, 0, 70.0), probe.ProcSample(3, "k", None, 0, None)])

    top = tracker.top_growth(5)

    assert top[0] == {"pid": 1, "name": "gz", "label": "gz_server", "first_mb": 1000.0, "last_mb": 1600.0,
                      "growth_mb": 600.0, "span_min": 10.0}
    assert {"pid": 2, "name": "new"}.items() <= top[1].items() and top[1]["growth_mb"] == 0.0
    assert len(top) == 2
    assert tracker.top_growth(1) == top[:1]


def test_slope_per_min():
    """남은 메모리 기울기(값/분): 10분에 2 GB 줄면 -0.2, 점이 모자라거나 시간이 같으면 None."""
    assert probe.slope_per_min([(0, 10.0), (300, 9.0), (600, 8.0)]) == pytest.approx(-0.2)
    assert probe.slope_per_min([(0, 1.0)]) is None
    assert probe.slope_per_min([(60, 1.0), (60, 2.0)]) is None


def _record(t_s, rtf_mean, rtf_min, samples, mem, gz_cpu):
    """요약 시험용 최소 기록."""
    return {"condition": "cam15", "t_s": t_s, "rtf_mean": rtf_mean, "rtf_min": rtf_min, "rtf_samples": samples,
            "load1": 2.0, "mem_available_gb": mem, "labels": {"gz_server": {"cpu_pct": gz_cpu, "rss_mb": 1000.0}}}


def test_summarize_segments_and_memory_slope():
    """구간별 RTF는 표본 수 가중 평균·최소, 없는 RTF는 빼고, 남은 메모리 기울기를 GB/분으로 낸다."""
    records = [_record(60, 1.0, 0.9, 100, 10.0, 100.0), _record(120, 0.5, 0.4, 300, 9.8, 120.0),
               _record(360, None, None, 0, 9.0, 140.0)]

    summary = probe.summarize(records, segment_min=5.0, rss_growth=[{"pid": 1}])

    first, second = summary["segments"]
    assert (first["start_min"], first["records"], first["rtf_mean"], first["rtf_min"]) == (0.0, 2, 0.625, 0.4)
    assert first["labels"]["gz_server"]["cpu_pct"] == 110.0
    assert (second["start_min"], second["rtf_mean"], second["rtf_min"]) == (5.0, None, None)
    assert summary["mem_available_slope_gb_per_min"] == pytest.approx(-0.2, abs=1e-3)
    assert summary["condition"] == "cam15" and summary["records"] == 3 and summary["rss_growth_top"] == [{"pid": 1}]
    assert probe.summarize([])["records"] == 0


def test_main_writes_jsonl_csv_and_summary(tmp_path, monkeypatch):
    """짧은 실행(gz 없이 --no-rtf): 간격 기록 JSONL·프로세스 CSV·요약 JSON을 쓴다."""
    monkeypatch.setattr(probe.time, "sleep", lambda _s: None)
    times = iter([0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0])
    monkeypatch.setattr(probe.time, "monotonic", lambda: next(times))
    out = tmp_path / "perf" / "base"

    assert probe.main(["--condition", "base", "--out", str(out), "--no-rtf", "--interval-s", "1",
                       "--duration-s", "2"]) == 0

    lines = (tmp_path / "perf" / "base.jsonl").read_text().splitlines()
    assert len(lines) == 2 and all(json.loads(line)["condition"] == "base" for line in lines)
    assert (tmp_path / "perf" / "base_processes.csv").read_text().startswith("wall,condition,t_s,pid")
    summary = json.loads((tmp_path / "perf" / "base_summary.json").read_text())
    assert summary["records"] == 2 and summary["condition"] == "base"


@pytest.mark.parametrize("args", [["--interval-s", "0"], ["--duration-s", "-1"], ["--top", "-1"],
                                  ["--watch", "bad"], ["--watch", "x=("], ["--segment-min", "0"]])
def test_bad_arguments_stop_before_anything(tmp_path, args):
    """잘못된 인자는 파일을 만들기 전에 끝낸다."""
    with pytest.raises(SystemExit):
        probe.main(["--condition", "c", "--out", str(tmp_path / "o" / "x"), "--no-rtf", *args])
    assert not (tmp_path / "o").exists()
