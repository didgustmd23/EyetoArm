#!/usr/bin/env python3
"""통합 실행 측정 폴더에서 분류·물류·복구·안전·배터리·RTF 지표를 뽑아 JSON과 마크다운 표로 낸다.

    python3 scripts/integration_metrics.py <측정 폴더> [<측정 폴더> ...] [--json out.json] [--md out.md]

측정 폴더 하나 = 통합 실행 1회. 아래 파일을 읽고, 없으면 그 지표는 「자료 없음」(JSON에서는 null)으로 둔다.

| 파일 | 내용 |
|---|---|
| `meta.env` | `key=value` 줄. `start_wall`·`stop_wall`(벽시계 초), `start_sim`·`stop_sim`(시뮬 초), `commit` 등 |
| `clock.csv` | `wall_s,sim_s`. /clock 대 벽시계 표본 |
| `home.csv` | `sim_s,wall_s,dev_rad`. 팔 관절 6개와 HOME의 최대 차 |
| `mqtt.jsonl` | `{"wall": 초, "topic": …, "payload": …}` 줄(배터리 잔량, 같은 이름의 다른 VDA 발행자 확인) |
| `**/sort_runs.jsonl` | C 분류 사건 기록(`time_utc`는 벽시계) |
| `**/agent_events/*.jsonl` | 중앙 에이전트 사건 기록(`sim_time_ns`, `wall_time`) |
| `launch.log` | 쥔 채 HOME 잠김 줄(`holding a part after`) 수, ROS 로그 시각이 START~STOP 밖인 줄은 뺀다 |

측정 구간은 meta의 START~STOP(벽시계)이다. 구간 안에 받은 목표만 세고, 그 결과는 STOP 뒤에 와도 넣는다.
벽시계만 있는 C 기록은 clock.csv를 선형 보간해 시뮬 시각으로 바꾼다. 시간 지표는 모두 시뮬 초다.
ROS 없이 표준 라이브러리만 쓴다.
"""
from __future__ import annotations

import argparse
import bisect
import json
import re
import statistics
import sys
from collections import Counter
from datetime import datetime
from pathlib import Path

BOLTS = ("BOLT_A", "BOLT_B")
ARM_LIMIT_S = 8.0               # 팔 시간 기준(설계·사용자 기준, 12-16 보고서 §3)
HOME_TOL_RAD = 0.01             # HOME 판정 허용치(gazebo_sort_executor.at_home 기본값과 같음)
RTF_WINDOW_S = 180.0            # RTF 구간 길이(벽시계 3분)
HOLD_LINE = "holding a part after"
LOG_STAMP = re.compile(r"\] \[(\d+\.\d+)\] \[")   # ROS 로그 줄 "[WARN] [초] [노드]"의 벽시계 초
NO_DATA = "자료 없음"


# ---------------------------------------------------------------- 읽기

def read_meta(folder: Path) -> dict:
    """meta.env를 dict로. 숫자처럼 보이는 값은 float으로 바꾼다. 파일이 없으면 빈 dict."""
    path = folder / "meta.env"
    meta = {}

    if not path.is_file():
        return meta

    for line in path.read_text(encoding="utf-8").splitlines():
        key, sep, value = line.partition("=")

        if not sep:
            continue

        try:
            meta[key.strip()] = float(value)
        except ValueError:
            meta[key.strip()] = value.strip()

    return meta


def read_jsonl(paths) -> tuple[list[dict], int]:
    """jsonl 파일들을 읽어 (줄 목록, 해석 못 한 줄 수). 잘린 마지막 줄 등은 세기만 하고 건너뛴다."""
    rows, bad = [], 0

    for path in paths:
        with open(path, encoding="utf-8", errors="replace") as handle:
            for line in handle:
                line = line.strip()

                if not line:
                    continue

                try:
                    value = json.loads(line)
                except json.JSONDecodeError:
                    bad += 1
                    continue

                if isinstance(value, dict):
                    rows.append(value)
                else:
                    bad += 1

    return rows, bad


def read_csv(path: Path) -> list[list[float]]:
    """머리줄 하나가 있는 숫자 CSV를 행 목록으로. 숫자가 아닌 행은 건너뛴다. 없으면 빈 목록."""
    rows = []

    if not path.is_file():
        return rows

    with open(path, encoding="utf-8") as handle:
        next(handle, None)

        for line in handle:
            try:
                rows.append([float(cell) for cell in line.strip().split(",")])
            except ValueError:
                continue

    return rows


def utc_to_wall(text: str) -> float | None:
    """C 기록의 `time_utc`(ISO 8601, 시간대 포함)를 유닉스 초로. 틀리면 None."""
    try:
        return datetime.fromisoformat(text).timestamp()
    except (TypeError, ValueError):
        return None


class Clock:
    """벽시계 ↔ 시뮬 시각 변환(clock.csv 선형 보간). 표본 범위 밖은 None."""

    def __init__(self, rows: list[list[float]]):
        """rows: [wall_s, sim_s] 목록. 벽시계 순으로 정렬해 둔다."""
        pairs = sorted((row[0], row[1]) for row in rows if len(row) >= 2)
        self.wall = [pair[0] for pair in pairs]
        self.sim = [pair[1] for pair in pairs]

    def __bool__(self):
        """표본이 둘 이상이어야 보간할 수 있다."""
        return len(self.wall) >= 2

    def to_sim(self, wall: float | None) -> float | None:
        """벽시계 초 → 시뮬 초."""
        if wall is None or not self or wall < self.wall[0] or wall > self.wall[-1]:
            return None

        i = bisect.bisect_left(self.wall, wall)

        if self.wall[i] == wall:
            return self.sim[i]

        w0, w1, s0, s1 = self.wall[i - 1], self.wall[i], self.sim[i - 1], self.sim[i]

        return s0 + (s1 - s0) * (wall - w0) / (w1 - w0)


# ---------------------------------------------------------------- 통계 도우미

def stats(values: list[float], limit: float | None = None) -> dict:
    """개수·중앙값·평균·최소·최대(와 limit 이하 비율). 비면 개수 0과 나머지 None."""
    out = {"n": len(values), "median": None, "mean": None, "min": None, "max": None}

    if values:
        out.update(median=statistics.median(values), mean=statistics.fmean(values),
                   min=min(values), max=max(values))

    if limit is not None:
        within = sum(1 for value in values if value <= limit)
        out["within_limit"] = within
        out["within_ratio"] = within / len(values) if values else None

    return out


def ratio(part: int, whole: int) -> float | None:
    """나누는 수가 0이면 None."""
    return part / whole if whole else None


# ---------------------------------------------------------------- 지표

def sort_metrics(sort_rows: list[dict], start_wall: float, stop_wall: float, sim_span_s: float | None) -> dict:
    """분류 목표 수·결과별 수·성공률(취소 제외)·시간당 성공 수."""
    received = {}

    for row in sort_rows:
        if row.get("event") != "goal_received":
            continue

        wall = utc_to_wall(row.get("time_utc"))

        if wall is not None and start_wall <= wall <= stop_wall:
            received[row.get("goal_id")] = row

    results = {}

    for row in sort_rows:
        if row.get("event") == "goal_result" and row.get("goal_id") in received:
            results[row["goal_id"]] = row

    counts = {"succeeded": 0, "failed": 0, "canceled": 0, "missed": 0, "no_result": 0}
    reasons = {}

    for goal_id in received:
        result = results.get(goal_id)

        if result is None:
            counts["no_result"] += 1
            continue

        status, reason = result.get("status"), result.get("reason") or ""

        if status == "SUCCEEDED":
            counts["succeeded"] += 1
        elif status == "CANCELED":
            counts["canceled"] += 1
        elif reason == "MISSED":
            counts["missed"] += 1
        else:
            counts["failed"] += 1      # FAILED(MISSED 외)·EXPIRED

        if status != "SUCCEEDED":
            key = f"{status}:{reason}"
            reasons[key] = reasons.get(key, 0) + 1

    decided = len(received) - counts["canceled"] - counts["no_result"]
    per_hour = counts["succeeded"] * 3600.0 / sim_span_s if sim_span_s else None

    return {"goals": len(received), **counts, "not_succeeded_reasons": reasons,
            "success_rate_excl_canceled": ratio(counts["succeeded"], decided),
            "success_per_sim_hour": per_hour, "_received": received, "_results": results}


def arm_metrics(sort_rows: list[dict], received: dict, results: dict, clock: Clock,
                home_rows: list[list[float]]) -> dict:
    """성공한 목표의 「목표 받음 → 상자 도착」과 「목표 받음 → HOME」(시뮬 초).

    받은 시각은 벽시계를 clock.csv로 보간한 시뮬 시각, 상자 도착은 C 기록의 `arrived_stamp_ns`(시뮬)다.
    HOME은 상자 도착 뒤 처음으로 관절 6개가 모두 HOME에서 0.01 rad 안에 든 home.csv 표본이다. 다음 목표를
    받기 전에 HOME에 오지 않았으면(HOME을 거치지 않고 다음 목표로 감) HOME 시간은 재지 않는다.
    """
    arrivals = {row["goal_id"]: row for row in sort_rows
                if row.get("event") == "bin_arrival" and row.get("goal_id") in received}
    received_sim = {goal_id: clock.to_sim(utc_to_wall(row.get("time_utc"))) for goal_id, row in received.items()}
    starts = sorted(value for value in received_sim.values() if value is not None)
    home_sim = [row[0] for row in home_rows if len(row) >= 3 and row[2] <= HOME_TOL_RAD]
    to_bin, to_home, skipped_home = [], [], 0

    for goal_id, result in results.items():
        if result.get("status") != "SUCCEEDED":
            continue

        t0 = received_sim.get(goal_id)
        arrival = arrivals.get(goal_id, {}).get("arrived_stamp_ns") or result.get("arrived_stamp_ns")

        if t0 is None or not arrival:
            continue

        t_bin = arrival / 1e9
        to_bin.append(t_bin - t0)

        if not home_sim:
            continue

        i = bisect.bisect_left(home_sim, t_bin)
        j = bisect.bisect_right(starts, t0)
        next_goal = starts[j] if j < len(starts) else None

        if i < len(home_sim) and (next_goal is None or home_sim[i] <= next_goal):
            to_home.append(home_sim[i] - t0)
        else:
            skipped_home += 1

    home = stats(to_home, ARM_LIMIT_S) if home_rows else None

    if home is not None:
        home["not_measured"] = skipped_home

    return {"goal_to_bin_s": stats(to_bin, ARM_LIMIT_S) if clock else None, "goal_to_home_s": home}


def window_rows(agent_rows: list[dict], start_wall: float, stop_wall: float) -> list[dict]:
    """중앙 에이전트 사건 중 측정 구간(벽시계) 안의 것, 시뮬 시각 순."""
    rows = [row for row in agent_rows if start_wall <= float(row.get("wall_time") or 0) <= stop_wall]

    return sorted(rows, key=lambda row: row.get("sim_time_ns") or 0)


def count_match(succeeded: int, agent_window: list[dict]) -> dict | None:
    """분류 성공 수와 중앙 에이전트가 반영한 볼트 개수(`count` 사건 applied 수)가 같은지."""
    counts = [row for row in agent_window if row.get("event") == "count"]

    if not counts:
        return None

    applied = sum(1 for row in counts if row.get("applied") and row.get("part_class") in BOLTS)

    return {"sort_succeeded": succeeded, "agent_bolt_applied": applied, "match": succeeded == applied}


def logistics_metrics(agent_window: list[dict], stop_sim_ns: int | None) -> dict | None:
    """만재 → 교체 → 출하 → 복귀 구간, 운반 작업 성공률·시간, 볼트 보류 총 시간(시뮬 초)."""
    if not agent_window:
        return None

    tasks = {}

    for row in agent_window:
        if row.get("event") == "task" and row.get("kind") == "MOVE_PALLET":
            entry = tasks.setdefault(row["task_id"], {"plan_id": row.get("plan_id", ""),
                                                      "pallet_id": row.get("pallet_id", "")})
            entry.setdefault(row.get("state"), row["sim_time_ns"] / 1e9)

            if row.get("state") == "FAILED":
                entry.setdefault("reason", row.get("reason", ""))

    # 성공률은 분류와 같이 취소(STOP 등)를 뺀 성공 + 실패 기준이다
    done = [task for task in tasks.values() if "SUCCEEDED" in task or "FAILED" in task]
    ok = [task for task in done if "SUCCEEDED" in task]
    failed_reasons = dict(Counter(task.get("reason", "") for task in done if "SUCCEEDED" not in task))
    carry = [task["SUCCEEDED"] - task["RUNNING"] for task in ok if "RUNNING" in task]

    cycles = []
    decisions = [row for row in agent_window if row.get("event") == "decision"]

    for task in sorted(tasks.values(), key=lambda value: value.get("PENDING", 0)):
        if not task["plan_id"].startswith("SWAP/") or "PENDING" not in task:
            continue

        pallet, t_full = task["pallet_id"], task["PENDING"]
        full = [row["sim_time_ns"] / 1e9 for row in decisions
                if row.get("kind") == "DEACTIVATE" and row.get("pallet_id") == pallet
                and row["sim_time_ns"] / 1e9 <= t_full]
        t_full = full[-1] if full else t_full
        active = [row["sim_time_ns"] / 1e9 for row in decisions
                  if row.get("kind") == "ACTIVATE" and row.get("pallet_id") != pallet
                  and row["sim_time_ns"] / 1e9 >= t_full]
        t_ship = task.get("SUCCEEDED")
        fill = [other.get("SUCCEEDED") for other in tasks.values()
                if other["plan_id"].startswith("FILL/") and other["pallet_id"] == pallet
                and other.get("PENDING", -1) >= (t_ship or float("inf"))]
        t_back = min((value for value in fill if value is not None), default=None)
        cycles.append({"pallet": pallet, "full_s": t_full,
                       "swap_s": active[0] - t_full if active else None,
                       "ship_s": t_ship - t_full if t_ship is not None else None,
                       "return_s": t_back - t_ship if t_back is not None and t_ship is not None else None,
                       "full_to_return_s": t_back - t_full if t_back is not None else None})

    return {"move_tasks": len(tasks), "move_finished": len(done), "move_succeeded": len(ok),
            "move_success_rate": ratio(len(ok), len(done)), "move_failed_reasons": failed_reasons,
            "carry_s": stats(carry),
            "cycles": cycles, "full_count": len(cycles),
            "completed_cycles": sum(1 for cycle in cycles if cycle["full_to_return_s"] is not None),
            "bolt_hold_s": bolt_hold(decisions, stop_sim_ns)}


def bolt_hold(decisions: list[dict], stop_sim_ns: int | None) -> float:
    """볼트(A·B 중 하나라도)가 HOLD였던 시뮬 시간 합. 끝나지 않은 보류는 STOP 시각까지 센다."""
    held, since, total = set(), None, 0.0

    for row in decisions:
        if row.get("kind") != "SET_SORT_PLAN" or row.get("part_class") not in BOLTS:
            continue

        t = row["sim_time_ns"] / 1e9

        if row.get("value") == "HOLD":
            if not held:
                since = t
            held.add(row["part_class"])
        else:
            held.discard(row["part_class"])

            if not held and since is not None:
                total += t - since
                since = None

    if held and since is not None and stop_sim_ns:
        total += max(0.0, stop_sim_ns / 1e9 - since)

    return total


def recovery_metrics(agent_window: list[dict], launch_log: Path, procedure_commands,
                     start_wall: float | None = None, stop_wall: float | None = None) -> dict:
    """잠김 수, 자동 복구 시도·성공, 사람 개입(측정 절차의 START·STOP을 뺀 외부 명령) 수.

    잠김 줄은 ROS 로그 시각([1797512415.22])이 START~STOP 밖이면 뺀다(STOP 때 쥔 채 멈춘 줄 등).
    시각이 없는 줄은 센다.
    """
    locks = None

    if launch_log.is_file():
        locks = 0

        with open(launch_log, encoding="utf-8", errors="replace") as handle:
            for line in handle:
                if HOLD_LINE not in line:
                    continue

                stamp = LOG_STAMP.search(line)

                if stamp and start_wall is not None and stop_wall is not None \
                        and not start_wall <= float(stamp.group(1)) <= stop_wall:
                    continue

                locks += 1

    rec = [row for row in agent_window if row.get("event") == "recovery"]
    auto = [row for row in rec if row.get("phase") == "start" and row.get("initiator") == "AGENT"]
    auto_ok = [row for row in rec if row.get("phase") == "result" and row.get("initiator") == "AGENT"
               and row.get("accepted")]
    human = [row for row in agent_window if row.get("event") == "command"
             and row.get("requester") != "AGENT" and row.get("command") not in procedure_commands]

    return {"hold_lock_lines": locks, "auto_recovery_started": len(auto), "auto_recovery_succeeded": len(auto_ok),
            "human_interventions": len(human),
            "human_commands": sorted({row.get("command", "") for row in human})}


def zone_overlap(agent_window: list[dict]) -> dict | None:
    """같은 구역을 둘이 동시에 쥔 경우 수(부여된 ACQUIRE 때 다른 쥔 쪽이 이미 있으면 1건)."""
    rows = [row for row in agent_window if row.get("event") == "zone_lock"]

    if not rows:
        return None

    holders, overlaps = {}, 0

    for row in rows:
        zone, who = row.get("zone_id"), row.get("requester")

        if not row.get("granted"):
            continue

        if row.get("action") == "ACQUIRE":
            if holders.get(zone) not in (None, who):
                overlaps += 1

            holders[zone] = who
        elif row.get("action") == "RELEASE" and holders.get(zone) == who:
            holders[zone] = None

    return {"lock_events": len(rows), "overlaps": overlaps, "ok": overlaps == 0}


def foreign_state_flags(mqtt_rows: list[dict]) -> list[bool]:
    """VDA state 줄마다 다른 발행자가 낸 것인지(True) 표시한다.

    같은 토픽에 headerId가 지금까지 본 최댓값보다 GAP 넘게 작은 줄은 다른 프로그램(공용 브로커 1883에 붙은
    가짜 로봇 등)이 같은 이름으로 낸 것으로 본다. 측정 로봇이 다시 시작해 0부터 세는 경우와 구별하지 못하므로
    이 수가 0이 아니면 원자료를 직접 본다.
    """
    gap = 5
    top = {}
    flags = []

    for row in mqtt_rows:
        payload = row.get("payload")
        topic = str(row.get("topic", ""))
        header = payload.get("headerId") if isinstance(payload, dict) else None

        if not topic.endswith("/state") or not isinstance(header, int):
            flags.append(False)
            continue

        best = top.get(topic, -1)
        foreign = header < best - gap
        flags.append(foreign)

        if not foreign:
            top[topic] = max(best, header)

    return flags


def foreign_state_metrics(mqtt_rows: list[dict], start_wall: float, stop_wall: float) -> dict | None:
    """START~STOP 사이 다른 발행자의 VDA state 줄 수와 처음·마지막 시각(START 뒤 벽시계 초)."""
    if not mqtt_rows:
        return None

    walls = [row["wall"] for row, foreign in zip(mqtt_rows, foreign_state_flags(mqtt_rows))
             if foreign and isinstance(row.get("wall"), (int, float)) and start_wall <= row["wall"] <= stop_wall]

    return {"count": len(walls), "first_s": walls[0] - start_wall if walls else None,
            "last_s": walls[-1] - start_wall if walls else None}


def battery_metrics(mqtt_rows: list[dict], agent_window: list[dict], start_wall: float, stop_wall: float) -> dict | None:
    """이동 로봇별 시작·끝 잔량(%)과 충전 들어간 횟수.

    잔량은 VDA state의 `powerSupply.stateOfCharge`(3.0, 2.x는 `batteryState.batteryCharge`), 없으면 에이전트 robot 사건.
    """
    soc = {}

    for row, foreign in zip(mqtt_rows, foreign_state_flags(mqtt_rows)):
        payload = row.get("payload")

        if foreign:     # 다른 발행자의 잔량은 쓰지 않는다
            continue

        wall = row.get("wall")

        if not isinstance(payload, dict) or not str(row.get("topic", "")).endswith("/state"):
            continue

        if not isinstance(wall, (int, float)) or not start_wall <= wall <= stop_wall:
            continue

        supply = payload.get("powerSupply") or payload.get("batteryState") or {}   # VDA 3.0 / 2.x
        charge = supply.get("stateOfCharge", supply.get("batteryCharge"))

        if isinstance(charge, (int, float)):
            soc.setdefault(payload.get("serialNumber", "?"), []).append(float(charge))

    robots = [row for row in agent_window if row.get("event") == "robot"]

    if not soc:
        for row in robots:
            if isinstance(row.get("soc"), (int, float)):
                soc.setdefault(row.get("serial", "?"), []).append(float(row["soc"]))

    if not soc and not robots:
        return None

    out = {}

    for serial in sorted(set(soc) | {row.get("serial", "?") for row in robots}):
        values = soc.get(serial, [])
        charges = sum(1 for row in robots if row.get("serial") == serial
                      and row.get("state") == "CHARGING" and row.get("prev") != "CHARGING")
        out[serial] = {"start_pct": values[0] if values else None, "end_pct": values[-1] if values else None,
                       "charge_entries": charges}

    return out


def rtf_metrics(clock: Clock, start_wall: float, stop_wall: float) -> dict | None:
    """START~STOP 전체와 벽시계 3분 구간마다의 실시간 배율(Δ시뮬 / Δ벽시계)."""
    s0, s1 = clock.to_sim(start_wall), clock.to_sim(stop_wall)

    if s0 is None or s1 is None or stop_wall <= start_wall:
        return None

    windows, t = [], start_wall

    while t < stop_wall:
        end = min(t + RTF_WINDOW_S, stop_wall)
        a, b = clock.to_sim(t), clock.to_sim(end)

        if end - t >= RTF_WINDOW_S / 2 and a is not None and b is not None:
            windows.append((b - a) / (end - t))

        t = end

    return {"overall": (s1 - s0) / (stop_wall - start_wall), "windows_3min": windows,
            "sim_span_s": s1 - s0, "wall_span_s": stop_wall - start_wall}


# ---------------------------------------------------------------- 실행 하나·여러 개

def analyze_run(folder: Path, procedure_commands=("START", "STOP")) -> dict:
    """측정 폴더 하나의 지표 전체. 구간(START·STOP)을 모르면 오류 항목만 담아 돌려준다."""
    meta = read_meta(folder)
    start_wall, stop_wall = meta.get("start_wall"), meta.get("stop_wall")
    out = {"run": folder.name, "commit": meta.get("commit"), "result": meta.get("result")}

    if not isinstance(start_wall, float) or not isinstance(stop_wall, float):
        out["error"] = "meta.env에 start_wall·stop_wall이 없음"
        return out

    clock = Clock(read_csv(folder / "clock.csv"))
    sort_rows, bad_sort = read_jsonl(sorted(folder.rglob("sort_runs.jsonl")))
    agent_rows, bad_agent = read_jsonl(sorted(folder.rglob("agent_events/*.jsonl")))
    mqtt_path = folder / "mqtt.jsonl"
    mqtt_rows, bad_mqtt = read_jsonl([mqtt_path]) if mqtt_path.is_file() else ([], 0)
    home_rows = read_csv(folder / "home.csv")

    rtf = rtf_metrics(clock, start_wall, stop_wall) if clock else None
    sim_span = rtf["sim_span_s"] if rtf else None
    stop_sim = clock.to_sim(stop_wall)
    agent_window = window_rows(agent_rows, start_wall, stop_wall)

    sort = sort_metrics(sort_rows, start_wall, stop_wall, sim_span) if sort_rows else None

    if sort is not None:
        received, results = sort.pop("_received"), sort.pop("_results")
        out["arm"] = arm_metrics(sort_rows, received, results, clock, home_rows)
        out["count_match"] = count_match(sort["succeeded"], agent_window)
    else:
        out["arm"], out["count_match"] = None, None

    out.update(sort=sort, logistics=logistics_metrics(agent_window, int(stop_sim * 1e9) if stop_sim else None),
               recovery=recovery_metrics(agent_window, folder / "launch.log", procedure_commands,
                                        start_wall, stop_wall),
               safety=zone_overlap(agent_window),
               battery=battery_metrics(mqtt_rows, agent_window, start_wall, stop_wall), rtf=rtf,
               foreign_vda_state=foreign_state_metrics(mqtt_rows, start_wall, stop_wall),
               unparsed_lines={"sort_runs": bad_sort, "agent_events": bad_agent, "mqtt": bad_mqtt})

    return out


SUMMARY_FIELDS = [   # (표 이름, 값을 꺼내는 경로)
    ("목표 수", ("sort", "goals")),
    ("성공", ("sort", "succeeded")),
    ("실패(MISSED 외)", ("sort", "failed")),
    ("취소", ("sort", "canceled")),
    ("MISSED", ("sort", "missed")),
    ("결과 없음", ("sort", "no_result")),
    ("성공률(취소 제외)", ("sort", "success_rate_excl_canceled")),
    ("시간당 성공(시뮬)", ("sort", "success_per_sim_hour")),
    ("목표→상자 중앙값 s", ("arm", "goal_to_bin_s", "median")),
    ("목표→상자 최대 s", ("arm", "goal_to_bin_s", "max")),
    ("목표→상자 ≤8 s 비율", ("arm", "goal_to_bin_s", "within_ratio")),
    ("목표→HOME 잰 수", ("arm", "goal_to_home_s", "n")),
    ("목표→HOME 중앙값 s", ("arm", "goal_to_home_s", "median")),
    ("목표→HOME 최대 s", ("arm", "goal_to_home_s", "max")),
    ("목표→HOME ≤8 s 비율", ("arm", "goal_to_home_s", "within_ratio")),
    ("개수 일치", ("count_match", "match")),
    ("만재 수", ("logistics", "full_count")),
    ("만재→복귀 끝난 수", ("logistics", "completed_cycles")),
    ("운반 작업 수", ("logistics", "move_tasks")),
    ("운반 성공률", ("logistics", "move_success_rate")),
    ("운반 시간 중앙값 s", ("logistics", "carry_s", "median")),
    ("볼트 보류 총 s", ("logistics", "bolt_hold_s")),
    ("쥔 채 잠김 줄", ("recovery", "hold_lock_lines")),
    ("자동 복구 시도", ("recovery", "auto_recovery_started")),
    ("자동 복구 성공", ("recovery", "auto_recovery_succeeded")),
    ("사람 개입", ("recovery", "human_interventions")),
    ("구역 동시 보유", ("safety", "overlaps")),
    ("외부 VDA 상태 발행(측정 오염)", ("foreign_vda_state", "count")),
    ("RTF 전체", ("rtf", "overall")),
]


def pick(run: dict, path: tuple):
    """중첩 dict에서 경로의 값. 중간이 없으면 None."""
    value = run

    for key in path:
        if not isinstance(value, dict):
            return None
        value = value.get(key)

    return value


def aggregate(runs: list[dict]) -> dict:
    """요약 항목마다 실행별 값과 (숫자면) 평균·최소·최대."""
    out = {}

    for label, path in SUMMARY_FIELDS:
        values = [pick(run, path) for run in runs]
        numbers = [float(v) for v in values if isinstance(v, (int, float)) and not isinstance(v, bool)]
        out[label] = {"values": values,
                      "mean": statistics.fmean(numbers) if numbers else None,
                      "min": min(numbers) if numbers else None, "max": max(numbers) if numbers else None}

    return out


def fmt(value) -> str:
    """표 칸 글자. None은 「자료 없음」, 비율·실수는 소수 둘째 자리."""
    if value is None:
        return NO_DATA
    if isinstance(value, bool):
        return "예" if value else "아니오"
    if isinstance(value, float):
        return f"{value:.2f}"

    return str(value)


def render_markdown(runs: list[dict], summary: dict) -> str:
    """요약 표(실행별 + 평균·최소·최대)와 실행별 물류 구간·RTF 구간·배터리 표."""
    names = [run["run"] for run in runs]
    lines = ["| 지표 | " + " | ".join(names) + " | 평균 | 최소 | 최대 |",
             "|---|" + "---:|" * (len(names) + 3)]

    for label, _path in SUMMARY_FIELDS:
        item = summary[label]
        cells = [fmt(v) for v in item["values"]] + [fmt(item["mean"]), fmt(item["min"]), fmt(item["max"])]
        lines.append(f"| {label} | " + " | ".join(cells) + " |")

    for run in runs:
        lines += ["", f"### {run['run']}", ""]

        if run.get("error"):
            lines.append(f"- 오류: {run['error']}")
            continue

        rtf = run.get("rtf")
        lines.append("- RTF 3분 구간: " + (", ".join(f"{v:.2f}" for v in rtf["windows_3min"]) if rtf else NO_DATA))
        reasons = (run.get("sort") or {}).get("not_succeeded_reasons") or {}
        lines.append("- 성공 못 한 사유: " + (", ".join(f"{k} {v}" for k, v in sorted(reasons.items())) or "없음"))
        move_reasons = (run.get("logistics") or {}).get("move_failed_reasons") or {}
        lines.append("- 운반 실패 사유: " + (", ".join(f"{k} {v}" for k, v in sorted(move_reasons.items())) or "없음"))
        battery = run.get("battery")
        lines.append("- 배터리: " + ("; ".join(
            f"{serial} {fmt(item['start_pct'])} → {fmt(item['end_pct'])} %, 충전 {item['charge_entries']}회"
            for serial, item in battery.items()) if battery else NO_DATA))
        cycles = (run.get("logistics") or {}).get("cycles") or []

        if cycles:
            lines += ["", "| 파레트 | 만재(시뮬 s) | 만재→교체 s | 만재→출하 끝 s | 출하→복귀 s | 만재→복귀 s |",
                      "|---|---:|---:|---:|---:|---:|"]
            lines += [f"| {c['pallet']} | {fmt(c['full_s'])} | {fmt(c['swap_s'])} | {fmt(c['ship_s'])} | "
                      f"{fmt(c['return_s'])} | {fmt(c['full_to_return_s'])} |" for c in cycles]

    return "\n".join(lines) + "\n"


def main(argv: list[str] | None = None) -> int:
    """명령줄 진입점. 측정 폴더가 없으면 종료 코드 2."""
    parser = argparse.ArgumentParser(description="통합 실행 측정 폴더 지표 집계")
    parser.add_argument("runs", nargs="+", help="측정 폴더(meta.env가 있는 곳)")
    parser.add_argument("--json", help="JSON을 쓸 파일(없으면 표준 출력에 마크다운만)")
    parser.add_argument("--md", help="마크다운 표를 쓸 파일")
    args = parser.parse_args(argv)

    folders = [Path(path) for path in args.runs]
    missing = [str(path) for path in folders if not path.is_dir()]

    if missing:
        print("측정 폴더가 없음: " + ", ".join(missing), file=sys.stderr)
        return 2

    runs = [analyze_run(folder) for folder in folders]
    summary = aggregate(runs)
    markdown = render_markdown(runs, summary)

    if args.json:
        Path(args.json).write_text(json.dumps({"runs": runs, "summary": summary}, ensure_ascii=False, indent=1),
                                   encoding="utf-8")
    if args.md:
        Path(args.md).write_text(markdown, encoding="utf-8")

    print(markdown)

    return 0


if __name__ == "__main__":
    sys.exit(main())
