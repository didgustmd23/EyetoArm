"""scripts/integration_metrics.py 단위시험: 작은 가짜 측정 폴더로 지표마다 값을 확인한다.

가짜 폴더의 시계는 벽시계 1000 s = 시뮬 0 s에서 시작하고 RTF 0.5(벽시계 2 s에 시뮬 1 s)로 간다.
START는 벽시계 1000 s, STOP은 벽시계 1720 s(시뮬 360 s)다.
"""
import importlib.util
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

import pytest

_ROOT = Path(__file__).resolve().parents[2]
_spec = importlib.util.spec_from_file_location("integration_metrics", _ROOT / "scripts" / "integration_metrics.py")
im = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = im
_spec.loader.exec_module(im)

WALL0 = 1000.0
STOP_WALL = 1720.0


def utc(wall):
    """벽시계 초를 C 기록 형식(time_utc) 글자로."""
    return datetime.fromtimestamp(wall, tz=timezone.utc).isoformat()


def sim_of(wall):
    """가짜 시계의 벽시계 → 시뮬 초(RTF 0.5)."""
    return (wall - WALL0) / 2.0


def agent(event, sim_s, **fields):
    """중앙 에이전트 사건 한 줄."""
    return {"event": event, "sim_time_ns": int(sim_s * 1e9), "wall_time": WALL0 + sim_s * 2.0, **fields}


def goal(goal_id, recv_wall, status, reason="", arrive_sim=None, part="BOLT_A"):
    """목표 하나의 C 기록 줄들(받음, 상자 도착, 결과)."""
    rows = [{"event": "goal_received", "goal_id": goal_id, "part_class": part, "time_utc": utc(recv_wall)}]

    if arrive_sim is not None:
        rows.append({"event": "bin_arrival", "goal_id": goal_id, "arrived_stamp_ns": int(arrive_sim * 1e9),
                     "time_utc": utc(recv_wall + 1)})

    rows.append({"event": "goal_result", "goal_id": goal_id, "status": status, "reason": reason,
                 "arrived_stamp_ns": int(arrive_sim * 1e9) if arrive_sim else 0, "time_utc": utc(recv_wall + 2)})

    return rows


def write_jsonl(path, rows):
    """줄마다 JSON 하나로 쓴다."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8")


@pytest.fixture()
def run_dir(tmp_path):
    """지표마다 정답을 아는 가짜 측정 폴더."""
    folder = tmp_path / "base_run1"
    folder.mkdir()
    (folder / "meta.env").write_text(f"commit=abc\nstart_wall={WALL0}\nstop_wall={STOP_WALL}\nresult=OK\n")

    # 시계: 벽시계 0.5 s마다, RTF 0.5
    lines = ["wall_s,sim_s"] + [f"{WALL0 + i * 0.5:.3f},{sim_of(WALL0 + i * 0.5):.3f}" for i in range(0, 1500)]
    (folder / "clock.csv").write_text("\n".join(lines) + "\n")

    # 목표 6개: 성공 3(g1·g2·g3), 취소 1, MISSED 1, 다른 실패 1. 구간 밖 목표 1개(g0)는 세지 않는다.
    sort = goal("g0", 990.0, "SUCCEEDED", arrive_sim=1.0)
    sort += goal("g1", 1020.0, "SUCCEEDED", arrive_sim=16.0)        # 받음 시뮬 10 → 도착 6 s
    sort += goal("g2", 1100.0, "SUCCEEDED", arrive_sim=59.0, part="BOLT_B")   # 받음 50 → 도착 9 s
    sort += goal("g3", 1200.0, "SUCCEEDED", arrive_sim=107.0)       # 받음 100 → 도착 7 s, HOME 안 거침
    sort += goal("g4", 1210.0, "CANCELED", "ROBOT_STOP_CONFIRMED")
    sort += goal("g5", 1300.0, "FAILED", "MISSED")
    sort += goal("g6", 1400.0, "FAILED", "TRACK_LOST")
    write_jsonl(folder / "wt_logs" / "sort_runs.jsonl", sort)

    # HOME: g1은 시뮬 18 s, g2는 62 s에 HOME. g3 뒤에는 다음 목표(g4, 시뮬 105) 전까지 HOME 아님
    home = ["sim_s,wall_s,dev_rad"]
    for sim in range(0, 200):
        dev = 0.0 if sim in (0, 18, 19, 62, 63, 150) else 0.5
        home.append(f"{sim:.3f},{WALL0 + sim * 2:.3f},{dev}")
    (folder / "home.csv").write_text("\n".join(home) + "\n")

    events = [
        agent("command", 0.5, command="START", requester="agent_cmd", accepted=True),
        agent("count", 16.0, part_class="BOLT_A", applied=True),
        agent("count", 59.0, part_class="BOLT_B", applied=True),
        agent("count", 107.0, part_class="BOLT_A", applied=True),
        agent("count", 120.0, part_class="NUT", applied=True),
        # 만재 → 교체 → 출하 → 복귀(P1), 둘째 만재(P2)는 출하 중 STOP
        agent("decision", 100.0, kind="DEACTIVATE", pallet_id="P1", part_class=""),
        agent("decision", 100.0, kind="SET_SORT_PLAN", pallet_id="", part_class="BOLT_A", value="HOLD"),
        agent("decision", 100.0, kind="SET_SORT_PLAN", pallet_id="", part_class="BOLT_B", value="HOLD"),
        agent("task", 100.0, task_id="T1", kind="MOVE_PALLET", state="PENDING", plan_id="SWAP/P1/1", pallet_id="P1"),
        agent("decision", 110.0, kind="ACTIVATE", pallet_id="P2", part_class=""),
        agent("decision", 110.0, kind="SET_SORT_PLAN", pallet_id="", part_class="BOLT_A", value="PLACE"),
        agent("decision", 112.0, kind="SET_SORT_PLAN", pallet_id="", part_class="BOLT_B", value="PLACE"),
        agent("task", 105.0, task_id="T1", kind="MOVE_PALLET", state="RUNNING", plan_id="SWAP/P1/1", pallet_id="P1"),
        agent("task", 190.0, task_id="T1", kind="MOVE_PALLET", state="SUCCEEDED", plan_id="SWAP/P1/1", pallet_id="P1"),
        agent("task", 191.0, task_id="T2", kind="MOVE_PALLET", state="PENDING", plan_id="FILL/CELL_1", pallet_id="P1"),
        agent("task", 195.0, task_id="T2", kind="MOVE_PALLET", state="RUNNING", plan_id="FILL/CELL_1", pallet_id="P1"),
        agent("task", 255.0, task_id="T2", kind="MOVE_PALLET", state="SUCCEEDED", plan_id="FILL/CELL_1", pallet_id="P1"),
        agent("decision", 300.0, kind="DEACTIVATE", pallet_id="P2", part_class=""),
        agent("decision", 300.0, kind="SET_SORT_PLAN", pallet_id="", part_class="BOLT_A", value="HOLD"),
        agent("task", 300.0, task_id="T3", kind="MOVE_PALLET", state="PENDING", plan_id="SWAP/P2/3", pallet_id="P2"),
        agent("task", 305.0, task_id="T3", kind="MOVE_PALLET", state="RUNNING", plan_id="SWAP/P2/3", pallet_id="P2"),
        # 구역: 팔이 놓은 뒤 이동 로봇이 잡음(겹침 없음)
        agent("zone_lock", 20.0, zone_id="HZ_CELL_1", requester="ARM", action="ACQUIRE", granted=True),
        agent("zone_lock", 30.0, zone_id="HZ_CELL_1", requester="ARM", action="RELEASE", granted=True),
        agent("zone_lock", 101.0, zone_id="HZ_CELL_1", requester="AMR", action="ACQUIRE", granted=True),
        agent("zone_lock", 102.0, zone_id="HZ_CELL_1", requester="ARM", action="ACQUIRE", granted=False),
        # 복구: 자동 1회 성공, 사람 명령 1회(EMPTY_BIN)
        agent("recovery", 200.0, phase="start", initiator="AGENT", reason="HOLDING_AT_HOME"),
        agent("recovery", 202.0, phase="result", initiator="AGENT", accepted=True),
        agent("command", 210.0, command="EMPTY_BIN", requester="GUI", accepted=True),
        # 배터리 사건(충전 1회)
        agent("robot", 1.0, serial="amr_1", prev="", state="IDLE", soc=99.0),
        agent("robot", 250.0, serial="amr_1", prev="IDLE", state="CHARGING", soc=40.0),
        agent("robot", 400.0, serial="amr_1", prev="CHARGING", state="IDLE", soc=60.0),   # STOP 뒤, 빼야 함
    ]
    write_jsonl(folder / "wt_logs" / "integration_x" / "agent_events" / "central_agent-1.jsonl", events)

    mqtt = [{"wall": WALL0 + 5, "topic": "vda5050/v3/eyetoarm/amr_1/state",
             "payload": {"serialNumber": "amr_1", "powerSupply": {"stateOfCharge": 98.5, "charging": False}}},
            {"wall": WALL0 + 600, "topic": "vda5050/v3/eyetoarm/amr_1/state",
             "payload": {"serialNumber": "amr_1", "powerSupply": {"stateOfCharge": 71.25, "charging": False}}}]
    write_jsonl(folder / "mqtt.jsonl", mqtt)
    with open(folder / "mqtt.jsonl", "a") as handle:
        handle.write('{"wall":1001,"topic":"x","payload":}\n')    # 빈 payload(지운 retained)는 해석 못 한 줄

    # 잠김 줄: 시각 없는 줄 1, 구간 안 1, STOP 뒤 1(빼야 함)
    (folder / "launch.log").write_text("a\nERROR holding a part after STOP\nb\n"
                                       "[WARN] [1500.25] [c]: holding a part after failure\n"
                                       "[WARN] [1800.50] [c]: holding a part after stop_run\n")

    return folder


def test_sort_counts_and_rates(run_dir):
    """구간 안 목표 6개를 결과별로 세고, 성공률은 취소를 뺀 5개 기준, 시간당 성공은 시뮬 시간 기준이다."""
    sort = im.analyze_run(run_dir)["sort"]

    assert sort["goals"] == 6
    assert (sort["succeeded"], sort["canceled"], sort["missed"], sort["failed"], sort["no_result"]) == (3, 1, 1, 1, 0)
    assert sort["success_rate_excl_canceled"] == pytest.approx(3 / 5)
    assert sort["success_per_sim_hour"] == pytest.approx(3 * 3600 / 360)
    assert sort["not_succeeded_reasons"] == {"CANCELED:ROBOT_STOP_CONFIRMED": 1, "FAILED:MISSED": 1,
                                             "FAILED:TRACK_LOST": 1}


def test_arm_times_use_interpolated_sim_time(run_dir):
    """목표→상자는 받은 시각을 시뮬로 보간해 6·9·7 s, 8 s 이하는 2/3이다."""
    arm = im.analyze_run(run_dir)["arm"]["goal_to_bin_s"]

    assert arm["n"] == 3
    assert arm["median"] == pytest.approx(7.0)
    assert arm["max"] == pytest.approx(9.0)
    assert arm["within_limit"] == 2


def test_arm_home_skips_goal_that_never_returned_home(run_dir):
    """HOME은 g1 8 s·g2 12 s만 재고, 다음 목표 전 HOME에 오지 않은 g3은 재지 않은 수로 센다."""
    home = im.analyze_run(run_dir)["arm"]["goal_to_home_s"]

    assert home["n"] == 2
    assert sorted([home["min"], home["max"]]) == [pytest.approx(8.0), pytest.approx(12.0)]
    assert home["within_limit"] == 1
    assert home["not_measured"] == 1


def test_count_match_counts_only_bolts(run_dir):
    """개수 일치는 볼트 count 사건만 센다(너트 제외): 성공 3 = 반영 3."""
    match = im.analyze_run(run_dir)["count_match"]

    assert match == {"sort_succeeded": 3, "agent_bolt_applied": 3, "match": True}


def test_logistics_cycle_and_hold(run_dir):
    """P1 만재→교체 10 s, 출하 끝 90 s, 복귀 65 s, 합 155 s. P2는 출하 중. 보류는 12 + (360−300) = 72 s."""
    log = im.analyze_run(run_dir)["logistics"]
    p1, p2 = log["cycles"]

    assert (p1["pallet"], p1["swap_s"], p1["ship_s"], p1["return_s"], p1["full_to_return_s"]) == \
        ("P1", pytest.approx(10.0), pytest.approx(90.0), pytest.approx(65.0), pytest.approx(155.0))
    assert p2["pallet"] == "P2" and p2["ship_s"] is None and p2["full_to_return_s"] is None
    assert (log["full_count"], log["completed_cycles"]) == (2, 1)
    assert (log["move_tasks"], log["move_finished"], log["move_succeeded"]) == (3, 2, 2)
    assert log["carry_s"]["median"] == pytest.approx((85.0 + 60.0) / 2)
    assert log["bolt_hold_s"] == pytest.approx(72.0)


def test_recovery_and_human_interventions(run_dir):
    """잠김 줄은 STOP 뒤 줄을 빼고 2, 자동 복구 1/1, 사람 개입은 절차의 START를 빼고 EMPTY_BIN 1회."""
    rec = im.analyze_run(run_dir)["recovery"]

    assert rec["hold_lock_lines"] == 2
    assert (rec["auto_recovery_started"], rec["auto_recovery_succeeded"]) == (1, 1)
    assert rec["human_interventions"] == 1 and rec["human_commands"] == ["EMPTY_BIN"]


def test_zone_no_overlap_then_overlap(run_dir):
    """거절된 ACQUIRE는 겹침이 아니다. 놓지 않은 구역을 다른 쪽이 받으면 1건이다."""
    assert im.analyze_run(run_dir)["safety"] == {"lock_events": 4, "overlaps": 0, "ok": True}

    rows = [agent("zone_lock", 1, zone_id="Z", requester="ARM", action="ACQUIRE", granted=True),
            agent("zone_lock", 2, zone_id="Z", requester="AMR", action="ACQUIRE", granted=True)]
    assert im.zone_overlap(rows)["overlaps"] == 1


def test_battery_from_vda_state_and_charges(run_dir):
    """잔량은 VDA powerSupply 98.5 → 71.25 %, 충전은 구간 안 CHARGING 진입 1회."""
    run = im.analyze_run(run_dir)

    assert run["battery"] == {"amr_1": {"start_pct": 98.5, "end_pct": 71.25, "charge_entries": 1}}
    assert run["unparsed_lines"]["mqtt"] == 1


def test_battery_falls_back_to_agent_robot_events(run_dir):
    """MQTT 기록이 없으면 에이전트 robot 사건의 soc(구간 안 99 → 40)를 쓴다."""
    (run_dir / "mqtt.jsonl").unlink()

    assert im.analyze_run(run_dir)["battery"]["amr_1"]["start_pct"] == 99.0
    assert im.analyze_run(run_dir)["battery"]["amr_1"]["end_pct"] == 40.0


def test_rtf_overall_and_windows(run_dir):
    """RTF는 전체 0.5, 3분 구간 4개(720 s)도 모두 0.5."""
    rtf = im.analyze_run(run_dir)["rtf"]

    assert rtf["overall"] == pytest.approx(0.5)
    assert rtf["windows_3min"] == [pytest.approx(0.5)] * 4
    assert rtf["sim_span_s"] == pytest.approx(360.0)


def test_missing_files_are_no_data(tmp_path):
    """meta만 있으면 지표는 None(「자료 없음」)이고 예외가 나지 않는다. meta가 없으면 오류 항목."""
    folder = tmp_path / "r"
    folder.mkdir()
    (folder / "meta.env").write_text("start_wall=1\nstop_wall=2\n")
    run = im.analyze_run(folder)

    assert run["sort"] is None and run["rtf"] is None and run["safety"] is None and run["battery"] is None
    assert run["recovery"]["hold_lock_lines"] is None

    empty = tmp_path / "e"
    empty.mkdir()
    assert "error" in im.analyze_run(empty)


def test_aggregate_and_markdown(run_dir, tmp_path):
    """실행 둘을 주면 평균·최소·최대를 내고, 표에 「자료 없음」과 실행 이름이 나온다."""
    other = tmp_path / "base_run2"
    other.mkdir()
    (other / "meta.env").write_text("start_wall=1\nstop_wall=2\n")
    out_json, out_md = tmp_path / "o.json", tmp_path / "o.md"

    assert im.main([str(run_dir), str(other), "--json", str(out_json), "--md", str(out_md)]) == 0

    data = json.loads(out_json.read_text())
    assert data["summary"]["성공"] == {"values": [3, None], "mean": 3.0, "min": 3.0, "max": 3.0}
    text = out_md.read_text()
    assert "base_run1" in text and "base_run2" in text and im.NO_DATA in text


def test_main_rejects_missing_folder(tmp_path):
    """없는 폴더를 주면 종료 코드 2."""
    assert im.main([str(tmp_path / "none")]) == 2


def test_move_success_rate_excludes_canceled_and_keeps_fail_reason():
    """운반 성공률은 취소를 빼고 세고, 실패 작업의 사유를 남긴다(기준 run1의 NODE_UNREACHABLE 같은 경우)."""
    rows = [agent("task", 10, task_id="T1", kind="MOVE_PALLET", state="RUNNING", plan_id="SWAP/P1/1", pallet_id="P1"),
            agent("task", 50, task_id="T1", kind="MOVE_PALLET", state="FAILED", plan_id="SWAP/P1/1", pallet_id="P1",
                  reason="NODE_UNREACHABLE"),
            agent("task", 51, task_id="T1", kind="MOVE_PALLET", state="BLOCKED", plan_id="SWAP/P1/1", pallet_id="P1"),
            agent("task", 60, task_id="T2", kind="MOVE_PALLET", state="PENDING", plan_id="SWAP/P2/3", pallet_id="P2"),
            agent("task", 90, task_id="T2", kind="MOVE_PALLET", state="CANCELED", plan_id="SWAP/P2/3", pallet_id="P2")]

    log = im.logistics_metrics(rows, None)

    assert (log["move_tasks"], log["move_finished"], log["move_succeeded"]) == (2, 1, 0)
    assert log["move_success_rate"] == 0.0
    assert log["move_failed_reasons"] == {"NODE_UNREACHABLE": 1}


def test_foreign_vda_publisher_is_flagged_and_skipped_for_battery(run_dir):
    """같은 토픽에 headerId가 0부터 다시 도는 다른 발행자(잔량 25 %)는 오염으로 세고 배터리 값에서 뺀다."""
    topic = "vda5050/v3/eyetoarm/amr_1/state"
    rows = [{"wall": WALL0 + 10 + i, "topic": topic,
             "payload": {"serialNumber": "amr_1", "headerId": 80 + i, "powerSupply": {"stateOfCharge": 98.0 - i}}}
            for i in range(5)]
    rows.insert(3, {"wall": WALL0 + 12.5, "topic": topic,
                    "payload": {"serialNumber": "amr_1", "headerId": 0, "powerSupply": {"stateOfCharge": 24.99}}})
    rows.append({"wall": WALL0 + 20, "topic": topic,
                 "payload": {"serialNumber": "amr_1", "headerId": 1, "powerSupply": {"stateOfCharge": 24.98}}})
    write_jsonl(run_dir / "mqtt.jsonl", rows)

    run = im.analyze_run(run_dir)

    assert run["foreign_vda_state"] == {"count": 2, "first_s": pytest.approx(12.5), "last_s": pytest.approx(20.0)}
    assert run["battery"]["amr_1"]["end_pct"] == 94.0


def test_foreign_flags_allow_small_reorder():
    """같은 발행자의 줄이 조금 뒤바뀌어 도착한 것(headerId 차 5 이하)은 다른 발행자로 보지 않는다."""
    rows = [{"wall": 1, "topic": "a/state", "payload": {"headerId": h}} for h in (10, 11, 9, 12, 2)]

    assert im.foreign_state_flags(rows) == [False, False, False, False, True]
