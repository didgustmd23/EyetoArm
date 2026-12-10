"""d10_evidence 오프라인 시험(ROS·Gazebo 없음). pytest evaluation/logistics/map_coords/warehouse_slam_v1/integ"""
import csv
import io
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent))
import d10_evidence as D  # noqa: E402

GZ_MSG = """header {
  stamp {
    sec: 12
    nsec: 500000000
  }
}
pose {
  name: "amr1"
  id: 9
  position {
    x: 0.17
    y: -1.15
    z: 0.01
  }
  orientation {
    z: 0.70710678
    w: 0.70710678
  }
}
pose {
  name: "other"
  position {
    x: 9
  }
}
pose {
  name: "pallet_p1"
  position {
    x: 0.16
    y: -0.5
  }
}
"""

NODES = {"nodes": {"PRE_CELL_1": [0.16, -1.15, 1.5708], "CELL_1": [0.16, -0.50, 1.5708], "TP_CELL_1": [0.16, -3.75, None]},
         "docks": {"CELL_1": [0.16, -0.50, 1.5708], "SHIP_1": [-6.175, -3.65, -1.5708]}}
ARGS = SimpleNamespace(truth_gap=0.05, node_radius=0.20, dock_radius=0.20)
YAW = math.pi / 2 + math.radians(1.0)


def test_parse_pose_msg():
    rows = D.parse_pose_msg(GZ_MSG, ["amr1", "pallet_p1"])
    assert [r[1] for r in rows] == ["amr1", "pallet_p1"]
    t, _, x, y, z, yaw = rows[0]
    assert float(t) == 12.5 and float(x) == 0.17 and abs(float(yaw) - math.pi / 2) < 1e-6
    assert float(rows[1][5]) == 0.0   # orientation 없음 → yaw 0


# ------------------------------------------------------------ 정답 앞뒤 간격(#3)
def test_track_bracket_total_width():
    tr = D.Track([(0.0, 0.0, 0.0, 0.0), (0.04, 0.04, 0.0, 0.0), (0.20, 0.2, 0.0, 0.0)])
    assert tr.at(0.04) == (0.04, 0.0, 0.0)                    # 표본과 같은 시각
    assert abs(tr.at(0.02)[0] - 0.02) < 1e-9                  # 감싸는 폭 0.04 s
    assert tr.at(0.10) is None                                # 감싸는 폭 0.16 s
    assert tr.at(-0.01) is None and tr.at(0.25) is None       # 바깥은 외삽 안 함
    assert tr.at(0.10, max_gap=0.2) is not None


def test_track_bracket_08_at_midpoint_rejected():
    # 1판·2판 초안은 t 에서 각 끝까지(0.04 s)만 봐서 받아들였음. 리뷰 #3: 폭 q.t − p.t(0.08 s) ≤ 0.05 여야 함
    tr = D.Track([(1.00, 0.0, 0.0, 0.0), (1.08, 0.08, 0.0, 0.0)])
    assert tr.at(1.04) is None
    assert tr.at(1.00) == (0.0, 0.0, 0.0) and tr.at(1.08) == (0.08, 0.0, 0.0)   # 같은 시각 표본은 그대로
    assert tr.at(1.04, max_gap=0.08) is not None              # 폭과 같으면 받음
    tr5 = D.Track([(2.0, 0.0, 0.0, 0.0), (2.05, 0.05, 0.0, 0.0)])
    assert tr5.at(2.025) is not None                          # 폭 0.05 경계


# ------------------------------------------------------------ 기록기 끝내기(#11)
def test_spin_loop_expected_stop_and_unexpected_error(capsys):
    flushed = []

    def boom():
        raise RuntimeError("콜백 실패")
    r = D.spin_loop(boom, lambda: flushed.append(1), None)
    assert r["code"] == 1 and "RuntimeError: 콜백 실패" in r["reason"] and "Traceback" in r["traceback"]
    assert "Traceback" in capsys.readouterr().err

    def ctrl_c():
        raise KeyboardInterrupt
    assert D.spin_loop(ctrl_c, lambda: None, None) == {"code": 0, "reason": "KeyboardInterrupt"}

    class Ext(Exception):
        pass

    def ext():
        raise Ext
    assert D.spin_loop(ext, lambda: None, None, expected=(KeyboardInterrupt, Ext))["code"] == 0
    clock = iter([0.0, 0.5, 2.0])
    n = []
    r = D.spin_loop(lambda: n.append(1), lambda: None, 1.0, mono=lambda: next(clock))
    assert r == {"code": 0, "reason": "duration"} and len(n) == 2


def test_stop_tf_insufficient_when_truth_sparse():
    # 정답이 0.5 s 간격 → TF stamp 마다 앞뒤 0.05 s 안 정답 없음 → INSUFFICIENT, 판정 없음
    robot = D.Track([(t * 0.5, 0.16, -1.15, YAW, 0.0) for t in range(7)])
    tf = D.Track([(0.25 + 0.5 * k, 0.17, -1.15, YAW) for k in range(5)])
    seg = robot.rows
    rec = D.stop_report(seg, {k: tuple(v) for k, v in NODES["nodes"].items()}, tf, D.Track([]), robot, ARGS)
    assert rec["tf"]["status"] == "INSUFFICIENT" and rec["tf"]["skipped_no_truth_bracket"] == 5
    assert "ref_tf_estimate_ok" not in rec
    assert rec["amcl_in_stop"]["status"] == "INSUFFICIENT"


# ------------------------------------------------------------ node 반경(#8)
def test_stop_far_from_node_gets_no_node():
    robot = D.Track([(t * 0.02, 0.16, -1.45, YAW, 0.0) for t in range(100)])   # PRE_CELL_1 에서 0.30 m
    rec = D.stop_report(robot.rows, {k: tuple(v) for k, v in NODES["nodes"].items()}, D.Track([]), D.Track([]), robot, ARGS)
    assert rec["node"] is None and rec["nearest_node"] == "PRE_CELL_1" and abs(rec["nearest_dist_m"] - 0.30) < 1e-6
    assert "arrive_minus_node" not in rec and "ref_pre_arrive_ok" not in rec


# ------------------------------------------------------------ action 걸러내기(#4·#5), 1판 기록 호환
def _ev(goal, status, acc, recv, **extra):
    return {"action": "dock_robot", "goal": goal, "status": status, "accepted_stamp": acc, "recv_sim_t": recv,
            "wall_t": 0, **extra}


def test_classify_actions_old_format():
    acts = [
        _ev("preclk", "SUCCEEDED", 90.0, 0.0),                       # /clock 전
        _ev("old", "ABORTED", 95.0, 120.0),                          # 기록(100) 전 accepted, 처음부터 끝
        _ev("live", "EXECUTING", 95.0, 0.0), _ev("live", "SUCCEEDED", 95.0, 130.0),   # pre-clock 진행 → 끝: 전이 관측
        _ev("fast", "SUCCEEDED", 140.0, 141.0),                      # 기록 중 accepted, 처음 본 게 끝
        _ev("noend", "EXECUTING", 150.0, 150.0),
    ]
    usable, excl = D.classify_actions(acts, record_start=100.0)
    assert {x["goal"]: x["reason"].split(":")[0] for x in excl} == {"preclk": "pre_clock", "old": "pre_record"}
    u = {x["goal"]: x for x in usable}
    assert set(u) == {"live", "fast"}
    assert u["live"]["stale_risk"] == "transition_observed" and u["live"]["end_recv_sim_t"] == 130.0
    assert u["fast"]["stale_risk"] == "unknown"                  # 원자료로 구분 못 하면 위험 없다고 하지 않음
    assert all(x["end_time_basis"] == "recv_approx" for x in usable)


def test_classify_actions_new_fields():
    acts = [_ev("rep", "SUCCEEDED", 140.0, 141.0, clock_ok=True, first_msg=True),
            _ev("z", "SUCCEEDED", 140.0, 0.0, clock_ok=False, first_msg=False)]
    usable, excl = D.classify_actions(acts, record_start=100.0)
    assert usable == [] and sorted(x["reason"].split(":")[0] for x in excl) == ["pre_clock", "replay"]


def test_status_log_fields():
    buf, now = io.StringIO(), {"t": 0.0}
    log = D.StatusLog(buf, lambda: now["t"], wall=lambda: 1.0, mono=lambda: 2.0)
    log.on_status("dock_robot", [("g1", 2, 5.0)])
    now["t"] = 10.0
    log.on_status("dock_robot", [("g1", 2, 5.0)])                    # 같은 상태 반복은 안 적음
    log.on_status("dock_robot", [("g1", 4, 5.0)])
    rows = [json.loads(x) for x in buf.getvalue().splitlines()]
    assert [(r["status"], r["clock_ok"], r["first_msg"]) for r in rows] == [("EXECUTING", False, True),
                                                                          ("SUCCEEDED", True, False)]


# ------------------------------------------------------------ 끝에서 전체 흐름(#2·#9·#10)
def _write_run(d: Path, gap_after_dock=False):
    tr = csv.writer(open(d / "raw_truth.csv", "w", newline=""))
    tr.writerow(["sim_t", "model", "x", "y", "z", "yaw", "wall_t"])
    tf = csv.writer(open(d / "raw_tf.csv", "w", newline=""))
    tf.writerow(["stamp", "map_base_x", "map_base_y", "map_base_yaw", "map_odom_x", "map_odom_y", "map_odom_yaw", "wall_t"])
    # 0~2 s 이동, 2~5 s PRE_CELL_1 옆 정지, 5~7.5 s 진입, 7.5 s 도킹 끝 받음, 7.5~8.0 s 0.01 m 더 감, 8~10 s 정지
    for k in range(0, 501):
        t = k * 0.02
        if t < 2.0:
            x, y = 0.17, -3.0 + (1.83 * t / 2.0)
        elif t < 5.0:
            x, y = 0.17, -1.17
        elif t < 7.5:
            x, y = 0.17, -1.17 + 0.65 * (t - 5.0) / 2.5
        elif t < 8.0:
            x, y = 0.17, -0.52 + 0.01 * (t - 7.5) / 0.5
        else:
            x, y = 0.17, -0.51
        if gap_after_dock and 8.3 < t < 8.7:
            continue
        tr.writerow([f"{t:.2f}", "amr1", x, y, 0.0, YAW, ""])
        tr.writerow([f"{t:.2f}", "pallet_p1", 0.16, -0.50, 0.0 if t < 9.0 else 0.03, 0.0, ""])
        if k % 2 == 0:
            tf.writerow([f"{t + 0.01:.3f}", x + 0.01, y, YAW, 0, 0, 0, ""])   # TF 10 mm 옆, 정답 사이 시각
    am = csv.writer(open(d / "raw_amcl.csv", "w", newline=""))
    am.writerow(["stamp", "x", "y", "yaw", "cov_xx", "cov_yy", "cov_aa", "wall_t"])
    am.writerow([3.0, 0.17, -1.17 + 0.02, math.pi / 2, 0, 0, 0, ""])
    with open(d / "actions.jsonl", "w") as f:
        f.write(json.dumps(_ev("a", "EXECUTING", 5.0, 5.0)) + "\n")
        f.write(json.dumps(_ev("a", "SUCCEEDED", 5.0, 7.5)) + "\n")
        f.write(json.dumps(_ev("x", "SUCCEEDED", -1.0, 0.0)) + "\n")      # pre-clock 끝 → 빠짐
    (d / "meta.json").write_text(json.dumps({"argv": [], "env": {}}))   # 1판 meta(provenance 없음)
    (d / "nodes.json").write_text(json.dumps(NODES))


def _mqtt(d: Path):
    mq = d / "mqtt.log"
    st = lambda **k: json.dumps({"orderId": "o1", "lastNodeId": "", "driving": False, "actionStates": [], "loads": [],  # noqa: E731
                                 "errors": [], **k})
    zl = lambda holder, ps: json.dumps({"stamp_ns": ps, "mode": "ON", "pallets": [], "tasks": [],  # noqa: E731
                                        "zone_locks": [{"zone_id": "HZ_CELL_1", "holder": holder, "publish_stamp_ns": ps}]})
    mq.write_text("\n".join([
        "T1 vda5050/v3/eyetoarm/amr_1/order " + json.dumps({"orderId": "o1", "orderUpdateId": 0, "nodes": [
            {"nodeId": "SHIP_1", "actions": [{"actionType": "pick"}]}, {"nodeId": "CELL_1", "actions": [{"actionType": "drop"}]}]}),
        "T2 vda5050/v3/eyetoarm/amr_1/state " + st(), "T3 vda5050/v3/eyetoarm/amr_1/state " + st(),
        "T4 vda5050/v3/eyetoarm/amr_1/state " + st(loads=[{"loadId": "P1"}], lastNodeId="SHIP_1"),
        "T5 eyetoarm/agent/status " + zl("NONE", 1), "T6 eyetoarm/agent/status " + zl("NONE", 2),
        "T7 eyetoarm/agent/status " + zl("AMR", 3), "not json line"]) + "\n")
    return mq


def test_analyse_end_to_end(tmp_path):
    run, out = tmp_path / "run", tmp_path / "out"
    run.mkdir()
    _write_run(run)
    mq = _mqtt(tmp_path)
    el = tmp_path / "e.jsonl"
    el.write_text(json.dumps({"event": "zone_lock", "sim_time_ns": 6_000_000_000, "zone_id": "HZ_CELL_1",
                              "action": "ACQUIRE", "granted": True, "reason": ""}) + "\n"
                  + json.dumps({"event": "robot", "sim_time_ns": 0}) + "\n")
    assert D.main(["analyse", "--run", str(run), "--out-dir", str(out), "--nodes-json", str(run / "nodes.json"),
                   "--mqtt", str(mq), "--e-log", str(el)]) == 0
    assert not (run / "d10_analyse.json").exists()               # --out-dir: 기록 폴더 건드리지 않음
    r = json.loads((out / "d10_analyse.json").read_text())
    assert [s["node"] for s in r["stops"]] == ["PRE_CELL_1", "CELL_1"]
    pre = r["stops"][0]
    assert abs(pre["arrive_minus_node"]["long_m"] + 0.02) < 1e-3 and abs(pre["arrive_minus_node"]["lat_m"] + 0.01) < 1e-3
    assert pre["tf"]["status"] == "OK" and abs(pre["tf"]["max_xy_m"] - 0.01) < 1e-3 and pre["tf"]["skipped_no_truth_bracket"] == 0
    assert pre["ref_tf_estimate_ok"] is True and pre["ref_pre_arrive_ok"] is True
    assert pre["amcl_in_stop"]["n"] == 1 and abs(pre["amcl_in_stop"]["max_xy_m"] - 0.02) < 1e-3
    assert abs(r["stops"][1]["amcl_last_before_t1"]["age_s"] - 7.0) < 0.03   # 오래된 AMCL 은 나이로 드러냄
    # 도킹: 받은 끝(7.5 s, y −0.52)과 +1 s(8.5 s, y −0.51)를 따로, 판정은 +1 s
    assert [x["goal"] for x in r["actions_excluded"]] == ["x"]
    (dk,) = r["docks"]
    assert dk["stale_risk"] == "transition_observed" and dk["criterion_snapshot"] == "plus_1s"
    r0, r1 = dk["recv_terminal"], dk["plus_1s"]
    assert r0["t"] == 7.5 and r1["t"] == 8.5
    assert abs(r0["minus_pallet_truth"]["long_m"] + 0.02) < 1e-3 and abs(r1["minus_pallet_truth"]["long_m"] + 0.01) < 1e-3
    assert abs(r1["minus_pallet_truth"]["yaw_deg"] - 1.0) < 1e-3       # 파레트 yaw 0 → 90° 배수 맞춤
    assert abs(dk["moved_between_snapshots"]["xy_m"] - 0.01) < 1e-3
    assert dk["ref_dock_ok"] is True
    assert abs(r["pallets"]["pallet_p1"]["first_lifted_t"] - 9.0) < 0.03
    # 판(版) 기록
    an = r["analysis"]
    assert an["tool_md5"] == D.md5(Path(D.__file__)) and an["truth_gap_s"] == 0.05
    assert str(run / "raw_truth.csv") in an["inputs_md5"] and an["config_changed_since_record"] is None
    assert isinstance(an["record_provenance"], str)                      # 1판 기록엔 없다고 적음
    # MQTT·E
    m = r["mqtt"]
    assert m["orders"][0]["nodes"] == [["SHIP_1", ["pick"]], ["CELL_1", ["drop"]]]
    assert len(m["state_changes"]) == 2 and m["state_changes"][1]["loads"] == [{"loadId": "P1"}]
    assert len(m["agent_status_changes"]) == 2                           # publish_stamp_ns 만 바뀐 것은 변화 아님
    assert [e["event"] for e in r["e_log"]] == ["zone_lock"]
    txt = (out / "d10_analyse.txt").read_text()
    assert "plus_1s" in txt and "recv_terminal" in txt and "근사" in txt


def test_dock_plus_1s_insufficient_truth(tmp_path):
    _write_run(tmp_path, gap_after_dock=True)                            # 8.3~8.7 s 정답 없음 → +1 s 스냅숏 못 씀
    D.main(["analyse", "--run", str(tmp_path), "--nodes-json", str(tmp_path / "nodes.json")])
    (dk,) = json.loads((tmp_path / "d10_analyse.json").read_text())["docks"]
    assert dk["recv_terminal"]["status"] == "OK" and dk["plus_1s"]["status"] == "INSUFFICIENT"
    assert dk["ref_dock_ok"] is None and "moved_between_snapshots" not in dk


def test_config_change_since_record_detected(tmp_path):
    _write_run(tmp_path)
    prov = D.provenance()
    key = next(iter(prov["files_md5"]))
    prov["files_md5"][key] = "0" * 32
    (tmp_path / "meta.json").write_text(json.dumps({"argv": [], "env": {}, "provenance": prov}))
    D.main(["analyse", "--run", str(tmp_path), "--nodes-json", str(tmp_path / "nodes.json")])
    an = json.loads((tmp_path / "d10_analyse.json").read_text())["analysis"]
    assert an["config_changed_since_record"] == [key]


def test_no_focus_stop_flagged(tmp_path):
    _write_run(tmp_path)
    D.main(["analyse", "--run", str(tmp_path), "--nodes-json", str(tmp_path / "nodes.json"), "--focus", "SHIP_1"])
    assert "focus node" in (tmp_path / "d10_analyse.txt").read_text()
