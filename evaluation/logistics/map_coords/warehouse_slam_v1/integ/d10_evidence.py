#!/usr/bin/env python3
"""D 12/10 통합 증거 — 수동 기록(record)과 오프라인 분석(analyse) (평가 전용, builder, 2026-12-10, 2판).

목표를 보내지 않음. 주행·도킹은 E/VDA 연결부가 하고, 이 도구는 듣기만 함.

record  [ROS·Gazebo 필요] 통합 실행과 같은 ROS_DOMAIN_ID·GZ_PARTITION 에서 띄움. 원자료만 그대로 적음:
          raw_truth.csv    Gazebo 정답 /world/<w>/dynamic_pose/info: 모델 자세(메시지 header sim 시각) + 받은 벽시계
          raw_tf.csv       TF map→base_link, map→odom (변환 stamp, 20 Hz 조회) + 벽시계
          raw_amcl.csv     /<ns>/amcl_pose (header stamp, 공분산 xx·yy·aa) + 벽시계
          actions.jsonl    /<ns>/<action>/_action/status 의 목표별 상태 변화. recv_sim_t = 기록기가 **받은** 시각(근사)
                           2판 추가 필드: clock_ok(받을 때 /clock 있었나), first_msg(그 구독의 첫 메시지 = TRANSIENT_LOCAL
                           재전달일 수 있음), recv_mono
          meta.json        인자·환경·git HEAD·관련 파일 md5(2판) / meta_end.json 첫·끝 sim 시각, 행 수(2판)
        1판 기록(필드 없음)도 analyse 가 그대로 읽음.
analyse [ROS 없음] 원자료 + 후보 layout/graph/docks (+ MQTT 로그, E 사건 기록, 연결부 로그)로 계산. 결과 json 에
        분석기·입력·설정 md5 와 git HEAD 를 남김. 규칙:
          - 정답 비교는 비교 대상 stamp(TF stamp, AMCL stamp, 도킹 시각)에서 정답을 보간하되, 그 시각을 감싸는 앞·뒤
            정답 표본 사이 간격(q.t − p.t)이 --truth-gap(기본 0.05 s) 이하일 때만 씀. 같은 시각 표본은 그대로 씀. 못 쓰면 건너뛴 수를 세고, 하나도 없으면 INSUFFICIENT.
          - 정지 구간은 --node-radius(기본 0.20 m) 안의 node 에만 붙임. 밖이면 node 없음(도착 판정 안 함).
          - action: /clock 전(recv_sim_t ≤ 0)에 받은 것, 기록 시작 전 accepted 이고 처음 본 상태가 이미 끝인 것은
            끝 시각을 알 수 없어 뺌(excluded 에 이유와 함께). 남은 끝 관측도 같은 goal 의 진행 상태를 먼저 실시간으로
            본 경우만 stale_risk "transition_observed", 아니면 "unknown"(재전달인지 원자료로 구분 못 함).
          - 도킹 끝 자세: 받은 끝 시각(recv_terminal)과 그 +1.0 s(plus_1s) 두 스냅숏을 따로 냄. D 기준 판정(참고)은
            plus_1s 로 함(멈춘 뒤 자세). 끝 시각은 받은 시각 근사(서버 상태 변화 + 전달 지연)임.
        기준(참고 표시만): 접근점 도착 ±0.05 m·±5°(상세설계 §6.4), 추정 ≤ 0.03 m·2°(창고 N1),
        파레트 도킹 끝 옆 ±0.02·앞뒤 ±0.03 m·±3°(§6.4, 실제 파레트 기준).

    python3 d10_evidence.py record  --out <dir> [--ns amr1] [--world-name sort_cell] [--models amr1,pallet_p1,pallet_p2]
    python3 d10_evidence.py analyse --run <dir> [--out-dir <dir>] [--mqtt <log>] [--e-log <jsonl>...] [--conn-log <log>]
"""
import argparse
import bisect
import csv
import hashlib
import json
import math
import os
import platform
import re
import subprocess
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
V1 = HERE.parent
NAV2 = V1 / "nav2"
ROOT = V1.parents[3]
sys.path.insert(0, str(NAV2))

VERSION = "d10_evidence 2"
ACTIONS = ("dock_robot", "undock_robot", "navigate_to_pose", "navigate_through_poses", "follow_path")
STATUS = {0: "UNKNOWN", 1: "ACCEPTED", 2: "EXECUTING", 3: "CANCELING", 4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}
TERMINAL = ("SUCCEEDED", "CANCELED", "ABORTED")
CRIT = {"pre_arrive": (0.05, 5.0), "estimate": (0.03, 2.0), "dock_lat_long_yaw": (0.02, 0.03, 3.0)}
TRUTH_GAP_S = 0.05
SNAPSHOT_DT = 1.0
CRITERION_SNAPSHOT = "plus_1s"
# 판(版) 기록용 — 상대 경로(저장소 최상위 기준)
CONFIG_FILES = ("evaluation/logistics/map_coords/warehouse_slam_v1/nav2/candidate_layout.yaml",
                "evaluation/logistics/map_coords/warehouse_slam_v1/nav2/candidate_graph.yaml",
                "evaluation/logistics/map_coords/warehouse_slam_v1/nav2/candidate_docks.yaml",
                "evaluation/logistics/map_coords/warehouse_slam_v1/nav2/amcl_profile_v1.yaml",
                "evaluation/logistics/map_coords/warehouse_slam_v1/map/sort_warehouse_racks_v1.yaml",
                "evaluation/logistics/map_coords/warehouse_slam_v1/map/sort_warehouse_racks_v1.pgm",
                "evaluation/logistics/map_coords/warehouse_slam_v1/keepout/sort_warehouse_racks_v1_keepout.yaml",
                "evaluation/logistics/map_coords/warehouse_slam_v1/keepout/sort_warehouse_racks_v1_keepout.pgm",
                "scripts/integration_stack.launch.py", "scripts/integration_setup.py",
                "robot_ws/src/eyetoarm_amr/config/vda_connector_warehouse.yaml",
                "robot_ws/src/eyetoarm_amr/config/amr_nodes_warehouse.yaml")


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_q(z, w, x=0.0, y=0.0):
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def md5(path):
    p = Path(path)
    if not p.is_file():
        return None
    h = hashlib.md5()
    with open(p, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def provenance(root=ROOT):
    """git HEAD·관련 파일 변경 여부·md5. git 이 없으면 None 으로 둠(지어내지 않음)."""
    def git(*args):
        try:
            return subprocess.run(["git", "-C", str(root), *args], capture_output=True, text=True, timeout=10).stdout.strip()
        except Exception:
            return None
    return {"tool": VERSION, "tool_md5": md5(Path(__file__).resolve()), "git_head": git("rev-parse", "HEAD"),
            "git_dirty": git("status", "--porcelain", "--", *CONFIG_FILES, str(HERE.relative_to(root))),
            "files_md5": {f: md5(root / f) for f in CONFIG_FILES},
            "python": platform.python_version()}


# ================================================================ record
class GzTruthMulti(threading.Thread):
    """gz topic -e 텍스트 흐름에서 여러 model 의 자세를 header sim 시각과 함께 CSV 로(wh_nav2_trial.GzTruth 와 같은 해석)."""
    _NUM = r"(-?[\d.]+(?:e[-+]?\d+)?)"

    def __init__(self, world, models, path, topic="dynamic_pose/info"):
        super().__init__(daemon=True)
        self.models, self.path = list(models), path
        self.cmd = ["gz", "topic", "-e", "-t", f"/world/{world}/{topic}"]
        self.n = {m: 0 for m in self.models}
        self.first_t = self.last_t = None
        self.proc = None

    def run(self):
        self.proc = subprocess.Popen(self.cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
        buf = []
        with open(self.path, "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["sim_t", "model", "x", "y", "z", "yaw", "wall_t"])
            for line in self.proc.stdout:
                if line.startswith("header {") and buf:
                    for row in parse_pose_msg("".join(buf), self.models):
                        w.writerow([*row, f"{time.time():.3f}"])
                        self.n[row[1]] += 1
                        self.first_t = self.first_t or float(row[0])
                        self.last_t = float(row[0])
                    fh.flush()
                    buf = []
                buf.append(line)

    def stop(self):
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()


def parse_pose_msg(msg, models):
    """gz Pose_V 텍스트 한 개 → [(sim_t, model, x, y, z, yaw)]."""
    num = GzTruthMulti._NUM
    m = re.search(r"header \{\s*stamp \{\s*(?:sec: (\d+))?\s*(?:nsec: (\d+))?", msg)
    if not m:
        return []
    t = int(m.group(1) or 0) + int(m.group(2) or 0) * 1e-9
    out = []
    for blk in msg.split("pose {")[1:]:
        nm = re.search(r'name: "([^"]+)"', blk)
        if not nm or nm.group(1) not in models:
            continue
        g = lambda k, s: float((re.search(rf"\b{k}: {num}", s) or [0, 0])[1])  # noqa: E731
        pos, ori = blk.split("orientation")[0], (blk.split("orientation")[1] if "orientation" in blk else "")
        qw = g("w", ori) if "w:" in ori else 1.0
        out.append((f"{t:.4f}", nm.group(1), f"{g('x', pos):.5f}", f"{g('y', pos):.5f}", f"{g('z', pos):.5f}",
                    f"{yaw_q(g('z', ori), qw, g('x', ori), g('y', ori)):.6f}"))
    return out


class StatusLog:
    """action 상태 변화 → actions.jsonl 한 줄. ROS 없이 시험할 수 있게 분리."""

    def __init__(self, fh, sim_now, wall=time.time, mono=time.monotonic):
        self.fh, self.sim_now, self.wall, self.mono = fh, sim_now, wall, mono
        self.seen, self.got_first = {}, set()

    def on_status(self, action, statuses):
        """statuses: [(goal_id_hex, status_int, accepted_stamp_s)]."""
        first = action not in self.got_first
        self.got_first.add(action)
        now = self.sim_now()
        for gid, code, acc in statuses:
            name = STATUS.get(code, code)
            if self.seen.get((action, gid)) == name:
                continue
            self.seen[(action, gid)] = name
            self.fh.write(json.dumps({"action": action, "goal": gid, "status": name, "accepted_stamp": acc,
                                      "recv_sim_t": round(now, 4), "clock_ok": now > 0.0, "first_msg": first,
                                      "recv_mono": round(self.mono(), 3), "wall_t": round(self.wall(), 3)}) + "\n")
        self.fh.flush()


def cmd_record(a):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rclpy.parameter import Parameter
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from action_msgs.msg import GoalStatusArray
    from tf2_ros import Buffer
    from tf2_msgs.msg import TFMessage

    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / "meta.json").write_text(json.dumps({
        "argv": sys.argv, "start_wall": time.time(),
        "env": {k: os.environ.get(k, "") for k in ("ROS_DOMAIN_ID", "GZ_PARTITION", "ROS_AUTOMATIC_DISCOVERY_RANGE",
                                                    "FASTRTPS_DEFAULT_PROFILES_FILE", "RMW_IMPLEMENTATION")},
        "provenance": provenance(),
    }, ensure_ascii=False, indent=1))
    rclpy.init()
    node = rclpy.create_node("d10_evidence_rec", namespace=a.ns,
                             parameter_overrides=[Parameter("use_sim_time", value=True)])
    st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9  # noqa: E731
    sim_now = lambda: node.get_clock().now().nanoseconds * 1e-9  # noqa: E731
    tl = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    buf = Buffer()
    # 이름공간 tf(/<ns>/tf) 를 직접 넣음 — wh_nav2_trial 과 같은 방식. --tf-topic /tf 로 바꿀 수 있음
    node.create_subscription(TFMessage, a.tf_topic, lambda m: [buf.set_transform(t, "d10") for t in m.transforms], 100)
    node.create_subscription(TFMessage, a.tf_topic + "_static",
                             lambda m: [buf.set_transform_static(t, "d10") for t in m.transforms], tl)
    ftf, famcl = open(out / "raw_tf.csv", "w", newline=""), open(out / "raw_amcl.csv", "w", newline="")
    wtf, wam = csv.writer(ftf), csv.writer(famcl)
    wtf.writerow(["stamp", "map_base_x", "map_base_y", "map_base_yaw", "map_odom_x", "map_odom_y", "map_odom_yaw", "wall_t"])
    wam.writerow(["stamp", "x", "y", "yaw", "cov_xx", "cov_yy", "cov_aa", "wall_t"])
    fact = open(out / "actions.jsonl", "w")
    slog = StatusLog(fact, sim_now)
    last_tf = {"t": None}
    first_clock = {"sim": None, "wall": None}

    def tf_tick():
        if first_clock["sim"] is None and sim_now() > 0:
            first_clock.update(sim=sim_now(), wall=time.time())
        try:
            mb = buf.lookup_transform("map", "base_link", rclpy.time.Time())
            mo = buf.lookup_transform("map", "odom", rclpy.time.Time())
        except Exception:
            return
        t = st(mb.header)
        if t == last_tf["t"]:
            return
        last_tf["t"] = t
        r = lambda tr: (tr.transform.translation.x, tr.transform.translation.y,  # noqa: E731
                        yaw_q(tr.transform.rotation.z, tr.transform.rotation.w, tr.transform.rotation.x, tr.transform.rotation.y))
        wtf.writerow([f"{t:.4f}", *(f"{v:.6f}" for v in r(mb)), *(f"{v:.6f}" for v in r(mo)), f"{time.time():.3f}"])

    def on_amcl(m):
        p, c = m.pose.pose, m.pose.covariance
        wam.writerow([f"{st(m.header):.4f}", f"{p.position.x:.5f}", f"{p.position.y:.5f}",
                      f"{yaw_q(p.orientation.z, p.orientation.w, p.orientation.x, p.orientation.y):.6f}",
                      f"{c[0]:.3e}", f"{c[7]:.3e}", f"{c[35]:.3e}", f"{time.time():.3f}"])
        famcl.flush()

    def on_status(action):
        return lambda m: slog.on_status(action, [(bytes(s.goal_info.goal_id.uuid).hex()[:12], s.status, st(s.goal_info))
                                                 for s in m.status_list])

    node.create_subscription(PoseWithCovarianceStamped, "amcl_pose", on_amcl, tl)
    for act in ACTIONS:
        node.create_subscription(GoalStatusArray, f"{act}/_action/status", on_status(act), tl)
    node.create_timer(0.05, tf_tick)
    truth = GzTruthMulti(a.world_name, a.models.split(","), out / "raw_truth.csv", a.truth_topic)
    truth.start()
    print(f"[d10 record] {out} ns={a.ns} models={a.models} — Ctrl-C 로 끝냄", flush=True)
    t_end = time.monotonic() + a.duration if a.duration > 0 else None
    from rclpy.executors import ExternalShutdownException
    exit_info = {"code": 1, "reason": "spin_loop 가 끝나지 않음(BaseException)"}
    try:
        exit_info = spin_loop(lambda: rclpy.spin_once(node, timeout_sec=0.05), ftf.flush, t_end,
                              expected=(KeyboardInterrupt, ExternalShutdownException))
    finally:
        truth.stop()
        for f in (ftf, famcl, fact):
            f.close()
        (out / "meta_end.json").write_text(json.dumps({
            "end_wall": time.time(), "first_clock": first_clock, "truth_rows": truth.n,
            "truth_first_sim": truth.first_t, "truth_last_sim": truth.last_t, "exit": exit_info}, indent=1))
        print(f"[d10 record] truth 행 {truth.n}", flush=True)
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass
    return exit_info["code"]


def spin_loop(spin_once, flush, t_end, expected=(KeyboardInterrupt,), mono=time.monotonic):
    """spin 을 돌림. 예상한 끝(Ctrl-C·외부 종료)은 code 0, 그 밖 예외(콜백 예외 포함 — rclpy 는 spin_once 로 올림)는
    traceback 을 stderr 에 찍고 code 1. 정리는 부르는 쪽 finally 가 함."""
    try:
        while t_end is None or mono() < t_end:
            spin_once()
            flush()
    except expected as e:
        print(f"[d10 record] 끝: {type(e).__name__}", flush=True)
        return {"code": 0, "reason": type(e).__name__}
    except Exception as e:
        import traceback
        tb = traceback.format_exc()
        print(f"[d10 record] 예상 못 한 예외로 멈춤: {type(e).__name__}: {e}\n{tb}", file=sys.stderr, flush=True)
        return {"code": 1, "reason": f"{type(e).__name__}: {e}", "traceback": tb}
    return {"code": 0, "reason": "duration"}


# ================================================================ analyse
class Track:
    """시각 정렬 표본 [(t, x, y, yaw, …)]. at(t): 같은 시각 표본이 있으면 그 값,
    아니면 t 를 감싸는 앞·뒤 표본 간격(q.t − p.t)이 max_gap 이하일 때만 보간, 아니면 None."""

    def __init__(self, rows):
        self.rows = sorted(rows)
        self.ts = [r[0] for r in self.rows]

    def __len__(self):
        return len(self.rows)

    def at(self, t, max_gap=TRUTH_GAP_S):
        if not self.rows:
            return None
        k = bisect.bisect_left(self.ts, t)
        if k < len(self.ts) and self.ts[k] == t:
            return self.rows[k][1:4]
        if k == 0 or k >= len(self.ts):
            return None
        p, q = self.rows[k - 1], self.rows[k]
        if q[0] - p[0] > max_gap + 1e-9:       # 감싸는 두 표본 사이 전체 폭(리뷰 #3). 1e-9 는 부동소수 오차만

            return None
        u = (t - p[0]) / (q[0] - p[0])
        return (p[1] + u * (q[1] - p[1]), p[2] + u * (q[2] - p[2]), wrap(p[3] + u * wrap(q[3] - p[3])))

    def between(self, t0, t1):
        return self.rows[bisect.bisect_left(self.ts, t0):bisect.bisect_right(self.ts, t1)]

    def last_before(self, t):
        k = bisect.bisect_right(self.ts, t)
        return self.rows[k - 1] if k else None


def _err(p, ref):
    """p − ref 를 ref 자세 기준 앞뒤(long)·옆(lat)으로."""
    dx, dy = p[0] - ref[0], p[1] - ref[1]
    c, s = math.cos(ref[2]), math.sin(ref[2])
    return {"long_m": round(dx * c + dy * s, 4), "lat_m": round(-dx * s + dy * c, 4),
            "xy_m": round(math.hypot(dx, dy), 4), "yaw_deg": round(math.degrees(wrap(p[2] - ref[2])), 3)}


def load_truth(path):
    tr = {}
    for r in csv.DictReader(open(path)):
        tr.setdefault(r["model"], []).append((float(r["sim_t"]), float(r["x"]), float(r["y"]), float(r["yaw"]), float(r["z"])))
    return {m: Track(v) for m, v in tr.items()}


def load_xyyaw(path, cols):
    if not Path(path).exists():
        return Track([])
    return Track(tuple(float(r[c]) for c in cols) for r in csv.DictReader(open(path)))


def load_nodes():
    """후보 graph node(이름 → x, y, theta). theta 없으면 None."""
    import wh_nav2_v1 as W
    import yaml
    _, g = W._graph()
    nodes = {n: (v.x, v.y, v.theta) for n, v in g.nodes.items()}
    docks = {k: tuple(v["pose"]) for k, v in yaml.safe_load(open(W.DOCKS))["docks"].items()}
    return nodes, docks


def nearest(points, x, y, radius):
    """반경 안 가장 가까운 이름과 거리. 없으면 (None, 가장 가까운 거리)."""
    name = min(points, key=lambda k: math.hypot(points[k][0] - x, points[k][1] - y))
    d = math.hypot(points[name][0] - x, points[name][1] - y)
    return (name if d <= radius else None), round(d, 4), name


def find_stops(robot, min_stop=1.0, tol_xy=0.002, tol_yaw_deg=0.2):
    """정답 표본이 구간 첫 표본에서 tol 안에 머문 구간(≥ min_stop sim 초)."""
    rows = robot.rows
    segs, cur = [], [rows[0]] if rows else []
    for p in rows[1:]:
        c0 = cur[0]
        if math.hypot(p[1] - c0[1], p[2] - c0[2]) < tol_xy and abs(math.degrees(wrap(p[3] - c0[3]))) < tol_yaw_deg:
            cur.append(p)
        else:
            if cur[-1][0] - cur[0][0] >= min_stop:
                segs.append(cur)
            cur = [p]
    if cur and cur[-1][0] - cur[0][0] >= min_stop:
        segs.append(cur)
    return segs


def est_vs_truth(est, robot, t0, t1, gap):
    """est 표본(stamp t0..t1)마다 그 stamp 의 정답(감싸는 표본 폭 ≤ gap)과 비교. 정답이 없으면 건너뜀."""
    errs, skipped = [], 0
    for e in est.between(t0, t1):
        tv = robot.at(e[0], gap)
        if tv is None:
            skipped += 1
            continue
        errs.append(_err(e[1:4], tv))
    out = {"n": len(errs), "skipped_no_truth_bracket": skipped}
    if errs:
        out.update(max_xy_m=max(x["xy_m"] for x in errs), max_yaw_deg=max(abs(x["yaw_deg"]) for x in errs), status="OK")
    else:
        out["status"] = "INSUFFICIENT"
    return out


def stop_report(seg, nodes, tf, amcl, robot, a):
    t0, t1 = seg[0][0], seg[-1][0]
    x, y, yaw = seg[-1][1:4]
    name, dist, closest = nearest(nodes, x, y, a.node_radius)
    rec = {"t0": round(t0, 3), "t1": round(t1, 3), "n_truth": len(seg), "node": name, "nearest_node": closest,
           "nearest_dist_m": dist, "truth": [round(x, 4), round(y, 4), round(math.degrees(yaw), 3)]}
    if name:
        nx, ny, nth = nodes[name]
        e = _err((x, y, yaw), (nx, ny, nth if nth is not None else yaw))
        if nth is None:
            e["yaw_deg"] = None
        rec["arrive_minus_node"] = e
        if name.startswith("PRE_") and nth is not None:
            pa = CRIT["pre_arrive"]
            rec["ref_pre_arrive_ok"] = bool(abs(e["long_m"]) <= pa[0] and abs(e["lat_m"]) <= pa[0] and abs(e["yaw_deg"]) <= pa[1])
    rec["tf"] = est_vs_truth(tf, robot, t0, t1, a.truth_gap)
    rec["amcl_in_stop"] = est_vs_truth(amcl, robot, t0, t1, a.truth_gap)
    last = amcl.last_before(t1)
    if last:
        tv = robot.at(last[0], a.truth_gap)
        rec["amcl_last_before_t1"] = {"stamp": round(last[0], 3), "age_s": round(t1 - last[0], 3),
                                      **(_err(last[1:4], tv) if tv else {"status": "INSUFFICIENT"})}
    es = CRIT["estimate"]
    if rec["tf"]["status"] == "OK":
        rec["ref_tf_estimate_ok"] = rec["tf"]["max_xy_m"] <= es[0] and rec["tf"]["max_yaw_deg"] <= es[1]
    return rec


def classify_actions(actions, record_start):
    """goal 별로 묶어 끝 관측을 쓸 수 있는지 가름. 반환 (usable 끝 관측 목록, excluded 목록)."""
    goals = {}
    for ev in actions:
        goals.setdefault((ev["action"], ev["goal"]), []).append(ev)
    usable, excluded = [], []
    for (act, gid), evs in goals.items():
        ti = next((i for i, e in enumerate(evs) if e["status"] in TERMINAL), None)
        if ti is None:
            continue
        end = evs[ti]
        clock_ok = end.get("clock_ok", end["recv_sim_t"] > 0.0)
        base = {"action": act, "goal": gid, "status": end["status"], "accepted_stamp": end["accepted_stamp"]}
        if not clock_ok:
            excluded.append({**base, "reason": "pre_clock: /clock 전에 받음, 끝 시각 모름"})
            continue
        # 끝 전에 진행 상태를 (시계 유무와 상관없이) 한 번이라도 봤으면 끝으로 바뀐 것은 기록 중에 일어남
        live_before = ti > 0
        if not live_before and end.get("first_msg"):
            excluded.append({**base, "reason": "replay: 구독 첫 메시지(TRANSIENT_LOCAL)에서 처음 본 상태가 끝"})
            continue
        if not live_before and record_start is not None and end["accepted_stamp"] < record_start:
            excluded.append({**base, "reason": "pre_record: 기록 전 accepted, 처음 본 상태가 끝 — 재전달일 수 있음"})
            continue
        usable.append({**base, "end_recv_sim_t": end["recv_sim_t"], "end_time_basis": "recv_approx",
                       "stale_risk": "transition_observed" if live_before else "unknown"})
    return usable, excluded


def snapshot(t, robot, tf, truth, docks, robot_model, a):
    tv = robot.at(t, a.truth_gap)
    if tv is None:
        return {"t": round(t, 4), "status": "INSUFFICIENT", "why": f"감싸는 정답 표본 폭 ≤ {a.truth_gap} s 없음"}
    snap = {"t": round(t, 4), "status": "OK", "truth": [round(tv[0], 4), round(tv[1], 4), round(math.degrees(tv[2]), 3)]}
    dname, dd, closest = nearest(docks, tv[0], tv[1], a.dock_radius)
    snap.update(dock=dname, nearest_dock=closest, nearest_dock_dist_m=dd)
    if dname:
        snap["minus_dock_pose"] = _err(tv, docks[dname])
    best = None
    for m, tr in truth.items():
        if m == robot_model:
            continue
        pv = tr.at(t, a.truth_gap)
        if pv is None:
            continue
        d = math.hypot(pv[0] - tv[0], pv[1] - tv[1])
        if best is None or d < best[0]:
            best = (d, m, pv)
    if best and best[0] <= a.dock_radius:
        d, m, pv = best
        k = round(wrap(tv[2] - pv[2]) / (math.pi / 2))          # 파레트 정사각 대칭: 가장 가까운 90° 배수
        snap["minus_pallet_truth"] = {"pallet": m, **_err(tv, (pv[0], pv[1], wrap(pv[2] + k * math.pi / 2)))}
    # TF 추정: t 이전 가장 가까운 TF(≤ truth_gap) 를 그 stamp 정답과 비교
    last = tf.last_before(t)
    if last and t - last[0] <= a.truth_gap:
        tt = robot.at(last[0], a.truth_gap)
        snap["tf_minus_truth"] = _err(last[1:4], tt) if tt else {"status": "INSUFFICIENT"}
    else:
        snap["tf_minus_truth"] = {"status": "INSUFFICIENT"}
    return snap


def dock_reports(usable, truth, tf, docks, robot_model, a):
    robot = truth.get(robot_model, Track([]))
    out = []
    for g in usable:
        if g["action"] not in ("dock_robot", "undock_robot"):
            continue
        t = g["end_recv_sim_t"]
        rec = {**g, "recv_terminal": snapshot(t, robot, tf, truth, docks, robot_model, a),
               "plus_1s": snapshot(t + SNAPSHOT_DT, robot, tf, truth, docks, robot_model, a),
               "criterion_snapshot": CRITERION_SNAPSHOT}
        r0, r1 = rec["recv_terminal"], rec["plus_1s"]
        if r0["status"] == "OK" and r1["status"] == "OK":
            p0, p1 = r0["truth"], r1["truth"]
            rec["moved_between_snapshots"] = {"xy_m": round(math.hypot(p1[0] - p0[0], p1[1] - p0[1]), 4),
                                              "yaw_deg": round(abs(((p1[2] - p0[2] + 180) % 360) - 180), 3)}
        e = r1.get("minus_pallet_truth")
        if g["action"] == "dock_robot" and e:
            c = CRIT["dock_lat_long_yaw"]
            rec["ref_dock_ok"] = abs(e["lat_m"]) <= c[0] and abs(e["long_m"]) <= c[1] and abs(e["yaw_deg"]) <= c[2]
        elif g["action"] == "dock_robot":
            rec["ref_dock_ok"] = None
            rec["ref_dock_why"] = "plus_1s 스냅숏에 정답 또는 반경 안 파레트 없음"
        out.append(rec)
    return out


def pallet_report(truth, robot_model, move_tol=0.01, lift_tol=0.01):
    out = {}
    for m, tr in truth.items():
        s = tr.rows
        if m == robot_model or not s:
            continue
        x0, y0, z0 = s[0][1], s[0][2], s[0][4]
        moved = [p for p in s if math.hypot(p[1] - x0, p[2] - y0) > move_tol]
        lifted = [p for p in s if p[4] - z0 > lift_tol]
        out[m] = {"start": [round(x0, 4), round(y0, 4), round(z0, 4)],
                  "end": [round(s[-1][1], 4), round(s[-1][2], 4), round(s[-1][4], 4)],
                  "first_moved_t": moved[0][0] if moved else None, "first_lifted_t": lifted[0][0] if lifted else None,
                  "max_dz_m": round(max(p[4] for p in s) - z0, 4), "n": len(s)}
    return out


def mqtt_report(path):
    """mosquitto_sub -v -F '<시각> %t %p' 줄 → order·state 변화·agent/status 변화."""
    orders, changes, status_changes, n = [], [], [], {}
    prev, sprev = {}, {}
    for line in open(path, errors="replace"):
        parts = line.rstrip("\n").split(" ", 2)
        if len(parts) < 3 or not parts[2].startswith("{"):
            continue
        ts, topic, payload = parts
        try:
            msg = json.loads(payload)
        except ValueError:
            continue
        kind = topic.rsplit("/", 1)[-1]
        n[kind] = n.get(kind, 0) + 1
        if kind == "order":
            orders.append({"time": ts, "orderId": msg.get("orderId"), "orderUpdateId": msg.get("orderUpdateId"),
                           "nodes": [(nd.get("nodeId"), [ac.get("actionType") for ac in nd.get("actions", [])])
                                     for nd in msg.get("nodes", [])]})
        elif kind == "state":
            cur = {"orderId": msg.get("orderId"), "lastNodeId": msg.get("lastNodeId"), "driving": msg.get("driving"),
                   "actions": sorted((a.get("actionType"), a.get("actionId"), a.get("actionStatus"))
                                     for a in msg.get("actionStates", [])),
                   "loads": msg.get("loads"),
                   "errors": sorted((e.get("errorType"), e.get("errorLevel")) for e in msg.get("errors", []))}
            diff = {k: v for k, v in cur.items() if prev.get(k) != v}
            if diff:
                changes.append({"time": ts, **diff})
            prev = cur
        elif kind == "status" and "pallets" in msg:
            cur = {"pallets": [(p.get("pallet_id"), p.get("state"), p.get("slot_id"), p.get("on_robot_serial"), p.get("fill"),
                                [(b.get("part_class"), b.get("count"), b.get("fill"), b.get("max_count"),
                                  b.get("near_full_count")) for b in p.get("bins", [])])
                               for p in msg.get("pallets", [])],
                   "tasks": [(t.get("task_id"), t.get("state"), t.get("order_id")) for t in msg.get("tasks", [])],
                   # publish_stamp_ns 는 매 발행 바뀌므로 비교에서 뺌(잠금 상태 변화만)
                   "zone_locks": [(z.get("zone_id"), z.get("holder"), z.get("holder_serial"), z.get("lease_id"),
                                   z.get("granted_stamp_ns"), z.get("handover_requested"), z.get("waiting"))
                                  for z in (msg.get("zone_locks") or [])],
                   "mode": msg.get("mode")}
            diff = {k: v for k, v in cur.items() if sprev.get(k) != v}
            if diff:
                status_changes.append({"time": ts, "stamp_ns": msg.get("stamp_ns"), **diff})
            sprev = cur
    return {"counts": n, "orders": orders, "state_changes": changes, "agent_status_changes": status_changes}


E_EVENTS = ("zone_lock", "task", "count", "decision", "recovery", "order_unsent", "vda_drop", "cancel_order")


def e_log_report(paths):
    out = []
    for p in paths:
        for line in open(p, errors="replace"):
            try:
                r = json.loads(line)
            except ValueError:
                continue
            if r.get("event") in E_EVENTS:
                out.append(r)
    return out


CONN_RE = re.compile(r"zone|lock|잠금|dock|도킹|pick|drop|붙|들|내려|load|ACTION_FAILED|FATAL", re.I)


def conn_report(path, limit=400):
    return [ln.rstrip() for ln in open(path, errors="replace") if CONN_RE.search(ln)][:limit]


def cmd_analyse(a):
    run = Path(a.run)
    outd = Path(a.out_dir) if a.out_dir else run
    outd.mkdir(parents=True, exist_ok=True)
    truth = load_truth(run / "raw_truth.csv")
    tf = load_xyyaw(run / "raw_tf.csv", ("stamp", "map_base_x", "map_base_y", "map_base_yaw"))
    amcl = load_xyyaw(run / "raw_amcl.csv", ("stamp", "x", "y", "yaw"))
    actions = [json.loads(ln) for ln in open(run / "actions.jsonl")] if (run / "actions.jsonl").exists() else []
    if a.nodes_json:
        nj = json.load(open(a.nodes_json))
        nodes, docks = {k: tuple(v) for k, v in nj["nodes"].items()}, {k: tuple(v) for k, v in nj["docks"].items()}
    else:
        nodes, docks = load_nodes()
    robot = truth.get(a.robot_model, Track([]))
    record_start = robot.rows[0][0] if robot.rows else None
    stops = [stop_report(s, nodes, tf, amcl, robot, a) for s in find_stops(robot, a.min_stop)]
    focus = set(a.focus.split(","))
    usable, excluded = classify_actions(actions, record_start)
    meta = json.load(open(run / "meta.json")) if (run / "meta.json").exists() else {}
    inputs = [run / f for f in ("raw_truth.csv", "raw_tf.csv", "raw_amcl.csv", "actions.jsonl", "meta.json", "meta_end.json")]
    inputs += [Path(p) for p in ([a.mqtt] if a.mqtt else []) + list(a.e_log) + ([a.conn_log] if a.conn_log else [])]
    prov = provenance()
    rec_prov = meta.get("provenance")
    res = {"analysis": {**prov, "argv": sys.argv, "truth_gap_s": a.truth_gap, "node_radius_m": a.node_radius,
                        "dock_radius_m": a.dock_radius, "snapshot_dt_s": SNAPSHOT_DT,
                        "criterion_snapshot": CRITERION_SNAPSHOT,
                        "inputs_md5": {str(p): md5(p) for p in inputs if p.exists()},
                        "record_provenance": rec_prov or "없음(1판 기록: 기록 때 git·설정 md5 를 남기지 않음)",
                        "config_changed_since_record": (
                            sorted(k for k, v in rec_prov["files_md5"].items() if prov["files_md5"].get(k) != v)
                            if rec_prov else None)},
           "run": str(run), "criteria_reference": CRIT,
           "truth_rows": {m: len(v) for m, v in truth.items()}, "tf_rows": len(tf), "amcl_rows": len(amcl),
           "truth_span": [robot.rows[0][0], robot.rows[-1][0]] if robot.rows else None,
           "stops": stops, "focus_stops": [s for s in stops if s["node"] in focus],
           "docks": dock_reports(usable, truth, tf, docks, a.robot_model, a),
           "actions_usable_terminal": usable, "actions_excluded": excluded, "actions_raw_count": len(actions),
           "pallets": pallet_report(truth, a.robot_model)}
    if a.mqtt:
        res["mqtt"] = mqtt_report(a.mqtt)
    if a.e_log:
        res["e_log"] = e_log_report(a.e_log)
    if a.conn_log:
        res["conn_log_lines"] = conn_report(a.conn_log)
    (outd / "d10_analyse.json").write_text(json.dumps(res, ensure_ascii=False, indent=1))
    txt = summary_text(res)
    (outd / "d10_analyse.txt").write_text(txt + "\n")
    print(txt)
    return 0


def _fmt_est(e):
    if e["status"] != "OK":
        return f"INSUFFICIENT(건너뜀 {e['skipped_no_truth_bracket']})"
    return f"{e['max_xy_m']} m {e['max_yaw_deg']}° (n {e['n']}, 건너뜀 {e['skipped_no_truth_bracket']})"


def _fmt_snap(s):
    if s["status"] != "OK":
        return "INSUFFICIENT"
    return (f"정답 {s['truth']} 자리 {s['dock']}({s['nearest_dock_dist_m']} m) −자리 {s.get('minus_dock_pose')} "
            f"−파레트 {s.get('minus_pallet_truth')} TF−정답 {s.get('tf_minus_truth')}")


def summary_text(res):
    an = res["analysis"]
    L = [f"{an['tool']} md5 {an['tool_md5']} git {an['git_head']}  truth_gap {an['truth_gap_s']} s  "
         f"node_radius {an['node_radius_m']} m  판정 스냅숏 {an['criterion_snapshot']}",
         f"기록 판: {'있음' if isinstance(an['record_provenance'], dict) else an['record_provenance']}"
         + (f"  기록 뒤 바뀐 설정: {an['config_changed_since_record']}" if an['config_changed_since_record'] else ""),
         f"run {res['run']}  truth {res['truth_rows']}  tf {res['tf_rows']}  amcl {res['amcl_rows']}  span {res['truth_span']}"]
    L.append("[정지 구간] t0-t1 | node(반경 안)/가장 가까운 node 거리 | 도착−node long/lat/yaw | TF−정답 | AMCL−정답(정지 중) | "
             "정지 끝 전 마지막 AMCL | 참고 PRE·추정")
    for s in res["stops"]:
        e = s.get("arrive_minus_node")
        e = f"{e['long_m']:+.4f} {e['lat_m']:+.4f} {e['yaw_deg']}" if e else "-"
        la = s.get("amcl_last_before_t1")
        if la:
            la = (f"{la['xy_m']} m {la['yaw_deg']}°" if "xy_m" in la else "INSUFFICIENT") + f" (나이 {la['age_s']} s)"
        L.append(f"  {s['t0']:.1f}-{s['t1']:.1f} | {s['node'] or '-'} / {s['nearest_node']} {s['nearest_dist_m']} m | {e} | "
                 f"{_fmt_est(s['tf'])} | {_fmt_est(s['amcl_in_stop'])} | {la} | "
                 f"{s.get('ref_pre_arrive_ok', '-')} {s.get('ref_tf_estimate_ok', '-')}")
    if not res["focus_stops"]:
        L.append("  ! focus node(PRE_CELL_1 등) 반경 안 정지 구간 없음")
    L.append(f"[action] 원자료 {res['actions_raw_count']}줄, 쓸 수 있는 끝 {len(res['actions_usable_terminal'])}, "
             f"뺀 goal {len(res['actions_excluded'])} "
             f"({', '.join(sorted({x['reason'].split(':')[0] for x in res['actions_excluded']})) or '-'}). "
             f"끝 시각 = 기록기가 받은 sim 시각(근사)")
    L.append("[도킹] action status stale_risk | recv_terminal | plus_1s(판정) | 두 스냅숏 사이 이동 | 참고")
    for d in res["docks"]:
        L.append(f"  {d['action']} {d['status']} {d['stale_risk']} t={d['end_recv_sim_t']}")
        L.append(f"    recv_terminal: {_fmt_snap(d['recv_terminal'])}")
        L.append(f"    plus_1s     : {_fmt_snap(d['plus_1s'])}")
        L.append(f"    이동 {d.get('moved_between_snapshots')}  참고 {d.get('ref_dock_ok', '-')} {d.get('ref_dock_why', '')}")
    if not res["docks"]:
        L.append("  (쓸 수 있는 dock_robot/undock_robot 끝 관측 없음)")
    L.append(f"[파레트] {res['pallets']}")
    if "mqtt" in res:
        m = res["mqtt"]
        L.append(f"[MQTT] {m['counts']}  order {len(m['orders'])}  state 변화 {len(m['state_changes'])}  "
                 f"agent/status 변화 {len(m['agent_status_changes'])}")
        for o in m["orders"]:
            L.append(f"  order {o['time']} {o['orderId']}#{o['orderUpdateId']} {o['nodes']}")
    if "e_log" in res:
        L.append(f"[E 사건] {len(res['e_log'])}개, zone_lock {sum(r['event'] == 'zone_lock' for r in res['e_log'])}")
        for r in res["e_log"]:
            if r["event"] == "zone_lock":
                L.append(f"  zone_lock sim {r['sim_time_ns'] / 1e9:.3f} {r.get('zone_id')} {r.get('action')} "
                         f"granted={r.get('granted')} {r.get('reason')}")
    if "conn_log_lines" in res:
        L.append(f"[연결부 로그] 관련 줄 {len(res['conn_log_lines'])}")
    return "\n".join(L)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("record")
    p.add_argument("--out", required=True)
    p.add_argument("--ns", default="amr1")
    p.add_argument("--tf-topic", default="tf", help="이름공간 상대 'tf'(=/amr1/tf). 전역이면 /tf")
    p.add_argument("--world-name", default="sort_cell")
    p.add_argument("--truth-topic", default="dynamic_pose/info")
    p.add_argument("--models", default="amr1,pallet_p1,pallet_p2")
    p.add_argument("--duration", type=float, default=0.0, help="벽시계 s, 0 이면 Ctrl-C/SIGINT 까지")
    p = sub.add_parser("analyse")
    p.add_argument("--run", required=True)
    p.add_argument("--out-dir", default="", help="결과를 쓸 곳(기본 --run). 남의 기록 폴더를 건드리지 않으려면 지정")
    p.add_argument("--robot-model", default="amr1")
    p.add_argument("--min-stop", type=float, default=1.0)
    p.add_argument("--truth-gap", type=float, default=TRUTH_GAP_S, help="보간에 쓰는 정답 앞·뒤 표본 사이 최대 폭 s(q.t − p.t)")
    p.add_argument("--node-radius", type=float, default=0.20, help="정지 구간을 node 에 붙이는 최대 거리 m")
    p.add_argument("--dock-radius", type=float, default=0.20, help="도킹 끝을 자리·파레트에 붙이는 최대 거리 m")
    p.add_argument("--focus", default="PRE_CELL_1,CELL_1,PRE_SHIP_1,SHIP_1")
    p.add_argument("--mqtt", default="")
    p.add_argument("--e-log", nargs="*", default=[])
    p.add_argument("--conn-log", default="")
    p.add_argument("--nodes-json", default="", help="시험용: {nodes:{..}, docks:{..}} (graph_tools 대신)")
    a = ap.parse_args(argv)
    return cmd_record(a) if a.cmd == "record" else cmd_analyse(a)


if __name__ == "__main__":
    sys.exit(main())
