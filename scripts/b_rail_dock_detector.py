"""라이다로 벨트 프레임 레일(직선)을 찾아 셀 내려놓기 도킹 목표의 옆·방향을 바로잡는 노드 (B파트 담당자, 인식·주행).

왜: 인식 없는 내려놓기 도킹(place_dock)은 셀 진입 옆 오차가 +110~+182 mm였고 원인은 AMCL 위치 오차(126 mm)
(B 상세설계 §7.1 「셀 내려놓기 진입」, 협업 요청 §9.2 DB-03). 도킹 서버는 목표를 시작 때 odom에 한 번 고정하므로
(opennav_docking 1.3.14 docking_server.cpp:273) 바로잡으려면 detected_dock_pose를 계속 내야 함(simple_non_charging_dock.cpp:151~191).

입력   /amr1/scan              sensor_msgs/LaserScan (lidar_link, 평면 높이 0.04 m — A #309). --scan으로 바꿈
                               (B-19 ②: 파레트를 든 채 돌므로 A가 다리를 지운 scan_filtered가 생기면 그쪽, 기본은 scan)
       /amr1/lift/load_state   std_msgs/String JSON {"attached", ...} (A, TRANSIENT_LOCAL)
       /amr1/tf·tf_static      map → lidar_link (AMCL 위치: 진입 방향 앞뒤와 「어느 셀인지」에만 씀)
출력   /amr1/detected_dock_pose geometry_msgs/PoseStamped (lidar_link 기준 자리 가운데 = 도킹 목표 base_link, 방향 = 자리 θ)

찾는 법
  1. 셀 고르기: TF로 본 로봇이 어느 셀(layout.yaml CELL_*) 진입로 위에 있는지 — 자리까지 ACTIVE_RANGE_M 안,
     방향 차 ACTIVE_YAW_RAD 안, 진입 직선에서 옆으로 ACTIVE_LATERAL_M 안. 없으면 아무것도 안 냄
  2. 레일 예측: 지도의 레일 직선(기본 벨트 프레임 안쪽 면 x 0.420, frame.stl 단면 — b_layout_clearance.py z 0.04)을
     TF로 lidar_link에 옮김. 예측 직선 ± GATE_M, 방향 ± GATE_YAW_RAD 안의 스캔 점만 봄
  3. RANSAC 직선(점 두 개 → 직선, INLIER_M 안 점 셈) → 맞은 점으로 최소제곱(주성분) 다시 맞춤.
     맞은 점 MIN_INLIERS개 이상·길이 MIN_SPAN_M 이상이어야 씀
  4. 자리 = 레일에서 로봇 쪽으로 「자리↔레일 거리 d」 떨어진 평행선 위. 옆·방향은 레일로 정하고,
     레일 방향 위치는 레일로 알 수 없어 TF x·y로 본 자리를 레일 방향으로 투영해 씀(방향은 레일로 고친 값, AMCL 위치 오차만 남음)
     d는 layout.yaml 자리와 레일 직선에서 계산(D가 BD-05로 자리 x를 바꿔도 따라감), --seat-to-rail로 덮어쓸 수 있음
  5. 파레트를 들고 있을 때(attached true)만 냄. 들린 파레트 다리 밑은 0.05 m로 라이다 평면 0.04 위(A lift_up_m 0.05)

파레트 인식기(b_pallet_dock_detector.py)와 나누기
  SimpleNonChargingDock은 이름이 고정된 토픽 `detected_dock_pose` 하나만 구독함(simple_non_charging_dock.cpp:97~98,
  플러그인 이름이 안 붙음) → 같은 도킹 서버의 pallet_dock·place_dock이 같은 토픽을 봄. 그래서 토픽이 아니라 「들고 있나」로 나눔:
  파레트 인식기는 attached true면 안 내고(#277), 이 노드는 attached true일 때만 냄 → 동시에 내지 않음.
  남는 것: 도킹 플러그인은 마지막 값을 들고 있으나 쓸 때 나이(external_detection_timeout 1.0 s)를 보고, 필터도
  1.0 s 넘게 끊기면 새로 시작(pose_filter.cpp:36) → 내려놓기 뒤 다음 파레트 도킹까지는 그보다 길어 섞이지 않음.
  place_dock 설정은 use_external_detection_pose true, external_detection_* 보정은 모두 0(기본값은 AprilTag용
  x −0.20·pitch 1.57·roll −1.57)이어야 함.

    source /opt/ros/jazzy/setup.bash
    python3 scripts/b_rail_dock_detector.py [--ns amr1]
    python3 scripts/b_rail_dock_detector.py --selftest     # ROS 없이 창고 월드 단면 레이캐스트로 확인
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
WH = ROOT / "evaluation" / "logistics" / "map_coords" / "warehouse_slam_v1"
LAYOUT = WH / "nav2" / "candidate_layout.yaml"   # 통합 = 창고 판(D 후보 배치). D가 운영 layout.yaml로 옮기면 바꿈
WORLD = ROOT / "simulation" / "rack_preview" / "worlds" / "sort_warehouse_racks.sdf"
RAIL_MAP = ((0.420, -3.02), (0.420, 3.02))   # 벨트 프레임 레일 안쪽 면(창고 월드 conveyor_belt_compact_6m, z 0.04 단면)
CELL_SLOTS = ("CELL_1", "CELL_2")

LIDAR_Z_M = 0.06             # 라이다 평면(B-19 A 확정 0.06 m, main 반영 PR #362). 12/8까지 0.04
LIDAR_X_M = 0.19             # base_link → lidar_link (A amr_lowdeck/model.sdf 75행)
MAX_RANGE_M = 2.5            # 이보다 먼 점은 안 봄(가안: 준비 자세 0.65 m + 레일을 비스듬히 보는 거리)
GATE_M = 0.20                # 예측 레일에서 이 안의 점만(가안: AMCL 옆 오차 실측 126 mm + 여유)
GATE_YAW_RAD = math.radians(10)   # 맞춘 레일 방향이 예측과 이 안(가안: AMCL 방향 오차 실측 3.0° + 여유)
INLIER_M = 0.012             # RANSAC 맞은 점(라이다 잡음 σ 0.005, model.sdf 87행 → 약 2.4σ)
MIN_INLIERS = 12
MIN_SPAN_M = 0.30
RANSAC_ITERS = 60
ACTIVE_RANGE_M = 1.6         # 자리까지 이 안이면 그 셀 진입 중(준비 자세 0.65 m + Nav2 도착 허용 0.25 + 여유)
ACTIVE_YAW_RAD = math.radians(30)
ACTIVE_LATERAL_M = 0.40


# ---------- 기하 ----------
def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def to_frame(pose, xy):
    """map 점 → pose(x, y, yaw) 기준 좌표."""
    dx, dy = xy[0] - pose[0], xy[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.array([c * dx + s * dy, -s * dx + c * dy])


def compose(pose, local):
    """pose 기준 (x, y, yaw) → map."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (pose[0] + c * local[0] - s * local[1], pose[1] + s * local[0] + c * local[1], wrap(pose[2] + local[2]))


def lidar_pose(base):
    return compose(base, (LIDAR_X_M, 0.0, 0.0))


def line_nc(p0, p1):
    """두 점 직선 → (단위 법선 n, c): n·p = c, c ≥ 0(원점 → 직선 쪽 법선)."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    t = (p1 - p0) / np.linalg.norm(p1 - p0)
    n = np.array([-t[1], t[0]])
    c = float(n @ p0)
    return (-n, -c) if c < 0 else (n, c)


def seat_rail_distance(seat, rail=RAIL_MAP):
    """자리 가운데(map)에서 레일 직선까지 거리."""
    n, c = line_nc(*rail)
    return abs(c - float(n @ np.array(seat[:2])))   # 부호 없는 거리(자리는 레일의 로봇 쪽)


def predict_rail(lidar, seat, rail=RAIL_MAP):
    """map 레일 → lidar 기준 (n, c). n은 자리 → 레일 쪽(로봇이 레일 너머라고 TF가 틀려도 같은 쪽, c는 음수일 수 있음)."""
    n, c = line_nc(to_frame(lidar, rail[0]), to_frame(lidar, rail[1]))
    s = to_frame(lidar, seat[:2])
    if c - n @ s < 0:
        n, c = -n, -c
    return n, c


# ---------- 맞추기 ----------
def fit_line(pts):
    """최소제곱(주성분) 직선 → (n, c), c ≥ 0(뒤에서 예측 n 쪽으로 다시 맞춤)."""
    m = pts.mean(axis=0)
    _, _, vt = np.linalg.svd(pts - m)
    t = vt[0]
    return line_nc(m, m + t)


def fit_rail(pts, n_pred, c_pred, rng=None):
    """예측 레일 근처 점에서 직선을 찾음 → dict(n, c, inliers, span) 또는 None."""
    if len(pts) < MIN_INLIERS:
        return None
    near = pts[np.abs(pts @ n_pred - c_pred) <= GATE_M]
    if len(near) < MIN_INLIERS:
        return None
    rng = rng or np.random.default_rng(0)
    best = None
    for _ in range(RANSAC_ITERS):
        i, j = rng.choice(len(near), 2, replace=False)
        if np.linalg.norm(near[i] - near[j]) < 0.05:
            continue
        n, c = line_nc(near[i], near[j])
        if n @ n_pred < 0:
            n, c = -n, -c
        if abs(math.asin(np.clip(n[0] * n_pred[1] - n[1] * n_pred[0], -1, 1))) > GATE_YAW_RAD:
            continue
        mask = np.abs(near @ n - c) <= INLIER_M
        if best is None or mask.sum() > best.sum():
            best = mask
    if best is None or best.sum() < MIN_INLIERS:
        return None
    inl = near[best]
    n, c = fit_line(inl)
    if n @ n_pred < 0:
        n, c = -n, -c
    mask = np.abs(near @ n - c) <= INLIER_M          # 다시 맞춘 직선으로 한 번 더
    inl = near[mask]
    if len(inl) < MIN_INLIERS:
        return None
    n, c = fit_line(inl)
    if n @ n_pred < 0:
        n, c = -n, -c
    t = np.array([-n[1], n[0]])
    along = inl @ t
    span = float(along.max() - along.min())
    if span < MIN_SPAN_M or abs(math.asin(np.clip(n[0] * n_pred[1] - n[1] * n_pred[0], -1, 1))) > GATE_YAW_RAD:
        return None
    return {"n": n, "c": float(c), "inliers": int(len(inl)), "span_m": span,
            "rms_m": float(np.sqrt(np.mean((inl @ n - c) ** 2)))}


def seat_from_rail(fit, d, seat_nom):
    """레일 맞춤 + 자리↔레일 거리 d + TF로 본 자리(lidar 기준 x, y, yaw) → 자리 (x, y, yaw) lidar 기준.

    레일 법선 쪽 위치와 방향은 레일로, 레일 방향 위치는 TF로 본 자리를 투영.
    방향: 자리 θ는 레일과 나란하거나(옛 y 방향 진입) 수직(#728 A D-20 +x 진입, 레일이 앞에 있음)이라
    레일 방향 + k·90° 중 TF로 본 자리 방향에 가장 가까운 값(TF 방향 오차 45° 미만 가정, 실측 3°·문턱 GATE_YAW_RAD 10°).
    """
    n, c = fit["n"], fit["c"]
    t = np.array([-n[1], n[0]])
    p = (c - d) * n + float(t @ np.asarray(seat_nom[:2])) * t
    rail_yaw = math.atan2(t[1], t[0])
    k = round(wrap(seat_nom[2] - rail_yaw) / (math.pi / 2))   # #728: 옛 코드는 레일 방향(k 0·2)만 써서 +x 진입에서 90° 틀림
    return float(p[0]), float(p[1]), wrap(rail_yaw + k * math.pi / 2)


def select_seat(base, seats):
    """TF로 본 로봇(base_link, map)이 진입 중인 셀 이름 또는 None."""
    best = None
    for name, s in seats.items():
        loc = to_frame(s, base[:2])                    # 자리 기준 로봇 위치(진입 중이면 x < 0)
        dist = math.hypot(*loc)
        if dist > ACTIVE_RANGE_M or abs(loc[1]) > ACTIVE_LATERAL_M or abs(wrap(base[2] - s[2])) > ACTIVE_YAW_RAD:
            continue
        if best is None or dist < best[0]:
            best = (dist, name)
    return best[1] if best else None


def estimate(pts, base_tf, seat, d, rail=RAIL_MAP, rng=None):
    """스캔 점(lidar 기준 N×2)·TF로 본 로봇(map)·자리(map) → (자리 lidar 기준 (x, y, yaw), 맞춤 정보) 또는 (None, None)."""
    lid = lidar_pose(base_tf)
    n_pred, c_pred = predict_rail(lid, seat, rail)
    fit = fit_rail(pts, n_pred, c_pred, rng)
    if fit is None:
        return None, None
    # 레일 방향 위치도 TF 방향 오차만큼 밀리지 않게, 로봇 방향을 레일로 고친 뒤 자리를 다시 봄(TF x·y 오차만 남음)
    n = fit["n"]
    dyaw = math.atan2(n_pred[1], n_pred[0]) - math.atan2(n[1], n[0])
    lid = lidar_pose((base_tf[0], base_tf[1], base_tf[2] + dyaw))
    nom = to_frame(lid, seat[:2])
    seat_nom = (nom[0], nom[1], wrap(seat[2] - lid[2]))
    return seat_from_rail(fit, d, seat_nom), fit


def read_attached(data):
    """load_state JSON 글 → `attached`(JSON true/false)만 bool로, 그 밖(문자열 "false", 키 없음, 깨진 JSON)은 None.

    None이면 지금 값을 그대로 둠 — 파레트 인식기(`b_pallet_dock_detector.py`)·외곽 전환 노드(#278)와 같은 규칙(#354).
    """
    try:
        attached = json.loads(data).get("attached")
    except (ValueError, TypeError, AttributeError):
        return None
    return attached if isinstance(attached, bool) else None


def scan_points(ranges, angle_min, angle_inc, range_min, range_max):
    r = np.asarray(ranges, float)
    a = angle_min + angle_inc * np.arange(r.size)
    ok = np.isfinite(r) & (r >= range_min) & (r <= min(range_max, MAX_RANGE_M))
    return np.column_stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])])


def load_seats(layout=LAYOUT, names=CELL_SLOTS):
    import yaml
    d = yaml.safe_load(Path(layout).read_text())
    out = {}
    for s in d.get("slots") or []:
        if s["slot_id"] in names:
            p = s["pose"]
            out[s["slot_id"]] = (float(p["x"]), float(p["y"]), float(p["theta"]))
    return out


# ---------- 합성 스캔(시험·--selftest) ----------
def world_segments(world=WORLD, z=LIDAR_Z_M, bounds=None):
    """월드 SDF를 z에서 자른 선분 (M, 2, 2) — b_layout_clearance.Slicer(겉모양 visual, 라이다가 보는 것)."""
    import xml.etree.ElementTree as ET
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import b_layout_clearance as lc
    w = ET.parse(world).getroot().find("world")
    s = lc.Slicer(z, "visual")
    for m in w.findall("model"):
        s.model(m, np.eye(4), m.get("name"))
    for inc in w.findall("include"):
        s.include(inc, np.eye(4))
    segs = []
    for poly in s.polys:
        import cv2
        hull = cv2.convexHull(np.asarray(poly, np.float32)).reshape(-1, 2).astype(float)
        segs += [(hull[k], hull[(k + 1) % len(hull)]) for k in range(len(hull))]
    for mesh in s.meshes:
        segs += [(np.asarray(a, float), np.asarray(b, float)) for a, b in mesh]
    segs = np.array(segs)
    if bounds is not None:
        x0, y0, x1, y1 = bounds
        lo, hi = segs.min(axis=1), segs.max(axis=1)
        segs = segs[(hi[:, 0] >= x0) & (lo[:, 0] <= x1) & (hi[:, 1] >= y0) & (lo[:, 1] <= y1)]
    return segs


def box_segments(cx, cy, hx, hy):
    c = [(cx - hx, cy - hy), (cx + hx, cy - hy), (cx + hx, cy + hy), (cx - hx, cy + hy)]
    return np.array([(c[k], c[(k + 1) % 4]) for k in range(4)], float)


def raycast(segs, lidar, n=181, fov=math.pi, rmin=0.05, rmax=8.0, noise=0.005, quant=0.0, rng=None):
    """선분들에 광선을 쏜 LaserScan 값(ranges, angle_min, angle_inc). 기본은 A 라이다(181개 −90°~+90°, σ 5 mm)."""
    rng = rng or np.random.default_rng(0)
    ang = -fov / 2 + fov / (n - 1) * np.arange(n)
    o = np.array(lidar[:2])
    d = np.column_stack([np.cos(ang + lidar[2]), np.sin(ang + lidar[2])])       # (n, 2)
    a, b = segs[:, 0], segs[:, 1]
    e = b - a                                                                   # (m, 2)
    oa = a - o
    den = d[:, None, 0] * e[None, :, 1] - d[:, None, 1] * e[None, :, 0]         # (n, m)
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (oa[None, :, 0] * e[None, :, 1] - oa[None, :, 1] * e[None, :, 0]) / den
        u = (oa[None, :, 0] * d[:, None, 1] - oa[None, :, 1] * d[:, None, 0]) / den
    hit = (np.abs(den) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1)
    r = np.where(hit, t, np.inf).min(axis=1)
    r = r + rng.normal(0, noise, n) * np.isfinite(r)
    if quant:
        r = np.round(r / quant) * quant
    r[(r < rmin) | (r > rmax)] = np.inf
    return r, float(ang[0]), float(ang[1] - ang[0])


def pallet_leg_segments(seat, half=0.225, leg=0.015):
    out = [box_segments(*compose(seat, (sx * half, sy * half, 0))[:2], leg, leg) for sx in (-1, 1) for sy in (-1, 1)]
    return np.concatenate(out)


def trial(segs, seat, d, lat, yaw_deg, along, amcl=(0.0, 0.0, 0.0), quant=0.0, rng=None):
    """참 로봇 = 자리 기준 (along, lat, yaw) / TF로 본 로봇 = 참 + amcl(자리 기준 앞뒤·옆 m, 방향 °).

    → (자리 기준 앞뒤·옆 오차 mm, 방향 오차 °, 맞춤) — 도킹 서버가 쓰는 「참 lidar 기준 자리」와 추정의 차이.
    """
    true_base = compose(seat, (along, lat, math.radians(yaw_deg)))
    tf_base = compose(seat, (along + amcl[0], lat + amcl[1], math.radians(yaw_deg + amcl[2])))
    lid = lidar_pose(true_base)
    r, amin, ainc = raycast(segs, lid, quant=quant, rng=rng)
    pts = scan_points(r, amin, ainc, 0.05, 8.0)
    est, fit = estimate(pts, tf_base, seat, d, rng=rng)
    if est is None:
        return None
    est_map = compose(lid, est)                       # 참 lidar로 map에 놓음 = 도킹 서버가 보게 될 목표
    e = to_frame(seat, est_map[:2])
    return e[0] * 1000, e[1] * 1000, math.degrees(wrap(est_map[2] - seat[2])), fit


def selftest():
    seats = load_seats()
    segs = world_segments(bounds=(-1.5, -6.0, 2.0, 6.0))
    print(f"월드 단면 z {LIDAR_Z_M} m 선분 {len(segs)}개, 자리 {seats}")
    worst = {}
    rng = np.random.default_rng(1)
    for name, seat in seats.items():
        d = seat_rail_distance(seat)
        for extra, label in ((None, "빈 이웃"), ("pallet", "옆 셀에 파레트")):
            s = segs
            if extra:
                other = seats["CELL_2" if name == "CELL_1" else "CELL_1"]
                s = np.concatenate([segs, pallet_leg_segments(other)])
            errs, miss = [], 0
            for along in (-0.65, -0.40, -0.15, 0.0):
                for lat in (-0.15, 0.0, 0.15):
                    for yaw in (-5.0, 0.0, 5.0):
                        for amcl in ((0.03, 0.126, 3.0), (-0.03, -0.126, -3.0)):
                            res = trial(s, seat, d, lat, yaw, along, amcl, rng=rng)
                            if res is None:
                                miss += 1
                            else:
                                errs.append(res[:3])
            e = np.array(errs)
            worst[(name, label)] = (np.abs(e[:, 1]).max(), np.abs(e[:, 2]).max(), np.abs(e[:, 0]).max(), miss, len(e))
            print(f"{name} d {d:.3f} m, {label}: 옆 |최대| {worst[(name, label)][0]:.1f} mm, 방향 |최대| "
                  f"{worst[(name, label)][1]:.2f}°, 앞뒤 |최대| {worst[(name, label)][2]:.1f} mm(AMCL 앞뒤 30 mm 그대로), "
                  f"못 찾음 {miss}/{miss + len(e)}")
    return 0


# ---------- ROS ----------
def run_ros(a):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformException

    seats = load_seats(a.layout)
    rail = ((a.rail[0], a.rail[1]), (a.rail[2], a.rail[3]))
    dist = {k: (a.seat_to_rail if a.seat_to_rail is not None else seat_rail_distance(v, rail)) for k, v in seats.items()}

    rclpy.init()
    node = rclpy.create_node("b_rail_dock_detector", namespace=a.ns)
    log = node.get_logger()
    buf = Buffer()
    node.create_subscription(TFMessage, "tf", lambda m: [buf.set_transform(t, "b") for t in m.transforms], 100)
    node.create_subscription(TFMessage, "tf_static", lambda m: [buf.set_transform_static(t, "b") for t in m.transforms],
                             QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    pub = node.create_publisher(PoseStamped, "detected_dock_pose", 1)
    state = {"attached": False, "seat": None}
    log.info(f"자리 {seats}, 자리↔레일 {dist}, 레일 {rail}")

    def on_load(m):
        attached = read_attached(m.data)
        if attached is None:
            log.warn(f"load_state attached를 읽지 못함, 그대로 둠: {m.data!r}")
            return
        state["attached"] = attached

    def base_in_map(stamp):
        for t in (stamp, Time()):
            try:
                tr = buf.lookup_transform("map", "base_link", t)
            except TransformException:
                continue
            q = tr.transform.rotation
            return (tr.transform.translation.x, tr.transform.translation.y,
                    math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        return None

    def on_scan(m):
        if not state["attached"]:                     # 파레트 인식기와 나눔: 들고 있을 때만
            return
        base = base_in_map(Time.from_msg(m.header.stamp))
        if base is None:
            return
        name = select_seat(base, seats)
        if name != state["seat"]:
            log.info(f"셀 진입: {name}")
            state["seat"] = name
        if name is None:
            return
        pts = scan_points(m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max)
        est, fit = estimate(pts, base, seats[name], dist[name], rail)
        if est is None:
            return                                    # 못 찾으면 안 냄 → 도킹 서버가 1.0 s 뒤 멈춤(잘못된 값으로 안 들어감)
        out = PoseStamped()
        out.header.stamp = m.header.stamp
        out.header.frame_id = m.header.frame_id or "lidar_link"
        out.pose.position.x, out.pose.position.y = est[0], est[1]
        out.pose.orientation.z, out.pose.orientation.w = math.sin(est[2] / 2), math.cos(est[2] / 2)
        pub.publish(out)

    node.create_subscription(String, "lift/load_state", on_load,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                        durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(LaserScan, a.scan, on_scan, 10)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--ns", default="amr1")
    ap.add_argument("--scan", default="scan",
                    help="스캔 토픽(이름공간 기준). 운반 중 다리를 지운 A 필터 스캔이 생기면 scan_filtered(B-19 ②)")
    ap.add_argument("--layout", default=str(LAYOUT), help="D layout.yaml(CELL_1·CELL_2 자리)")
    ap.add_argument("--rail", type=lambda s: [float(v) for v in s.split(",")], default=[*RAIL_MAP[0], *RAIL_MAP[1]],
                    help="레일 직선 map 두 점 x0,y0,x1,y1 (기본 벨트 프레임 안쪽 면 x 0.420)")
    ap.add_argument("--seat-to-rail", type=float, help="자리↔레일 거리(m) 덮어쓰기. 없으면 layout과 레일로 계산")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args(argv)
    if a.selftest:
        return selftest()
    if len(a.rail) != 4:
        ap.error("--rail은 x0,y0,x1,y1")
    return run_ros(a)


if __name__ == "__main__":
    sys.exit(main())
