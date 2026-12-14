"""색으로 상자를 찾아 「현재 놓을 상자 표」에 맞춰 내는 노드 (B파트 담당자, 인식·주행).

계획 §2.8.3, E 협업 요청 EB-01, B 인식·주행 상세설계 §5, D 지도·좌표 상세설계 §7.3(BinObservation 필드 안).

입력
  /overview_cam/image          sensor_msgs/Image (분류 셀 고정 관전 카메라 960x720, sim_sort_cell.launch.py 브리지)
  /central_agent/place_table   eyetoarm_interfaces/PlaceTable (E). 없으면(인터페이스 미빌드·E 미실행) 세 색 모두 찾음
출력 (임시: 메시지 정의 전까지 JSON 문자열. 필드는 D §7.3 BinObservation 안과 같은 이름)
  /b/bin_observations          std_msgs/String, JSON:
    {"stamp_ns":…, "observations":[{stamp_ns, frame_id, camera, color, part_class, slot_id, generation,
      center_m[3], top_z_m, yaw_rad, confidence, found, bin_id, u, v, area_px, plane_z_m}]}
    - center_m: 상자 가운데 xy(m, world = base_link)와 바닥 높이 z. --layout이면 상자 모양 맞춤(B-25, 아래),
      layout에 없는 자리면 색 영역 중심 픽셀을 평면 z = plane_z_m에 내린 점.
    - top_z_m·yaw_rad: 아직 재지 않음 → null(D §7.3 「모르면 NaN」, D §7.1 7번: 자리 표 기준 높이를 씀).
    - 못 찾으면 found=false, center_m=null.

카메라 자세는 TF에 없어(overview_cam은 Gazebo 영상만 냄, sort_cell.sdf 94~95행) SDF 값으로 계산한다:
    world → camera_link : sort_cell.sdf 100행 pose (1.489 0.131 1.04, rpy 0 0.6025 3.1237)
    camera_link → 광학   : overview_camera/model.sdf 31행 rpy(-π/2, 0, -π/2)
    K                    : 960x720, horizontal_fov 1.0034063702 (model.sdf 24~25행), 왜곡 0

자리별 찾기 (D 요청 DB-05, --layout):
  D config/logistics/layout.yaml의 slots[].bins[] = (slot_id, 종류)별 상자 기준 가운데. 셀에 같은 색 상자가 둘이라
  (slot_id, 종류)마다 그 색 영역 중 기준에서 R_MATCH_M(0.10 m, D §7.2) 안의 가장 가까운 것을 고름.
  평면 높이 = 기준 가운데 z − 상자 높이 반(BIN_HALF_H_M) = 상자 바닥(파레트 윗면 0.100 m, A #542).
  상자 모양 맞춤(B-25): 비스듬한 카메라에는 상자 벽·윗테두리까지 색으로 보여 영역 중심을 바닥에 내리면 카메라
  반대쪽(−x)으로 5~6 cm 밀리고, 먼 상자는 앞 상자에 아래가 가려 10 cm 넘게 밀려 못 찾았음(A 영상). 그래서 상자
  (0.12 × 0.16 × 0.08 외곽, 기준 yaw)를 지금 추정 자리에 두고 카메라에 보일 모양(8 꼭짓점 볼록 껍질 − 더 가까운
  다른 상자를 찾은 자리의 껍질, locate_bins)을 그려 그 중심을 구한 뒤, 영상 영역 중심과 같아질 때까지 추정을 옮김(predict_centroid, fit_center).
  - 표(E PlaceTable)가 있으면 그 항목의 slot_id로, 없으면 layout의 모든 (자리, 종류)를 냄
  - 기준이 카메라 화면 밖이면 found=false, in_view=false (강의실 월드 너트 상자 (0.55, 4.87)는 overview_cam 밖)
  - layout에 없는 slot_id(옛 이름 등)는 예전처럼 그 색의 가장 큰 영역

아직 안 한 것(TODO)
  - 상자 윗면 높이·yaw 측정

    source /opt/ros/jazzy/setup.bash && source robot_ws/install/setup.bash   # PlaceTable을 쓰려면
    python3 scripts/b_color_bin_observer.py [--plane-z 0.100]     # 상자 바닥 높이(기본 0, 파레트 윗면 0.100, A #542)
    python3 scripts/b_color_bin_observer.py --layout config/logistics/layout.yaml   # 자리별 찾기(DB-05)
    python3 scripts/b_color_bin_observer.py --image <저장 영상.png>  # ROS 없이 영상 한 장
    python3 scripts/b_color_bin_observer.py --selftest   # ROS 없이 투영 영상으로 색 찾기·좌표 확인
"""
import argparse
import json
import sys

from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
from eyetoarm.calibration.profile import from_fov  # noqa: E402
from eyetoarm.transforms.planar_transform import make_T, pixels_to_w, rot_rpy, w_to_image  # noqa: E402

CAMERA = "overview_cam"
FRAME_ID = "world"
PROFILE = from_fov(960, 720, 1.0034063702, "overview_cam_optical_frame")
T_W_C = (make_T(rot_rpy(0.0, 0.6025, 3.1237), [1.489, 0.131, 1.04])
         @ make_T(rot_rpy(-np.pi / 2, 0.0, -np.pi / 2), [0.0, 0.0, 0.0]))
# 색 영역 중심을 내릴 평면 = 상자 바닥 높이(m). sort_cell 실제 영상 측정(2026-12-02): 평면 0.00 → 볼트 A 1.1 cm·
# 볼트 B 0.4 cm·너트 6.3 cm, 0.04 → 2.5·2.6·2.9 cm. 놓는 목표는 볼트만(D §7)이라 0.00. 파레트 위 상자면 0.100(A #542 파레트 윗면)
PLANE_Z_M = 0.0

# 상자 색 → OpenCV HSV(H 0~179) 구간. sort_cell 관전 카메라 실제 영상에서 잰 값(2026-12-02):
#   볼트 A 파랑 H≈105 / 볼트 B 초록 H 74~75·S 100~108 / 너트 주황 H≈18.
#   벨트도 초록(H 68~69, S 151~156)이라 초록은 S 상한 130으로 벨트를 뺌(벨트 픽셀 0개 확인).
COLOR_HSV = {
    "blue": ((95, 80, 60), (125, 255, 255)),
    "green": ((72, 85, 60), (80, 130, 255)),
    "orange": ((5, 80, 60), (25, 255, 255)),
}
DEFAULT_TABLE = {  # 표가 없을 때: 부품 종류 → (색, bin_id, 세대, slot_id)
    "BOLT_A": ("blue", "sort_bin_bolt_a", 0, ""),
    "BOLT_B": ("green", "sort_bin_bolt_b", 0, ""),
    "NUT": ("orange", "sort_bin_nut", 0, ""),
}
MIN_AREA_PX = 200
R_MATCH_M = 0.10         # 기준 가운데에서 이 거리 안만 같은 상자로 봄 (D §7.2 r_match)
BIN_HALF_H_M = 0.04      # 상자 높이 0.08의 반 (D layout.yaml bin_size_m)
PART_COLOR = {"BOLT_A": "blue", "BOLT_B": "green", "NUT": "orange"}   # 계획 §2.8.3
BIN_SIZE_M = (0.16, 0.12, 0.08)   # 상자 외곽 긴 변·짧은 변·높이(sort_bin/meshes/bin.stl 경계, D layout bin_size_m)
BIN_YAW_RAD = np.pi / 2           # 기준 yaw가 없을 때(볼트 상자는 긴 변이 y축)
FIT_ITER, FIT_TOL_M = 8, 0.0005
# 보이는 모양과 예상 모양의 겹침(교집합/합집합) 하한. 팔이 상자를 가리면 가운데가 최대 약 10 cm 틀리므로 못 찾음으로 냄.
# 통합 실행 영상 131장(2026-12-13): 5 mm 안 정상 376건 0.915 이상, 10 mm 넘게 틀린 36건 0.821 이하
# 다른 실행 832장에서 확인(2026-12-14, 파레트 복귀 뒤 포함): 5 mm 안 정상 1468건 놓침 0, 최대 오차 104.1 → 20.2 mm
MIN_OVERLAP = 0.84
T_C_W = np.linalg.inv(T_W_C)


def _ref(ref):
    """refs 값 → (x, y, z 가운데, yaw). 예전 3-튜플이면 yaw = BIN_YAW_RAD."""
    return (*ref[:3], ref[3] if len(ref) > 3 else BIN_YAW_RAD)


def bin_hull_px(cx, cy, floor_z, yaw):
    """상자 외곽 8 꼭짓점을 영상에 투영한 볼록 껍질(int32 픽셀). 카메라 뒤면 None."""
    c, s_ = np.cos(yaw), np.sin(yaw)
    hl, hw, h = BIN_SIZE_M[0] / 2, BIN_SIZE_M[1] / 2, BIN_SIZE_M[2]
    pts = [(cx + c * dx - s_ * dy, cy + s_ * dx + c * dy, floor_z + dz)
           for dx in (-hl, hl) for dy in (-hw, hw) for dz in (0.0, h)]
    if ((np.c_[pts, np.ones(8)] @ T_C_W[2]) <= 0).any():
        return None
    return cv2.convexHull(w_to_image(pts, PROFILE.K, PROFILE.dist, T_W_C).astype(np.float32)).round().astype(np.int32)


def _cam_dist(x, y):
    return float(np.hypot(x - T_W_C[0, 3], y - T_W_C[1, 3]))


def visible_mask(center_xy, floor_z, yaw, occluders=()):
    """상자가 center_xy에 있을 때 보일 모양 (마스크, 왼쪽 위 u, v). occluders = [(x, y, 바닥 z, yaw)] 중 카메라에 더 가까운
    상자 껍질은 가림으로 뺌. 카메라 뒤면 None."""
    hull = bin_hull_px(*center_xy, floor_z, yaw)
    if hull is None:
        return None
    x0, y0, w, h = cv2.boundingRect(hull)   # 상자 껍질 칸만 그림(전체 영상이면 한 장 200 ms)
    off = np.array([x0, y0], np.int32)
    mask = np.zeros((h, w), np.uint8)
    cv2.fillConvexPoly(mask, hull - off, 255)
    me = _cam_dist(*center_xy)
    for ox, oy, oz, oyaw in occluders:
        if _cam_dist(ox, oy) < me and (oh := bin_hull_px(ox, oy, oz, oyaw)) is not None:
            cv2.fillConvexPoly(mask, oh - off, 0)
    mask[:max(0, -y0)], mask[:, :max(0, -x0)] = 0, 0              # 화면 밖은 안 보임
    mask[max(0, PROFILE.height - y0):], mask[:, max(0, PROFILE.width - x0):] = 0, 0
    return mask, x0, y0


def predict_centroid(center_xy, floor_z, yaw, occluders=()):
    """visible_mask의 중심 (u, v). 다 가려지거나 화면 밖이면 None."""
    vis = visible_mask(center_xy, floor_z, yaw, occluders)
    if vis is None:
        return None
    mask, x0, y0 = vis
    m = cv2.moments(mask, binaryImage=True)
    return None if m["m00"] < MIN_AREA_PX else (x0 + m["m10"] / m["m00"], y0 + m["m01"] / m["m00"])


def overlap(contour, center_xy, floor_z, yaw, occluders=()):
    """색 영역 윤곽과 그 자리 상자의 예상 모양의 교집합/합집합(0~1). 팔 등에 가려 일부만 보이면 작아짐."""
    vis = visible_mask(center_xy, floor_z, yaw, occluders)
    if vis is None:
        return 0.0
    mask, x0, y0 = vis
    seen = np.zeros_like(mask)
    cv2.drawContours(seen, [contour], -1, 255, -1, offset=(-x0, -y0))
    both = cv2.countNonZero(mask & seen)
    return both / max(1.0, cv2.countNonZero(mask) + max(cv2.contourArea(contour), cv2.countNonZero(seen)) - both)


def fit_center(uv, floor_z, yaw, occluders=()):
    """영상 색 영역 중심 uv에 맞는 상자 가운데 xy(B-25). 시작은 uv를 상자 높이 가운데 평면에 내린 점이고,
    예측 영역 중심과 uv의 차를 같은 평면에서 xy 차로 바꿔 옮기기를 되풀이. 맞출 수 없으면 None."""
    zm = floor_z + BIN_SIZE_M[2] / 2

    def to_w(p):
        return pixels_to_w([list(p)], PROFILE.K, PROFILE.dist, T_W_C, zm)[0]

    target = to_w(uv)
    xy = np.array(target, float)
    for _ in range(FIT_ITER):
        pred = predict_centroid(xy, floor_z, yaw, occluders)
        if pred is None:
            return None
        step = target - to_w(pred)
        xy = xy + step
        if np.hypot(*step) < FIT_TOL_M:
            break
    return float(xy[0]), float(xy[1])


def load_refs(path):
    """layout.yaml → {(slot_id, part_class): (x, y, z, yaw)} 상자 기준 가운데(world)·방향."""
    import yaml
    d = yaml.safe_load(Path(path).read_text())
    refs = {}
    for slot in d.get("slots", []):
        for b in slot.get("bins", []) or []:
            refs[(slot["slot_id"], b["part_class"])] = (*(float(v) for v in b["ref_center_m"]),
                                                       float(b.get("ref_yaw_rad", BIN_YAW_RAD)))
    return refs


def table_from_refs(refs):
    """표가 없을 때: layout의 모든 (자리, 종류) → [(종류, 색, bin_id, 세대, slot_id)]."""
    return [(pc, PART_COLOR.get(pc, ""), "", 0, slot) for (slot, pc) in sorted(refs)]


def find_blobs(bgr: np.ndarray, color: str):
    """해당 색 영역들의 (u, v, 넓이, 윤곽), 넓이 큰 순. MIN_AREA_PX 미만은 뺌."""
    lo, hi = COLOR_HSV[color]
    mask = cv2.inRange(cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV), np.array(lo), np.array(hi))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in contours:
        area = cv2.contourArea(c)
        if area >= MIN_AREA_PX:
            m = cv2.moments(c)
            out.append((m["m10"] / m["m00"], m["m01"] / m["m00"], area, c))
    return sorted(out, key=lambda b: -b[2])


def in_view(point):
    """world 점이 카메라 앞·화면 안인지."""
    pc = T_C_W @ np.array([*point, 1.0])
    if pc[2] <= 0:
        return False
    u, v = w_to_image([point], PROFILE.K, PROFILE.dist, T_W_C)[0]
    return bool(0 <= u < PROFILE.width and 0 <= v < PROFILE.height)   # numpy bool이면 JSON으로 못 냄(DB-10 Gazebo에서 확인)


def find_color(bgr: np.ndarray, color: str):
    """가장 큰 해당 색 영역의 중심 (u, v, 넓이). 없으면 None."""
    lo, hi = COLOR_HSV[color]
    mask = cv2.inRange(cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV), np.array(lo), np.array(hi))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    c = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(c)
    if area < MIN_AREA_PX:
        return None
    m = cv2.moments(c)
    return m["m10"] / m["m00"], m["m01"] / m["m00"], area


def locate_bins(bgr, refs, colors):
    """{(slot_id, 종류): ((u, v, 넓이, 윤곽), (x, y))} 기준 상자를 카메라에 가까운 것부터 찾음. 먼 상자의 가림은 앞 상자를 찾은 자리로
    계산함: 기준 자리로 계산하면 파레트가 3 cm 어긋날 때 먼 상자가 약 3 cm 틀림(Gazebo 2026-12-13). 못 찾은 앞 상자는 기준 자리.
    팔 등에 가려 모양이 예상과 MIN_OVERLAP보다 덜 겹치는 영역은 쓰지 않음(못 찾음)."""
    found, occluders, blobs = {}, [], {}
    for key in sorted(refs, key=lambda k: _cam_dist(*refs[k][:2])):
        x0, y0, zc, yaw = _ref(refs[key])
        z, color, best = zc - BIN_HALF_H_M, colors.get(key), None
        if color in COLOR_HSV and in_view((x0, y0, zc)):
            if color not in blobs:
                blobs[color] = find_blobs(bgr, color)
            for b in blobs[color]:
                rx, ry = pixels_to_w([list(b[:2])], PROFILE.K, PROFILE.dist, T_W_C, zc)[0]
                if np.hypot(rx - x0, ry - y0) > 2 * R_MATCH_M:   # 다른 상자 영역은 맞추지 않음(빠르게)
                    continue
                xy = fit_center(b[:2], z, yaw, occluders)
                if xy is None or overlap(b[3], xy, z, yaw, occluders) < MIN_OVERLAP:
                    continue
                d = float(np.hypot(xy[0] - x0, xy[1] - y0))
                if d <= R_MATCH_M and (best is None or d < best[0]):
                    best = (d, b, xy)
        if best is not None:
            found[key] = best[1:]
        occluders.append((*(best[2] if best else (x0, y0)), z, yaw))
    return found


def observe(bgr, table, stamp_ns=0, plane_z=PLANE_Z_M, refs=None):
    """table: {종류: (색, bin_id, 세대, slot_id)} 또는 [(종류, 색, bin_id, 세대, slot_id)]. refs: load_refs 결과."""
    rows = [(k, *v) for k, v in table.items()] if isinstance(table, dict) else list(table)
    refs = refs or {}
    # 표에 없는 상자도 앞을 가리므로 기준 상자는 모두 찾음(색은 표 값이 먼저)
    colors = {k: PART_COLOR.get(k[1]) for k in refs} | {(slot, pc): color for pc, color, _, _, slot in rows}
    located = locate_bins(bgr, refs, colors) if refs else {}
    out = []
    for part_class, color, bin_id, generation, slot_id in rows:
        ref = refs.get((slot_id, part_class))
        z = plane_z if ref is None else round(ref[2] - BIN_HALF_H_M, 4)
        visible = True if ref is None else in_view(ref[:3])
        hit, center = None, None
        if color in COLOR_HSV and visible:
            if ref is None:
                hit = find_color(bgr, color)
                if hit is not None:
                    x, y = pixels_to_w([[hit[0], hit[1]]], PROFILE.K, PROFILE.dist, T_W_C, z)[0]
                    center = [round(float(x), 4), round(float(y), 4), z]
            else:
                if (slot_id, part_class) in located:
                    hit, (x, y) = located[(slot_id, part_class)]
                    center = [round(float(x), 4), round(float(y), 4), z]
        out.append({
            "stamp_ns": stamp_ns, "frame_id": FRAME_ID, "camera": CAMERA, "color": color,
            "part_class": part_class, "slot_id": slot_id, "generation": int(generation),
            "center_m": center, "top_z_m": None, "yaw_rad": None,
            "confidence": 0.0 if hit is None else 1.0,  # 아직 이진값(찾음/못 찾음)
            "found": hit is not None, "bin_id": bin_id, "plane_z_m": z, "in_view": visible,
            "u": None if hit is None else round(hit[0], 1),
            "v": None if hit is None else round(hit[1], 1),
            "area_px": None if hit is None else int(hit[2]),
        })
    return out


def selftest():
    """sort_cell 상자 자리(frames.yaml bins)의 z=PLANE_Z_M 사각형을 같은 카메라로 투영해 그리고, 되돌린 좌표를 비교."""
    img = np.full((PROFILE.height, PROFILE.width, 3), 128, np.uint8)
    # 색 = 실제 렌더 영상에서 잰 HSV 중앙값(COLOR_HSV 주석)
    truth = {"BOLT_A": ((0.72, -0.05), (105, 131, 170), 1.5708), "BOLT_B": ((0.72, 0.17), (74, 101, 190), 1.5708),
             "NUT": ((0.55, 0.70), (18, 140, 140), 0.0)}
    for (cx, cy), hsv, yaw in truth.values():
        bgr = cv2.cvtColor(np.uint8([[hsv]]), cv2.COLOR_HSV2BGR)[0, 0].tolist()
        c, s_ = np.cos(yaw), np.sin(yaw)
        corners = [(cx + c * dx - s_ * dy, cy + s_ * dx + c * dy, PLANE_Z_M)
                   for dx, dy in ((-0.08, -0.06), (0.08, -0.06), (0.08, 0.06), (-0.08, 0.06))]
        px = w_to_image(corners, PROFILE.K, PROFILE.dist, T_W_C).astype(np.int32)
        cv2.fillPoly(img, [px], bgr)
    ok = True
    for o in observe(img, DEFAULT_TABLE):
        (tx, ty), _, _ = truth[o["part_class"]]
        err = None if o["center_m"] is None else float(np.hypot(o["center_m"][0] - tx, o["center_m"][1] - ty))
        good = err is not None and err < 0.01
        ok &= good
        print(o["part_class"], o["color"], o["center_m"], "truth", (tx, ty), "err_m", None if err is None else round(err, 4))
    print("selftest", "OK" if ok else "FAIL")
    return 0 if ok else 1


def run_ros(plane_z, refs=None):
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    try:
        from eyetoarm_interfaces.msg import PlaceTable
    except ImportError:
        PlaceTable = None

    PLANE_Z = plane_z

    class Observer(Node):
        def __init__(self):
            super().__init__("b_color_bin_observer")
            self.bridge = CvBridge()
            self.table = table_from_refs(refs) if refs else dict(DEFAULT_TABLE)
            self.pub = self.create_publisher(String, "/b/bin_observations", 10)
            self.create_subscription(Image, "/overview_cam/image", self.on_image, 1)
            if PlaceTable is not None:
                self.create_subscription(PlaceTable, "/central_agent/place_table", self.on_table, 10)
            else:
                self.get_logger().warn("eyetoarm_interfaces 없음 → 놓을 상자 표 없이 세 색 모두 찾음")

        def on_table(self, msg):
            # 활성 상자만, 종류별 세대 그대로. 표가 바뀌면 다음 영상부터 새 세대로 냄(옛 세대 관측은 내지 않음).
            self.table = [(e.part_class, e.color, e.bin_id, e.generation, e.slot_id) for e in msg.entries if e.active]

        def on_image(self, msg):
            bgr = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            self.pub.publish(String(data=json.dumps(
                {"stamp_ns": stamp_ns, "observations": observe(bgr, self.table, stamp_ns, PLANE_Z, refs)},
                ensure_ascii=False)))

    rclpy.init()
    node = Observer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--selftest", action="store_true", help="ROS 없이 투영 영상으로 색 찾기·좌표 확인")
    ap.add_argument("--plane-z", type=float, default=PLANE_Z_M, help="색 영역 중심을 내릴 world 평면 높이(m)")
    ap.add_argument("--image", help="ROS 없이 저장한 영상 한 장을 관측해 JSON 출력")
    ap.add_argument("--layout", help="D layout.yaml — (자리, 종류)별 상자 기준 가운데로 찾음(DB-05)")
    a = ap.parse_args()
    refs = load_refs(a.layout) if a.layout else None
    if a.selftest:
        sys.exit(selftest())
    if a.image:
        table = table_from_refs(refs) if refs else DEFAULT_TABLE
        print(json.dumps(observe(cv2.imread(a.image), table, 0, a.plane_z, refs), ensure_ascii=False, indent=1))
        sys.exit(0)
    sys.exit(run_ros(a.plane_z, refs))
