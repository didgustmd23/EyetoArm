"""D 경로 그래프가 Nav2로 지나갈 수 있는 폭인지 월드 파일에서 미리 재는 도구 (B파트 담당자, 인식·주행).

지도(SLAM)가 나오기 전에, 월드 SDF의 형상을 라이다 높이(기본 0.04 m, simulation/models/amr_lowdeck/model.sdf 75행 lidar 센서 pose)에서 잘라
2D 점유 격자(0.05 m, Nav2 costmap과 같음)를 만들고, D layout.yaml의 node를 잇는 길을 따라 가장 가까운 장애물까지
거리(여유)를 잰다. ROS·Gazebo 없이 돈다.

  - 라이다는 gpu_lidar라 「보이는 형상(visual)」을 본다 → 기본은 visual을 자름(--geom collision으로 바꿀 수 있음).
    예: 컨베이어 프레임 레일은 visual만 있어 Gazebo에서 몸이 닿지는 않지만 라이다·costmap에는 잡힘.
  - 필요한 여유(가운데 → 장애물):
      빈 로봇 직진    = 몸체 반폭 0.15 + footprint_padding     (Nav2가 가운데를 둘 수 없는 거리 = 내접 반지름)
      파레트 든 직진  = 윗판 반폭 0.24 + footprint_padding
      제자리 회전     = 외접 반지름(빈 √(0.20²+0.15²), 든 √2·0.24) + footprint_padding (회전 node에서만)
  - 격자 0.05 m라 ±0.025 m 오차가 있음. 0.03 m 안쪽 차이는 「경계」로 표시.
  - 못 읽는 형상(STL 아닌 메시·없는 파일·model:// 밖 URI·sphere 등)이나 `relative_to` 자세가 하나라도 있으면
    경고로 모두 적고, 「OK」를 「확인 못 함」으로 바꿈(빠진 장애물 옆 길이 넓게 보일 수 있어서, #307).
  - 길(EDGES)은 layout.yaml 주석의 이어지는 길을 옮긴 것. D graph.yaml(12/4)이 나오면 거기서 읽도록 바꿈.

    python3 scripts/b_layout_clearance.py                       # 강의실 월드 + layout.yaml, 표 출력
    python3 scripts/b_layout_clearance.py --png /tmp/x.png      # 격자와 길 그림
"""
import argparse
import math
import re
import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
MODELS = ROOT / "simulation" / "models"
MODELS_EXTRA = ROOT / "simulation" / "rack_preview" / "models"   # 창고 월드 전용 모델(벨트 6 m 등)
RES = 0.05
LIDAR_Z = 0.06       # A #309: 0.08 → 0.04 m, B-19 A 확정(2026-12-04, main 반영 PR #362): 0.06 m (amr_lowdeck/model.sdf lidar)
# footprint_padding: 설정 파일에 없어 Nav2 기본 0.01이나,
# published_footprint 실측 0.43×0.33(B §3.3)에 맞춰 0.015로 봄(보수적)
PADDING = 0.015
BODY_HALF = (0.20, 0.15)
PALLET_HALF = (0.24, 0.24)
MARGIN_WARN = 0.03
EPS = 1e-6           # m — STL은 float32라 높이 0.08이 0.0799999982가 됨(#307-1)
UNCHECKED = "확인 못 함"

# layout.yaml v0 주석 「이어지는 길」 (D 제안). (from, to, 회전하는 node인가)
EDGES = [
    ("TP_CELL_1", "PRE_CELL_1"), ("PRE_CELL_1", "CELL_1"),
    ("TP_CELL_2", "PRE_CELL_2"), ("PRE_CELL_2", "CELL_2"),
    ("TP_CELL_1", "AISLE_R_B"), ("AISLE_R_B", "AISLE_M_B"), ("AISLE_M_B", "AISLE_L_B"), ("AISLE_L_B", "TP_CELL_2"),
    ("AISLE_M_B", "TP_SHIP"), ("TP_SHIP", "PRE_SHIP_1"), ("PRE_SHIP_1", "SHIP_1"), ("SHIP_1", "PRE_SHIP_2"),
    ("PRE_SHIP_2", "SHIP_2"), ("TP_SHIP", "PRE_CHARGER_1"), ("PRE_CHARGER_1", "CHARGER_1"),
    ("START", "AISLE_M_B"),
]
TURN_NODES = {"TP_CELL_1", "TP_CELL_2", "AISLE_R_B", "AISLE_L_B", "AISLE_M_B", "TP_SHIP", "PRE_CHARGER_1", "START"}


# ---------- 자세 ----------
def pose_T(text, degrees=False):
    v = [float(t) for t in (text or "0 0 0 0 0 0").split()]
    x, y, z, r, p, w = v + [0.0] * (6 - len(v))
    if degrees:
        r, p, w = (math.radians(a) for a in (r, p, w))
    cr, sr, cp, sp, cw, sw = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(w), math.sin(w)
    T = np.eye(4)
    T[:3, :3] = [[cw * cp, cw * sp * sr - sw * cr, cw * sp * cr + sw * sr],
                 [sw * cp, sw * sp * sr + cw * cr, sw * sp * cr - cw * sr],
                 [-sp, cp * sr, cp * cr]]
    T[:3, 3] = [x, y, z]
    return T


def child_pose(el, warn=None):
    """el의 <pose> → 4×4. degrees="true"는 바꿔 읽음. relative_to는 따르지 않고(부모 기준으로 읽음) warn에 적음."""
    p = el.find("pose")
    if p is None:
        return pose_T(None)
    if p.get("relative_to") and warn is not None:
        warn.append(f"{el.tag} {el.get('name')}: pose relative_to={p.get('relative_to')!r}는 부모 기준으로 읽음")
    return pose_T(p.text, degrees=(p.get("degrees", "false").strip().lower() == "true"))


# ---------- 자르기 ----------
def slice_convex(verts, edges, z):
    """볼록 입체(꼭짓점, 모서리 쌍)를 z 평면으로 자른 다각형 점들(xy)."""
    pts = []
    for i, j in edges:
        a, b = verts[i], verts[j]
        if (a[2] - z) * (b[2] - z) <= 0 and a[2] != b[2]:
            t = (z - a[2]) / (b[2] - a[2])
            pts.append(a[:2] + t * (b[:2] - a[:2]))
    return np.array(pts) if len(pts) >= 3 else None


def box_solid(size, T):
    sx, sy, sz = (s / 2 for s in size)
    c = np.array([[x, y, zz, 1] for x in (-sx, sx) for y in (-sy, sy) for zz in (-sz, sz)])
    verts = (T @ c.T).T[:, :3]
    edges = [(i, j) for i in range(8) for j in range(i + 1, 8) if bin(i ^ j).count("1") == 1]
    return verts, edges


def cyl_solid(r, length, T, n=16):
    R = r / math.cos(math.pi / n)        # 외접 다각형 — 원을 다 덮음(내접이면 반지름이 약 2% 작아 여유가 넓게 나옴)
    ring = [(R * math.cos(2 * math.pi * k / n), R * math.sin(2 * math.pi * k / n)) for k in range(n)]
    c = np.array([[x, y, zz, 1] for zz in (-length / 2, length / 2) for x, y in ring])
    verts = (T @ c.T).T[:, :3]
    edges = [(k, (k + 1) % n) for k in range(n)] + [(n + k, n + (k + 1) % n) for k in range(n)] + \
            [(k, n + k) for k in range(n)]
    return verts, edges


def read_stl(path):
    data = Path(path).read_bytes()
    if data[:5] == b"solid" and b"facet" in data[:400]:
        nums = [float(v) for v in re.findall(r"vertex\s+(\S+)\s+(\S+)\s+(\S+)", data.decode(errors="ignore"))
                for v in v]
        return np.array(nums).reshape(-1, 3, 3)
    n = struct.unpack("<I", data[80:84])[0]
    a = np.frombuffer(data[84:84 + n * 50], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    return a["v"].reshape(-1, 3, 3).astype(float)


def slice_mesh(tris, T, scale, z):
    """삼각형들 → z 평면 선분들."""
    v = tris.reshape(-1, 3) * scale
    v = (T @ np.c_[v, np.ones(len(v))].T).T[:, :3].reshape(-1, 3, 3)
    segs = []
    for tri in v:
        d = tri[:, 2] - z
        d[np.abs(d) < EPS] = 0.0           # 평면과 EPS 안 = 평면 위(윗면이 자르는 높이와 같은 물체도 잡음)
        pts = []
        for i in range(3):
            a, b, da, db = tri[i], tri[(i + 1) % 3], d[i], d[(i + 1) % 3]
            if da * db < 0:
                pts.append(a[:2] + da / (da - db) * (b[:2] - a[:2]))
            elif da == 0:
                pts.append(a[:2])
        if len(pts) >= 2:
            segs.append((pts[0], pts[1]))
    return segs


def resolve_uri(uri):
    """model://이름[/경로] → 파일. 경로가 없으면 model.config의 <sdf>(없으면 model.sdf). model:// 밖이면 None."""
    m = re.match(r"model://([^/]+)(/.*)?", uri.strip())
    if not m:
        return None
    base = MODELS / m.group(1)
    if not base.exists() and (MODELS_EXTRA / m.group(1)).exists():
        base = MODELS_EXTRA / m.group(1)
    if m.group(2) and m.group(2) != "/":
        return base / m.group(2).lstrip("/")
    cfg = base / "model.config"
    if cfg.exists():
        sdf = ET.parse(cfg).getroot().findtext("sdf")
        if sdf and sdf.strip():
            return base / sdf.strip()
    return base / "model.sdf"


class Slicer:
    def __init__(self, z, geom):
        self.z, self.geom = z, geom
        self.polys, self.meshes, self.names = [], [], []
        self.skipped = []     # 못 읽고 건너뛴 형상·따르지 않은 자세 (경고)

    def model(self, el, T, name):
        T = T @ child_pose(el, self.skipped)
        for link in el.findall("link"):
            TL = T @ child_pose(link, self.skipped)
            for g in link.findall(self.geom):
                self.geometry(g.find("geometry"), TL @ child_pose(g, self.skipped), name)
        for sub in el.findall("model"):
            self.model(sub, T, name)
        for inc in el.findall("include"):
            self.include(inc, T)

    def include(self, inc, T):
        uri = inc.findtext("uri", "")
        path = resolve_uri(uri)
        if path is None or not path.exists():
            self.skipped.append(f"include {inc.findtext('name') or uri}: 모델 파일 못 찾음({uri})")
            return
        m = ET.parse(path).getroot().find("model")
        if m is None:
            self.skipped.append(f"include {inc.findtext('name') or uri}: {path.name}에 <model> 없음")
            return
        name = inc.findtext("name") or m.get("name")
        Ti = T @ child_pose(inc, self.skipped)
        # include에 pose가 있을 때만 모델 자체 pose를 대신함(SDF 규칙). 없으면 모델 pose를 include 원점 기준으로 씀
        m_pose = m.find("pose")
        if inc.find("pose") is not None and m_pose is not None:
            m.remove(m_pose)
        self.model(m, Ti, name)

    def geometry(self, g, T, name):
        if g is None:
            return
        if g.find("box") is not None:
            size = [float(v) for v in g.find("box").findtext("size").split()]
            poly = slice_convex(*box_solid(size, T), self.z)
        elif g.find("cylinder") is not None:
            c = g.find("cylinder")
            poly = slice_convex(*cyl_solid(float(c.findtext("radius")), float(c.findtext("length")), T), self.z)
        elif g.find("mesh") is not None:
            mesh = g.find("mesh")
            uri = mesh.findtext("uri", "")
            path = resolve_uri(uri)
            if path is None or not path.exists() or path.suffix.lower() != ".stl":
                why = "model:// 밖 URI" if path is None else ("파일 없음" if not path.exists() else "STL 아님")
                self.skipped.append(f"{name}: 메시 {uri} ({why})")
                return
            sc = [float(v) for v in (mesh.findtext("scale") or "1 1 1").split()]
            segs = slice_mesh(read_stl(path), T, np.array(sc), self.z)
            if segs:
                self.meshes.append(segs)
                self.names.append(name)
            return
        else:
            kinds = [c.tag for c in g]
            if kinds == ["plane"]:
                return        # 바닥 평면(높이 0, 라이다 평면에 안 걸림)
            self.skipped.append(f"{name}: 형상 {','.join(kinds) or '빈 값'} 못 읽음")
            return
        if poly is not None:
            self.polys.append(poly)
            self.names.append(name)


def fill_closed(segs, shape, px):
    """메시 단면 선분 → 닫힌 윤곽 안까지 채운 칸(uint8). 바깥에서 4-이웃으로 물을 채워 안 닿는 칸 = 선 또는 안쪽."""
    lines = np.zeros(shape, np.uint8)
    for a, b in segs:
        cv2.line(lines, tuple(px(a)), tuple(px(b)), 255, 1)      # 8-이웃 선이라 4-이웃 채움이 새지 않음
    pad = np.pad(lines, 1)                                         # 테두리 바깥 한 칸에서 시작
    mask = np.zeros((pad.shape[0] + 2, pad.shape[1] + 2), np.uint8)
    cv2.floodFill(pad, mask, (0, 0), 128)
    return np.where(pad[1:-1, 1:-1] == 128, 0, 255).astype(np.uint8)


def occupancy(world, z, geom, bounds, warnings=None):
    """월드 → (격자, 걸린 모델 이름). warnings 목록을 주면 건너뛴 형상·자세 경고를 넣음."""
    root = ET.parse(world).getroot()
    w = root.find("world")
    s = Slicer(z, geom)
    for m in w.findall("model"):
        s.model(m, np.eye(4), m.get("name"))
    for inc in w.findall("include"):
        s.include(inc, np.eye(4))
    x0, y0, x1, y1 = bounds
    W, H = int(math.ceil((x1 - x0) / RES)), int(math.ceil((y1 - y0) / RES))
    grid = np.zeros((H, W), np.uint8)

    def px(p):
        return [int(round((p[0] - x0) / RES)), int(round((p[1] - y0) / RES))]
    for poly in s.polys:
        hull = cv2.convexHull(np.array([px(p) for p in poly], np.int32))
        cv2.fillConvexPoly(grid, hull, 255)
    for segs in s.meshes:
        grid |= fill_closed(segs, grid.shape, px)
    if warnings is not None:
        warnings += s.skipped
    return grid, sorted(set(s.names))


# ---------- 길 ----------
def load_nodes(layout):
    d = yaml.safe_load(Path(layout).read_text())
    nodes = {}
    for s in d.get("slots") or []:
        nodes[s["slot_id"]] = (s["pose"]["x"], s["pose"]["y"])
    for a in d.get("approach_points") or []:
        nodes[a["node_id"]] = (a["pose"]["x"], a["pose"]["y"])
    for a in d.get("aisle_nodes") or []:
        nodes[a["node_id"]] = (a["x"], a["y"])
    sp = d.get("mapping_start_pose")
    if sp:
        nodes["START"] = (sp["x"], sp["y"])
    w = (d.get("walls") or {}).get("inner_m")
    bounds = (w["x_min"] - 0.3, w["y_min"] - 0.3, w["x_max"] + 0.3, w["y_max"] + 0.3) if w else (-9, -7, 3, 7)
    return nodes, bounds


def required():
    straight = {"빈": BODY_HALF[1] + PADDING, "든": PALLET_HALF[1] + PADDING}
    turn = {"빈": math.hypot(*BODY_HALF) + PADDING, "든": math.hypot(*PALLET_HALF) + PADDING}
    return straight, turn


def judge(clear, need, unchecked=False):
    """unchecked: 못 읽은 형상이 있음 → 넓다는 판정(OK)은 믿을 수 없어 「확인 못 함」. 경계·막힘은 그대로(더 나빠질 뿐)."""
    if clear >= need + MARGIN_WARN:
        return UNCHECKED if unchecked else "OK"
    return "경계" if clear >= need - MARGIN_WARN else "막힘"


def analyse(grid, bounds, nodes, edges=EDGES, unchecked=False):
    x0, y0 = bounds[0], bounds[1]
    free = np.where(grid > 0, 0, 255).astype(np.uint8)
    # 칸 가운데 → 가장 가까운 점유 칸 가운데. 정확한 유클리드 거리(5×5 근사는 대각선 쪽을 넓게 봄)
    dist = cv2.distanceTransform(free, cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * RES

    def at(p):
        i, j = int(round((p[1] - y0) / RES)), int(round((p[0] - x0) / RES))
        if not (0 <= i < dist.shape[0] and 0 <= j < dist.shape[1]):
            return 0.0
        return max(0.0, float(dist[i, j]) - RES / 2)              # 점유 칸 가장자리까지(보수적으로)
    straight, turn = required()
    rows = []
    for a, b in edges:
        if a not in nodes or b not in nodes:
            rows.append({"edge": f"{a}→{b}", "missing": True})
            continue
        pa, pb = np.array(nodes[a]), np.array(nodes[b])
        n = max(2, int(np.linalg.norm(pb - pa) / (RES / 2)) + 1)
        samples = [pa + t * (pb - pa) for t in np.linspace(0, 1, n)]
        cl = [at(p) for p in samples]
        k = int(np.argmin(cl))
        rows.append({"edge": f"{a}→{b}", "len_m": round(float(np.linalg.norm(pb - pa)), 2),
                     "min_clear_m": round(cl[k], 3), "where": tuple(round(float(v), 2) for v in samples[k]),
                     "empty": judge(cl[k], straight["빈"], unchecked), "carry": judge(cl[k], straight["든"], unchecked)})
    turns = []
    for name in sorted(TURN_NODES):
        if name in nodes:
            c = at(np.array(nodes[name]))
            turns.append({"node": name, "clear_m": round(c, 3),
                          "empty": judge(c, turn["빈"], unchecked), "carry": judge(c, turn["든"], unchecked)})
    return rows, turns, dist


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--world", default=str(ROOT / "simulation" / "worlds" / "sort_classroom.sdf"))
    ap.add_argument("--layout", default=str(ROOT / "config" / "logistics" / "layout.yaml"))
    ap.add_argument("--z", type=float, default=LIDAR_Z, help="자를 높이(m) — 라이다 평면")
    ap.add_argument("--geom", choices=("visual", "collision"), default="visual")
    ap.add_argument("--png", help="격자·길 그림 저장 경로")
    a = ap.parse_args(argv)
    nodes, bounds = load_nodes(a.layout)
    warnings = []
    grid, names = occupancy(a.world, a.z, a.geom, bounds, warnings)
    rows, turns, _ = analyse(grid, bounds, nodes, unchecked=bool(warnings))
    straight, turn = required()
    print(f"자른 높이 {a.z} m, {a.geom}, 격자 {RES} m. 걸린 모델: {', '.join(names)}")
    if warnings:
        print(f"경고 {len(warnings)}건 — 아래 형상은 빠졌거나 자세가 다를 수 있어 「OK」를 「{UNCHECKED}」로 바꿈:",
              file=sys.stderr)
        for w in warnings:
            print(f"  {w}", file=sys.stderr)
    print(f"필요 여유: 직진 빈 {straight['빈']:.3f} / 든 {straight['든']:.3f} m, "
          f"회전 빈 {turn['빈']:.3f} / 든 {turn['든']:.3f} m (±{MARGIN_WARN} m는 경계)")
    for r in rows:
        if r.get("missing"):
            print(f"  {r['edge']:28} node 없음")
        else:
            print(f"  {r['edge']:28} 길이 {r['len_m']:5.2f}  최소 여유 {r['min_clear_m']:.3f} @ {r['where']}"
                  f"  빈 {r['empty']}  든 {r['carry']}")
    print("회전 node:")
    for t in turns:
        print(f"  {t['node']:14} 여유 {t['clear_m']:.3f}  빈 {t['empty']}  든 {t['carry']}")
    if a.png:
        img = cv2.cvtColor(255 - grid, cv2.COLOR_GRAY2BGR)
        x0, y0 = bounds[0], bounds[1]

        def px(p):
            return int(round((p[0] - x0) / RES)), int(round((p[1] - y0) / RES))
        for r, (ea, eb) in zip(rows, EDGES):
            if r.get("missing"):
                continue
            col = {"OK": (0, 160, 0), UNCHECKED: (160, 160, 160), "경계": (0, 160, 255), "막힘": (0, 0, 255)}[r["carry"]]
            cv2.line(img, px(nodes[ea]), px(nodes[eb]), col, 1)
        img = cv2.flip(img, 0)                                     # 위 = +y
        cv2.imwrite(a.png, cv2.resize(img, None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST))
        print(f"그림 → {a.png}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
