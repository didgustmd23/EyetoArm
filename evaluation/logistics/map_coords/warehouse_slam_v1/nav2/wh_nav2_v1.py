#!/usr/bin/env python3
"""창고 v1 후보 배치·그래프의 정적 검사와 격리 Nav2 시험 보조 (D, builder2, 2026-12-08). 운영 설정을 바꾸지 않음.

하위 명령
  check   [Gazebo 없음] candidate_graph/layout 를 graph_tools 로 검사 + 자리·회전 지점을 월드 SDF 와 대조
          + 월드 충돌·겉모양을 높이 여러 개로 자른 격자에서 edge·회전 node 여유(빈/든, b_layout_clearance 규칙) 표
          + 랙 하부(under-rack 차단 상자) 안을 지나는 node·edge 가 없는지. 결과 outputs/warehouse_slam_v1/nav2/static/
  world   [Gazebo 없음] 시험용 월드 사본(Sensors 시스템은 원본에 없을 때만 추가·있으면 유지·중복이면 거부, 월드 안 amr1 include 제거 — 로봇은 amr_spawn 이 생성)
  params  [Gazebo 없음] B config/nav2/amr_nav2_params.yaml 사본 + **전역 costmap 에만** KeepoutFilter + 필터 서버 설정
          (B-17·A 확정 2026-12-07: 파레트 자리 포함 keepout 은 전역 지도에만. 지역 costmap 은 B 원본 그대로, 마스크 복제 안 함)
  gate    [ROS 필요]    시험 전 관문: 지도 lidar_z·map_id, Gazebo 스캔 z, TF base_link→lidar_link z, Nav2·필터 lifecycle active,
          전역 filters=[keepout_filter]·지역 필터 없음, costmap_filter_info 구독자가 전역뿐, 전역 costmap 에 마스크가 실제로 들어감
  goals   [Gazebo 없음] b_nav_trials.py 인자(--goal …, 접근점은 정밀 BT --bt-goal) 출력
  align   [Gazebo 없음] 지도(.yaml)·keepout 마스크와 node·검증 경유점·edge 정렬: 칸 값(free/occupied/unknown),
          지도 점유까지 거리(빈 외곽 반폭·회전 반지름과 비교), keepout 칸. 지도·마스크는 읽기만
  plan    [ROS 필요]    떠 있는 격리 Nav2 의 compute_path_to_pose 로 그래프 edge 마다 계획만(로봇 안 움직임)
  eval    [Gazebo 없음] b_nav_trials.py CSV → TF(=AMCL 결과 map→base_link)·정답 오차 0.03 m·2° 판정

    PY=python3; N=evaluation/logistics/map_coords/warehouse_slam_v1/nav2
    $PY $N/wh_nav2_v1.py check                    # rc 0 = 막힘 없음(알려진 셀 레일 경계는 KNOWN 으로 따로 셈)
    $PY $N/wh_nav2_v1.py world  --out outputs/warehouse_slam_v1/nav2/world/sort_warehouse_racks_nav2.sdf
    $PY $N/wh_nav2_v1.py params --mask <keepout.yaml> --out outputs/warehouse_slam_v1/nav2/params
    $PY $N/wh_nav2_v1.py goals
    $PY $N/wh_nav2_v1.py eval   --csv <trials.csv>
실제 Gazebo 시험 순서는 run_nav2_v1.sh (main 승인 전 --go 금지).
"""
import argparse
import hashlib
import json
import math
import re
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent


def _repo_root(start):
    for p in Path(start).resolve().parents:
        if (p / "scripts" / "b_layout_clearance.py").is_file() and (p / "src" / "eyetoarm").is_dir():
            return p
    raise SystemExit(f"저장소 루트를 {start} 위에서 찾지 못함")


ROOT = _repo_root(__file__)
WORLD = ROOT / "simulation" / "rack_preview" / "worlds" / "sort_warehouse_racks.sdf"
MODEL_DIRS = [ROOT / "simulation" / "rack_preview" / "models", ROOT / "simulation" / "models"]
LAYOUT = HERE / "candidate_layout.yaml"
GRAPH = HERE / "candidate_graph.yaml"
DOCKS = HERE / "candidate_docks.yaml"
B_PARAMS = ROOT / "config" / "nav2" / "amr_nav2_params.yaml"
PRECISE_BT = ROOT / "config" / "nav2" / "bt" / "b_nav_to_pose_precise.xml"
OUT = ROOT / "outputs" / "warehouse_slam_v1" / "nav2"
MAP_ID = "sort_warehouse_racks_v1"
SLICE_Z = (0.02, 0.04, 0.10, 0.20, 0.30)   # 바퀴·라이다(0.04)·차체·파레트 든 높이(윗판 0.06+0.10, 상자 +0.08)까지
ARM_BASE = (0.0, 0.0, 0.0755)                # launch 가 원점에 생성하는 UR5e 받침(월드 SDF 밖). r 0.0755 = main·builder3 값(ur_description base.stl 바닥 반지름, 시뮬 모델 기준)
TOL_POS_M, TOL_YAW_DEG = 0.03, 2.0          # 과제 기준: Gazebo 정답 대비 0.03 m · 2°
WORLD_TOL = 1e-3


def md5(p):
    return hashlib.md5(Path(p).read_bytes()).hexdigest()


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ---------------------------------------------------------------- 월드 읽기
def world_root():
    return ET.parse(WORLD).getroot().find("world")


def include_pose(name):
    for inc in world_root().findall("include"):
        if inc.findtext("name") == name:
            v = [float(t) for t in inc.findtext("pose").split()]
            return v[0], v[1], v[5]
    raise KeyError(name)


def rack_boxes():
    """랙 하부 차단 충돌 상자(c_underside_block) → world 축 정렬 사각형 (xmin, xmax, ymin, ymax). 모델 yaw −π/2 만 다룸."""
    out = {}
    for m in world_root().findall("model"):
        if not m.get("name", "").startswith("rack_"):
            continue
        mx, my, _, _, _, myaw = [float(t) for t in m.findtext("pose").split()[:6]]
        for c in m.iter("collision"):
            if c.get("name") != "c_underside_block":
                continue
            px, py = [float(t) for t in c.findtext("pose").split()[:2]]
            sx, sy = [float(t) for t in c.find("geometry/box/size").text.split()[:2]]
            cx = mx + math.cos(myaw) * px - math.sin(myaw) * py
            cy = my + math.sin(myaw) * px + math.cos(myaw) * py
            hx, hy = (sy / 2, sx / 2) if abs(abs(myaw) - math.pi / 2) < 1e-3 else (sx / 2, sy / 2)
            out[m.get("name")] = (round(cx - hx, 4), round(cx + hx, 4), round(cy - hy, 4), round(cy + hy, 4))
    return out


def world_expected_slots():
    """월드에서 계산한 자리 pose (근거 문자열과 함께). candidate_layout 값과 대조."""
    exp = {}
    for pid, sid in (("pallet_p1", "CELL_1"), ("pallet_p2", "CELL_2")):
        x, y, _ = include_pose(pid)
        exp[sid] = (x, y, None, f"[월드 충돌] {pid} include xy")
    x, y, yaw = include_pose("charger_1")
    # charging_dock_preview: 원점 = 로봇 서는 곳, 함체 모델 −x, 로봇 앞 = 모델 −x 방향
    th = wrap(yaw + math.pi)
    # D-21(A 결정 2026-12-13, A 반영 2026-12-15): 옛 PARK(충전소와 같은 자리)를 빼서 충전소 자리만 대조.
    #   대기 자리 PARK_A·PARK_B 는 바닥 표시(시각 전용 model)라 include 대조 대상이 아님
    exp["CHARGER_1"] = (x, y, th, "[월드 충돌] charger_1 include, 로봇 앞 = 모델 −x")
    mx, my, myaw = include_pose("ship_mat_red")
    for sid, ly in (("SHIP_1", -0.525), ("SHIP_2", 0.475)):   # shipping_stage_preview 칸 U자 가운데 로컬 (0, ly)
        wx = mx + math.cos(myaw) * 0 - math.sin(myaw) * ly
        wy = my + math.sin(myaw) * 0 + math.cos(myaw) * ly
        # 로컬 −x(열린 쪽)에서 들어와 로컬 +x(U 바닥) 쪽으로 감 → 로봇 앞 = 로컬 +x = world yaw myaw
        th = wrap(myaw)
        exp[sid] = (round(wx, 4), round(wy, 4), th, "[월드 표시] ship_mat_red 칸 U자 가운데, 열린 쪽에서 앞으로")
    x, y, _ = include_pose("bin_nut")
    exp["CELL_NUT"] = (x, y, None, "[월드 충돌] bin_nut include")
    return exp


# ---------------------------------------------------------------- check
def _occupancy(bounds):
    sys.path.insert(0, str(ROOT / "scripts"))
    import numpy as np
    import cv2
    import b_layout_clearance as blc

    def resolve_uri(uri):
        m = re.match(r"model://([^/]+)(/.*)?", uri.strip())
        if not m:
            return None
        for d in MODEL_DIRS:
            base = d / m.group(1)
            if base.exists():
                if m.group(2):
                    return base / m.group(2).lstrip("/")
                cfg = base / "model.config"
                if cfg.exists():
                    sdf = ET.parse(cfg).getroot().findtext("sdf")
                    if sdf:
                        return base / sdf.strip()
                return base / "model.sdf"
        return MODEL_DIRS[-1] / m.group(1) / "model.sdf"
    blc.resolve_uri = resolve_uri
    text = re.sub(r"<include><uri>model://amr_lowdeck</uri>.*?</include>", "", WORLD.read_text())
    with tempfile.NamedTemporaryFile("w", suffix=".sdf", delete=False) as f:
        f.write(text)
        tmp = f.name
    grid, warn, names = None, [], set()
    for z in SLICE_Z:
        for geom in ("collision", "visual"):
            g, n = blc.occupancy(tmp, z, geom, bounds, warn)
            names |= set(n)
            grid = g if grid is None else (grid | g)
    Path(tmp).unlink()
    x0, y0 = bounds[0], bounds[1]
    cv2.circle(grid, (int(round((ARM_BASE[0] - x0) / blc.RES)), int(round((ARM_BASE[1] - y0) / blc.RES))),
               int(math.ceil(ARM_BASE[2] / blc.RES)), 255, -1)
    return blc, np, cv2, grid, sorted(names), warn


def _seg_hits_rect(a, b, r, pad=0.0):
    xmin, xmax, ymin, ymax = r[0] - pad, r[1] + pad, r[2] - pad, r[3] + pad
    for t in [i / 200 for i in range(201)]:
        x, y = a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
        if xmin <= x <= xmax and ymin <= y <= ymax:
            return True
    return False


def cmd_check(a):
    sys.path.insert(0, str(ROOT / "src"))
    from eyetoarm.logistics import graph_tools as gt
    out_dir = Path(a.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    report = {"world": str(WORLD.relative_to(ROOT)), "world_md5": md5(WORLD), "layout": str(LAYOUT.relative_to(ROOT)),
              "graph": str(GRAPH.relative_to(ROOT)), "map_id": MAP_ID, "fail": [], "known": [], "warn": []}
    g, gd, lay = gt.load_graph(GRAPH, LAYOUT)
    errs = gt.validate(g, lay)
    report["graph_tools"] = errs or "OK"
    report["fail"] += [f"graph_tools: {e}" for e in errs]
    for d in (gd, lay):
        if d.get("map_id") != MAP_ID:
            report["fail"].append(f"map_id {d.get('map_id')} ≠ {MAP_ID}")

    # 자리 ↔ 월드
    slots = {s["slot_id"]: s for s in lay["slots"]}
    rows = []
    for sid, (x, y, th, why) in world_expected_slots().items():
        p = slots[sid]["pose"]
        dx, dy = p["x"] - x, p["y"] - y
        dth = None if th is None else math.degrees(wrap(p["theta"] - th))
        ok = abs(dx) <= WORLD_TOL and abs(dy) <= WORLD_TOL and (dth is None or abs(dth) <= 0.01)
        rows.append({"slot": sid, "layout": [p["x"], p["y"], p["theta"]], "world": [round(x, 4), round(y, 4), th],
                     "d_mm": [round(dx * 1000, 1), round(dy * 1000, 1)], "d_deg": dth, "why": why, "ok": ok})
        if not ok:
            report["fail"].append(f"{sid}: layout ≠ 월드 ({why})")
    report["slots_vs_world"] = rows
    # docks 사본 ↔ layout
    docks = yaml.safe_load(DOCKS.read_text())["docks"]
    for did, d in docks.items():
        p = slots[did]["pose"]
        if [round(v, 4) for v in d["pose"]] != [p["x"], p["y"], p["theta"]]:
            report["fail"].append(f"docks {did} {d['pose']} ≠ layout {p}")
    # PRE = 자리 − 0.65·(cos θ, sin θ)
    for ap in lay["approach_points"]:
        s = slots[ap["slot_id"]]["pose"]
        ex, ey = s["x"] - 0.65 * math.cos(s["theta"]), s["y"] - 0.65 * math.sin(s["theta"])
        if abs(ap["pose"]["x"] - ex) > WORLD_TOL or abs(ap["pose"]["y"] - ey) > WORLD_TOL:
            report["fail"].append(f"{ap['node_id']}: 자리에서 0.65 m 뒤가 아님 ({ex:.3f}, {ey:.3f})")

    # 랙 하부·뒤 통로
    racks = rack_boxes()
    report["racks_underside"] = racks
    xy = {n: (v.x, v.y) for n, v in g.nodes.items()}
    for nid, p in xy.items():
        for rn, r in racks.items():
            if r[0] <= p[0] <= r[1] and r[2] <= p[1] <= r[3]:
                report["fail"].append(f"{nid}: 랙 {rn} 하부 안")
    for eid, e in g.edges.items():
        for rn, r in racks.items():
            if _seg_hits_rect(xy[e.start], xy[e.end], r):
                report["fail"].append(f"{eid}: 랙 {rn} 하부를 지나감")
    back_face = min(r[0] for r in racks.values())
    wall = lay["walls"]["inner_m"]
    report["back_aisle_m"] = round(back_face - wall["x_min"], 3)

    # 여유 격자
    bounds = (wall["x_min"] - 0.3, wall["y_min"] - 0.3, wall["x_max"] + 0.3, wall["y_max"] + 0.3)
    blc, np, cv2, grid, names, warn = _occupancy(bounds)
    report["occupancy"] = {"z_m": list(SLICE_Z), "geom": "collision ∪ visual", "res_m": blc.RES, "models": names,
                           "arm_base_disc": {"xy": ARM_BASE[:2], "r_m": ARM_BASE[2], "source": "main·builder3 r 0.0755(launch 생성, 월드 밖, 시뮬 모델 기준)"},
                           "skipped": warn}
    if warn:
        report["warn"] += [f"형상 못 읽음: {w}" for w in warn]
    nodes = {n: xy[n] for n in xy}
    edges_fwd = sorted({tuple(sorted((e.start, e.end))) for e in g.edges.values()})
    turn = {n for n in nodes if n.startswith(gt.TURN_PREFIXES)}
    blc.TURN_NODES = turn
    rows, turns, _ = blc.analyse(grid, bounds, nodes, edges=edges_fwd, unchecked=bool(warn))
    # 「든」 판정은 파레트를 들고 지나가는 edge 만 의미. 충전소·대기 자리 갈래는 빈 로봇만
    #   (D-21: 옛 PRE_PARK·PARK 대신 PARK_A·PARK_B 와 그 접근점, 에이전트는 할 일 없는 로봇만 대기 자리로 보냄)
    empty_only = {"PRE_CHARGER_1", "CHARGER_1", "PRE_PARK_A", "PARK_A", "PRE_PARK_B", "PARK_B"}
    rail = []
    # #728 D-20: 셀 도킹 edge = 셀 자리 ↔ 그 접근점. 셀을 +x 로 들어가면 접근점 x 가 0.16 이 아니므로 x 대신 이름 쌍으로 가림
    cell_dock_pairs = {frozenset((a["slot_id"], a["node_id"])) for a in lay["approach_points"]
                       if a["slot_id"] in ("CELL_1", "CELL_2")}
    for r in rows:
        a_, b_ = r["edge"].split("→")
        r["carry_applies"] = not ({a_, b_} & empty_only)
        # 옛 y 방향 셀 직선(x 0.16) 규칙. #728 +x 진입 뒤로는 해당 edge 없음(옛 그래프 대조용으로 남김)
        on_cell_line = all(abs(nodes[n][0] - 0.16) < 1e-6 for n in (a_, b_))
        bad_e = r["empty"] in ("막힘",)
        bad_c = r["carry_applies"] and r["carry"] in ("막힘",)
        if (bad_e or bad_c) and frozenset((a_, b_)) in cell_dock_pairs:
            r["note"] = "KNOWN 도킹 edge: 최소 여유 지점 = 자리 파레트 자체(월드 pallet_p*, 로봇이 그 아래로 들어감)"
            rail.append(r["edge"])
        elif (bad_e or bad_c) and on_cell_line:
            r["note"] = "KNOWN 셀 직선 벨트 받침 옆(docking.yaml cell_lateral_limits COSTMAP_RAIL, 지금 판과 같음)"
            rail.append(r["edge"])
        elif bad_e or bad_c:
            report["fail"].append(f"edge {r['edge']} 여유 {r['min_clear_m']} @ {r['where']} 빈 {r['empty']} 든 {r['carry']}")
        elif r["empty"] == "경계" or (r["carry_applies"] and r["carry"] == "경계"):
            if on_cell_line:
                rail.append(r["edge"])
                r["note"] = "KNOWN 셀 직선(COSTMAP_RAIL)"
            else:
                report["warn"].append(f"edge {r['edge']} 경계 {r['min_clear_m']} @ {r['where']}")
    for t in turns:
        carry_applies = t["node"] not in empty_only
        t["carry_applies"] = carry_applies
        if t["empty"] == "막힘" or (carry_applies and t["carry"] == "막힘"):
            report["fail"].append(f"회전 {t['node']} 여유 {t['clear_m']} 빈 {t['empty']} 든 {t['carry']}")
        elif t["empty"] == "경계" or (carry_applies and t["carry"] == "경계"):
            report["warn"].append(f"회전 {t['node']} 경계 {t['clear_m']}")
    report["known"] = sorted(set(rail))
    straight, turnreq = blc.required()
    report["required_m"] = {"straight": straight, "turn": turnreq, "band": blc.MARGIN_WARN}
    report["edges"], report["turn_nodes"] = rows, turns
    # 검증 전용 경유점(운영 그래프 밖): 주행 시험 VERIFY_TOUR 구간의 여유. 빈 로봇 기준으로 판정, 든 값은 참고
    vnodes = dict(nodes) | dict(VERIFY_WP)
    vtour = TOUR[-1:] + VERIFY_TOUR
    vedges = sorted({tuple(sorted(p)) for p in zip(vtour, vtour[1:]) if p[0] != p[1]})
    blc.TURN_NODES = set(VERIFY_WP)
    vrows, vturns, _ = blc.analyse(grid, bounds, vnodes, edges=vedges, unchecked=bool(warn))
    for r in vrows:
        (ax, ay), (bx, by) = (tuple(vnodes[n]) for n in r["edge"].split("→"))
        r["corridors"] = corridors([(ax + u / 50 * (bx - ax), ay + u / 50 * (by - ay)) for u in range(51)])
        if r["empty"] == "막힘":
            report["fail"].append(f"검증 경유 {r['edge']} 여유 {r['min_clear_m']} 빈 막힘")
    for t in vturns:
        if t["empty"] == "막힘":
            report["fail"].append(f"검증 경유점 회전 {t['node']} 여유 {t['clear_m']} 빈 막힘")
    report["verify_only"] = {"note": "Nav2 검증 전용 경유점, 운영 후보 그래프 node 아님", "points": VERIFY_WP,
                             "edges": vrows, "turns": vturns}

    # 그림
    img = cv2.cvtColor(255 - grid, cv2.COLOR_GRAY2BGR)
    x0, y0 = bounds[0], bounds[1]

    def px(p):
        return int(round((p[0] - x0) / blc.RES)), int(round((p[1] - y0) / blc.RES))
    for r in rows:
        a_, b_ = r["edge"].split("→")
        key = r["carry"] if r["carry_applies"] else r["empty"]
        col = {"OK": (0, 160, 0), blc.UNCHECKED: (160, 160, 160), "경계": (0, 160, 255), "막힘": (0, 0, 255)}[key]
        cv2.line(img, px(nodes[a_]), px(nodes[b_]), col, 1)
    for n, p in nodes.items():
        cv2.circle(img, px(p), 2, (200, 0, 0) if n in turn else (0, 0, 200), -1)
    img = cv2.flip(img, 0)
    png = out_dir / "candidate_graph_clearance.png"
    cv2.imwrite(str(png), cv2.resize(img, None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST))
    (out_dir / "check.json").write_text(json.dumps(report, ensure_ascii=False, indent=1))

    print(f"world {report['world']} md5 {report['world_md5'][:8]}…  graph_tools {'OK' if not errs else 'FAIL'}")
    print(f"필요 여유(중심→장애물): 직진 빈 {straight['빈']:.3f}/든 {straight['든']:.3f}, 회전 빈 {turnreq['빈']:.3f}/든 {turnreq['든']:.3f} (±{blc.MARGIN_WARN} 경계)")
    for r in rows:
        print(f"  {r['edge']:26} {r['len_m']:5.2f} m  여유 {r['min_clear_m']:.3f} @ {r['where']}  빈 {r['empty']}  "
              f"든 {r['carry'] if r['carry_applies'] else '-'}  {r.get('note', '')}")
    for t in turns:
        print(f"  회전 {t['node']:12} 여유 {t['clear_m']:.3f}  빈 {t['empty']}  든 {t['carry'] if t['carry_applies'] else '-'}")
    print("검증 전용 경유(운영 그래프 아님):")
    for r in report["verify_only"]["edges"]:
        print(f"  {r['edge']:26} {r['len_m']:5.2f} m  여유 {r['min_clear_m']:.3f} @ {r['where']}  빈 {r['empty']}  "
              f"(든 {r['carry']})  통로 {'>'.join(r['corridors'])}")
    for t in report["verify_only"]["turns"]:
        print(f"  회전 {t['node']:12} 여유 {t['clear_m']:.3f}  빈 {t['empty']}  (든 {t['carry']})")
    sv = report["slots_vs_world"]
    print(f"자리-월드 대조: {sum(r['ok'] for r in sv)}/{len(sv)} 같음. "
          f"뒤 통로 폭 {report['back_aisle_m']} m. 랙 하부 침범 node/edge: "
          f"{sum('하부' in f for f in report['fail'])}")
    for w in report["warn"]:
        print(f"WARN {w}")
    for f in report["fail"]:
        print(f"FAIL {f}")
    print(f"KNOWN {len(report['known'])}: {', '.join(report['known'])}")
    print(f"결과 {out_dir / 'check.json'}, 그림 {png}")
    print("RESULT", "FAIL" if report["fail"] else "OK")
    return 1 if report["fail"] else 0


# ---------------------------------------------------------------- world / params / goals
def sensors_counts(s):
    """(world 바로 아래 Sensors plugin 수, world 안 전체 Sensors plugin 수). XML 로 셈(주석·따옴표·공백 무관)."""
    def is_sensors(p):
        return p.get("filename") == "gz-sim-sensors-system" or p.get("name") == "gz::sim::systems::Sensors"
    w = ET.fromstring(s.encode()).find("world")
    return sum(map(is_sensors, w.findall("plugin"))), sum(map(is_sensors, w.iter("plugin")))


def make_test_world(s, src_label):
    """원본 월드 텍스트 → 시험 사본 텍스트. Sensors 시스템은 원본에 없을 때만 넣고, 있으면 원본 것을 글자 그대로 둠
    (origin/main 197a2c9 월드는 overview_cam 때문에 이미 가짐. 둘이면 Gazebo 가 'Scene already exists' 뒤 멈춤, 2026-12-09 R2).
    world 바로 아래 하나 말고 다른 모양(중복·다른 곳)은 사본을 만들지 않고 멈춤. 월드 안 amr1 include 는 지움."""
    anchor = '<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>\n'
    sensors = ('    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">'
               '<render_engine>ogre2</render_engine></plugin>\n')   # record/make_world.py 와 같음(Imu 없음)
    amr = re.compile(r"\s*<include><uri>model://amr_lowdeck</uri>.*?</include>")
    if s.count(anchor) != 1 or len(amr.findall(s)) != 1:
        raise SystemExit("월드 모양이 예상과 다름(SceneBroadcaster 1개·amr1 include 1개)")
    direct, total = sensors_counts(s)
    if direct != total or direct > 1:
        raise SystemExit(f"원본 Sensors plugin 이 world 바로 아래 {direct}개·전체 {total}개. world 바로 아래 0개 또는 1개만 받음: 원본을 고칠 것")
    if direct == 0:
        s = s.replace(anchor, anchor + sensors, 1)
    note = "Sensors 추가" if direct == 0 else "Sensors 원본 것 유지"
    s = amr.sub("\n    <!-- nav2 시험: amr1 은 amr_spawn.launch.py start_world:=false 로 생성 -->", s, 1)
    return s.replace("<!--", f"<!-- 시험 사본(wh_nav2_v1.py world): 원본 {src_label}. {note}, amr1 제거 -->\n<!--", 1)


def cmd_world(a):
    s = make_test_world(WORLD.read_text(), f"{WORLD.relative_to(ROOT)} md5 {md5(WORLD)}")
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(s)
    print(out)
    return 0


def cmd_params(a):
    d = yaml.safe_load(B_PARAMS.read_text())
    ns = a.ns.strip("/")
    # 절대 이름: 상대 "costmap_filter_info" 는 costmap 노드 이름공간(/amr1/global_costmap/…)으로 풀려 info 서버(/amr1/…)와
    # 어긋남 → run 20261208_032139 gate FAIL(구독자 0, 마스크 미수신). info·mask 둘 다 /<ns>/… 로 맞춤
    info_topic, mask_topic = f"/{ns}/costmap_filter_info", f"/{ns}/keepout_filter_mask"
    filt = {"plugin": "nav2_costmap_2d::KeepoutFilter", "enabled": True, "filter_info_topic": info_topic}
    g = d["global_costmap"]["global_costmap"]["ros__parameters"]
    if a.mask:
        g["filters"] = ["keepout_filter"]
        g["keepout_filter"] = dict(filt)
    amcl_changed = {}
    if a.amcl_profile:
        prof = yaml.safe_load(Path(a.amcl_profile).read_text())
        am = d["amcl"]["ros__parameters"]
        for k, v in prof.items():
            if k not in am:
                raise SystemExit(f"AMCL 프로필 키 {k} 가 B 원본에 없음")
            amcl_changed[k] = [am[k], v]
            am[k] = v
    amcl_map_yaml = None
    if a.amcl_map_comp:
        # main 040800 승인 실험: nav2_amcl 1.3.14 map.hpp MAP_WXGX 는 칸 i 를 origin + i·res(아래 모서리)로 둠.
        # 표준 OccupancyGrid(map_server·costmap·지도 제작)는 칸 가운데 origin + (i+0.5)·res → AMCL 안에서만 반 칸 어긋남.
        # AMCL 입력 지도만 원점 +res/2(양 축). PGM 은 같은 파일(바이트 동일), 해상도·크기 동일. costmap·keepout·gate 는 원본 /map.
        src = Path(a.amcl_map_comp).resolve()
        my = yaml.safe_load(src.read_text())
        res = float(my["resolution"])
        o = list(my["origin"])
        my["origin"] = [o[0] + res / 2, o[1] + res / 2, o[2]]
        my["image"] = str((src.parent / yaml.safe_load(src.read_text())["image"]).resolve())
        amcl_map_yaml = Path(a.out) / "amcl_map_compensated.yaml"
        Path(a.out).mkdir(parents=True, exist_ok=True)
        amcl_map_yaml.write_text(
            f"# AMCL_CONVENTION_COMPENSATED NOT_FOR_OPS. 원본 {src} (md5 {md5(src)}), 원점만 +{res / 2:g} m(x·y). "
            f"AMCL 만 /{ns}/amcl_map 로 구독. 이미지 = 원본 PGM 그대로\n" + yaml.safe_dump(my, sort_keys=False))
        am = d["amcl"]["ros__parameters"]
        amcl_changed["map_topic"] = [am.get("map_topic", "map(기본)"), f"/{ns}/amcl_map"]
        am["map_topic"] = f"/{ns}/amcl_map"
    if a.precise_stopped:
        # main 040016 승인: 정밀 도착 판정을 StoppedGoalChecker 로(허용 xy·yaw 는 B 원본 그대로). 근거: SUCCEEDED 가
        # ω≈0.5~1 rad/s 회전 중에 나와 평활기 감속으로 5~7° 더 돎(033956·035159 원자료)
        pg = d["controller_server"]["ros__parameters"]["precise_goal_checker"]
        amcl_changed["precise_goal_checker"] = [dict(pg), None]
        pg.update({"plugin": "nav2_controller::StoppedGoalChecker", "trans_stopped_velocity": 0.01, "rot_stopped_velocity": 0.02})
        amcl_changed["precise_goal_checker"][1] = dict(pg)
    loc = d["local_costmap"]["local_costmap"]["ros__parameters"]
    if "filters" in loc or "keepout_filter" in loc:
        raise SystemExit("B 원본 local_costmap 에 filters 가 있음 — 정책(B-17) 확인 필요, 사본을 만들지 않음")
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    pf = out / "amr_nav2_params_wh_v1.yaml"
    head = (f"# 격리 시험용 사본(wh_nav2_v1.py params). 원본 {B_PARAMS.relative_to(ROOT)} md5 {md5(B_PARAMS)}. "
            f"바뀐 것: global_costmap filters {'[keepout_filter]' if a.mask else '없음'}(local 은 원본 그대로, B-17). "
            f"AMCL {('프로필 ' + str(Path(a.amcl_profile).name) + ' ' + json.dumps(amcl_changed)) if amcl_changed else '원본 그대로'}. 운영 아님, map_id {MAP_ID}\n")
    pf.write_text(head + yaml.safe_dump(d, sort_keys=False, allow_unicode=True))
    print(pf)
    if a.mask:
        ff = out / "keepout_filter_servers.yaml"
        ff.write_text(yaml.safe_dump({
            f"/{ns}/filter_mask_server": {"ros__parameters": {
                "use_sim_time": True, "frame_id": "map", "topic_name": mask_topic,
                "yaml_filename": str(Path(a.mask).resolve())}},
            f"/{ns}/costmap_filter_info_server": {"ros__parameters": {
                "use_sim_time": True, "type": 0, "filter_info_topic": info_topic,
                "mask_topic": mask_topic, "base": 0.0, "multiplier": 1.0}},
            f"/{ns}/lifecycle_manager_filters": {"ros__parameters": {
                "use_sim_time": True, "autostart": True,
                "node_names": ["filter_mask_server", "costmap_filter_info_server"] + (["amcl_map_server"] if amcl_map_yaml else [])}},
            **({f"/{ns}/amcl_map_server": {"ros__parameters": {
                "use_sim_time": True, "frame_id": "map", "topic_name": f"/{ns}/amcl_map",
                "yaml_filename": str(amcl_map_yaml)}}} if amcl_map_yaml else {}),
        }, sort_keys=False))
        print(ff)
    return 0


def _graph():
    sys.path.insert(0, str(ROOT / "src"))
    from eyetoarm.logistics import graph_tools as gt
    g, _, _ = gt.load_graph(GRAPH, LAYOUT)
    return gt, g


# 충전·주차 접근점은 맨 끝(TOUR_TAIL)에서 잼: 시작 직후(생성 자세 0.15 m 옆, AMCL 센서 갱신 전)는 정확도 근거가 안 됨(main 033244).
# #728 A D-20: 셀 회전 지점이 통로와 바로 이어져 AISLE_R_E·AISLE_L_E 경유를 뺌
TOUR = ["AISLE_B_L", "TP_SHIP_1", "PRE_SHIP_1", "TP_SHIP_1", "TP_SHIP_2", "PRE_SHIP_2",
        "TP_SHIP_2", "AISLE_R_F", "TP_CELL_1", "PRE_CELL_1", "TP_CELL_1", "AISLE_R_F",
        "TP_SHIP_2", "TP_SHIP_1", "AISLE_B_L", "AISLE_L_F", "TP_CELL_2", "PRE_CELL_2", "TP_CELL_2",
        "AISLE_L_F", "AISLE_B_L"]
# D-21(A 반영 2026-12-15): 옛 PRE_PARK 는 PRE_CHARGER_1 과 같은 점이라 뒤 통로 대기점으로 빠졌다 다시 들어왔지만,
#   대기 접근점 PRE_PARK_A·PRE_PARK_B 는 북 통로 끝(AISLE_L_F) 쪽 다른 점이라 갈래 통로 node AISLE_L_E·AISLE_L_P 를 거쳐
#   차례로 도착·계측(그래프 edge 만 따라감)
TOUR_TAIL = ["PRE_CHARGER_1", "AISLE_B_L", "AISLE_L_F", "AISLE_L_E", "PRE_PARK_A", "AISLE_L_E", "AISLE_L_F",
             "AISLE_L_P", "PRE_PARK_B", "AISLE_L_P", "AISLE_L_F"]

# Nav2 검증 전용 경유점 — 운영 후보 그래프 node 가 아니고 목적지로 발표하지 않음(STORE 미정 유지).
# main 2026-12-08 요청: 기존 문서 N4 「양쪽 통로」·사용자 「랙 3열·골목 2개」를 계획·실제 주행으로 확인.
# 안쪽 통로 가운데 y ±1.00(랙 면 ±0.35·±1.65 에서 0.65), x −6.15(뒤 통로) ↔ −0.85(랙 앞, 팔 받침 0.85 m 밖).
# 벨트 앞 띠(팔 작업 반경)는 지금 결정대로 좌우로 건너지 않음 → 통로마다 들어갔다 같은 길로 나옴(재배치 없음).
VERIFY_WP = {"VX_IN_L_B": (-6.15, 1.00), "VX_IN_L_F": (-0.85, 1.00),
             "VX_IN_R_B": (-6.15, -1.00), "VX_IN_R_F": (-0.85, -1.00)}
VERIFY_TOUR = ["VX_IN_L_B", "VX_IN_L_F", "VX_IN_L_B", "VX_IN_R_B", "VX_IN_R_F", "VX_IN_R_B", "TP_SHIP_1", "AISLE_B_L"]
# 계획만 하는 쌍: 안쪽 통로 직선 + 그래프는 바깥 통로로 도는데 Nav2 가 안쪽을 고를 수 있는 쌍(바깥 우회/지름길 기록)
VERIFY_PLAN = [("VX_IN_L_B", "VX_IN_L_F"), ("VX_IN_L_F", "VX_IN_L_B"), ("VX_IN_R_B", "VX_IN_R_F"),
               ("VX_IN_R_F", "VX_IN_R_B"), ("AISLE_B_L", "AISLE_L_F"), ("TP_SHIP_1", "AISLE_R_F"),
               ("AISLE_B_L", "AISLE_R_F"), ("TP_SHIP_1", "AISLE_L_F"), ("VX_IN_L_F", "AISLE_L_F"),
               ("VX_IN_R_F", "AISLE_R_F")]
RACK_X = (-5.475, -1.475)          # 랙 하부 차단 상자 x 범위(check 의 racks_underside 와 같음)


def corridor(x, y):
    """점이 있는 통로 이름. 랙 x 범위 밖이면 back/front."""
    if x < RACK_X[0]:
        return "back"
    if x > RACK_X[1]:
        return "front"
    if y > 2.35:
        return "outer_L"
    if 0.35 < y < 1.65:
        return "inner_L"
    if -1.65 < y < -0.35:
        return "inner_R"
    if y < -2.35:
        return "outer_R"
    return "RACK"


def corridors(pts):
    seq = []
    for p in pts:
        c = corridor(*p)
        if not seq or seq[-1] != c:
            seq.append(c)
    return seq


def point_of(g, n):
    if n in VERIFY_WP:
        return VERIFY_WP[n]
    return g.nodes[n].x, g.nodes[n].y


# 분리 시험(main 035905): 같은 지도·마스크·프로필, 각 run 은 생성 자세(AISLE_B_L)에서 한 번 시작해 실제로 이동.
# 셀 접근점은 각 run 의 마지막 목표(긴 뒤로 퇴장을 N1 의 선행조건으로 두지 않음). 결과는 run ID 와 함께 합침.
TOURS = {
    "full": None,
    "n4_ship_charger": ["AISLE_B_L", "TP_SHIP_1", "PRE_SHIP_1", "TP_SHIP_1", "TP_SHIP_2", "PRE_SHIP_2", "TP_SHIP_2",
                        "TP_SHIP_1", "AISLE_B_L"] + VERIFY_TOUR + TOUR_TAIL,
    "cell1": ["AISLE_B_L", "TP_SHIP_1", "TP_SHIP_2", "AISLE_R_F", "TP_CELL_1", "PRE_CELL_1"],   # #728: AISLE_R_E 뺌
    "cell2": ["AISLE_B_L", "AISLE_L_F", "TP_CELL_2", "PRE_CELL_2"],                           # #728: AISLE_L_E 뺌
}


def tour_goals(verify=True, tour="full"):
    """목표 (x, y, yaw, 이름, 정밀BT, kind). kind graph | verify_only. 접근점 yaw = 자리 θ,
    그 밖은 다음 edge 앞 방향(그래프 edge 가 없으면 다음 점 쪽)."""
    gt, g = _graph()
    seq = TOURS[tour] if TOURS.get(tour) else TOUR + (VERIFY_TOUR if verify else []) + TOUR_TAIL
    out = []
    for i, n in enumerate(seq):
        x, y = point_of(g, n)
        theta = g.nodes[n].theta if n in g.nodes else None
        if theta is not None:
            yaw = theta
        else:
            nxt = seq[i + 1] if i + 1 < len(seq) else seq[i - 1]
            e = g.edges.get(f"{n}__{nxt}")
            nx, ny = point_of(g, nxt)
            yaw = gt.edge_heading(g, e) if e else math.atan2(ny - y, nx - x)
        out.append((x, y, wrap(yaw), n, n.startswith("PRE_"), "verify_only" if n in VERIFY_WP else "graph"))
    return out


def cmd_goals(a):
    gs = tour_goals(tour=a.tour)
    args = []
    for x, y, yaw, *_ in gs:
        args += ["--goal", f"{x:.3f},{y:.3f},{yaw:.4f}"]
    if a.precise:
        args += ["--bt", str(PRECISE_BT)]
        for i, g in enumerate(gs):
            if g[4]:
                args += ["--bt-goal", str(i)]
    if a.list:
        for i, (x, y, yaw, n, p, k) in enumerate(gs):
            print(f"{i:2} {n:14} {x:8.3f} {y:8.3f} {math.degrees(yaw):8.1f}°  {k:11} {'precise' if p else ''}")
    else:
        print(" ".join(args))
    return 0


# ---------------------------------------------------------------- plan (ROS)
def cmd_plan(a):
    import rclpy
    from rclpy.action import ActionClient
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import ComputePathToPose
    gt, g = _graph()
    mask = None
    if a.mask:
        mask = _load_mask(a.mask)
    rclpy.init()
    node = rclpy.create_node("wh_v1_plan_check", namespace=a.ns)
    cli = ActionClient(node, ComputePathToPose, "compute_path_to_pose")
    if not cli.wait_for_server(timeout_sec=a.wait):
        print(f"FAIL /{a.ns}/compute_path_to_pose 없음")
        return 2

    def ps(x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = "map"
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p
    rows, bad = [], 0
    sys.path.insert(0, str(HERE))
    import wh_geom
    gwarn = []
    obstacles = wh_geom.world_obstacles(WORLD, MODEL_DIRS, warn=gwarn)

    def plan_one(name, kind, sxy, txy, h, goal_yaw):
        goal = ComputePathToPose.Goal()
        goal.start, goal.goal, goal.use_start = ps(*sxy, h), ps(*txy, goal_yaw), True
        straight = math.hypot(txy[0] - sxy[0], txy[1] - sxy[1])
        fut = cli.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=10)
        gh = fut.result()
        row = {"edge": name, "kind": kind, "start": list(sxy), "goal": list(txy), "straight_m": round(straight, 3),
               "straight_corridors": corridors([sxy, txy] if straight < 1e-9 else
                                               [(sxy[0] + u / 50 * (txy[0] - sxy[0]), sxy[1] + u / 50 * (txy[1] - sxy[1]))
                                                for u in range(51)])}
        if gh is None or not gh.accepted:
            row["status"] = "REJECTED"
            return row
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(node, rf, timeout_sec=20)
        res = rf.result()
        pts = [(p.pose.position.x, p.pose.position.y) for p in res.result.path.poses] if res else []
        if not pts:
            row["status"] = f"NO_PATH(error_code {getattr(res.result, 'error_code', None) if res else None})"
            return row
        L = sum(math.hypot(b[0] - a_[0], b[1] - a_[1]) for a_, b in zip(pts, pts[1:]))
        dev = max(_dist_seg(p, sxy, txy) for p in pts)
        row |= {"status": "OK", "path_m": round(L, 3), "ratio": round(L / straight, 3) if straight else None,
                "max_dev_m": round(dev, 3), "corridors": corridors(pts),
                "path_xy": [[round(p[0], 3), round(p[1], 3)] for p in pts]}
        row["outer_detour"] = bool(set(row["corridors"]) & {"outer_L", "outer_R"}) and \
            not set(row["straight_corridors"]) & {"outer_L", "outer_R"}
        if mask is not None:
            row["keepout_cells"] = sum(_in_keepout(mask, p) for p in pts)
        # 경로 중심만이 아니라 빈 외곽(0.40 × 0.30)을 선분 보간(0.01 m·1°)해 월드 충돌 다각형·마스크 칸 가운데와 직접 검사
        row["footprint"] = wh_geom.check_path([(p[0], p[1], None) for p in pts], obstacles, mask=mask)
        if kind == "graph" and row["ratio"] and row["ratio"] > a.max_ratio:
            row["status"] = "DETOUR"
        if row.get("keepout_cells"):
            row["status"] = "KEEPOUT"
        if row["footprint"]["keepout_samples"]:
            row["status"] = "FOOTPRINT_KEEPOUT"
        if row["footprint"]["overlap_samples"]:
            row["status"] = "FOOTPRINT_HIT"
        if "RACK" in row["corridors"]:
            row["status"] = "THROUGH_RACK"
        return row

    jobs = []
    for eid, e in sorted(g.edges.items()):
        if e.docking or e.reverse or g.nodes[e.start].slot:
            continue   # 도킹·뒤로 edge 는 Nav2 경로 계획이 아니라 도킹 서버·직선 몫
        t = g.nodes[e.end]
        h = gt.edge_heading(g, e)
        jobs.append((eid, "graph", point_of(g, e.start), point_of(g, e.end), h, t.theta if t.theta is not None else h))
    for s_, t_ in VERIFY_PLAN:
        sxy, txy = point_of(g, s_), point_of(g, t_)
        h = math.atan2(txy[1] - sxy[1], txy[0] - sxy[0])
        jobs.append((f"{s_}__{t_}", "verify_only", sxy, txy, h, h))
    for job in jobs:
        row = plan_one(*job)
        bad += row["status"] != "OK"
        rows.append(row)
        print(f"  {row['edge']:28} {row['kind']:11} {row['status']:12} 직선 {row['straight_m']:6.3f}  경로 {row.get('path_m', '-')}  "
              f"비 {row.get('ratio', '-')}  벗어남 {row.get('max_dev_m', '-')}  통로 {'>'.join(row.get('corridors', []))}"
              f"{'  바깥우회' if row.get('outer_detour') else ''}  keepout {row.get('keepout_cells', '-')}  "
              f"외곽 최소 {row.get('footprint', {}).get('min_gap_m', '-')} ({row.get('footprint', {}).get('nearest', '')})")
    if gwarn:
        print("WARN 형상", gwarn)
        bad += 1
    Path(a.json).parent.mkdir(parents=True, exist_ok=True)
    Path(a.json).write_text(json.dumps(rows, ensure_ascii=False, indent=1))
    node.destroy_node()
    rclpy.shutdown()
    print("RESULT", "OK" if not bad else f"FAIL {bad}")
    return 0 if not bad else 1


def map_meta(map_yaml):
    """지도 yaml·pgm 머리 주석에서 lidar_z·map_id (없으면 None). 지도는 읽기만."""
    y = Path(map_yaml)
    txt = y.read_text()
    img = y.parent / yaml.safe_load(txt)["image"]
    head = img.read_bytes()[:2048].decode("latin-1")
    head = "\n".join(line for line in head.split("\n")[:8] if line.startswith("#"))
    allt = txt + "\n" + head
    lz = re.search(r"lidar_z\s*[=:]\s*([0-9.]+)", allt)
    mid = re.search(r"map_id\s*[=:]?\s*(sort_[A-Za-z0-9_]+)", allt)
    return {"lidar_z": float(lz.group(1)) if lz else None, "map_id": mid.group(1) if mid else None,
            "pgm_comments": head, "image": str(img)}


def cmd_gate(a):
    """시험 전 관문. 하나라도 FAIL 이면 rc 1 → runner 가 trial 을 하지 않음."""
    import os
    import time
    import importlib.util
    res = {"map": str(Path(a.map).resolve()), "mask": str(Path(a.mask).resolve()) if a.mask else None,
           "want_lidar_z": a.lidar_z, "checks": []}

    def chk(name, ok, detail):
        res["checks"].append({"check": name, "ok": bool(ok), "detail": detail})
        print(f"  {'OK  ' if ok else 'FAIL'} {name}: {detail}", flush=True)
    meta = map_meta(a.map)
    res["map_meta"] = meta
    chk("지도 lidar_z", meta["lidar_z"] is not None and abs(meta["lidar_z"] - a.lidar_z) <= 0.005,
        f"지도 {meta['lidar_z']} / 기준 {a.lidar_z}")
    chk("지도 map_id", (meta["map_id"] or Path(a.map).stem) == a.map_id,
        f"주석 {meta['map_id']} · 파일 {Path(a.map).stem} / 기준 {a.map_id}")
    spec = importlib.util.spec_from_file_location("d_map_odom_grid", ROOT / "scripts" / "d_map_odom_grid.py")
    G = importlib.util.module_from_spec(spec)
    sys.dont_write_bytecode = True
    spec.loader.exec_module(G)
    swz, txt = G.scan_world_z(os.environ.copy(), a.ns)
    chk("Gazebo 스캔 world_pose z", swz is not None and abs(swz - a.lidar_z) <= 0.005, f"{swz} ({txt.splitlines()[0] if txt else ''})")

    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from tf2_msgs.msg import TFMessage
    from nav_msgs.msg import OccupancyGrid
    from lifecycle_msgs.srv import GetState
    from rcl_interfaces.srv import GetParameters
    rclpy.init()
    node = rclpy.create_node("wh_v1_gate", namespace=a.ns)
    tl = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    got = {"tf": {}, "gcm": None, "lcm": None}
    node.create_subscription(TFMessage, "tf_static", lambda m: [got["tf"].__setitem__(t.child_frame_id, t) for t in m.transforms], tl)
    node.create_subscription(OccupancyGrid, "global_costmap/costmap", lambda m: got.__setitem__("gcm", m), tl)
    node.create_subscription(OccupancyGrid, "local_costmap/costmap", lambda m: got.__setitem__("lcm", m), tl)

    def spin_until(cond, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end and not cond():
            rclpy.spin_once(node, timeout_sec=0.1)
        return cond()
    spin_until(lambda: any(k.endswith("lidar_link") for k in got["tf"]), 10)
    lz, chain = None, []
    k = next((k for k in got["tf"] if k.endswith("lidar_link")), None)
    z = 0.0
    while k is not None and k in got["tf"]:
        t = got["tf"][k]
        z += t.transform.translation.z
        chain.append(f"{t.header.frame_id}→{k} z {t.transform.translation.z:.4f}")
        if t.header.frame_id.endswith("base_link"):
            lz = z
            break
        k = t.header.frame_id
    chk("TF base_link→lidar_link z", lz is not None and abs(lz - a.lidar_z) <= 0.005, f"{lz} ({'; '.join(chain)})")

    def call(srv_type, name, req, sec=5.0):
        cli = node.create_client(srv_type, name)
        if not cli.wait_for_service(timeout_sec=sec):
            return None
        fut = cli.call_async(req)
        spin_until(fut.done, sec)
        return fut.result() if fut.done() else None
    names = ["map_server", "amcl", "planner_server", "controller_server", "bt_navigator"]
    if a.mask:
        names += ["filter_mask_server", "costmap_filter_info_server"]
    for n in names:
        r = call(GetState, f"/{a.ns}/{n}/get_state", GetState.Request())
        lab = r.current_state.label if r else None
        chk(f"lifecycle {n}", lab == "active", str(lab))

    def params(nodepath, keys):
        r = call(GetParameters, f"/{a.ns}/{nodepath}/get_parameters", GetParameters.Request(names=keys))
        if r is None:
            return None
        out = {}
        for k, v in zip(keys, r.values):
            out[k] = {0: None, 1: v.bool_value, 4: v.string_value, 9: list(v.string_array_value)}.get(v.type, f"type{v.type}")
        return out
    gp = params("global_costmap/global_costmap", ["filters", "keepout_filter.enabled", "keepout_filter.filter_info_topic"])
    lp = params("local_costmap/local_costmap", ["filters"])
    res["global_params"], res["local_params"] = gp, lp
    want_g = ["keepout_filter"] if a.mask else None
    chk("전역 costmap filters", gp is not None and (gp["filters"] or None) == want_g and
        (not a.mask or gp["keepout_filter.enabled"] is True), str(gp))
    chk("지역 costmap filters 없음(B-17)", lp is not None and not lp["filters"], str(lp))
    if a.mask:
        mp = params("filter_mask_server", ["yaml_filename"])
        chk("filter_mask_server yaml_filename", mp is not None and mp["yaml_filename"] == res["mask"], str(mp))
        subs = [f"{i.node_namespace.rstrip('/')}/{i.node_name}" for i in node.get_subscriptions_info_by_topic(f"/{a.ns}/costmap_filter_info")]
        res["filter_info_subscribers"] = subs
        msubs = [f"{i.node_namespace.rstrip('/')}/{i.node_name}" for i in node.get_subscriptions_info_by_topic(f"/{a.ns}/keepout_filter_mask")]
        res["mask_subscribers"] = msubs
        chk("keepout_filter_mask 구독 = 전역만", any("global_costmap" in x for x in msubs) and not any("local_costmap" in x for x in msubs),
            str(msubs))
        chk("costmap_filter_info 구독 = 전역만", any("global_costmap" in x for x in subs) and not any("local_costmap" in x for x in subs),
            str(subs))
    if a.amcl_map:
        # AMCL 은 /<ns>/amcl_map(반 칸 보정 사본)만, costmap 은 /<ns>/map(원본)만 구독하는지
        ap = params("amcl", ["map_topic"])
        res["amcl_map_topic"] = ap
        chk("AMCL map_topic = 보정 사본", ap is not None and ap["map_topic"] == f"/{a.ns}/amcl_map", str(ap))
        r = call(GetState, f"/{a.ns}/amcl_map_server/get_state", GetState.Request())
        chk("lifecycle amcl_map_server", r is not None and r.current_state.label == "active", str(r.current_state.label if r else None))
        amp = params("amcl_map_server", ["yaml_filename", "topic_name"])
        chk("amcl_map_server yaml", amp is not None and amp["yaml_filename"] == str(Path(a.amcl_map).resolve()), str(amp))
        s_am = [f"{i.node_namespace.rstrip('/')}/{i.node_name}" for i in node.get_subscriptions_info_by_topic(f"/{a.ns}/amcl_map")]
        s_m = [f"{i.node_namespace.rstrip('/')}/{i.node_name}" for i in node.get_subscriptions_info_by_topic(f"/{a.ns}/map")]
        res["amcl_map_subscribers"], res["map_subscribers"] = s_am, s_m
        chk("/amcl_map 구독 = AMCL 만", any(x.endswith("/amcl") for x in s_am) and len(s_am) == 1, str(s_am))
        chk("/map 구독에 AMCL 없음(costmap 은 원본)", not any(x.endswith("/amcl") for x in s_m) and any("costmap" in x for x in s_m), str(s_m))
        cy, oy_ = yaml.safe_load(Path(a.amcl_map).read_text()), yaml.safe_load(Path(a.map).read_text())
        img_c = Path(cy["image"]) if Path(cy["image"]).is_absolute() else Path(a.amcl_map).parent / cy["image"]
        img_o = Path(a.map).parent / oy_["image"]
        d_o = [cy["origin"][k] - oy_["origin"][k] for k in range(3)]
        res["amcl_map_compare"] = {"origin_delta": d_o, "res": [cy["resolution"], oy_["resolution"]],
                                   "pgm_md5": [md5(img_c), md5(img_o)]}
        chk("보정 사본 = 원본 PGM·해상도, 원점만 +res/2", md5(img_c) == md5(img_o) and cy["resolution"] == oy_["resolution"]
            and abs(d_o[0] - oy_["resolution"] / 2) < 1e-9 and abs(d_o[1] - oy_["resolution"] / 2) < 1e-9 and d_o[2] == 0,
            str(res["amcl_map_compare"]))
    mp_ = map_server_yaml = params("map_server", ["yaml_filename"])
    chk("map_server yaml_filename", mp_ is not None and mp_["yaml_filename"] == res["map"], str(map_server_yaml))

    # 실제 반영: 마스크 keepout 칸 가운데(주변 3×3 도 keepout, 지도 free, 지도 점유에서 0.5 m 이상)의 costmap 값
    spin_until(lambda: got["gcm"] is not None and got["lcm"] is not None, 15)
    if a.mask:
        import numpy as np
        import cv2
        mk = _load_mask(a.mask)
        mm = _load_mask(a.map)
        kimg = np.frombuffer(mk["pix"], np.uint8).reshape(mk["h"], mk["w"])[::-1]
        kmask = (kimg == 0) if not mk["negate"] else (kimg == 255)
        y_ = yaml.safe_load(Path(a.map).read_text())
        mimg = np.frombuffer(mm["pix"], np.uint8).reshape(mm["h"], mm["w"])[::-1].astype(float)
        occp = (mimg / 255.0) if y_.get("negate", 0) else (255 - mimg) / 255.0
        occ = occp > y_.get("occupied_thresh", 0.65)
        far = cv2.distanceTransform(np.where(occ, 0, 255).astype(np.uint8), cv2.DIST_L2, 5) * mm["res"] >= 0.5
        inner = cv2.erode(kmask.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
        freek = cv2.erode((~kmask).astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)

        def cm_val(m, x, y):
            c = int((x - m.info.origin.position.x) / m.info.resolution)
            r = int((y - m.info.origin.position.y) / m.info.resolution)
            if 0 <= c < m.info.width and 0 <= r < m.info.height:
                return m.data[r * m.info.width + c]
            return None

        def sample(sel, cm, k=300):
            rr, cc = np.nonzero(sel)
            idx = np.linspace(0, len(rr) - 1, min(k, len(rr))).astype(int) if len(rr) else []
            vals = [cm_val(cm, mk["ox"] + (cc[i] + 0.5) * mk["res"], mk["oy"] + (rr[i] + 0.5) * mk["res"]) for i in idx]
            return [v for v in vals if v is not None]
        gcm, lcm = got["gcm"], got["lcm"]
        if gcm is None:
            chk("전역 costmap 받음", False, "global_costmap/costmap 없음")
        else:
            kv = sample(inner & far & ~occ, gcm)
            fv = sample(freek & far & ~occ, gcm)
            nk, nf = sum(v == 100 for v in kv), sum(v == 100 for v in fv)
            res["global_applied"] = {"keepout_tested": len(kv), "keepout_lethal": nk, "free_tested": len(fv), "free_lethal": nf}
            chk("전역 costmap 에 keepout 반영", kv and nk == len(kv) and nf == 0,
                f"keepout 칸 {nk}/{len(kv)} lethal, 대조 free 칸 {nf}/{len(fv)} lethal")
            for sid, (x, y) in (("CELL_1", (0.16, -0.50)), ("CELL_2", (0.16, 0.50))):
                c, r = int((x - mk["ox"]) / mk["res"]), int((y - mk["oy"]) / mk["res"])
                if kmask[r, c]:
                    v = cm_val(gcm, x, y)
                    chk(f"전역 {sid} 파레트 자리 lethal", v == 100, f"값 {v}")
        if lcm is None:
            chk("지역 costmap 받음", False, "local_costmap/costmap 없음")
        else:
            kv = sample(inner & far & ~occ, lcm, 2000)
            res["local_applied"] = {"keepout_cells_in_window_tested": len(kv), "lethal": sum(v == 100 for v in kv)}
            chk("지역 costmap 에 마스크 없음", sum(v == 100 for v in kv) == 0,
                f"창 안 keepout(지도 free·장애물 0.5 m 밖) 칸 {len(kv)}개 중 lethal {sum(v == 100 for v in kv)}"
                + (" — 창 안에 시험할 칸 없음, 파라미터·구독자 근거만" if not kv else ""))
    node.destroy_node()
    rclpy.shutdown()
    res["fail"] = [c["check"] for c in res["checks"] if not c["ok"]]
    Path(a.json).parent.mkdir(parents=True, exist_ok=True)
    Path(a.json).write_text(json.dumps(res, ensure_ascii=False, indent=1, default=str))
    print("RESULT", "OK" if not res["fail"] else f"FAIL {len(res['fail'])}: {', '.join(res['fail'])}")
    return 0 if not res["fail"] else 1


def cmd_align(a):
    import numpy as np
    import cv2
    m = _load_mask(a.map)
    img = np.frombuffer(m["pix"], np.uint8).reshape(m["h"], m["w"])[::-1]     # 행 0 = y 원점
    my = yaml.safe_load(Path(a.map).read_text())
    occ_t, free_t, neg = my.get("occupied_thresh", 0.65), my.get("free_thresh", 0.25), my.get("negate", 0)
    p = (img.astype(float) / 255.0) if neg else (255 - img.astype(float)) / 255.0
    occ, free = p > occ_t, p < free_t
    dist = cv2.distanceTransform(np.where(occ, 0, 255).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * m["res"]
    mask = _load_mask(a.mask) if a.mask else None
    if mask is not None and (mask["w"], mask["h"], mask["res"], round(mask["ox"], 4), round(mask["oy"], 4)) != \
            (m["w"], m["h"], m["res"], round(m["ox"], 4), round(m["oy"], 4)):
        print("FAIL 마스크 격자 ≠ 지도 격자")
        return 1
    gt, g = _graph()

    def cell(x, y):
        c, r = int((x - m["ox"]) / m["res"]), int((y - m["oy"]) / m["res"])
        return (r, c) if 0 <= c < m["w"] and 0 <= r < m["h"] else None

    def look(x, y):
        rc = cell(x, y)
        if rc is None:
            return "OUT", 0.0
        st = "occupied" if occ[rc] else ("free" if free[rc] else "unknown")
        return st, max(0.0, float(dist[rc]) - m["res"] / 2)
    rows, bad = [], []
    pts = {n: (v.x, v.y) for n, v in g.nodes.items()} | dict(VERIFY_WP)
    for n, (x, y) in sorted(pts.items()):
        st, d = look(x, y)
        need = 0.265 if (n.startswith(gt.TURN_PREFIXES) or n in VERIFY_WP) else 0.165
        slot = n in g.nodes and g.nodes[n].slot
        ko = _in_keepout(mask, (x, y)) if mask else None
        ok = st == "free" and (slot or d >= need) and not ko
        rows.append({"node": n, "kind": "verify_only" if n in VERIFY_WP else "graph", "cell": st, "clear_m": round(d, 3),
                     "need_m": need, "keepout": ko, "ok": ok or slot})
        if not ok and not slot:
            bad.append(n)
    segs = [(e.start, e.end) for e in g.edges.values() if not e.docking and not g.nodes[e.end].slot and not g.nodes[e.start].slot]
    vt = TOUR[-1:] + VERIFY_TOUR
    segs += [p for p in zip(vt, vt[1:])]
    erows = []
    for s_, t_ in sorted(set(tuple(sorted(p)) for p in segs)):
        (ax, ay), (bx, by) = pts[s_], pts[t_]
        n_ = max(2, int(math.hypot(bx - ax, by - ay) / (m["res"] / 2)))
        samp = [(ax + u / n_ * (bx - ax), ay + u / n_ * (by - ay)) for u in range(n_ + 1)]
        looks = [look(*q) for q in samp]
        k = min(range(len(looks)), key=lambda i: looks[i][1])
        nonfree = sum(st != "free" for st, _ in looks)
        ko = sum(_in_keepout(mask, q) for q in samp) if mask else None
        ok = nonfree == 0 and looks[k][1] >= 0.165 and not ko
        erows.append({"edge": f"{s_}–{t_}", "min_clear_m": round(looks[k][1], 3), "where": [round(v, 2) for v in samp[k]],
                      "nonfree_samples": nonfree, "keepout_samples": ko, "ok": ok})
        if not ok:
            bad.append(f"{s_}–{t_}")
    for r in rows:
        print(f"  {r['node']:14} {r['kind']:11} {r['cell']:8} 여유 {r['clear_m']:.3f} (필요 {r['need_m']})  keepout {r['keepout']}  "
              f"{'OK' if r['ok'] else 'FAIL'}")
    for r in erows:
        print(f"  {r['edge']:26} 최소 {r['min_clear_m']:.3f} @ {r['where']}  free 아님 {r['nonfree_samples']}  "
              f"keepout {r['keepout_samples']}  {'OK' if r['ok'] else 'FAIL'}")
    out = {"map": str(Path(a.map).resolve()), "mask": a.mask or None, "nodes": rows, "edges": erows, "fail": bad,
           "note": "셀 직선(x 0.16)은 빈 반폭 0.165 기준. 든 0.255 는 check 의 KNOWN COSTMAP_RAIL"}
    Path(a.json).parent.mkdir(parents=True, exist_ok=True)
    Path(a.json).write_text(json.dumps(out, ensure_ascii=False, indent=1))
    print("RESULT", "OK" if not bad else f"FAIL {len(bad)}: {', '.join(bad)}")
    return 0 if not bad else 1


def _dist_seg(p, a, b):
    ax, ay, bx, by = *a, *b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy or 1e-12
    t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def _load_mask(path):
    y = yaml.safe_load(Path(path).read_text())
    img = Path(path).parent / y["image"]
    data = img.read_bytes()
    parts, i = [], 0
    while len(parts) < 4:   # P5 헤더(주석 건너뜀)
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b"#":
            while data[i:i + 1] != b"\n":
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        parts.append(data[i:j])
        i = j
    w, h = int(parts[1]), int(parts[2])
    pix = data[i + 1:i + 1 + w * h]
    return {"w": w, "h": h, "res": y["resolution"], "ox": y["origin"][0], "oy": y["origin"][1], "pix": pix,
            "negate": y.get("negate", 0)}


def _in_keepout(m, p):
    c, r = int((p[0] - m["ox"]) / m["res"]), int((p[1] - m["oy"]) / m["res"])
    if not (0 <= c < m["w"] and 0 <= r < m["h"]):
        return False
    v = m["pix"][(m["h"] - 1 - r) * m["w"] + c]
    return (v == 0) if not m["negate"] else (v == 255)


# ---------------------------------------------------------------- eval
def cmd_eval(a):
    import csv
    rows = list(csv.DictReader(open(a.csv)))
    goals = tour_goals()
    res, fails = [], 0
    for i, r in enumerate(rows):
        def f(k):
            try:
                return float(r[k])
            except (TypeError, ValueError, KeyError):
                return None
        lo, la, yw = f("tf_long_mm"), f("tf_lat_mm"), f("tf_yaw_deg")
        name = goals[i % len(goals)][3] if len(rows) % len(goals) == 0 else "?"   # b_nav_trials 를 goals 순서로 돌렸을 때
        if None in (lo, la, yw):
            ok, err_m = False, None
        else:
            err_m = math.hypot(lo, la) / 1000
            ok = r.get("status") == "SUCCEEDED" and err_m <= TOL_POS_M and abs(yw) <= TOL_YAW_DEG
        fails += not ok
        res.append({"i": i, "node": name, "status": r.get("status"), "tf_err_m": None if err_m is None else round(err_m, 4),
                    "tf_yaw_deg": yw, "goal_long_mm": f("goal_long_mm"), "goal_lat_mm": f("goal_lat_mm"),
                    "goal_yaw_deg": f("goal_yaw_deg"), "ok": ok})
        print(f"  {i:3} {name:14} {r.get('status', ''):10} TF오차 {res[-1]['tf_err_m']} m {yw}°  "
              f"도착 {f('goal_long_mm')}/{f('goal_lat_mm')} mm {f('goal_yaw_deg')}°  {'OK' if ok else 'FAIL'}")
    Path(a.json).parent.mkdir(parents=True, exist_ok=True)
    Path(a.json).write_text(json.dumps({"tol_m": TOL_POS_M, "tol_deg": TOL_YAW_DEG, "rows": res}, ensure_ascii=False, indent=1))
    print(f"기준 TF(map→base_link) − Gazebo 정답 ≤ {TOL_POS_M} m · {TOL_YAW_DEG}°, 상태 SUCCEEDED")
    print("RESULT", "OK" if not fails and rows else f"FAIL {fails}/{len(rows)}")
    return 0 if not fails and rows else 1


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("check")
    p.add_argument("--out", default=str(OUT / "static"))
    p = sub.add_parser("world")
    p.add_argument("--out", default=str(OUT / "world" / "sort_warehouse_racks_nav2.sdf"))
    p = sub.add_parser("params")
    p.add_argument("--mask", default="", help="keepout 마스크 .yaml (builder3). 비우면 필터 없이")
    p.add_argument("--ns", default="amr1")
    p.add_argument("--out", default=str(OUT / "params"))
    p.add_argument("--amcl-map-comp", default="", help="이 지도 yaml 로 AMCL 전용 반 칸 보정 사본을 만들어 /<ns>/amcl_map 으로 연결")
    p.add_argument("--precise-stopped", action="store_true", help="precise_goal_checker → StoppedGoalChecker(격리 사본)")
    p.add_argument("--amcl-profile", default="", help="AMCL 값 덮어쓰기 yaml(격리 후보만, 예: amcl_profile_v1.yaml)")
    p = sub.add_parser("goals")
    p.add_argument("--precise", action="store_true", help="접근점(PRE_*) 목표만 정밀 BT")
    p.add_argument("--list", action="store_true", help="표로")
    p.add_argument("--tour", default="full", help="분리 시험 경로(TOURS)")
    p = sub.add_parser("gate")
    p.add_argument("--map", required=True)
    p.add_argument("--mask", default="")
    p.add_argument("--ns", default="amr1")
    p.add_argument("--lidar-z", type=float, default=0.06)
    p.add_argument("--amcl-map", default="", help="AMCL 전용 보정 지도 yaml(있으면 구독 분리 검사)")
    p.add_argument("--map-id", default=MAP_ID)
    p.add_argument("--json", default=str(OUT / "gate.json"))
    p = sub.add_parser("align")
    p.add_argument("--map", required=True)
    p.add_argument("--mask", default="")
    p.add_argument("--json", default=str(OUT / "align.json"))
    p = sub.add_parser("plan")
    p.add_argument("--ns", default="amr1")
    p.add_argument("--mask", default="")
    p.add_argument("--wait", type=float, default=30.0)
    p.add_argument("--max-ratio", type=float, default=1.25, help="경로/직선 길이 비 상한(넘으면 DETOUR)")
    p.add_argument("--json", default=str(OUT / "plan.json"))
    p = sub.add_parser("eval")
    p.add_argument("--csv", required=True)
    p.add_argument("--json", default=str(OUT / "eval.json"))
    a = ap.parse_args(argv)
    return {"check": cmd_check, "world": cmd_world, "params": cmd_params, "goals": cmd_goals, "align": cmd_align, "gate": cmd_gate,
            "plan": cmd_plan, "eval": cmd_eval}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
