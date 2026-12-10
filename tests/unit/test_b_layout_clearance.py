"""B 통로 폭 점검(`scripts/b_layout_clearance.py`) — 작은 합성 월드와 실제 강의실 월드로."""
import importlib.util
import math
import tempfile
import unittest
from unittest import mock
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

_ROOT = Path(__file__).resolve().parents[2]
_SPEC = importlib.util.spec_from_file_location("b_layout_clearance", _ROOT / "scripts" / "b_layout_clearance.py")
lc = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(lc)

# 길이 4 m 복도: 벽 두 개가 y = ±0.40 (안쪽 면 ±0.375), 높이 0~0.3. 공중 상자(z 0.5)는 라이다 평면에 안 걸림.
WORLD = """<?xml version="1.0"?><sdf version="1.9"><world name="t">
  <model name="wall_a"><static>true</static><pose>0 0.40 0.15 0 0 0</pose><link name="l">
    <visual name="v"><geometry><box><size>4 0.05 0.3</size></box></geometry></visual>
    <collision name="c"><geometry><box><size>4 0.05 0.3</size></box></geometry></collision></link></model>
  <model name="wall_b"><static>true</static><pose>0 -0.40 0 0 0 0</pose><link name="l"><pose>0 0 0.15 0 0 0</pose>
    <visual name="v"><geometry><box><size>4 0.05 0.3</size></box></geometry></visual></link></model>
  <model name="shelf"><static>true</static><pose>0 0 0.5 0 0 0</pose><link name="l">
    <visual name="v"><geometry><box><size>0.5 0.5 0.1</size></box></geometry></visual></link></model>
</world></sdf>"""


class SliceTest(unittest.TestCase):
    def test_box_slice_is_its_footprint(self):
        poly = lc.slice_convex(*lc.box_solid([0.4, 0.2, 0.3], lc.pose_T("1 2 0.15 0 0 0.5")), 0.08)
        self.assertIsNotNone(poly)
        c = poly.mean(axis=0)
        self.assertAlmostEqual(c[0], 1.0, places=6)
        self.assertAlmostEqual(c[1], 2.0, places=6)
        self.assertIsNone(lc.slice_convex(*lc.box_solid([1, 1, 0.1], lc.pose_T("0 0 0.5 0 0 0")), 0.08))

    def test_mesh_triangle_crossing_plane_gives_segment(self):
        tri = np.array([[[0, 0, 0], [1, 0, 0.2], [0, 1, 0.2]]], float)
        segs = lc.slice_mesh(tri, np.eye(4), np.ones(3), 0.1)
        self.assertEqual(len(segs), 1)
        for p in segs[0]:
            self.assertAlmostEqual(sum(p), 0.5, places=6)    # z = 0.2·(x + y) = 0.1

    def test_required_clearances(self):
        straight, turn = lc.required()
        self.assertAlmostEqual(straight["빈"], 0.15 + lc.PADDING)
        self.assertAlmostEqual(straight["든"], 0.24 + lc.PADDING)
        self.assertAlmostEqual(turn["든"], math.hypot(0.24, 0.24) + lc.PADDING)


class CorridorTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.world = Path(self.tmp.name) / "w.sdf"
        self.world.write_text(WORLD)
        self.bounds = (-2.5, -1.0, 2.5, 1.0)

    def tearDown(self):
        self.tmp.cleanup()

    def test_corridor_fits_empty_and_carrying(self):
        grid, names = lc.occupancy(self.world, 0.08, "visual", self.bounds)
        self.assertEqual(names, ["wall_a", "wall_b"])            # 공중 상자 shelf는 안 걸림
        nodes = {"A": (-1.5, 0.0), "B": (1.5, 0.0)}
        rows, _, _ = lc.analyse(grid, self.bounds, nodes, edges=[("A", "B")])
        r = rows[0]
        # 안쪽 면까지 0.375 m, 격자 오차 ±0.05 안
        self.assertAlmostEqual(r["min_clear_m"], 0.375, delta=0.05)
        self.assertEqual(r["empty"], "OK")
        self.assertEqual(r["carry"], "OK")

    def test_collision_only_sees_collision_elements(self):
        _, names = lc.occupancy(self.world, 0.08, "collision", self.bounds)
        self.assertEqual(names, ["wall_a"])


class Issue307Test(unittest.TestCase):
    """#307: 장애물이 빠져 여유가 말없이 넓어지는 경로들."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def world(self, body):
        w = self.dir / "w.sdf"
        w.write_text(f'<?xml version="1.0"?><sdf version="1.9"><world name="t">{body}</world></sdf>')
        return w

    def test_float32_top_at_slice_height_is_kept(self):
        # 윗면 z = float32(0.08) = 0.0799999982 — 예전에는 da·db < 0도 da == 0도 아니라 빠짐
        z = float(np.float32(0.08))
        tri = np.array([[[0, 0, 0], [1, 0, z], [0, 1, z]]], float)
        self.assertEqual(len(lc.slice_mesh(tri, np.eye(4), np.ones(3), 0.08)), 1)

    def test_mesh_section_is_filled(self):
        # 가운데가 막힌 정사각 고리 단면(속 빈 테두리만 그리면 안쪽이 빈 칸이 됨)
        segs = [((-0.5, -0.5), (0.5, -0.5)), ((0.5, -0.5), (0.5, 0.5)), ((0.5, 0.5), (-0.5, 0.5)), ((-0.5, 0.5), (-0.5, -0.5))]
        grid = lc.fill_closed(segs, (41, 41), lambda p: [int(round((p[0] + 1) / lc.RES)), int(round((p[1] + 1) / lc.RES))])
        self.assertEqual(grid[20, 20], 255)        # 가운데 (0, 0)
        self.assertEqual(grid[2, 2], 0)            # 바깥 (−0.9, −0.9)

    def test_unreadable_shape_warns_and_marks_unchecked(self):
        w = self.world('<model name="ball"><static>true</static><link name="l"><pose>0 0 0.08 0 0 0</pose>'
                       '<visual name="v"><geometry><sphere><radius>0.1</radius></sphere></geometry></visual></link></model>'
                       '<model name="deco"><static>true</static><link name="l"><visual name="v"><geometry>'
                       '<mesh><uri>model://no_such_model/meshes/x.dae</uri></mesh></geometry></visual></link></model>'
                       '<include><uri>model://no_such_model</uri></include>')
        warnings = []
        grid, names = lc.occupancy(w, 0.08, "visual", (-1, -1, 1, 1), warnings)
        self.assertEqual(names, [])
        self.assertEqual(len(warnings), 3)
        rows, turns, _ = lc.analyse(grid, (-1, -1, 1, 1), {"A": (-0.5, 0), "B": (0.5, 0)}, edges=[("A", "B")],
                                    unchecked=True)
        self.assertEqual(rows[0]["empty"], lc.UNCHECKED)
        self.assertEqual(lc.judge(0.0, 0.2, unchecked=True), "막힘")     # 좁다는 판정은 그대로

    def test_include_without_pose_keeps_model_pose(self):
        mdir = self.dir / "_b_test_pose_model"     # 임시 모델 폴더를 model:// 뿌리로
        mdir.mkdir()
        self.enterContext(mock.patch.object(lc, "MODELS", self.dir))
        (mdir / "model.config").write_text("<model><sdf>other.sdf</sdf></model>")    # model.sdf 아닌 이름
        (mdir / "other.sdf").write_text(
            '<sdf version="1.9"><model name="m"><pose>0.5 0 0 0 0 0</pose><link name="l"><visual name="v">'
            '<geometry><box><size>0.1 0.1 0.2</size></box></geometry></visual></link></model></sdf>')
        s = lc.Slicer(0.08, "visual")
        s.include(ET.fromstring("<include><uri>model://_b_test_pose_model</uri></include>"), np.eye(4))
        self.assertAlmostEqual(s.polys[0].mean(axis=0)[0], 0.5, places=6)          # 모델 pose 유지
        s = lc.Slicer(0.08, "visual")
        s.include(ET.fromstring("<include><uri>model://_b_test_pose_model</uri><pose>2 0 0 0 0 0</pose></include>"),
                  np.eye(4))
        self.assertAlmostEqual(s.polys[0].mean(axis=0)[0], 2.0, places=6)          # include pose가 대신함
        self.assertEqual(s.skipped, [])

    def test_pose_degrees_and_relative_to(self):
        el = ET.fromstring('<link><pose degrees="true">0 0 0 0 0 90</pose></link>')
        self.assertAlmostEqual(lc.child_pose(el)[1, 0], 1.0, places=6)            # 90° → x축이 +y
        warn = []
        lc.child_pose(ET.fromstring('<link name="l"><pose relative_to="x">0 0 0 0 0 0</pose></link>'), warn)
        self.assertEqual(len(warn), 1)

    def test_cylinder_polygon_covers_circle(self):
        poly = lc.slice_convex(*lc.cyl_solid(0.1, 0.2, np.eye(4)), 0.0)
        # 외접 16각형: 변의 가운데(가장 가까운 곳)까지 거리가 반지름 이상
        mids = (poly + np.roll(poly, 1, axis=0)) / 2
        self.assertGreaterEqual(np.linalg.norm(mids, axis=1).min(), 0.1 - 1e-9)

    def test_empty_walls_in_layout(self):
        y = self.dir / "layout.yaml"
        y.write_text("walls:\nslots:\n")
        nodes, bounds = lc.load_nodes(y)
        self.assertEqual(nodes, {})
        self.assertEqual(bounds, (-9, -7, 3, 7))


class ClassroomTest(unittest.TestCase):
    """실제 강의실 월드·D layout.yaml — 셀 진입로는 파레트를 들면 경계(벨트 프레임 레일 x 0.42)."""

    def test_cell_route_is_tight_when_carrying(self):
        world = _ROOT / "simulation" / "worlds" / "sort_classroom.sdf"
        layout = _ROOT / "config" / "logistics" / "layout.yaml"
        if not world.exists() or not layout.exists():
            self.skipTest("강의실 월드 또는 layout 없음")
        nodes, bounds = lc.load_nodes(layout)
        grid, _ = lc.occupancy(world, lc.LIDAR_Z, "visual", bounds)     # 실제 라이다 평면(B-19 뒤 0.06)
        rows, turns, _ = lc.analyse(grid, bounds, nodes)
        by = {r["edge"]: r for r in rows}
        self.assertEqual(by["TP_CELL_1→PRE_CELL_1"]["empty"], "OK")
        self.assertNotEqual(by["TP_CELL_1→PRE_CELL_1"]["carry"], "OK")
        self.assertEqual(by["AISLE_R_B→AISLE_M_B"]["carry"], "OK")
        self.assertTrue(all(t["carry"] == "OK" for t in turns))
        # 벨트 프레임 레일(높이 0.036~0.096)은 라이다 0.04·0.06에도 걸려 셀 진입로 여유는 0.08 때와 같음
        self.assertAlmostEqual(by["TP_CELL_1→PRE_CELL_1"]["min_clear_m"], 0.225, places=3)

    def test_lidar_plane_matches_robot_model(self):
        # 기본 자르는 높이 = 로봇 모델 lidar 센서 pose z (A가 바꾸면 이 시험이 알려 줌)
        sdf = (_ROOT / "simulation" / "models" / "amr_lowdeck" / "model.sdf").read_text()
        sensor = ET.fromstring(sdf).find(".//sensor[@name='lidar']")
        self.assertAlmostEqual(float(sensor.findtext("pose").split()[2]), lc.LIDAR_Z)


if __name__ == "__main__":
    unittest.main()
