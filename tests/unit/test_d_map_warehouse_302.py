"""scripts/d_map_warehouse.py 이슈 #302 회귀 시험 (지도·좌표 기능 D). Gazebo·ROS 없이 순수 함수만 봄."""
from __future__ import annotations

import importlib.util
import math
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts" / "d_map_warehouse.py"
WORLDS = ROOT / "simulation" / "worlds"


def load():
    spec = importlib.util.spec_from_file_location("d_map_warehouse_302_under_test", SCRIPT)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


D = load()

MAP_YAML = ("image: a.pgm\nmode: trinary\nresolution: 0.050\norigin: [-5.1, -7.634, 0.0]\nnegate: 0\n"
            "occupied_thresh: 0.65\nfree_thresh: 0.196\n")


class StartAndRoute(unittest.TestCase):
    """#1: 시작 자세·경로를 layout.yaml 에서 읽음."""

    def test_start_from_layout(self):
        _, start, _ = D.load_layout()
        self.assertEqual(D.START, start)
        self.assertEqual(D.START, (-2.975, 1.65, 0.0))

    def test_route_go_points_are_layout_or_mapping_nodes(self):
        known = {**D._NODES, **D.MAP_ONLY, "START": D.START[:2]}
        for step in D.ROUTE:
            if step[0] == "go":
                self.assertEqual(known[step[3]], (step[1], step[2]))


class ShiftOrigin(unittest.TestCase):
    """#3: origin 을 못 찾거나 못 바꾸면 실패."""

    def write(self, text):
        d = Path(tempfile.mkdtemp())
        p = d / "m.yaml"
        p.write_text(text)
        return p

    def test_shifts_top_level_origin(self):
        p = self.write(MAP_YAML)
        before, after = D.shift_origin(p, -2.975, 1.65)
        self.assertEqual(before, [-5.1, -7.634, 0.0])
        self.assertEqual(after, [-8.075, -5.984, 0.0])
        self.assertIn("origin: [-8.075, -5.984, 0.0]", p.read_text())

    def test_indented_origin_is_failure(self):
        text = "image: a.pgm\nresolution: 0.05\n  origin: [-1.0, -2.0, 0.0]\n"
        p = self.write(text)
        with self.assertRaises(ValueError):
            D.shift_origin(p, -1.3, 0.0)
        self.assertEqual(p.read_text(), text)  # 건드리지 않음

    def test_missing_origin_is_failure(self):
        p = self.write("image: a.pgm\nresolution: 0.05\n")
        with self.assertRaises(ValueError):
            D.shift_origin(p, -1.3, 0.0)

    def test_unreadable_origin_is_failure(self):
        for bad in ("origin: -1.0, -2.0\n", "origin: [-1.0, x, 0.0]\n", "origin: [-1.0, -2.0]\n"):
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    D.shift_origin(self.write("image: a.pgm\n" + bad), -1.3, 0.0)

    def test_two_origins_is_failure(self):
        with self.assertRaises(ValueError):
            D.shift_origin(self.write(MAP_YAML + "origin: [0, 0, 0]\n"), -1.3, 0.0)


class MapPaths(unittest.TestCase):
    """#4: --out 이름에 점이 있어도 map_saver 가 쓰는 파일을 찾음."""

    def test_dotted_name(self):
        pgm, yml = D.map_paths(Path("/x/sort_classroom_v0.1"))
        self.assertEqual(yml, Path("/x/sort_classroom_v0.1.yaml"))
        self.assertEqual(pgm, Path("/x/sort_classroom_v0.1.pgm"))

    def test_plain_name(self):
        self.assertEqual(D.map_paths("/x/sort_classroom_v0")[1], Path("/x/sort_classroom_v0.yaml"))


class RunDefaults(unittest.TestCase):
    """#2: world 이름은 SDF 에서, 있는 지도는 덮어쓰지 않음."""

    def test_world_name_from_sdf(self):
        self.assertEqual(D.resolve_world_name(WORLDS / "sort_classroom.sdf"), "sort_cell")
        self.assertEqual(D.resolve_world_name(WORLDS / "sort_warehouse.sdf"), "sort_warehouse")

    def test_world_name_given_must_match(self):
        self.assertEqual(D.resolve_world_name(WORLDS / "sort_classroom.sdf", "sort_cell"), "sort_cell")
        with self.assertRaises(ValueError):
            D.resolve_world_name(WORLDS / "sort_classroom.sdf", "sort_warehouse")

    def test_existing_map_refused_without_force(self):
        d = Path(tempfile.mkdtemp())
        out = d / "m"
        self.assertEqual(D.check_out(out), [])
        (d / "m.yaml").write_text(MAP_YAML)
        with self.assertRaises(ValueError):
            D.check_out(out)
        self.assertEqual(D.check_out(out, force=True), [str(d / "m.yaml")])

    def test_committed_maps_refused_by_default(self):
        for name in ("sort_warehouse_v0", "sort_classroom_v0"):
            out = ROOT / "config" / "logistics" / "map" / name
            if Path(str(out) + ".yaml").exists():
                with self.subTest(name=name), self.assertRaises(ValueError):
                    D.check_out(out)

    def test_parser_defaults(self):
        import sys
        old = sys.argv
        try:
            sys.argv = ["d_map_warehouse.py", "run", "--log-dir", "/tmp/x"]
            captured = {}
            orig_run = D.run
            D.run = lambda a: captured.setdefault("a", a) and 0
            try:
                with self.assertRaises(SystemExit):
                    D.main()
            finally:
                D.run = orig_run
        finally:
            sys.argv = old
        a = captured["a"]
        self.assertIsNone(a.world_name)
        self.assertFalse(a.force)
        self.assertTrue(a.world.endswith("sort_classroom.sdf"))


class RunRoute(unittest.TestCase):
    """#5: 첫 시간 초과에서 멈춤."""

    def test_stops_at_first_failure(self):
        done = []

        def step(s):
            done.append(s)
            return s != "b"
        msgs = []
        self.assertFalse(D.run_route(["a", "b", "c", "d"], step, report=msgs.append))
        self.assertEqual(done, ["a", "b"])
        self.assertEqual(len(msgs), 1)

    def test_all_ok(self):
        self.assertTrue(D.run_route(["a", "b"], lambda s: True, report=lambda m: None))


class OdomToWorld(unittest.TestCase):
    """#6: odom → world 에 시작 yaw 회전."""

    def test_yaw_zero_is_translation(self):
        x, y, yaw = D.odom_to_world((-2.975, 1.65, 0.0), 1.0, 0.5, 0.2)
        self.assertAlmostEqual(x, -1.975)
        self.assertAlmostEqual(y, 2.15)
        self.assertAlmostEqual(yaw, 0.2)

    def test_rotated_start(self):
        x, y, yaw = D.odom_to_world((1.0, 2.0, math.pi / 2), 1.0, 0.0, math.pi)
        self.assertAlmostEqual(x, 1.0)
        self.assertAlmostEqual(y, 3.0)
        self.assertAlmostEqual(abs(yaw), math.pi / 2)
        self.assertLess(yaw, 0)


# ---------- reviewer 반영 (2026-12-03) ----------
class FakePopen:
    """run() 이 부르는 프로세스를 흉내 냄. rc 는 명령 종류로 정함."""
    calls = []
    rc = {"drive": 0, "map_saver": 0, "lifecycle": 0}
    saver_yaml = MAP_YAML

    def __init__(self, cmd, **kw):
        self.cmd = list(cmd)
        self.pid = 4242
        FakePopen.calls.append(self.cmd)
        if "map_saver_cli" in self.cmd:
            out = self.cmd[self.cmd.index("-f") + 1]
            Path(out + ".yaml").write_text(FakePopen.saver_yaml)
            Path(out + ".pgm").write_bytes(b"P5\n1 1\n255\n\xfe")

    def kind(self):
        if "map_saver_cli" in self.cmd:
            return "map_saver"
        if "drive" in self.cmd:
            return "drive"
        if "lifecycle" in self.cmd:
            return "lifecycle"
        return "long"

    def wait(self, timeout=None):
        return FakePopen.rc.get(self.kind(), 0)

    def poll(self):
        return 0


class RunExitCodes(unittest.TestCase):
    """run() 의 종료 코드: 1 주행 실패(지도 저장 안 함), 5 Gazebo 전 거부, 6 원점 이동 실패."""

    def setUp(self):
        from types import SimpleNamespace
        from unittest import mock
        self.dir = Path(tempfile.mkdtemp())
        FakePopen.calls = []
        FakePopen.rc = {"drive": 0, "map_saver": 0, "lifecycle": 0}
        FakePopen.saver_yaml = MAP_YAML
        self.args = SimpleNamespace(world=str(WORLDS / "sort_classroom.sdf"), world_name=None, out=str(self.dir / "m"),
                                    force=False, log_dir=str(self.dir / "log"), wait_s=0, settle_s=0,
                                    drive_timeout_s=5, slam_set=None, domain_id=99)
        self.patches = [mock.patch.object(D.subprocess, "Popen", FakePopen),
                        mock.patch.object(D.time, "sleep", lambda s: None),
                        mock.patch.object(D.os, "killpg", lambda pid, sig: None)]
        for pt in self.patches:
            pt.start()

    def tearDown(self):
        for pt in self.patches:
            pt.stop()

    def saver_called(self):
        return any("map_saver_cli" in c for c in FakePopen.calls)

    def test_ok(self):
        self.assertEqual(D.run(self.args), 0)
        self.assertIn("origin: [-8.075, -5.984, 0.0]", (self.dir / "m.yaml").read_text())

    def test_drive_failure_rc1_no_save(self):
        FakePopen.rc["drive"] = 1
        self.assertEqual(D.run(self.args), 1)
        self.assertFalse(self.saver_called())
        self.assertFalse((self.dir / "m.yaml").exists())

    def test_refuse_before_gazebo_rc5(self):
        (self.dir / "m.yaml").write_text(MAP_YAML)
        self.assertEqual(D.run(self.args), 5)
        self.assertEqual(FakePopen.calls, [])
        self.args.world_name = "sort_warehouse"
        self.args.force = True
        self.assertEqual(D.run(self.args), 5)
        self.assertEqual(FakePopen.calls, [])

    def test_shift_origin_error_rc6(self):
        FakePopen.saver_yaml = "image: m.pgm\nresolution: 0.05\n  origin: [-1.0, -2.0, 0.0]\n"
        self.assertEqual(D.run(self.args), 6)
        self.assertTrue(self.saver_called())


def synthetic_map(res, face_x, rows_hit, n_rows=40, free=-1):
    """x = face_x 에 세로 면이 있는 가짜 지도. rows_hit 개 칸줄에만 점유 칸."""
    import numpy as np
    w = int(round(2.0 / res))
    meta = {"resolution": res, "origin": [-1.0, 0.0, 0.0], "occupied_thresh": 0.65, "free_thresh": 0.196}
    occ = np.zeros((n_rows, w), dtype=bool)
    col = int((face_x - (-1.0)) // res)  # 면을 담는 칸
    for r in range(rows_hit):
        occ[r, col] = True
        occ[r, col + (1 if free < 0 else -1)] = True  # 벽 두께
    span = (0.0, n_rows * res)
    return meta, occ, span


class FaceEstimate(unittest.TestCase):
    """면 읽기: 칸 가운데(치우침 없음, 오차 ±res/2), 최소 줄 수·비율."""

    def test_reads_cell_containing_face(self):
        for res in (0.05, 0.025):
            for face_x in (0.30, 0.312, 0.324):
                meta, occ, span = synthetic_map(res, face_x, rows_hit=40)
                v, n, n_all = D.face_estimate(meta, occ, "x", face_x, -1, span)
                with self.subTest(res=res, face_x=face_x):
                    self.assertLessEqual(abs(v - face_x), res / 2 + 1e-9)
                    self.assertEqual((n, n_all), (40, 40))

    def test_free_side_first_hit(self):
        meta, occ, span = synthetic_map(0.05, 0.30, rows_hit=40, free=+1)
        v, _, _ = D.face_estimate(meta, occ, "x", 0.30, +1, span)
        self.assertLessEqual(abs(v - 0.30), 0.025 + 1e-9)

    def test_too_few_lines_is_unreadable(self):
        meta, occ, span = synthetic_map(0.05, 0.30, rows_hit=D.MIN_LINES - 1)
        self.assertIsNone(D.face_estimate(meta, occ, "x", 0.30, -1, span)[0])

    def test_low_ratio_is_unreadable(self):
        meta, occ, span = synthetic_map(0.05, 0.30, rows_hit=15, n_rows=40)  # 15/40 < 50 %
        self.assertIsNone(D.face_estimate(meta, occ, "x", 0.30, -1, span)[0])
        meta, occ, span = synthetic_map(0.05, 0.30, rows_hit=20, n_rows=40)
        self.assertIsNotNone(D.face_estimate(meta, occ, "x", 0.30, -1, span)[0])

    def test_judge_unreadable_corner_fails(self):
        import numpy as np
        meta = {"resolution": 0.05, "origin": [-9.0, -7.0, 0.0]}
        occ = np.zeros((280, 240), dtype=bool)
        _, rows, ok = D.judge_map(meta, occ)
        self.assertFalse(ok)
        self.assertTrue(all(r["dist"] is None for r in rows))


class PgmToGrid(unittest.TestCase):
    def test_trinary_and_row_order(self):
        import numpy as np
        meta = {"occupied_thresh": 0.65, "free_thresh": 0.196, "negate": 0}
        img = np.array([[0, 254], [205, 254]], dtype=np.uint8)  # 위 줄: 점유·빈, 아래 줄: 모름·빈
        self.assertEqual(D.pgm_to_grid(meta, img).tolist(), [-1, 0, 100, 0])


class MappingPointSymmetry(unittest.TestCase):
    """오른쪽 매핑 지점(−_Y_ML)은 책상 c1·c3 이 world y 에 대칭이라는 가정에 기댐 (reviewer 6)."""

    def test_desk_columns_symmetric(self):
        import xml.etree.ElementTree as ET
        w = ET.parse(WORLDS / "sort_classroom.sdf").getroot().find("world")
        pose = {m.get("name"): [float(v) for v in m.findtext("pose").split()] for m in w.findall("model")
                if m.get("name", "").startswith("desk_")}
        for r in range(1, 5):
            c1, c2, c3 = (pose[f"desk_r{r}_c{c}"] for c in (1, 2, 3))
            with self.subTest(row=r):
                self.assertAlmostEqual(c1[1], -c3[1])
                self.assertAlmostEqual(c2[1], 0.0)
        self.assertEqual(D.P["FRONT_R"], (D.FRONT_X, -D.P["FRONT_L"][1]))
        self.assertEqual(D.P["AISLE_MR_B"][1], -D.START[1])


class FacesMatchWorldSlice(unittest.TestCase):
    """§5.4 높이별 월드 면 값(FACES_BY_Z)이 그 높이에서 자른 월드 겉모양과 같은지, 기본 표가 로봇 라이다 높이를 따르는지."""

    def test_faces_height_follows_sensor_frames(self):
        import sys
        sys.path.insert(0, str(SCRIPT.parent))
        from amr_sdf import SENSOR_FRAMES
        z = {f: z for f, x, y, z in SENSOR_FRAMES}["lidar_link"]
        self.assertEqual(D.LIDAR_Z, z)
        self.assertIsNotNone(D.faces_for(D.LIDAR_Z), msg="로봇 라이다 높이가 바뀌면 그 높이 단면을 재서 FACES_BY_Z 에 넣음")
        self.assertIs(D.MODEL_FACES, D.faces_for(D.LIDAR_Z))
        self.assertAlmostEqual(D.FACES_Z, 0.04)          # FACES 는 0.04 m 표로 남김(0.04 m 판 지도 판정용)
        self.assertIs(D.faces_for(D.FACES_Z), D.FACES)

    def test_judge_default_table_is_model_height(self):
        """table 을 안 주면 로봇 라이다 높이의 표로 판정. 그 높이 표가 없으면 멈춤."""
        import numpy as np
        meta = {"resolution": 0.025, "origin": [-9.0, -7.0, 0.0]}
        occ = np.zeros((560, 480), bool)
        faces, rows, ok = D.judge_map(meta, occ)
        self.assertEqual([r["world"] for r in rows], [r["world"] for r in D.judge_map(meta, occ, table=D.MODEL_FACES)[1]])
        belt = [r for r in rows if r["name"].startswith("벨트")][0]
        self.assertEqual(belt["world"][1], D.MODEL_FACES["belt_up_end"][1])
        old = D.MODEL_FACES
        D.MODEL_FACES = None
        try:
            with self.assertRaises(ValueError):
                D.judge_map(meta, occ)
            self.assertEqual(len(D.judge_map(meta, occ, table=D.FACES)[1]), len(D.CORNERS))   # table 을 주면 됨
        finally:
            D.MODEL_FACES = old

    def test_faces_match_world_slice(self):
        import sys
        import xml.etree.ElementTree as ET
        try:
            import cv2
            import numpy as np
        except ImportError as e:  # pragma: no cover
            self.skipTest(f"cv2/numpy 없음: {e}")
        sys.path.insert(0, str(SCRIPT.parent))
        import b_layout_clearance as B
        res = 0.0025
        w = ET.parse(WORLDS / "sort_classroom.sdf").getroot().find("world")
        for z, table in D.FACES_BY_Z.items():
            self._check_height(B, w, z, table, res, cv2, np)

    def _check_height(self, B, w, z, table, res, cv2, np):
        s = B.Slicer(z, "visual")
        for m in w.findall("model"):
            s.model(m, np.eye(4), m.get("name"))
        for i in w.findall("include"):
            s.include(i, np.eye(4))
        for name, (axis, val, free, span) in table.items():
            got = []
            for a0, a1 in (span if isinstance(span, list) else [span]):
                if axis == "x":
                    x0, x1, y0, y1 = val - 0.15, val + 0.15, a0, a1
                else:
                    x0, x1, y0, y1 = a0, a1, val - 0.15, val + 0.15
                g = np.zeros((int(round((y1 - y0) / res)), int(round((x1 - x0) / res))), np.uint8)

                def px(p):
                    return [int(round((p[0] - x0) / res)), int(round((p[1] - y0) / res))]
                for poly in s.polys:
                    cv2.fillConvexPoly(g, cv2.convexHull(np.array([px(p) for p in poly], np.int32)), 255)
                for segs in s.meshes:
                    g |= B.fill_closed(segs, g.shape, px)
                lines = g > 0 if axis == "x" else (g > 0).T
                lo = x0 if axis == "x" else y0
                for row in lines:
                    idx = np.where(row)[0]
                    if idx.size:
                        got.append(lo + (idx.min() if free < 0 else idx.max() + 1) * res)
            with self.subTest(z=z, face=name):
                self.assertTrue(got, "단면에 면이 없음")
                self.assertAlmostEqual(float(np.median(got)), val, delta=0.004)


class CheckLidarHeight(unittest.TestCase):
    """check: 월드 면 값 높이(FACES_Z)·로봇 라이다(LIDAR_Z)·지도 머리 lidar_z 가 어긋나면 판정하지 않음(rc 2)."""

    def run_check(self, header_note):
        import contextlib
        import io
        from types import SimpleNamespace
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            head = "P5\n# CREATOR: test\n" + (f"# {header_note}\n" if header_note else "") + "4 4\n255\n"
            (d / "m.pgm").write_bytes(head.encode() + bytes([254]) * 16)
            (d / "m.yaml").write_text(MAP_YAML.replace("a.pgm", "m.pgm"))
            self.assertEqual(D.map_lidar_z(d / "m.yaml"),
                             None if not header_note or "lidar_z" not in header_note
                             else float(header_note.split("lidar_z=")[1].split()[0]))
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                rc = D.check(SimpleNamespace(map=str(d / "m.yaml"), tol=0.03))
            return rc, out.getvalue()

    def test_same_height_judged(self):
        rc, out = self.run_check(f"pose=odom rc=(0,0.0125) rec=x/rec.npz robot=amr_lowdeck lidar_z={D.FACES_Z:g}")
        self.assertEqual(rc, 1)                     # 빈 지도라 판정은 미달
        self.assertIn("RESULT FAIL\n", out)
        self.assertNotIn("미상", out)

    def test_other_height_not_judged(self):
        rc, out = self.run_check("pose=odom robot=amr_lowdeck lidar_z=0.08")
        self.assertEqual(rc, 2)
        self.assertIn("이 지도는 라이다 z=0.08 m 판", out)
        self.assertIn("RESULT NOT_JUDGED", out)
        self.assertNotIn("모서리", out)

    def test_unknown_height_judged_with_note(self):
        rc, out = self.run_check(None)
        self.assertEqual(rc, 1)
        self.assertIn("라이다 높이 미상", out)
        self.assertIn("RESULT FAIL (라이다 높이 미상)", out)

    def test_unknown_height_robot_unmeasured_not_judged(self):
        """머리에 높이가 없고 저장소 로봇 라이다가 잰 높이가 아니면 판정하지 않음."""
        old = D.LIDAR_Z
        D.LIDAR_Z = 0.05
        try:
            rc, out = self.run_check(None)
        finally:
            D.LIDAR_Z = old
        self.assertEqual(rc, 2)
        self.assertIn("RESULT NOT_JUDGED", out)

    def test_map_header_height_wins_over_robot(self):
        """지도 머리 lidar_z 가 저장소 로봇 라이다와 달라도 잰 높이면 그 높이 표로 판정(0.04·0.06 둘 다)."""
        for z in sorted(D.FACES_BY_Z):
            with self.subTest(header=z, robot=D.LIDAR_Z):
                rc, out = self.run_check(f"pose=odom robot=amr_lowdeck lidar_z={z:g}")
                self.assertEqual(rc, 1)                     # 빈 지도라 판정은 미달
                self.assertIn(f"월드 면 값: 라이다 높이 {z:g} m 단면", out)
                self.assertIn(f"저장소 로봇 라이다 {D.LIDAR_Z:g} m", out)
                self.assertIn("RESULT FAIL\n", out)
        self.assertTrue(any(abs(z - D.LIDAR_Z) > 1e-9 for z in D.FACES_BY_Z))   # 로봇과 다른 높이를 하나는 거침


class FacesByHeight(unittest.TestCase):
    def test_tables(self):
        self.assertIs(D.faces_for(0.04), D.FACES)
        t6 = D.faces_for(0.06)
        self.assertEqual(t6["belt_up_end"][1], -4.8025)
        self.assertEqual({k: v for k, v in t6.items() if k != "belt_up_end"},
                         {k: v for k, v in D.FACES.items() if k != "belt_up_end"})
        self.assertIsNone(D.faces_for(0.08))
        self.assertIsNone(D.faces_for(None))


# ---------- 12/4 라이다 높이를 바꾼 로봇 사본으로 기록 (scripts/d_map_odom_grid.py) ----------
def _load_grid():
    import sys
    sys.path.insert(0, str(SCRIPT.parent))
    spec = importlib.util.spec_from_file_location("d_map_odom_grid_302_under_test", SCRIPT.parent / "d_map_odom_grid.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class LidarHeightCopy(unittest.TestCase):
    MODEL = ROOT / "simulation" / "models" / "amr_lowdeck" / "model.sdf"

    @staticmethod
    def other_z(G):
        """저장소 모델과 다른, 월드 면 값을 잰 높이(모델 0.06 이면 0.04)."""
        z = [k for k in sorted(D.FACES_BY_Z) if abs(k - G.LIDAR[2]) > 1e-9][0]
        assert abs(z - G.LIDAR[2]) > 1e-9
        return z

    def copy_at(self, d, z):
        """저장소 모델 사본의 lidar 센서 pose z 만 z 로 바꿈."""
        G = _load_grid()
        text = self.MODEL.read_text(encoding="utf-8")
        old = f'<sensor name="lidar" type="gpu_lidar">\n        <pose>0.19 0 {G.LIDAR[2]:g} 0 0 0</pose>'
        self.assertIn(old, text)                     # 모델 센서 높이 = amr_sdf.py SENSOR_FRAMES
        p = Path(d) / "amr_lowdeck" / "model.sdf"
        p.parent.mkdir()
        new = old.replace(f"0.19 0 {G.LIDAR[2]:g}", f"0.19 0 {z:g}")
        self.assertNotEqual(new, old)
        p.write_text(text.replace(old, new), encoding="utf-8")
        return p

    def test_sdf_lidar_z(self):
        G = _load_grid()
        self.assertAlmostEqual(G.sdf_lidar_z(self.MODEL), G.LIDAR[2])
        z = self.other_z(G)
        with tempfile.TemporaryDirectory() as d:
            self.assertAlmostEqual(G.sdf_lidar_z(self.copy_at(d, z)), z)

    def test_spawn_wrapper_swaps_model_and_tf(self):
        """감싼 launch 가 생성 SDF 를 사본으로, lidar_link TF z 를 사본 값으로 바꿈(A 모듈 파일은 그대로)."""
        import sys
        G = _load_grid()
        sys.path.insert(0, str(SCRIPT.parent))
        import amr_sdf
        saved = (amr_sdf.make_robot_sdf, amr_sdf.SENSOR_FRAMES)
        model_z = {f: z for f, x, y, z in saved[1]}["lidar_link"]
        target = self.other_z(G)
        self.assertNotAlmostEqual(target, model_z)        # 실제로 다른 높이로 바꾸는 경우를 시험
        self.assertAlmostEqual(model_z, G.LIDAR[2])
        try:
            with tempfile.TemporaryDirectory() as d:
                copy = self.copy_at(d, target)
                text = G.spawn_wrapper_text(copy, target)
                compile(text, "spawn_wrapper.launch.py", "exec")
                head = text.split("_spec = ")[0]      # amr_spawn.launch.py 불러오기(ROS launch 필요) 앞까지만 실행
                exec(head, {"__name__": "wrapper_under_test"})
                self.assertAlmostEqual({f: z for f, x, y, z in amr_sdf.SENSOR_FRAMES}["lidar_link"], target)
                self.assertEqual({f: z for f, x, y, z in amr_sdf.SENSOR_FRAMES}["imu_link"],
                                 {f: z for f, x, y, z in saved[1]}["imu_link"])
                out = Path(amr_sdf.make_robot_sdf("amr1"))
                try:
                    self.assertAlmostEqual(G.sdf_lidar_z(out), target)
                    self.assertIn("<topic>amr1/scan</topic>", out.read_text(encoding="utf-8"))
                finally:
                    out.unlink()
        finally:
            amr_sdf.make_robot_sdf, amr_sdf.SENSOR_FRAMES = saved
        self.assertAlmostEqual(G.sdf_lidar_z(self.MODEL), model_z)   # 저장소 모델은 그대로
        self.assertEqual(amr_sdf.SENSOR_FRAMES, saved[1])

    def test_parse_scan_world_z(self):
        G = _load_grid()
        txt = ('header {\n  stamp {\n    sec: 12\n  }\n}\nframe: "amr1::base_link::lidar"\nworld_pose {\n'
               '  position {\n    x: -2.7849\n    y: 1.65\n    z: 0.06\n  }\n  orientation {\n    w: 1\n  }\n}\n'
               'angle_min: -1.5708\nranges: 1.0\n')
        self.assertAlmostEqual(G.parse_scan_world_z(txt), 0.06)
        self.assertEqual(G.parse_scan_world_z(txt.replace("    z: 0.06\n", "")), 0.0)
        self.assertIsNone(G.parse_scan_world_z("angle_min: 0\n"))

    def test_build_note_and_yaml_comment(self):
        import numpy as np
        G = _load_grid()
        g = np.array([[100, 0], [0, -1]], dtype=np.int16)
        with tempfile.TemporaryDirectory() as d:
            pgm, yml = G.write_map(Path(d) / "m", g, 0.025, (0.0, 0.0), "lidar_z=0.06 lidar_z_status=A_draft",
                                   ["lidar_z 0.06 (A 가안)"])
            self.assertTrue(yml.read_text(encoding="utf-8").startswith("# lidar_z 0.06 (A 가안)\nimage: m.pgm\n"))
            self.assertEqual(D.map_lidar_z(yml), 0.06)
            meta, img, occ = D.read_map(str(yml))
            self.assertEqual(D.pgm_to_grid(meta, img).tolist(), g.reshape(-1).tolist())


if __name__ == "__main__":
    unittest.main()
