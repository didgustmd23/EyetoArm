"""B 파레트 도킹 인식기(`scripts/b_pallet_dock_detector.py`) — 받침 면이 뒤 다리 바로 뒤에 있을 때(A 협업 요청 B-16 ②).

ROS·Gazebo 없이 선분 레이캐스트로 합성 스캔을 만든다. 다리는 A 파레트 모델(`simulation/models/pallet/model.sdf`)처럼
0.03 m 사각 기둥(중심 ±0.225 m), 받침 면은 뒤 다리 바깥 면(파레트 x 0.24 m)에서 `gap`만큼 뒤에 놓인 선분.
받침 실제 크기·자리는 D-16 회신 전이라 인자로 둠.
"""
import importlib.util
import itertools
import math
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

_ROOT = Path(__file__).resolve().parents[2]
_SPEC = importlib.util.spec_from_file_location("b_pallet_dock_detector", _ROOT / "scripts" / "b_pallet_dock_detector.py")
pd = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(pd)

PALLET = (1.0, 0.0, 0.0)          # 파레트 가운데 (x, y, yaw). 로봇은 −x 쪽에서 +x로 들어감 → 뒤 다리는 x +0.225
LEG_HALF = 0.015                  # 다리 반 폭(0.03 m 사각 기둥)
LEG_BACK_X = pd.LEG_HALF_SPACING_M + LEG_HALF   # 뒤 다리 바깥 면, 파레트 기준 0.24 m


def scene(gap=None, base_half_width=0.5, pallet=PALLET):
    """다리 4개(사각 기둥 변 16개) + 받침 면 선분(gap이 None이면 없음). 월드 기준 선분 목록."""
    px, py, pyaw = pallet
    c, s = math.cos(pyaw), math.sin(pyaw)

    def w(x, y):
        return (px + x * c - y * s, py + x * s + y * c)

    segs = []
    for sx, sy in itertools.product((1, -1), (1, -1)):
        cx, cy = sx * pd.LEG_HALF_SPACING_M, sy * pd.LEG_HALF_SPACING_M
        k = [w(cx - LEG_HALF, cy - LEG_HALF), w(cx + LEG_HALF, cy - LEG_HALF),
             w(cx + LEG_HALF, cy + LEG_HALF), w(cx - LEG_HALF, cy + LEG_HALF)]
        segs += [(k[i], k[(i + 1) % 4]) for i in range(4)]
    if gap is not None:
        fx = LEG_BACK_X + gap
        segs.append((w(fx, -base_half_width), w(fx, base_half_width)))
    return segs


def cast(robot, segs, n=181):
    """라이다(base_link 앞 LIDAR_X_M) −90°~+90° 1° 간격 레이캐스트. (ranges, angle_min, angle_inc)."""
    rx, ry, ryaw = robot
    lx, ly = rx + pd.LIDAR_X_M * math.cos(ryaw), ry + pd.LIDAR_X_M * math.sin(ryaw)
    a_ = np.array([sg[0] for sg in segs])
    e = np.array([sg[1] for sg in segs]) - a_
    wx, wy = a_[:, 0] - lx, a_[:, 1] - ly
    ranges = np.full(n, np.inf)
    for k, ang in enumerate(np.radians(np.linspace(-90, 90, n))):
        dx, dy = math.cos(ryaw + ang), math.sin(ryaw + ang)
        det = -dx * e[:, 1] + dy * e[:, 0]
        ok = np.abs(det) > 1e-12
        safe = np.where(ok, det, 1.0)
        t = np.where(ok, (-wx * e[:, 1] + wy * e[:, 0]) / safe, np.inf)
        u = np.where(ok, (dx * wy - dy * wx) / safe, -1.0)
        hit = ok & (t > 0) & (u >= 0) & (u <= 1)
        if hit.any():
            ranges[k] = t[hit].min()
    return ranges, -math.pi / 2, math.radians(1.0)


def legs_and_hyps(robot, segs):
    r, amin, ainc = cast(robot, segs)
    pts = pd.scan_points(r, amin, ainc, 0.05, 8.0)
    legs = pd.leg_candidates(pts, ainc)
    return legs, pd.hypotheses(legs)


def has_true_pallet(robot, segs, pallet=PALLET):
    """가설 중 참 파레트 가운데(1 cm·3° 안)가 있는지."""
    lidar = pd._compose(robot, (pd.LIDAR_X_M, 0.0, 0.0))
    for h in legs_and_hyps(robot, segs)[1]:
        x, y, yaw = pd._compose(lidar, h[:3])
        if math.hypot(x - pallet[0], y - pallet[1]) < 0.01 and pd._dyaw(yaw, pallet[2]) < math.radians(3):
            return True
    return False


# 준비 자세(가운데 0.65 m 앞)부터 파레트 밑까지, 옆 ±0.2 m(B-16 시험의 옆 0.2 m 포함)·방향 ±10°
POSES = [(x, lat, math.radians(yaw)) for x, lat, yaw in
         itertools.product(np.linspace(0.35, 0.95, 7), (-0.2, -0.1, 0.0, 0.1, 0.2), (-10, 0, 10))]


class BaseBehindRearLegsTest(unittest.TestCase):
    def misses(self, gap):
        segs = scene(gap)
        return sum(not has_true_pallet(p, segs) for p in POSES)

    def test_gap_1cm_same_as_without_base(self):
        """A 시험 가정(받침 면 |y| 0.25 m, 뒤 다리 바깥 면 0.26 m → 틈 0.01 m). 받침이 없을 때보다 더 놓치지 않아야 함."""
        self.assertLessEqual(self.misses(0.01), self.misses(None))

    def test_other_gaps(self):
        base = self.misses(None)
        for gap in (0.0, 0.005, 0.015, 0.025):
            with self.subTest(gap=gap):
                self.assertLessEqual(self.misses(gap), base)

    def test_narrow_base(self):
        """받침 면이 뒤 다리 사이만 막는 좁은 것(반 폭 0.1 m)이어도 그대로."""
        segs = scene(0.01, base_half_width=0.1)
        base = sum(not has_true_pallet(p, scene(None)) for p in POSES)
        self.assertLessEqual(sum(not has_true_pallet(p, segs) for p in POSES), base)

    @mock.patch.object(pd, "GATE_LAT_M", 1.0)   # 추적만 봄: 옆 0.2 m 출발은 B-23 시작 검사가 막는 자세
    def test_entry_tracks_every_scan_with_base(self):
        """준비 자세에서 옆 0.2 m·3°로 시작해 가운데까지 들어가는 동안 모든 스캔에서 같은 파레트를 냄(B-16 904 시나리오)."""
        segs = scene(0.01)
        for lat0 in (0.0, 0.2, -0.2):
            tr = pd.Tracker()
            for k, s in enumerate(np.linspace(0.0, 0.65, 27)):
                f = 1 - s / 0.65
                robot = (PALLET[0] - 0.65 + s, lat0 * f, math.radians(3) * f)
                r, amin, ainc = cast(robot, segs)
                h = tr.update(pd.scan_points(r, amin, ainc, 0.05, 8.0), robot, k * 0.1, angle_inc=ainc)
                with self.subTest(lat0=lat0, s=round(float(s), 3)):
                    self.assertIsNotNone(h)
                    x, y, _ = pd._compose(pd._compose(robot, (pd.LIDAR_X_M, 0.0, 0.0)), h[:3])
                    self.assertLess(math.hypot(x - PALLET[0], y - PALLET[1]), 0.01)


class NoFakeLegsTest(unittest.TestCase):
    def test_flat_face_alone_gives_nothing(self):
        """다리 없이 받침 면(직선)만인 넓은 덩어리는 다리 후보를 만들지 않음."""
        g = np.column_stack([np.full(20, 0.6), np.linspace(-0.2, 0.2, 20)])
        self.assertEqual(pd.occluding_pieces(g), [])

    def test_leg_in_front_of_face(self):
        """면 앞 0.04 m에 선 다리 앞면 점들만 떼어 냄."""
        face = np.column_stack([np.full(15, 0.6), np.linspace(-0.2, 0.0, 15)])
        leg = np.column_stack([np.full(3, 0.56), np.linspace(0.005, 0.025, 3)])
        face2 = np.column_stack([np.full(15, 0.6), np.linspace(0.03, 0.2, 15)])
        pieces = pd.occluding_pieces(np.vstack([face, leg, face2]))
        self.assertEqual(len(pieces), 1)
        self.assertTrue(np.allclose(pieces[0], leg))

    def test_face_behind_leg_not_a_leg(self):
        """면보다 뒤(라이다에서 먼 쪽)에 있는 점 조각은 다리로 보지 않음."""
        face = np.column_stack([np.full(30, 0.6), np.linspace(-0.2, 0.2, 30)])
        behind = np.column_stack([np.full(3, 0.64), np.linspace(0.21, 0.23, 3)])
        self.assertEqual(pd.occluding_pieces(np.vstack([face, behind])), [])


class DockStartGateTest(unittest.TestCase):
    """B-23: 새 도킹 요청의 첫 출력 전에 파레트 기준 옆·방향이 한계 밖이면 내지 않음."""

    def scan(self, robot, segs):
        r, amin, ainc = cast(robot, segs)
        return pd.scan_points(r, amin, ainc, 0.05, 8.0), ainc

    def first_output(self, robot, n=5):
        """준비 자세에 멈춘 채 새 도킹 요청 → n 스캔 동안 낸 출력 수와 마지막 검사."""
        segs = scene(None)
        tr = pd.Tracker()
        pts, ainc = self.scan(robot, segs)
        tr.update(pts, robot, 0.0, angle_inc=ainc)
        tr.new_dock_request(robot, 0.05)
        outs = [tr.update(pts, robot, 0.1 * (k + 1), angle_inc=ainc) for k in range(n)]
        return sum(o is not None for o in outs), tr

    def staging(self, lat, yaw_deg):
        return (PALLET[0] - 0.65, PALLET[1] + lat, math.radians(yaw_deg))

    def test_signs(self):
        """옆 +0.10 m에서 머리가 +y(바깥)면 바깥 방향 +, −y(안쪽)면 −. 옆 −0.10 m는 반대."""
        lidar = pd._compose(self.staging(0.10, 8), (pd.LIDAR_X_M, 0.0, 0.0))
        h = pd._compose(pd._inverse(lidar), PALLET)
        ok, lat, yo = pd.staging_check(h)
        self.assertAlmostEqual(lat, 0.10, places=6)
        self.assertAlmostEqual(math.degrees(yo), 8.0, places=6)
        lidar = pd._compose(self.staging(-0.10, 8), (pd.LIDAR_X_M, 0.0, 0.0))
        _, lat, yo = pd.staging_check(pd._compose(pd._inverse(lidar), PALLET))
        self.assertAlmostEqual(lat, -0.10, places=6)
        self.assertAlmostEqual(math.degrees(yo), -8.0, places=6)

    def test_blocks_a_pushed_cases(self):
        """A 시험(12/7)에서 파레트가 밀린 시작 자세(옆 0.19 m·12°, 0.17 m·11°, 바깥 방향)는 내지 않음."""
        for lat, yaw in ((0.19, 12), (0.17, 11), (-0.19, -12), (-0.17, -11)):
            with self.subTest(lat=lat, yaw=yaw):
                n, tr = self.first_output(self.staging(lat, yaw))
                self.assertEqual(n, 0)
                self.assertEqual(tr.gate_blocked, 5)
                self.assertIsNotNone(tr.est)          # 추정은 들고 있음(내지만 않음)

    def test_passes_good_staging(self):
        for lat, yaw in ((0.0, 0), (0.05, 4), (0.10, -8), (-0.12, 3), (0.15, -10)):
            with self.subTest(lat=lat, yaw=yaw):
                n, tr = self.first_output(self.staging(lat, yaw))
                self.assertEqual(n, 5)
                self.assertFalse(tr.gate_pending)

    def test_outward_yaw_shrinks_limit(self):
        """같은 옆 0.12 m라도 바깥 4°는 통과, 바깥 16°는 막음(허용 0.16 − 0.29·rad)."""
        self.assertEqual(self.first_output(self.staging(0.12, 4))[0], 5)
        self.assertEqual(self.first_output(self.staging(0.12, 16))[0], 0)

    def test_no_check_after_first_pass(self):
        """한 번 통과하면 들어가는 동안 크게 틀어져도 계속 냄."""
        segs = scene(None)
        robot = self.staging(0.05, 0)
        tr = pd.Tracker()
        pts, ainc = self.scan(robot, segs)
        tr.update(pts, robot, 0.0, angle_inc=ainc)
        tr.new_dock_request(robot, 0.05)
        self.assertIsNotNone(tr.update(pts, robot, 0.1, angle_inc=ainc))
        turned = (PALLET[0] - 0.45, 0.12, math.radians(-20))  # 들어가며 안쪽으로 크게 돈 자세
        pts, ainc = self.scan(turned, segs)
        self.assertIsNotNone(tr.update(pts, turned, 0.2, moving=True, angle_inc=ainc))

    def test_checks_before_request_while_still(self):
        """요청 전이라도 파레트 밖에 멈춰 있으면 검사함. 요청 전 출력을 도킹 서버가 external_detection_timeout(1.0 s) 안이면
        첫 인식으로 써서, 준비 자세에 먼저 선 뒤 요청하면 검사가 우회됐음(Gazebo 12/11, 막을 10개 중 4개)."""
        segs = scene(None)
        tr = pd.Tracker()
        bad = self.staging(0.19, 12)
        pts, ainc = self.scan(bad, segs)
        self.assertIsNone(tr.update(pts, bad, 0.0, angle_inc=ainc))
        self.assertIsNotNone(tr.est)                  # 추정은 들고 있음(내지만 않음)
        good = self.staging(0.05, 0)
        pts, ainc = self.scan(good, segs)
        self.assertIsNotNone(tr.update(pts, good, 0.1, angle_inc=ainc))

    def test_no_check_under_pallet(self):
        """파레트 밑 재시도 요청이면 검사하지 않음."""
        tr = pd.Tracker()
        tr.est, tr.seen_t = PALLET, 0.0
        tr.new_dock_request((PALLET[0] - 0.05, 0.0, 0.0), 0.1)
        self.assertFalse(tr.gate_pending)


class ParseArgsTest(unittest.TestCase):
    def test_typo_rejected_and_ros_args_pass(self):
        """오타 인자는 거부하고, launch가 붙이는 --ros-args 뒤는 rclpy 몫으로 남긴다."""
        a = pd.parse_args(["--ns", "amr2", "--scan", "scan_filtered", "--ros-args", "-p", "use_sim_time:=true"])
        self.assertEqual((a.ns, a.scan, a.selftest), ("amr2", "scan_filtered", False))
        with mock.patch("sys.stderr"), self.assertRaises(SystemExit):
            pd.parse_args(["--selftset"])


if __name__ == "__main__":
    unittest.main()
