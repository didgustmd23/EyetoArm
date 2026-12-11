"""B 레일 내려놓기 인식기(`scripts/b_rail_dock_detector.py`) — ROS·Gazebo 없이 창고 월드 단면 레이캐스트로."""
import importlib.util
import math
import unittest
from pathlib import Path

import numpy as np

_ROOT = Path(__file__).resolve().parents[2]
_SPEC = importlib.util.spec_from_file_location("b_rail_dock_detector", _ROOT / "scripts" / "b_rail_dock_detector.py")
rd = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(rd)

AMCL = ((0.03, 0.126, 3.0), (-0.03, -0.126, -3.0))   # 실측 AMCL 오차 126 mm·3.0°(§7.1 「셀 내려놓기 진입」) 양쪽


class GeometryTest(unittest.TestCase):
    def test_line_and_distance(self):
        n, c = rd.line_nc((0.42, -1), (0.42, 1))
        self.assertTrue(np.allclose(n, [1, 0]))
        self.assertAlmostEqual(c, 0.42)
        self.assertAlmostEqual(rd.seat_rail_distance((0.19, -0.5, 1.5708)), 0.23)
        self.assertAlmostEqual(rd.seat_rail_distance((0.16, 0.5, -1.5708)), 0.26)   # BD-05로 자리를 옮겨도 따라감

    def test_seat_from_rail_uses_rail_for_lateral_and_tf_for_along(self):
        fit = {"n": np.array([0.0, -1.0]), "c": 0.20}          # 레일이 lidar 오른쪽(−y) 0.20 m, x축과 나란함
        x, y, yaw = rd.seat_from_rail(fit, 0.23, (0.50, 0.08, 0.02))
        self.assertAlmostEqual(y, 0.03)                         # 레일에서 로봇 쪽으로 0.23 → y = −0.20 + 0.23
        self.assertAlmostEqual(x, 0.50)                         # 앞뒤는 TF로 본 자리 그대로
        self.assertAlmostEqual(yaw, 0.0)                        # 방향은 레일(TF의 0.02 rad는 버림)

    def test_seat_from_rail_rail_ahead_for_plus_x_entry(self):
        """#728 +x 진입: 레일이 앞(수직)이면 앞뒤와 방향을 레일로, 옆은 TF로 본 자리를 쓴다(방향이 90° 틀리지 않음)."""
        t = 0.03                                                # 레일이 lidar 기준 0.03 rad 돌아 보임
        fit = {"n": np.array([math.cos(t), math.sin(t)]), "c": 0.70}
        x, y, yaw = rd.seat_from_rail(fit, 0.26, (0.45, 0.05, 0.10))
        self.assertAlmostEqual(yaw, t)                          # 레일 법선 방향(TF의 0.10 rad 아님, ±90°도 아님)
        self.assertAlmostEqual(x * math.cos(t) + y * math.sin(t), 0.44)        # 레일 앞 0.70 − 0.26
        self.assertAlmostEqual(-x * math.sin(t) + y * math.cos(t), -0.45 * math.sin(t) + 0.05 * math.cos(t))  # 옆 = TF 투영

    def test_select_seat(self):
        seats = {"CELL_1": (0.19, -0.5, math.pi / 2), "CELL_2": (0.19, 0.5, -math.pi / 2)}
        self.assertEqual(rd.select_seat((0.19, -1.15, math.pi / 2), seats), "CELL_1")     # 준비 자세
        self.assertEqual(rd.select_seat((0.25, 1.0, -math.pi / 2), seats), "CELL_2")
        self.assertIsNone(rd.select_seat((0.19, -1.15, -math.pi / 2), seats))           # 반대로 봄
        self.assertIsNone(rd.select_seat((-3.0, 1.65, 0.0), seats))                     # 멀리


class LoadStateTest(unittest.TestCase):
    """#354: `attached`는 JSON true/false만 받고, 나머지는 None(지금 값 그대로) — 파레트 인식기와 같은 규칙."""

    def test_only_json_bool(self):
        self.assertIs(rd.read_attached('{"attached": true, "pallet_id": "P1", "lifted": true}'), True)
        self.assertIs(rd.read_attached('{"attached": false}'), False)
        for bad in ('{"attached": "false"}', '{"attached": "no"}', '{"attached": 1}', '{}',
                    '{"attached": null}', 'null', '[]', 'not json', ''):
            self.assertIsNone(rd.read_attached(bad), bad)


class WarehouseScanTest(unittest.TestCase):
    """창고 월드를 라이다 평면 0.04 m로 자른 선분에 광선을 쏜 합성 스캔(A 라이다 181개·σ 5 mm)."""

    @classmethod
    def setUpClass(cls):
        world, layout = rd.WORLD, rd.LAYOUT
        if not world.exists() or not layout.exists():
            raise unittest.SkipTest("창고 월드 또는 후보 배치 없음")
        cls.segs = rd.world_segments(world, bounds=(-1.5, -6.0, 2.0, 6.0))
        cls.seats = rd.load_seats(layout)

    def sweep(self, seat, segs, quant=0.0):
        """자리 기준 오차를 레일 축으로 바꿔 |벨트 쪽(레일 법선) mm, 방향 °, 레일 방향 mm| 배열로 돌려줌.

        #728 A D-20: 셀 +x 진입(θ 0)이면 레일이 로봇 앞이라 벨트 쪽 = 앞뒤, 레일 방향 = 옆. 옛 y 방향 진입은 그 반대.
        """
        d = rd.seat_rail_distance(seat)
        n, _ = rd.line_nc(*rd.RAIL_MAP)                     # 레일 법선(map)
        cs, sn = math.cos(seat[2]), math.sin(seat[2])
        rng = np.random.default_rng(3)
        out = []
        for along in (-0.65, -0.3, 0.0):
            for lat in (-0.15, 0.15):
                for yaw in (-5.0, 5.0):
                    for amcl in AMCL:
                        res = rd.trial(segs, seat, d, lat, yaw, along, amcl, quant=quant, rng=rng)
                        self.assertIsNotNone(res, f"못 찾음 along {along} lat {lat} yaw {yaw} amcl {amcl}")
                        fwd, side, yaw_err = res[:3]
                        e_map = np.array([cs * fwd - sn * side, sn * fwd + cs * side])   # 자리 기준 → map
                        out.append((float(e_map @ np.array([-n[1], n[0]])), float(e_map @ n), yaw_err))
        # 열 순서는 옛 시험과 같게 [레일 방향, 벨트 쪽, 방향]
        return np.abs(np.array(out))

    def test_lateral_and_yaw_within_da05(self):
        # DA-05: 벨트 쪽 ≤ 0.011 m·≤ 2°. 로봇 옆 ±0.15 m·방향 ±5°, AMCL 126 mm·3°에서도 레일로 벨트 쪽 수 mm
        for name in ("CELL_1", "CELL_2"):
            e = self.sweep(self.seats[name], self.segs)
            self.assertLess(e[:, 1].max(), 6.0, name)          # 벨트 쪽 mm (합성 최대 약 3 mm)
            self.assertLess(e[:, 2].max(), 1.0, name)          # 방향 ° (창고 월드 합성 최대 0.85°: CELL_2 준비 자세 옆 0.15·5°·AMCL 3°)
            # 레일 방향은 레일로 알 수 없어 AMCL 몫이 남음. #728 +x 진입이면 AMCL 옆 126 mm·방향 3°가 이 축으로 와서
            # 합성 최대 약 162 mm(옛 y 방향 진입은 AMCL 앞뒤 30 mm 몫으로 50 미만). D 허용값 없음 — 보고서에 적음
            self.assertLess(e[:, 0].max(), 170.0, name)

    def test_neighbour_pallet_and_range_quantisation(self):
        # 옆 셀(CELL_2)에 파레트가 있어 다리(x 0.415)가 레일과 거의 한 줄 + 거리 1 cm 양자화(미확인 Gazebo 동작, 비관적 가정)
        segs = np.concatenate([self.segs, rd.pallet_leg_segments(self.seats["CELL_2"])])
        e = self.sweep(self.seats["CELL_1"], segs, quant=0.01)
        self.assertLess(e[:, 1].max(), 6.0)
        self.assertLess(e[:, 2].max(), 0.6)

    def test_no_rail_no_output(self):
        # 레일이 없으면(다른 곳) 아무것도 안 냄 → 도킹 서버가 시간 초과로 멈춤
        seat = self.seats["CELL_1"]
        walls_only = rd.box_segments(-3.0, 0.0, 0.05, 5.0)
        self.assertIsNone(rd.trial(walls_only, seat, 0.23, 0.0, 0.0, -0.65))


if __name__ == "__main__":
    unittest.main()
