"""B 외곽 전환(`scripts/b_footprint_switcher.py`)의 load_state 해석 — ROS 없이 (#278 포함)."""
import importlib.util
import unittest
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[2]
_SPEC = importlib.util.spec_from_file_location("b_footprint_switcher", _ROOT / "scripts" / "b_footprint_switcher.py")
fs = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(fs)


def size(fp):
    return round(fp[0][0] * 2, 2), round(fp[0][1] * 2, 2)


class FootprintForTest(unittest.TestCase):
    def test_attached_is_pallet_top_before_lift(self):
        """붙음만 오고 아직 안 들었어도 큰 외곽: 들기 시간 동안 국소 지도가 다리 칸을 지움(12/11 backup Collision Ahead)."""
        for lifted in ("false", "true"):
            with self.subTest(lifted=lifted):
                fp = fs.footprint_for(f'{{"attached": true, "pallet_id": "P1", "lifted": {lifted}}}')
                self.assertEqual(size(fp), (0.48, 0.48))

    def test_detached_is_body(self):
        fp = fs.footprint_for('{"attached": false, "pallet_id": null, "lifted": false}')
        self.assertEqual(size(fp), (0.40, 0.30))

    def test_rectangle_is_centered_on_base_link(self):
        self.assertEqual(fs.footprint_for('{"attached": false}'),
                         [(0.20, 0.15), (0.20, -0.15), (-0.20, -0.15), (-0.20, 0.15)])

    def test_non_bool_or_missing_keeps_current(self):
        for bad in ('{"attached": "false"}', '{"attached": "true"}', '{"attached": 1}',
                    '{"attached": null, "pallet_id": "P1", "lifted": false}', '{"lifted": true}',
                    '{}', '[true]', 'not json', ''):
            with self.subTest(state=bad):
                self.assertIsNone(fs.footprint_for(bad))

    def test_body_matches_nav2_params(self):
        text = (_ROOT / "config" / "nav2" / "amr_nav2_params.yaml").read_text()
        self.assertIn("footprint: '[[0.20, 0.15], [0.20, -0.15], [-0.20, -0.15], [-0.20, 0.15]]'", text)
        self.assertEqual(fs.BODY, (0.40, 0.30))


if __name__ == "__main__":
    unittest.main()
