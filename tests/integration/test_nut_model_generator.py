"""너트 모델(nut_m6) 생성기 일치 회귀 시험(#818).

simulation/models/nut_m6/ 파일이 scripts/write_sim_model_sdfs.py의 너트 출력과 같은지(치수를 한 곳에서 바꿈),
충돌 상자가 원래 원기둥보다 커지지 않았는지 본다. 생성기는 import만으로 파일을 쓰지 않아야 한다.
다른 모델(bolt_m6x40·conveyor_belt)은 생성기 출력과 이미 달라 여기서 보지 않는다. Gazebo는 띄우지 않는다.
"""

import importlib.util
import math
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
NUT_DIR = ROOT / "simulation/models/nut_m6"
OLD_CYL_R = 0.0053      # 바꾸기 전 충돌 원기둥 반지름(m)
NUT_H = 0.0052          # 너트 두께(m), 충돌 높이
ROUND_TOL = 0.00001     # 한 변 7.5 mm는 10.6/√2 = 7.495 mm를 올린 값이라 반대각선이 5.303 mm(3 µm 넘음). 반올림 여유 0.01 mm


def load_generator():
    """scripts/write_sim_model_sdfs.py를 모듈로 읽는다(scripts는 패키지가 아님)."""
    spec = importlib.util.spec_from_file_location("write_sim_model_sdfs", ROOT / "scripts/write_sim_model_sdfs.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class NutModelGenerator(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        before = {p: p.stat().st_mtime_ns for p in NUT_DIR.iterdir()}
        cls.gen = load_generator()
        cls.mtimes_unchanged = before == {p: p.stat().st_mtime_ns for p in NUT_DIR.iterdir()}

    def test_import_does_not_write(self):
        """생성기를 import해도 모델 파일을 다시 쓰지 않는다(쓰기는 직접 실행할 때만)."""
        self.assertTrue(self.mtimes_unchanged)

    def test_files_match_generator(self):
        """nut_m6/model.sdf·model.config가 생성기 출력과 같다."""
        self.assertEqual((NUT_DIR / "model.sdf").read_text(encoding="utf-8"), self.gen.nut_m6_sdf())
        self.assertEqual((NUT_DIR / "model.config").read_text(encoding="utf-8"), self.gen.nut_m6_config())

    def test_collision_is_square_box_inside_old_cylinder(self):
        """충돌은 상자 하나이고, 정사각 단면의 반대각선이 옛 원기둥 반지름 안(반올림 여유 0.01 mm)이며 높이·가운데 z는 그대로다."""
        cols = list(ET.parse(NUT_DIR / "model.sdf").getroot().iter("collision"))
        self.assertEqual(len(cols), 1)

        sx, sy, sz = (float(v) for v in cols[0].findtext("geometry/box/size").split())
        self.assertAlmostEqual(sx, sy)
        self.assertLessEqual(math.hypot(sx, sy) / 2, OLD_CYL_R + ROUND_TOL)
        self.assertAlmostEqual(sz, NUT_H)

        z = float(cols[0].findtext("pose").split()[2])
        self.assertAlmostEqual(z, NUT_H / 2)


if __name__ == "__main__":
    unittest.main()
