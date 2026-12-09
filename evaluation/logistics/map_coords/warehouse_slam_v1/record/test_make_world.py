#!/usr/bin/env python3
"""make_world.py 회귀 시험: world Sensors 0·1·중복, 현재 원본 → 추적 사본, 주석·CDATA 속 글자 교체 거부, CLI 종료 코드.

    python3 -B -m unittest evaluation/logistics/map_coords/warehouse_slam_v1/record/test_make_world.py
저장소 원본·추적 사본은 읽기만 하고, 쓰기는 임시 폴더에서만 한다.
"""
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import make_world as mw  # noqa: E402

SRC_TEXT = mw.SRC.read_text(encoding="utf-8")
BLOCK = (f'    <plugin filename="{mw.SENSORS_FILE}" name="{mw.SENSORS_NAME}">\n'
         '      <render_engine>ogre2</render_engine>\n    </plugin>\n')


def world_sensors(text):
    return sum(1 for p in mw._world(text).findall("plugin") if p.get("filename") == mw.SENSORS_FILE)


class SensorsRule(unittest.TestCase):
    def test_one_is_kept(self):
        out = mw.render(SRC_TEXT)
        self.assertEqual(world_sensors(SRC_TEXT), 1)
        self.assertEqual(world_sensors(out), 1)
        self.assertNotIn("v1 record 매핑 사본", out)   # 이미 있으면 덧붙이지 않는다

    def test_zero_gets_one(self):
        out = mw.render(SRC_TEXT.replace(BLOCK, "", 1))
        self.assertEqual(world_sensors(out), 1)
        self.assertIn("v1 record 매핑 사본", out)

    def test_duplicate_is_refused(self):
        with self.assertRaisesRegex(mw.WorldShapeError, "2개"):
            mw.render(SRC_TEXT.replace(BLOCK, BLOCK + BLOCK, 1))


class RealOutputs(unittest.TestCase):
    def test_current_source_gives_tracked_copy(self):
        out = mw.render(SRC_TEXT)
        self.assertEqual(out, mw.DST.read_text(encoding="utf-8"))
        names = [i.findtext("name") for i in mw._world(out).findall("include")]
        self.assertIn("overview_cam", names)
        self.assertFalse(mw.DROP & set(names))


class ReplacementMustHitRealInclude(unittest.TestCase):
    """실제 include 서식이 다르고, LINES 와 같은 글자가 주석·CDATA 속에만 있을 때."""

    def _moved(self, wrap):
        line = mw.LINES["pallet_p1"]
        real = line.replace("<name>", "\n      <name>")   # 실제 include 는 줄바꿈 서식(글자 일치 안 됨)
        src = SRC_TEXT.replace(line, real, 1)
        return src.replace("<world name=\"sort_cell\">", "<world name=\"sort_cell\">\n    " + wrap(line), 1)

    def test_exact_line_only_in_comment(self):
        src = self._moved(lambda line: f"<!-- 옛 줄: {line} -->")
        with self.assertRaises(mw.WorldShapeError):
            mw.render(src)

    def test_exact_line_only_in_cdata(self):
        src = self._moved(lambda line: f"<description><![CDATA[{line}]]></description>")
        with self.assertRaisesRegex(mw.WorldShapeError, "실제 include"):
            mw.render(src)


class Cli(unittest.TestCase):
    def test_verify_exit_codes(self):
        self.assertEqual(subprocess.run([sys.executable, "-B", mw.__file__, "--verify"]).returncode, 0)
        with tempfile.TemporaryDirectory() as tmp:
            src, dst = Path(tmp) / "src.sdf", Path(tmp) / "dst.sdf"
            src.write_text(SRC_TEXT, encoding="utf-8")
            mw.build(src, dst)
            self.assertEqual(mw.verify(src, dst), 0)
            dst.write_text(dst.read_text(encoding="utf-8") + " ", encoding="utf-8")
            self.assertEqual(mw.verify(src, dst), 1)   # 한 글자라도 다르면 DIFF
            src.write_text(SRC_TEXT.replace(BLOCK, BLOCK + BLOCK, 1), encoding="utf-8")
            self.assertEqual(mw.verify(src, dst), 1)   # 원본이 규칙을 어기면 DIFF
            before = dst.read_bytes()
            with self.assertRaises(mw.WorldShapeError):
                mw.build(src, dst)
            self.assertEqual(dst.read_bytes(), before)   # 거부할 때 사본을 쓰지 않는다
            dst.write_text("<sdf><world", encoding="utf-8")
            src.write_text(SRC_TEXT, encoding="utf-8")
            self.assertEqual(mw.verify(src, dst), 1)   # 깨진 사본도 DIFF(예외로 죽지 않음)
            mw.build(src, dst)
            stamp = dst.stat().st_mtime_ns
            mw.build(src, dst)
            self.assertEqual(dst.stat().st_mtime_ns, stamp)   # 같으면 다시 쓰지 않는다


if __name__ == "__main__":
    unittest.main()
