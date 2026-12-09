"""B Nav2 설정의 스캔 입력(B-19): 충돌 감시는 A 다리 지우기 필터의 scan_filtered, 위치 추정은 원래 scan."""
import importlib.util
import os
import unittest
from pathlib import Path

import yaml

_ROOT = Path(__file__).resolve().parents[2]
_PARAMS = _ROOT / "config" / "nav2" / "amr_nav2_params.yaml"
_DOCKS = _ROOT / "config" / "nav2" / "docks.yaml"


def _load(path):
    return yaml.safe_load(Path(path).read_text())


class Nav2ScanTopicTest(unittest.TestCase):
    def test_collision_monitor_reads_filtered_scan(self):
        self.assertEqual(_load(_PARAMS)["collision_monitor"]["ros__parameters"]["scan"]["topic"], "scan_filtered")

    def test_amcl_keeps_raw_scan(self):
        # 위치 추정은 A 시험(2026-12-09)과 같이 원래 스캔. 바꾸면 B-22 비교 기준이 달라짐
        self.assertEqual(_load(_PARAMS)["amcl"]["ros__parameters"]["scan_topic"], "scan")

    def test_filter_output_name_matches(self):
        # A 필터 노드 기본 출력과 같은 이름이어야 충돌 감시가 받음
        src = (_ROOT / "robot_ws" / "src" / "eyetoarm_amr" / "eyetoarm_amr" / "scan_footprint_filter_node.py").read_text()
        self.assertIn("declare_parameter('output_topic', 'scan_filtered')", src)


try:
    import launch  # noqa: F401
    _spec = importlib.util.spec_from_file_location("amr_nav2_launch", _ROOT / "scripts" / "amr_nav2.launch.py")
    _launch = importlib.util.module_from_spec(_spec)
    _spec.loader.exec_module(_launch)
except ImportError:
    _launch = None


@unittest.skipIf(_launch is None, "ROS launch 없음")
class ParamsCopyNavScanTest(unittest.TestCase):
    def _copy(self, nav_scan):
        path = _launch._params_copy(_PARAMS, _DOCKS, 0.0, 0.0, 0.0, nav_scan)
        self.addCleanup(os.remove, path)
        return _load(path)["collision_monitor"]["ros__parameters"]["scan"]["topic"]

    def test_empty_keeps_file_value(self):
        self.assertEqual(self._copy(""), "scan_filtered")

    def test_override_for_launch_without_filter(self):
        self.assertEqual(self._copy("scan"), "scan")


if __name__ == "__main__":
    unittest.main()
