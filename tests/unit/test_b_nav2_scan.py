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


@unittest.skipIf(_launch is None, "ROS launch 없음")
class ParamsCopyCostmapAndAmclMapTest(unittest.TestCase):
    """B-21: 비용 지도 스캔은 절대 이름. 반 칸 보정: AMCL만 원점 +res/2 지도."""

    def _data(self, src=_PARAMS, **kw):
        path = _launch._params_copy(src, _DOCKS, 0.0, 0.0, 0.0, "", **kw)
        self.addCleanup(os.remove, path)
        return _load(path)

    @staticmethod
    def _topics(d):
        return (d["local_costmap"]["local_costmap"]["ros__parameters"]["voxel_layer"]["scan"]["topic"],
                d["global_costmap"]["global_costmap"]["ros__parameters"]["obstacle_layer"]["scan"]["topic"])

    def test_relative_costmap_scan_becomes_namespaced(self):
        self.assertEqual(self._topics(self._data(namespace="amr1")), ("/amr1/scan", "/amr1/scan"))

    def test_integration_copy_scan_filtered(self):
        # A integration_setup.nav2_params_copy가 상대 이름 scan_filtered를 넣은 사본도 고쳐짐
        d = _load(_PARAMS)
        for cm, layer in (("local_costmap", "voxel_layer"), ("global_costmap", "obstacle_layer")):
            d[cm][cm]["ros__parameters"][layer]["scan"]["topic"] = "scan_filtered"
        src = Path(self.enterContext(__import__("tempfile").TemporaryDirectory())) / "p.yaml"
        src.write_text(yaml.safe_dump(d))
        self.assertEqual(self._topics(self._data(src, namespace="/amr1")), ("/amr1/scan_filtered",) * 2)

    def test_absolute_kept(self):
        d = _load(_PARAMS)
        d["local_costmap"]["local_costmap"]["ros__parameters"]["voxel_layer"]["scan"]["topic"] = "/x/scan"
        src = Path(self.enterContext(__import__("tempfile").TemporaryDirectory())) / "p.yaml"
        src.write_text(yaml.safe_dump(d))
        self.assertEqual(self._topics(self._data(src))[0], "/x/scan")

    def test_amcl_map_topic(self):
        self.assertNotIn("map_topic", self._data()["amcl"]["ros__parameters"])
        self.assertEqual(self._data(amcl_map_topic="/amr1/amcl_map")["amcl"]["ros__parameters"]["map_topic"],
                         "/amr1/amcl_map")

    def test_amcl_map_copy_shifts_origin_half_cell(self):
        src = _ROOT / "evaluation" / "logistics" / "map_coords" / "warehouse_slam_v1" / "map" / "sort_warehouse_racks_v1.yaml"
        path = _launch._amcl_map_copy(src)
        self.addCleanup(os.remove, path)
        a, b = _load(src), _load(path)
        r = a["resolution"]
        self.assertEqual(b["resolution"], r)
        self.assertAlmostEqual(b["origin"][0] - a["origin"][0], r / 2)
        self.assertAlmostEqual(b["origin"][1] - a["origin"][1], r / 2)
        self.assertEqual(Path(b["image"]), (src.parent / a["image"]).resolve())



@unittest.skipIf(_launch is None, "ROS launch 없음")
class BondTimeoutTest(unittest.TestCase):
    """Nav2 수명 관리자 heartbeat 한도(벽시계)를 낮은 RTF에서도 버티게 30 s로, 묶음 안 노드에만."""

    def test_nav2_group_sets_bond_timeout(self):
        from launch import LaunchContext
        from launch.actions import DeclareLaunchArgument, GroupAction
        from launch_ros.actions import Node, SetParameter

        ctx = LaunchContext()
        for a in _launch.generate_launch_description().entities:
            if isinstance(a, DeclareLaunchArgument):
                ctx.launch_configurations[a.name] = a.default_value[0].perform(ctx)
        (group,) = _launch.nav2(ctx)
        self.assertIsInstance(group, GroupAction)
        self.assertTrue(group._GroupAction__scoped)
        acts = group.get_sub_entities()
        sp = [a for a in acts if isinstance(a, SetParameter)]
        self.assertEqual(len(sp), 1)
        sp[0].execute(ctx)
        self.assertIn(("bond_timeout", 30.0), ctx.launch_configurations["global_params"])
        self.assertLess(acts.index(sp[0]), min(i for i, a in enumerate(acts) if isinstance(a, Node)))   # 노드보다 먼저
        self.assertTrue(any(isinstance(a, Node) for a in acts))   # amcl_half_cell 기본 true: 관리자도 묶음 안


class ShutdownTimeoutTest(unittest.TestCase):
    """F15: 바깥 launch의 SIGTERM(5 s)보다 먼저 자식을 SIGKILL까지 정리하도록 최상위에서 종료 대기를 줄임."""

    def test_top_level_kill_timeouts_under_outer_sigterm(self):
        from launch import LaunchContext
        from launch.actions import SetLaunchConfiguration

        ctx = LaunchContext()
        for a in _launch.generate_launch_description().entities:
            if isinstance(a, SetLaunchConfiguration):
                a.execute(ctx)
        total = float(ctx.launch_configurations["sigterm_timeout"]) + float(ctx.launch_configurations["sigkill_timeout"])
        self.assertLess(total, 5.0)   # launch 기본 sigterm_timeout 5 s(바깥이 안쪽 ros2 launch에 SIGTERM 보내는 시각)


@unittest.skipIf(_launch is None, "ROS launch 없음")
class SpawnWorldTest(unittest.TestCase):
    """D 창고 월드에 든 amr1을 빼야 B가 이름공간 붙여 만든 로봇과 겹치지 않음(B 단독 실행, 12/15)."""

    def test_warehouse_world_copy_has_no_amr1(self):
        src = _ROOT / "simulation" / "rack_preview" / "worlds" / "sort_warehouse_racks.sdf"
        self.assertIn("<name>amr1</name>", src.read_text())
        out = Path(_launch.spawn_world(str(src), "amr1"))
        self.assertNotEqual(out, src)
        text = out.read_text()
        self.assertNotIn("<name>amr1</name>", text)
        self.assertIn("<name>pallet_p1</name>", text)   # 다른 모델은 그대로

    def test_world_without_robot_is_unchanged(self):
        src = str(_ROOT / "simulation" / "worlds" / "amr_empty.sdf")
        self.assertEqual(_launch.spawn_world(src, "amr1"), src)


if __name__ == "__main__":
    unittest.main()
