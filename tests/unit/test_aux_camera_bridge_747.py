"""#747 보조 카메라 lazy 다리·영상 중계 구독 방식 launch 시험.

sim_sort_cell.launch.py의 parameter_bridge 묶음(기본은 이전과 같은 다리 하나)과 c_stack.launch.py가 두 인자를
하위 launch·중계기 명령으로 넘기는지 본다. ROS launch 패키지가 없으면 건너뛴다(미검증으로 보고).
"""
import importlib.util
import sys
from pathlib import Path

import pytest

pytest.importorskip("launch.actions")
try:
    from launch import LaunchContext  # noqa: E402
    from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription  # noqa: E402
    from launch.conditions import InvalidConditionExpressionError  # noqa: E402
    from launch_ros.actions import Node  # noqa: E402
    from ament_index_python.packages import PackageNotFoundError  # noqa: E402
except ImportError:
    pytest.skip("ROS launch 패키지가 온전하지 않음", allow_module_level=True)

_ROOT = Path(__file__).resolve().parents[2]

# 이전 단일 다리 항목(#747 전 sim_sort_cell.launch.py 그대로, 순서 포함)
_OLD_ARM_BRIDGE = [
    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
    "/link_cam/image@sensor_msgs/msg/Image[gz.msgs.Image",
    "/link_cam/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
    "/gripper_cam/image@sensor_msgs/msg/Image[gz.msgs.Image",
    "/gripper_cam/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
    "/gripper_cam/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
    "/overview_cam/image@sensor_msgs/msg/Image[gz.msgs.Image",
]


def _load(name, path):
    """파일 경로로 launch 모듈을 불러 돌려준다."""
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    try:
        spec.loader.exec_module(mod)
    except PackageNotFoundError as exc:
        pytest.skip(f"ROS 패키지 환경 없음: {exc}")
    return mod


def _sim():
    """sim_sort_cell.launch.py 모듈."""
    return _load("sim_sort_cell_under_test_747", _ROOT / "scripts" / "sim_sort_cell.launch.py")


def _text(value):
    """문자열·치환 목록을 한 문자열로."""
    if isinstance(value, str):
        return value
    if isinstance(value, (list, tuple)):
        return "".join(_text(v) for v in value)
    return value.text if hasattr(value, "text") else str(value)


def _entities(mod):
    """LaunchDescription 항목. ROS 패키지(ur_description 등)가 없으면 건너뛴다."""
    try:
        return mod.generate_launch_description().entities
    except PackageNotFoundError as exc:
        pytest.skip(f"ROS 패키지 환경 없음: {exc}")


def _bridges(mod, **values):
    """_bridge_actions가 만든 다리 노드: [(인자 목록, lazy 매개변수 사전 또는 None)]."""
    context = LaunchContext()
    context.launch_configurations.update({"arm": "true", "aux_camera_lazy": "false", **values})
    found = []
    for node in mod._bridge_actions(context):
        assert isinstance(node, Node)
        assert _text(node.node_executable) == "parameter_bridge"
        args = [_text(a) for a in node._Node__arguments]
        params = {}
        for group in node._Node__parameters or ():   # 정규화된 매개변수: {(치환,...): 값}
            params.update({_text(key): value for key, value in group.items()})
        found.append((args, params))
    return found


def test_default_bridge_is_the_previous_single_bridge():
    """lazy 기본(꺼짐)은 이전과 같은 항목·순서의 다리 하나이고 lazy 매개변수가 없다."""
    mod = _sim()

    assert mod.bridge_specs(True, False) == [(tuple(_OLD_ARM_BRIDGE), False)]
    bridges = _bridges(mod)
    assert len(bridges) == 1
    assert bridges[0][0] == _OLD_ARM_BRIDGE
    assert not bridges[0][1]


def test_arm_off_keeps_clock_only_regardless_of_lazy():
    """팔을 끄면 lazy 값과 무관하게 /clock 다리 하나만 띄운다(이전과 같음)."""
    mod = _sim()

    for lazy in (False, True):
        assert mod.bridge_specs(False, lazy) == [((_OLD_ARM_BRIDGE[0],), False)]
    assert [b[0] for b in _bridges(mod, arm="false", aux_camera_lazy="true")] == [[_OLD_ARM_BRIDGE[0]]]


def test_lazy_moves_only_gripper_rgb_and_overview_to_a_lazy_bridge():
    """lazy를 켜면 그리퍼 RGB·고정 관전만 lazy 다리로 가고, 나머지는 늘 받는 다리에 남으며 합은 이전과 같다."""
    mod = _sim()
    moved = {"/gripper_cam/image@sensor_msgs/msg/Image[gz.msgs.Image",
             "/overview_cam/image@sensor_msgs/msg/Image[gz.msgs.Image"}

    (eager, eager_lazy), (lazy_items, lazy_flag) = mod.bridge_specs(True, True)
    assert eager_lazy is False and lazy_flag is True
    assert set(lazy_items) == moved
    assert list(eager) == [item for item in _OLD_ARM_BRIDGE if item not in moved]

    bridges = _bridges(mod, aux_camera_lazy="true")
    assert len(bridges) == 2
    assert not bridges[0][1]
    assert bridges[1][1] == {"lazy": True}


def test_bad_lazy_value_stops_launch():
    """aux_camera_lazy 오타는 IfCondition과 같은 규칙으로 오류가 난다."""
    mod = _sim()

    with pytest.raises(InvalidConditionExpressionError):
        _bridges(mod, aux_camera_lazy="maybe")


def test_sim_declares_lazy_argument_default_false():
    """sim_sort_cell은 aux_camera_lazy를 기본 false로 선언한다."""
    declared = {e.name: e.default_value for e in _entities(_sim()) if isinstance(e, DeclareLaunchArgument)}

    assert _text(declared["aux_camera_lazy"]) == "false"


def test_c_stack_declares_and_forwards_both_arguments():
    """c_stack은 두 인자를 선언하고 lazy는 sim_sort_cell에, 구독 방식은 display_relay --aux-cameras로 넘긴다."""
    mod = _load("c_stack_under_test_747", _ROOT / "scripts" / "c_stack.launch.py")
    entities = _entities(mod)

    declared = {e.name: _text(e.default_value) for e in entities if isinstance(e, DeclareLaunchArgument)}
    assert declared["aux_camera_lazy"] == "false"
    assert declared["relay_aux_cameras"] == "on-demand"

    context = LaunchContext()
    context.launch_configurations.update({"aux_camera_lazy": "true", "relay_aux_cameras": "always"})

    sim = [e for e in entities if isinstance(e, IncludeLaunchDescription)
           and "sim_sort_cell" in _text(e.launch_description_source._LaunchDescriptionSource__location)]
    assert len(sim) == 1
    args = {_text(k): v for k, v in sim[0].launch_arguments}
    assert args["aux_camera_lazy"].perform(context) == "true"

    relay = [e for e in entities if isinstance(e, ExecuteProcess)
             and any("display_relay" in _text(part) for part in e.cmd)]
    assert len(relay) == 1
    cmd = ["".join(sub.perform(context) for sub in part) for part in relay[0].cmd]
    assert cmd[1:] == ["--aux-cameras", "always"]
