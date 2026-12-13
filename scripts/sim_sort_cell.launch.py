"""분류 셀 월드 + UR5e·2F-85 생성 + 제어기 기동 (D 외형 확인·데모, C 실행 구성의 대역).

    source /opt/ros/jazzy/setup.bash
    ros2 launch scripts/sim_sort_cell.launch.py            # GUI
    ros2 launch scripts/sim_sort_cell.launch.py gui:=false # 헤드리스(저사양)

Mesa 우회(#765): 기본으로 MESA_EXTENSION_OVERRIDE에 multi-draw-indirect 두 확장 숨김을 넣어 Gazebo 메모리 누수를 피한다.
셸에 이미 값이 있으면 그대로 두고, mesa_mdi_workaround:=false면 건드리지 않는다(통합 실행과 같은 처리, scripts/mesa_workaround.py).

DDS 설정: 이 launch는 모든 노드에 대용량 영상용 Fast DDS 프로필(config/dds/fastdds_large_image.xml)과
ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET을 준다(기본 SHM 512 KiB에서 2.76 MB 영상의 bridge 송신이 수 분 뒤 느려지는 문제, A #187·#191).
이 launch 밖에서 띄우는 영상 구독 프로세스(A run_pipeline, B·D 노드 등)도 같은 두 변수를 준다:
    export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
    export FASTRTPS_DEFAULT_PROFILES_FILE=<저장소>/config/dds/fastdds_large_image.xml
"""

import os
import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            SetEnvironmentVariable, Shutdown)
from launch.conditions import IfCondition, evaluate_condition_expression
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import ExecutableInPackage

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gz_clock_relay  # noqa: E402  #752a /clock 솎기 중계기
import mesa_workaround  # noqa: E402  #765 Mesa 우회(통합 실행과 같은 처리)

SIM = Path(__file__).resolve().parent.parent / "simulation"
DDS_PROFILE = Path(__file__).resolve().parent.parent / "config" / "dds" / "fastdds_large_image.xml"
ROBOT = SIM / "models" / "ur5e_2f85"

CLOCK_BRIDGE = "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"
# 팔 카메라 다리 항목(순서는 이전 단일 다리와 같다)
CAMERA_BRIDGES = (
    "/link_cam/image@sensor_msgs/msg/Image[gz.msgs.Image",
    "/link_cam/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
    "/gripper_cam/image@sensor_msgs/msg/Image[gz.msgs.Image",
    "/gripper_cam/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
    "/gripper_cam/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
    "/overview_cam/image@sensor_msgs/msg/Image[gz.msgs.Image",
)
# #747: aux_camera_lazy:=true일 때 따로 lazy 다리로 옮기는 표시 전용 영상(그리퍼 RGB·고정 관전)
LAZY_CAMERA_BRIDGES = (
    "/gripper_cam/image@sensor_msgs/msg/Image[gz.msgs.Image",
    "/overview_cam/image@sensor_msgs/msg/Image[gz.msgs.Image",
)


def bridge_specs(arm, aux_camera_lazy, clock_relay=False):
    """parameter_bridge 묶음 [(다리 항목, lazy)]. 기본(lazy 끔, 중계기 끔)은 이전과 같은 다리 하나다.

    lazy를 켜면 그리퍼 RGB·고정 관전 영상만 lazy 다리로 옮긴다: ROS 구독자가 없을 때 Gazebo 토픽을 받지 않는다.
    /clock·링크 카메라·그리퍼 깊이·카메라 정보는 늘 받는 다리에 남긴다.
    clock_relay(#752a)면 /clock 항목을 다리에서 빼고(중계기가 낸다), 항목이 비는 다리는 만들지 않는다.
    """
    clock = () if clock_relay else (CLOCK_BRIDGE,)
    if not arm:
        specs = [(clock, False)]
    elif not aux_camera_lazy:
        specs = [((*clock, *CAMERA_BRIDGES), False)]
    else:
        eager = tuple(item for item in CAMERA_BRIDGES if item not in LAZY_CAMERA_BRIDGES)
        specs = [((*clock, *eager), False), (LAZY_CAMERA_BRIDGES, True)]

    return [(items, lazy) for items, lazy in specs if items]


def _on(context, name):
    """launch 인자를 IfCondition과 같은 규칙(true/false/1/0, 그 밖은 오류)으로 읽는다."""
    return evaluate_condition_expression(context, [LaunchConfiguration(name)])


def _bridge_actions(context):
    """arm·aux_camera_lazy·clock_rate_hz 값으로 parameter_bridge 노드(와 /clock 중계기)를 만든다."""
    # #752a: clock_rate_hz > 0이면 /clock은 다리 대신 중계기가 그 빈도로 낸다(0 = 이전처럼 다리)
    rate = gz_clock_relay.parse_rate_arg(LaunchConfiguration("clock_rate_hz", default="0").perform(context))

    nodes = []
    for items, lazy in bridge_specs(_on(context, "arm"), _on(context, "aux_camera_lazy"), clock_relay=rate > 0):
        kwargs = {"parameters": [{"lazy": True}]} if lazy else {}
        nodes.append(Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
                          arguments=list(items), **kwargs))

    if rate > 0:
        nodes.append(ExecuteProcess(cmd=gz_clock_relay.relay_command(rate), name="gz_clock_relay", output="screen"))
    return nodes


def _mesa_actions(context):
    """Mesa 우회 환경 동작과 시작 기록 한 줄(#765). 셸 값·바깥 launch가 넣은 값은 덮지 않는다(scripts/mesa_workaround.py)."""
    return mesa_workaround.mesa_actions(_on(context, mesa_workaround.ARG_NAME))


def generate_launch_description():
    world = LaunchConfiguration("world")
    gui = LaunchConfiguration("gui")
    physics_engine = LaunchConfiguration("physics_engine")
    # false면 팔·제어기·카메라를 띄우지 않고 월드와 /clock 다리만 띄운다(통합 실행에서 분류 셀을 끈 판)
    arm = LaunchConfiguration("arm")

    description = Command([
        FindExecutable(name="xacro"), " ", str(ROBOT / "ur5e_2f85.urdf.xacro"),
        " simulation_controllers:=", str(ROBOT / "controllers.yaml"),
        ' link_camera_xyz:="', LaunchConfiguration("link_camera_xyz"), '"',
        ' link_camera_rpy:="', LaunchConfiguration("link_camera_rpy"), '"',
        ' gripper_camera_xyz:="', LaunchConfiguration("gripper_camera_xyz"), '"',
        ' gripper_camera_rpy:="', LaunchConfiguration("gripper_camera_rpy"), '"',
    ])
    robot_description = {"robot_description": ParameterValue(description, value_type=str)}

    # package://robotiq_description/... 메시를 Gazebo가 찾도록 share의 상위 폴더를 더한다
    resource_paths = {os.path.dirname(get_package_share_directory(p)) for p in ("robotiq_description", "ur_description")}

    def spawner(name):
        return Node(package="controller_manager", executable="spawner", condition=IfCondition(arm),
                    arguments=[name, "--controller-manager", "/controller_manager"], output="screen")

    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=str(SIM / "worlds" / "sort_cell.sdf")),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("arm", default_value="true",
                              description="false면 UR5e·제어기·카메라 없이 월드와 /clock 다리만 띄움"),
        DeclareLaunchArgument("aux_camera_lazy", default_value="false",
                              description="#747: true면 그리퍼 RGB·고정 관전 영상을 lazy 다리로 옮김(ROS 구독자가 없으면 "
                                          "Gazebo 토픽을 받지 않음). 기본 false = 이전과 같은 다리 하나"),
        DeclareLaunchArgument("clock_rate_hz", default_value="0",
                              description="#752a: 0보다 크면 /clock을 다리 대신 gz_clock_relay가 초당 이 횟수까지 솎아 냄"
                                          "(Gazebo는 물리 걸음마다 냄). 기본 0 = 이전과 같은 다리"),
        DeclareLaunchArgument(mesa_workaround.ARG_NAME, default_value="true",
                              description=mesa_workaround.ARG_DESCRIPTION),
        DeclareLaunchArgument("physics_engine", default_value="gz-physics-dartsim-plugin",
                              description="Gazebo physics engine"),
        DeclareLaunchArgument("link_camera_xyz", default_value="-0.3420864 -0.0601521 0.1400000",
                              description="upper_arm_link 기준 매립 시험 카메라 위치(m), 흰색 몸체 위쪽 옆면"),
        DeclareLaunchArgument("link_camera_rpy", default_value="1.5707963 0 -0.815927",
                              description="upper_arm_link 기준 자세(rad), 초기 대기 자세에서 정면 아래 약 43.3도"),
        DeclareLaunchArgument("gripper_camera_xyz", default_value="0 0 0.008",
                              description="robotiq_85_base_link 기준 앞면 중앙 매립 RGB-D 카메라 위치(m). 1/3 그리퍼 앞면 z 0.030 m 기준(xacro 기본값과 같음)"),
        DeclareLaunchArgument("gripper_camera_rpy", default_value="0 -1.57079632679 0",
                              description="그리퍼 기준 자세(rad), 기본값은 손가락 전방(+Z)을 봄"),
        # 대용량 영상용 DDS 설정(모듈 설명 참고). LOCALHOST에서는 rmw가 전송 설정을 덮어쓰므로 SUBNET과 함께 준다
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET"),
        SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", str(DDS_PROFILE)),
        # #765 Mesa 우회: Gazebo 서버·화면보다 먼저 넣어야 두 프로세스가 같은 값을 받는다
        OpaqueFunction(function=_mesa_actions),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(SIM / "models")),
        *[AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", p) for p in sorted(resource_paths)],
        ExecuteProcess(
            cmd=[ExecutableInPackage(package="ur5e_moveit_config", executable="eyetoarm_gz_server"),
                 world, physics_engine],
            name="gazebo_server", output="screen", sigterm_timeout="20",
        ),
        # ros_gz_sim의 gz_sim.launch.py는 /bin/sh -c로 감싸 띄워 SIGINT가 GUI에 닿지 않는다(SIGTERM까지 감). 직접 띄운다.
        # 창을 닫으면 전체를 끈다(이전 on_exit_shutdown:=true와 같음)
        ExecuteProcess(
            cmd=["gz", "sim", "-g", "--force-version", "8"],
            name="gazebo_gui", output="screen", condition=IfCondition(gui), on_exit=Shutdown(),
        ),
        # publish_frequency: /tf 발행 상한(기본 20 Hz). 카메라(sim 40 Hz)보다 낮으면 촬영 시각 TF를 다음 발행까지 기다려
        # 50 ms TF 대기 한도를 넘는 프레임이 생긴다. 50 Hz에서 tf_late 0, TF 대기 즉시 100%(A 측정 #197·#198)
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen", condition=IfCondition(arm),
             parameters=[{"use_sim_time": True, "publish_frequency": 50.0}, robot_description]),
        Node(package="ros_gz_sim", executable="create", output="screen", condition=IfCondition(arm),
             arguments=["-topic", "robot_description", "-name", "ur5e_2f85"]),
        # 팔을 끄면 /clock 다리만 띄운다(카메라는 팔에 붙어 있으므로 함께 뺌). aux_camera_lazy·clock_rate_hz는 bridge_specs 참고
        OpaqueFunction(function=_bridge_actions),
        spawner("joint_state_broadcaster"),
        spawner("joint_trajectory_controller"),
        spawner("gripper_controller"),
        # Gazebo world reset recreates gz_ros2_control's controller_manager;
        # this monitor respawns controllers when the services return.
        Node(package="robot_server_package", executable="controller_recovery", output="screen", condition=IfCondition(arm)),
    ])
