"""이동 로봇(amr_lowdeck) 1대를 Gazebo에 생성하고 ROS 2와 연결한다(4~5주차 C 기능, 계획서 §2.8 범위 2번).

    source /opt/ros/jazzy/setup.bash
    # 빈 월드를 새로 띄우고 로봇 생성(헤드리스)
    ros2 launch scripts/amr_spawn.launch.py
    # 이미 떠 있는 월드(예: sim_sort_cell.launch.py의 sort_cell)에 생성만
    ros2 launch scripts/amr_spawn.launch.py start_world:=false world_name:=sort_cell x:=2.0 y:=1.0

생성 뒤 ROS 토픽(이름공간 amr1 기본):
    /amr1/cmd_vel (geometry_msgs/TwistStamped, ROS→Gazebo)   /amr1/odom (nav_msgs/Odometry)
    /amr1/tf (base_link←odom)  /amr1/tf_static (base_link→lidar_link·imu_link)
    /amr1/scan (sensor_msgs/LaserScan)   /amr1/imu (sensor_msgs/Imu, 월드에 Imu 시스템이 있을 때)
    /amr1/joint_states   /amr1/lift/cmd_pos (std_msgs/Float64, 0~0.03 m, ROS→Gazebo)
start_world:=true면 /clock도 잇는다(이미 떠 있는 월드에서는 그 launch가 /clock을 잇는다).

파레트 붙이기(#506): pallets:=pallet_bolt_a,pallet_bolt_b,pallet_nut 처럼 파레트 모델 이름을 주면 파레트마다
    /amr1/pallet/<파레트>/attach·detach (std_msgs/Empty, ROS→Gazebo)   /amr1/pallet/<파레트>/state (std_msgs/String)
브리지를 잇는다. pallet_plugins_in_sdf:=true면 생성 SDF에 DetachableJoint 플러그인을 넣는다(불러올 때 바로 붙는지는
Gazebo 확인 대상 — 결과는 로봇 실행 상세설계 §4.3). false면 도킹 뒤 scripts/amr_sdf.py attach_system_request로
실행 중에 붙인다.

관절 상태 발행 상한(A/B 시험용, 기본 꺼짐): amr_joint_state_rate_hz:=50 처럼 주면 생성 SDF의 JointStatePublisher에만
<update_rate>를 넣는다. 기본 0은 상한 없음(매 물리 단계 발행)이라 예전과 같은 SDF를 만든다.
    # 파레트 시험 월드
    ros2 launch scripts/amr_spawn.launch.py world:=simulation/worlds/amr_pallet_test.sdf world_name:=amr_pallet_test \
        pallets:=pallet_bolt_a,pallet_bolt_b,pallet_nut
"""
import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, str(Path(__file__).resolve().parent))
import amr_sdf  # noqa: E402

SIM = Path(__file__).resolve().parent.parent / "simulation"


def robot(context):
    """이름공간 사본 SDF·브리지 설정을 만들고 생성·브리지·고정 TF 노드를 돌려준다."""
    ns = LaunchConfiguration("namespace").perform(context).strip("/")
    world_name = LaunchConfiguration("world_name").perform(context)
    pallets = [p.strip() for p in LaunchConfiguration("pallets").perform(context).split(",") if p.strip()]
    in_sdf = LaunchConfiguration("pallet_plugins_in_sdf").perform(context).lower() in ("1", "true", "yes")
    js_hz = amr_sdf.check_joint_state_rate_hz(LaunchConfiguration("amr_joint_state_rate_hz").perform(context))
    # 0(기본)이면 예전과 같은 호출(d_map_odom_grid.py의 make_robot_sdf 바꿔 끼우기와도 맞음)
    extra = {"joint_state_rate_hz": js_hz} if js_hz > 0 else {}
    sdf_path = amr_sdf.make_robot_sdf(ns, pallets=pallets if in_sdf else (), **extra)
    bridge_path = amr_sdf.write_bridge_yaml(ns, pallets)
    remap_tf = [("/tf", "tf"), ("/tf_static", "tf_static")]
    nodes = [
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-world", world_name, "-file", sdf_path, "-name", ns or "amr_lowdeck",
                        "-x", LaunchConfiguration("x").perform(context), "-y", LaunchConfiguration("y").perform(context),
                        "-z", "0.0", "-Y", LaunchConfiguration("yaw").perform(context)]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", namespace=ns, name="amr_bridge", output="screen",
             parameters=[{"config_file": bridge_path, "use_sim_time": True}]),
    ]
    for frame, x, y, z in amr_sdf.SENSOR_FRAMES:
        nodes.append(Node(package="tf2_ros", executable="static_transform_publisher", namespace=ns,
                          name=f"{frame}_tf", output="log", remappings=remap_tf,
                          parameters=[{"use_sim_time": True}],
                          arguments=["--x", str(x), "--y", str(y), "--z", str(z),
                                     "--frame-id", "base_link", "--child-frame-id", frame]))
    return nodes


def generate_launch_description():
    start_world = LaunchConfiguration("start_world")
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="amr1", description="로봇 이름공간 = Gazebo 모델 이름"),
        DeclareLaunchArgument("start_world", default_value="true", description="true면 world를 새로 띄움(헤드리스)"),
        DeclareLaunchArgument("world", default_value=str(SIM / "worlds" / "amr_empty.sdf")),
        DeclareLaunchArgument("world_name", default_value="amr_empty", description="생성할 월드 이름(SDF <world name>)"),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        DeclareLaunchArgument("pallets", default_value="", description="파레트 모델 이름들(쉼표), 붙이기 토픽 브리지"),
        DeclareLaunchArgument("pallet_plugins_in_sdf", default_value="false",
                              description="true면 DetachableJoint를 생성 SDF에 넣음"),
        DeclareLaunchArgument("amr_joint_state_rate_hz", default_value="0",
                              description="이동 로봇 joint_states 발행 상한(Hz, 시뮬 시간). 0이면 상한 없음(매 물리 단계, "
                                          "기존 동작). 후보 50. odom·TF·LiDAR·IMU는 그대로"),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(SIM / "models")),
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET"),
        ExecuteProcess(cmd=["gz", "sim", "-s", "-r", LaunchConfiguration("world")], output="screen",
                       condition=IfCondition(start_world)),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="amr_clock_bridge", output="screen",
             arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"], condition=IfCondition(start_world)),
        OpaqueFunction(function=robot),
    ])
