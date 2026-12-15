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
clock_rate_hz:=100처럼 0보다 크게 주면 그 /clock을 다리 대신 gz_clock_relay가 솎아 낸다(#752a, 기본 0 = 다리).

파레트 붙이기(#506): pallets:=pallet_bolt_a,pallet_bolt_b,pallet_nut 처럼 파레트 모델 이름을 주면 파레트마다
    /amr1/pallet/<파레트>/attach·detach (std_msgs/Empty, ROS→Gazebo)   /amr1/pallet/<파레트>/state (std_msgs/String)
브리지를 잇는다. pallet_plugins_in_sdf:=true면 생성 SDF에 DetachableJoint 플러그인을 넣는다(불러올 때 바로 붙는지는
Gazebo 확인 대상 — 결과는 로봇 실행 상세설계 §4.3). false면 도킹 뒤 scripts/amr_sdf.py attach_system_request로
실행 중에 붙인다.
    # 파레트 시험 월드
    ros2 launch scripts/amr_spawn.launch.py world:=simulation/worlds/amr_pallet_test.sdf world_name:=amr_pallet_test \
        pallets:=pallet_bolt_a,pallet_bolt_b,pallet_nut

이동 로봇 카메라(A 결정 12-16): amr_camera:=true면 앞 범퍼에 RGB-D 카메라를 넣고
    /amr1/camera/image·/amr1/camera/depth_image (sensor_msgs/Image, lazy 다리 amr_camera_bridge)
    /amr1/tf_static (base_link→amr_cam_optical_frame)
을 더한다. 다리 설정 YAML 항목마다 lazy: true 라 구독자가 있을 때만 Gazebo가 카메라를 그린다(실행 인자로 항목을 주면
lazy 매개변수가 무시된다). 기본 false면 생성 SDF·다리·TF가 예전과 같다.
"""
import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition, evaluate_condition_expression
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, str(Path(__file__).resolve().parent))
import amr_sdf  # noqa: E402
import gz_clock_relay  # noqa: E402  #752a /clock 솎기 중계기

SIM = Path(__file__).resolve().parent.parent / "simulation"


def robot(context):
    """이름공간 사본 SDF·브리지 설정을 만들고 생성·브리지·고정 TF 노드를 돌려준다."""
    ns = LaunchConfiguration("namespace").perform(context).strip("/")
    world_name = LaunchConfiguration("world_name").perform(context)
    pallets = [p.strip() for p in LaunchConfiguration("pallets").perform(context).split(",") if p.strip()]
    in_sdf = LaunchConfiguration("pallet_plugins_in_sdf").perform(context).lower() in ("1", "true", "yes")
    # 인자를 선언하지 않은 상위 launch에서도 쓰이게 기본값 false(IfCondition과 같은 규칙, 그 밖의 값은 오류)
    camera = evaluate_condition_expression(context, [LaunchConfiguration("amr_camera", default="false")])

    # 카메라를 끄면 예전과 똑같은 호출(생성 SDF 글이 바이트 단위로 같다)
    if camera:
        sdf_path = amr_sdf.make_robot_sdf(ns, pallets=pallets if in_sdf else (), camera=True)
    else:
        sdf_path = amr_sdf.make_robot_sdf(ns, pallets=pallets if in_sdf else ())
    bridge_path = amr_sdf.write_bridge_yaml(ns, pallets)
    remap_tf = [("/tf", "tf"), ("/tf_static", "tf_static")]

    # #752b: 다리·고정 TF는 노드 시계를 쓰지 않으므로 끌 수 있게 둔다(기본 true = 전과 같음, 근거는 인자 설명)
    on = lambda name: LaunchConfiguration(name).perform(context).lower() in ("1", "true", "yes")  # noqa: E731
    bridge_sim_time, static_tf_sim_time = on("bridge_sim_time"), on("static_tf_sim_time")

    nodes = [
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-world", world_name, "-file", sdf_path, "-name", ns or "amr_lowdeck",
                        "-x", LaunchConfiguration("x").perform(context), "-y", LaunchConfiguration("y").perform(context),
                        "-z", "0.0", "-Y", LaunchConfiguration("yaw").perform(context)]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", namespace=ns, name="amr_bridge", output="screen",
             parameters=[{"config_file": bridge_path, "use_sim_time": bridge_sim_time}]),
    ]
    for frame, x, y, z in amr_sdf.SENSOR_FRAMES:
        nodes.append(Node(package="tf2_ros", executable="static_transform_publisher", namespace=ns,
                          name=f"{frame}_tf", output="log", remappings=remap_tf,
                          parameters=[{"use_sim_time": static_tf_sim_time}],
                          arguments=["--x", str(x), "--y", str(y), "--z", str(z),
                                     "--frame-id", "base_link", "--child-frame-id", frame]))

    if camera:
        nodes += camera_nodes(ns, remap_tf, bridge_sim_time, static_tf_sim_time)
    return nodes


def camera_nodes(ns, remap_tf, bridge_sim_time, static_tf_sim_time):
    """amr_camera:=true일 때 더하는 노드: 색·깊이 lazy 다리 하나와 광학 프레임 고정 TF 하나.

    다리는 늘 받는 amr_bridge와 따로 둔다. config_file YAML 항목마다 lazy: true 라 parameter_bridge가 ROS 구독자가
    생길 때만 Gazebo 토픽을 구독한다. 그래서 영상 중계가 구독을 끊으면 Gazebo도 카메라를 그리지 않는다.
    항목을 실행 인자로 주고 노드 매개변수 lazy 를 붙이면 ros_gz_bridge 1.0.24 가 lazy 를 무시한다(「Lazy 0」, 12-16 재현)."""
    x, y, z = amr_sdf.CAMERA_POSE
    roll, pitch, yaw = amr_sdf.CAMERA_OPTICAL_RPY
    return [
        Node(package="ros_gz_bridge", executable="parameter_bridge", namespace=ns, name="amr_camera_bridge",
             output="screen",
             parameters=[{"config_file": amr_sdf.write_camera_bridge_yaml(ns), "use_sim_time": bridge_sim_time}]),
        Node(package="tf2_ros", executable="static_transform_publisher", namespace=ns,
             name=f"{amr_sdf.CAMERA_OPTICAL_FRAME}_tf", output="log", remappings=remap_tf,
             parameters=[{"use_sim_time": static_tf_sim_time}],
             arguments=["--x", str(x), "--y", str(y), "--z", str(z),
                        "--roll", str(roll), "--pitch", str(pitch), "--yaw", str(yaw),
                        "--frame-id", "base_link", "--child-frame-id", amr_sdf.CAMERA_OPTICAL_FRAME]),
    ]


def clock_actions(context):
    """start_world일 때만 /clock을 잇는다: clock_rate_hz가 0이면 다리(이전과 같음), 0보다 크면 중계기(#752a)."""
    # IfCondition과 같은 규칙(true/false/1/0, 그 밖은 오류)으로 읽는다
    if not evaluate_condition_expression(context, [LaunchConfiguration("start_world")]):
        return []

    rate = gz_clock_relay.parse_rate_arg(LaunchConfiguration("clock_rate_hz", default="0").perform(context))
    if rate > 0:
        return [ExecuteProcess(cmd=gz_clock_relay.relay_command(rate), name="gz_clock_relay", output="screen")]

    return [Node(package="ros_gz_bridge", executable="parameter_bridge", name="amr_clock_bridge", output="screen",
                 arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"])]


def generate_launch_description():
    start_world = LaunchConfiguration("start_world")
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="amr1", description="로봇 이름공간 = Gazebo 모델 이름"),
        DeclareLaunchArgument("start_world", default_value="true", description="true면 world를 새로 띄움(헤드리스)"),
        DeclareLaunchArgument("clock_rate_hz", default_value="0",
                              description="#752a: start_world일 때 0보다 크면 /clock을 다리 대신 gz_clock_relay가 솎아 냄"),
        DeclareLaunchArgument("world", default_value=str(SIM / "worlds" / "amr_empty.sdf")),
        DeclareLaunchArgument("world_name", default_value="amr_empty", description="생성할 월드 이름(SDF <world name>)"),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        DeclareLaunchArgument("pallets", default_value="", description="파레트 모델 이름들(쉼표), 붙이기 토픽 브리지"),
        DeclareLaunchArgument("bridge_sim_time", default_value="true",
                              description="#752b: false면 이동 로봇 다리가 /clock을 받지 않음. 다리는 Gazebo 메시지 시각을 "
                                          "그대로 옮기고(override_timestamps_with_wall_time 꺼짐) 노드 시계를 쓰지 않음"),
        DeclareLaunchArgument("static_tf_sim_time", default_value="true",
                              description="#752b: false면 센서 고정 TF 발행기가 /clock을 받지 않음. 고정 TF는 시각과 "
                                          "상관없이 늘 유효(tf2)하므로 발행 시각이 벽시계여도 됨"),
        DeclareLaunchArgument("pallet_plugins_in_sdf", default_value="false",
                              description="true면 DetachableJoint를 생성 SDF에 넣음"),
        DeclareLaunchArgument("amr_camera", default_value="false",
                              description="true면 앞 범퍼 RGB-D 카메라·lazy 영상 다리·광학 프레임 TF를 더함(false = 예전과 같음)"),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(SIM / "models")),
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET"),
        ExecuteProcess(cmd=["gz", "sim", "-s", "-r", LaunchConfiguration("world")], output="screen",
                       condition=IfCondition(start_world)),
        OpaqueFunction(function=clock_actions),
        OpaqueFunction(function=robot),
    ])
