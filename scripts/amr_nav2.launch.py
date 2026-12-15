"""이동 로봇(amr1)을 Gazebo에 띄우고 Nav2(지도·AMCL·경로·도킹)를 함께 켠다 (B파트 담당자, 인식·주행).

통합 = 창고 판(2026-12-10 결정, 강의실 판 기본값은 지움). 지도·배치·도킹 자리는 D파트 담당자 창고 후보
evaluation/logistics/map_coords/warehouse_slam_v1/(지도 map/sort_warehouse_racks_v1.yaml, 배치 nav2/candidate_layout.yaml),
월드는 simulation/rack_preview/worlds/sort_warehouse_racks.sdf(world 이름 sort_cell), 도킹 목록은 config/nav2/docks.yaml(창고 값).
기본 시작 자세 = AISLE_B_L (−6.225, 2.80, +π/2)(D 창고 Nav2 격리 시험 run_nav2_v1.sh와 같음).
x·y·yaw는 로봇 생성 위치와 AMCL 초기 위치에 함께 쓰인다. 로봇을 다른 곳에 두면 둘 다 그 값으로 넘긴다.

    source /opt/ros/jazzy/setup.bash
    # 창고 월드 + 로봇 생성 + Nav2 (헤드리스, 모두 기본값)
    ros2 launch scripts/amr_nav2.launch.py
    # 통합: 월드는 C 스택(c_stack.launch.py)이 이미 띄움 → 로봇 생성 + Nav2만
    ros2 launch scripts/amr_nav2.launch.py start_world:=false
    # 파레트 다리 인식기(b_pallet_dock_detector.py)·레일 인식기·외곽 전환(b_footprint_switcher.py)은 기본으로 함께 뜸.
    # 끄려면 dock_detector:=false / rail_detector:=false / footprint_switcher:=false. 인식기 스캔 토픽: pallet_scan:= / rail_scan:= (기본 scan)
    # 충돌 감시는 A 다리 지우기 필터의 scan_filtered를 받음(B-19). 필터(eyetoarm_amr launch) 없이 띄우면 nav_scan:=scan
    # 로봇은 따로 띄워 두고 Nav2만
    ros2 launch scripts/amr_nav2.launch.py spawn:=false x:=<로봇 x> y:=<로봇 y> yaw:=<로봇 yaw>
    # 화면으로 보기 (다른 터미널, 실행 중인 시뮬레이션에 붙음)
    gz sim -g

로봇 생성은 scripts/amr_spawn.launch.py(A파트 담당자)를 그대로 쓴다. Nav2는 nav2_bringup의 bringup_launch.py를
이름공간(기본 amr1)으로 켜며, 설정은 config/nav2/amr_nav2_params.yaml, 도킹 목록은 config/nav2/docks.yaml.
AMCL 초기 위치, dock_database 경로, 기본 BT 경로(config/nav2/bt/)는 이 launch가 설정 사본에 채운다.
도킹 준비 자세처럼 정밀하게 서야 하면 navigate_to_pose 요청의 behavior_tree에
config/nav2/bt/b_nav_to_pose_precise.xml 절대 경로를 넣는다(도착 허용 precise_goal_checker, A 협업 요청 B-16).

시험 예:
    ros2 action send_goal /amr1/navigate_to_pose nav2_msgs/action/NavigateToPose \
      "{pose: {header: {frame_id: map}, pose: {position: {x: 0.16, y: -1.15}, orientation: {z: 0.7071, w: 0.7071}}}}"
    ros2 action send_goal /amr1/dock_robot nav2_msgs/action/DockRobot "{dock_id: CELL_1, navigate_to_staging_pose: true}"
"""
import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, OpaqueFunction, SetLaunchConfiguration, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

ROOT = Path(__file__).resolve().parent.parent
WH = ROOT / "evaluation" / "logistics" / "map_coords" / "warehouse_slam_v1"   # D 창고 후보(통합 판)
NAV2_CFG = ROOT / "config" / "nav2"
BT_DIR = NAV2_CFG / "bt"


def _params_copy(params_file: Path, docks_file: Path, x: float, y: float, yaw: float, nav_scan: str = "",
                 namespace: str = "amr1", amcl_map_topic: str = "") -> str:
    """설정 사본에 AMCL 초기 위치와 dock_database 경로를 넣어 임시 파일로 쓴다.
    nav_scan이 있으면 충돌 감시 스캔 토픽을 그것으로 바꿈(B-19, 비우면 설정 파일 값 scan_filtered).
    비용 지도 스캔 토픽이 상대 이름이면 /<namespace>/…로 바꿈(B-21: 상대 이름은 /amr1/local_costmap/scan으로 풀려 아무것도 못 받음).
    amcl_map_topic이 있으면 AMCL이 그 지도를 받음(반 칸 보정 지도, _amcl_map_copy)."""
    data = yaml.safe_load(params_file.read_text())
    if nav_scan:
        data["collision_monitor"]["ros__parameters"]["scan"]["topic"] = nav_scan
    ns = namespace.strip("/")
    for cm, layer in (("local_costmap", "voxel_layer"), ("global_costmap", "obstacle_layer")):
        src = data[cm][cm]["ros__parameters"][layer]["scan"]
        if not src["topic"].startswith("/"):
            src["topic"] = f"/{ns}/{src['topic']}" if ns else f"/{src['topic']}"
    if amcl_map_topic:
        data["amcl"]["ros__parameters"]["map_topic"] = amcl_map_topic
    data["amcl"]["ros__parameters"]["initial_pose"] = {"x": x, "y": y, "z": 0.0, "yaw": yaw}
    data["docking_server"]["ros__parameters"]["dock_database"] = str(docks_file)
    # 도착 판정이 둘이라 기본 BT도 판정 이름을 넣은 B 사본을 씀(B-16). 정밀 BT는 BT_DIR/b_nav_to_pose_precise.xml
    bt = data["bt_navigator"]["ros__parameters"]
    bt["default_nav_to_pose_bt_xml"] = str(BT_DIR / "b_nav_to_pose.xml")
    bt["default_nav_through_poses_bt_xml"] = str(BT_DIR / "b_nav_through_poses.xml")
    fd, path = tempfile.mkstemp(prefix="amr_nav2_params_", suffix=".yaml")
    with open(fd, "w") as f:
        yaml.safe_dump(data, f, sort_keys=False)
    return path


def _amcl_map_copy(map_yaml: Path) -> str:
    """AMCL 전용 지도 사본: 원점만 +해상도/2(x·y), 그림은 원본 그대로.
    nav2_amcl 1.3.14 map.hpp MAP_WXGX·MAP_GXWX는 칸 i를 origin + i·res(모서리)로 보는데, map_server·비용 지도·지도 제작은
    칸 가운데 origin + (i+0.5)·res라 AMCL만 반 칸 어긋남(D 창고 시험 RESULT.md: 보정 없으면 PRE 3/6, 있으면 6/6)."""
    d = yaml.safe_load(map_yaml.read_text())
    res = float(d["resolution"])
    d["origin"] = [d["origin"][0] + res / 2, d["origin"][1] + res / 2, d["origin"][2]]
    d["image"] = str((map_yaml.parent / d["image"]).resolve())
    fd, path = tempfile.mkstemp(prefix="amr_amcl_map_", suffix=".yaml")
    with open(fd, "w") as f:
        yaml.safe_dump(d, f, sort_keys=False)
    return path


def nav2(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    x, y, yaw = float(lc("x")), float(lc("y")), float(lc("yaw"))
    ns = lc("namespace").strip("/")
    half = lc("amcl_half_cell").lower() == "true"
    amcl_topic = (f"/{ns}/amcl_map" if ns else "/amcl_map") if half else ""
    params = _params_copy(Path(lc("params_file")), Path(lc("docks")), x, y, yaw, lc("nav_scan"), ns, amcl_topic)
    bringup = Path(get_package_share_directory("nav2_bringup")) / "launch" / "bringup_launch.py"
    extra = []
    if half:   # AMCL 전용 지도 서버(자기 수명 관리자). 비용 지도·keepout은 원래 /<ns>/map 그대로
        extra = [
            Node(package="nav2_map_server", executable="map_server", name="amcl_map_server", namespace=ns,
                 output="screen", parameters=[{"yaml_filename": _amcl_map_copy(Path(lc("map"))),
                                               "topic_name": "amcl_map", "frame_id": "map", "use_sim_time": True}]),
            Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_amcl_map",
                 namespace=ns, output="screen",
                 parameters=[{"autostart": True, "node_names": ["amcl_map_server"], "use_sim_time": True}]),
        ]
    # Nav2 기본 bond_timeout 4 s는 벽시계라 통합 RTF 0.06(부하 30)에서 heartbeat가 늦어 내비 노드가 모두 꺼짐 → 30 s
    return [GroupAction(scoped=True, actions=[SetParameter(name="bond_timeout", value=30.0)] + extra + [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(bringup)),
        launch_arguments={
            "namespace": lc("namespace"),
            "use_namespace": "True",
            "map": lc("map"),
            "params_file": params,
            "use_sim_time": "True",
            "autostart": "True",
            "use_composition": "False",
        }.items(),
    )])]


def spawn_world(world: str, name: str) -> str:
    """월드를 새로 띄울 때 쓸 월드 경로. 월드에 같은 이름(name) 로봇 include가 하나 있으면 뺀 사본 경로.

    D 창고 월드는 amr1을 이름공간 없이 품고 있어(/scan·/cmd_vel·/odom) B가 이름공간을 붙여 만든 로봇과 겹치고
    Nav2가 odom TF를 못 받음(12/15 확인). 통합 스택과 같은 함수(integration_setup.strip_world_model)로 뺀다.
    없거나 둘 이상이면 원래 월드 그대로(예: amr_pallet_test.sdf).
    """
    import sys
    sys.path.insert(0, str(ROOT / "scripts"))
    from integration_setup import strip_world_model

    text = Path(world).read_text(encoding="utf-8")
    try:
        out = strip_world_model(text, name)
    except ValueError:
        return world
    copy = Path(tempfile.gettempdir()) / f"b_{name}_{Path(world).name}"
    copy.write_text(out, encoding="utf-8")
    return str(copy)


def _spawn(context):
    lc = lambda k: LaunchConfiguration(k).perform(context)  # noqa: E731
    world = lc("world")
    if lc("start_world").lower() == "true":
        world = spawn_world(world, lc("namespace").strip("/") or "amr1")
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(ROOT / "scripts" / "amr_spawn.launch.py")),
        launch_arguments={
            "namespace": lc("namespace"),
            "start_world": lc("start_world"),
            "world": world,
            "world_name": lc("world_name"),
            "x": lc("x"),
            "y": lc("y"),
            "yaw": lc("yaw"),
            "pallets": lc("pallets"),
        }.items(),
        condition=IfCondition(LaunchConfiguration("spawn")),
    )]


def generate_launch_description():
    spawn = OpaqueFunction(function=_spawn)
    return LaunchDescription([
        # 통합 스택은 이 launch를 별도 프로세스로 띄우고 Ctrl+C 5 s 뒤 SIGTERM을 보낸다. SIGTERM 받은 launch는 자식을 두고
        # 바로 끝나므로(launch_service._on_sigterm), 기본 5+5 s면 종료 중 멈춘 velocity_smoother가 남는다(F15) → 4 s 안에 정리
        SetLaunchConfiguration("sigterm_timeout", "2.0"),
        SetLaunchConfiguration("sigkill_timeout", "2.0"),
        # 창고 월드의 랙·벨트 모델(model://conveyor_belt_compact_6m 등) — integration_stack과 같은 경로
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(ROOT / "simulation" / "rack_preview" / "models")),
        DeclareLaunchArgument("namespace", default_value="amr1"),
        DeclareLaunchArgument("spawn", default_value="true", description="true면 amr_spawn.launch.py로 로봇 생성"),
        DeclareLaunchArgument("start_world", default_value="true", description="true면 월드도 새로 띄움(헤드리스)"),
        DeclareLaunchArgument("world", default_value=str(ROOT / "simulation" / "rack_preview" / "worlds" / "sort_warehouse_racks.sdf")),
        DeclareLaunchArgument("world_name", default_value="sort_cell"),
        DeclareLaunchArgument("map", default_value=str(WH / "map" / "sort_warehouse_racks_v1.yaml"),
                              description="D파트 담당자 저장 지도 .yaml (기본 창고 후보 지도)"),
        DeclareLaunchArgument("params_file", default_value=str(NAV2_CFG / "amr_nav2_params.yaml")),
        DeclareLaunchArgument("docks", default_value=str(NAV2_CFG / "docks.yaml")),
        DeclareLaunchArgument("x", default_value="-6.225"),   # AISLE_B_L(D 창고 후보)
        DeclareLaunchArgument("y", default_value="2.80"),
        DeclareLaunchArgument("yaw", default_value="1.5708"),
        DeclareLaunchArgument("pallets", default_value="pallet_p1,pallet_p2",
                              description="붙이기 토픽 브리지를 만들 파레트 모델 이름(쉼표, amr_spawn으로 넘김). integration_stack 기본과 같음"),
        DeclareLaunchArgument("dock_detector", default_value="true",
                              description="true면 파레트 다리 인식기(detected_dock_pose)를 함께 띄움"),
        DeclareLaunchArgument("rail_detector", default_value="true",
                              description="true면 셀 내려놓기용 벨트 레일 인식기(파레트를 들었을 때만 detected_dock_pose)를 띄움"),
        DeclareLaunchArgument("pallet_scan", default_value="scan",
                              description="파레트 인식기 스캔 토픽(들기 전에만 돌아 원래 scan, B-19 ②)"),
        DeclareLaunchArgument("rail_scan", default_value="scan",
                              description="레일 인식기 스캔 토픽. A 다리 지우기 필터가 생기면 scan_filtered (B-19 ②)"),
        DeclareLaunchArgument("amcl_half_cell", default_value="true",
                              description="true면 AMCL만 원점 +해상도/2 지도 사본을 받음(nav2_amcl 칸 모서리 규약 보정, D RESULT.md)"),
        DeclareLaunchArgument("nav_scan", default_value="",
                              description="충돌 감시 스캔 토픽. 비우면 설정 파일 값 scan_filtered(A 다리 지우기 필터, "
                                          "eyetoarm_amr launch가 띄움). 필터 없이 이 launch만 띄우면 scan (B-19)"),
        DeclareLaunchArgument("footprint_switcher", default_value="true",
                              description="true면 들기 상태(lift/load_state lifted)에 따라 Nav2 외곽을 바꾸는 노드를 띄움"),
        DeclareLaunchArgument("nav2_delay_s", default_value="5.0", description="로봇·브리지가 뜬 뒤 Nav2를 켜기까지 기다림"),
        spawn,
        ExecuteProcess(cmd=["python3", str(ROOT / "scripts" / "b_pallet_dock_detector.py"),
                            "--ns", LaunchConfiguration("namespace"), "--scan", LaunchConfiguration("pallet_scan"),
                            "--ros-args", "-p", "use_sim_time:=true"],   # 요청 시각을 스캔과 같은 sim 시계로(12/11 T3)
                       output="screen", condition=IfCondition(LaunchConfiguration("dock_detector"))),
        # 두 인식기는 같은 토픽(detected_dock_pose)을 내지만 load_state attached로 번갈아 냄(파레트: 안 들었을 때, 레일: 들었을 때)
        ExecuteProcess(cmd=["python3", str(ROOT / "scripts" / "b_rail_dock_detector.py"),
                            "--ns", LaunchConfiguration("namespace"), "--scan", LaunchConfiguration("rail_scan")],
                       output="screen", condition=IfCondition(LaunchConfiguration("rail_detector"))),
        ExecuteProcess(cmd=["python3", str(ROOT / "scripts" / "b_footprint_switcher.py"),
                            "--ns", LaunchConfiguration("namespace")],
                       output="screen", condition=IfCondition(LaunchConfiguration("footprint_switcher"))),
        TimerAction(period=LaunchConfiguration("nav2_delay_s"), actions=[OpaqueFunction(function=nav2)]),
    ])
