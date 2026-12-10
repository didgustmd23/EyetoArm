"""이동 로봇(amr1)을 Gazebo에 띄우고 Nav2(지도·AMCL·경로·도킹)를 함께 켠다 (B파트 담당자, 인식·주행).

지도(.yaml/.pgm)·창고 배치·도킹 자리는 D파트 담당자, 월드 파일 반영은 A파트 담당자 몫이라 이 launch는 기본 지도를
갖지 않는다. map:= 은 반드시 넘긴다. D 지도는 config/logistics/map/sort_classroom_v<n>.yaml(12/3 첫 매핑),
월드는 simulation/worlds/sort_classroom.sdf(world 이름 sort_cell). 12/2 sort_warehouse_v0는 쓰지 않음(D 요청 DB-07).
시작 자세는 D 매핑 시작 자세와 같게 world (−2.975, 1.65, 0)(layout.yaml mapping_start_pose, DB-07).
x·y·yaw는 로봇 생성 위치와 AMCL 초기 위치에 함께 쓰인다. 기본값 (0, 0)은 강의실 월드에서 팔 받침 자리라 쓰지 않는다.

    source /opt/ros/jazzy/setup.bash
    # 월드 + 로봇 생성 + Nav2 (헤드리스)
    ros2 launch scripts/amr_nav2.launch.py world:=<sdf> world_name:=<이름> map:=<지도.yaml> x:=0 y:=0 yaw:=0
    # 강의실 월드 + D 지도 (D 시작 자세)
    ros2 launch scripts/amr_nav2.launch.py world:=simulation/worlds/sort_classroom.sdf world_name:=sort_cell \
      map:=config/logistics/map/sort_classroom_v0.yaml x:=-2.975 y:=1.65 yaw:=0.0
    # 파레트 다리 인식기(b_pallet_dock_detector.py)·외곽 전환(b_footprint_switcher.py)은 기본으로 함께 뜸.
    # 끄려면 dock_detector:=false / footprint_switcher:=false. 인식기 스캔 토픽: pallet_scan:= / rail_scan:= (기본 scan)
    # 충돌 감시는 A 다리 지우기 필터의 scan_filtered를 받음(B-19). 필터(eyetoarm_amr launch) 없이 띄우면 nav_scan:=scan
    # 로봇은 따로 띄워 두고 Nav2만
    ros2 launch scripts/amr_nav2.launch.py spawn:=false map:=<지도.yaml>
    # 창고 후보 판: 창고 지도와 도킹 DB를 함께 지정(기본 docks.yaml은 강의실 판)
    ros2 launch scripts/amr_nav2.launch.py spawn:=false map:=evaluation/logistics/map_coords/warehouse_slam_v1/map/sort_warehouse_racks_v1.yaml \
      docks:=evaluation/logistics/map_coords/warehouse_slam_v1/nav2/candidate_docks.yaml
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
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

ROOT = Path(__file__).resolve().parent.parent
NAV2_CFG = ROOT / "config" / "nav2"
BT_DIR = NAV2_CFG / "bt"


def _params_copy(params_file: Path, docks_file: Path, x: float, y: float, yaw: float, nav_scan: str = "") -> str:
    """설정 사본에 AMCL 초기 위치와 dock_database 경로를 넣어 임시 파일로 쓴다.
    nav_scan이 있으면 충돌 감시 스캔 토픽을 그것으로 바꿈(B-19, 비우면 설정 파일 값 scan_filtered)."""
    data = yaml.safe_load(params_file.read_text())
    if nav_scan:
        data["collision_monitor"]["ros__parameters"]["scan"]["topic"] = nav_scan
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


def nav2(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    x, y, yaw = float(lc("x")), float(lc("y")), float(lc("yaw"))
    params = _params_copy(Path(lc("params_file")), Path(lc("docks")), x, y, yaw, lc("nav_scan"))
    bringup = Path(get_package_share_directory("nav2_bringup")) / "launch" / "bringup_launch.py"
    return [IncludeLaunchDescription(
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
    )]


def generate_launch_description():
    spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(ROOT / "scripts" / "amr_spawn.launch.py")),
        launch_arguments={
            "namespace": LaunchConfiguration("namespace"),
            "start_world": LaunchConfiguration("start_world"),
            "world": LaunchConfiguration("world"),
            "world_name": LaunchConfiguration("world_name"),
            "x": LaunchConfiguration("x"),
            "y": LaunchConfiguration("y"),
            "yaw": LaunchConfiguration("yaw"),
        }.items(),
        condition=IfCondition(LaunchConfiguration("spawn")),
    )
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="amr1"),
        DeclareLaunchArgument("spawn", default_value="true", description="true면 amr_spawn.launch.py로 로봇 생성"),
        DeclareLaunchArgument("start_world", default_value="true", description="true면 월드도 새로 띄움(헤드리스)"),
        DeclareLaunchArgument("world", default_value=str(ROOT / "simulation" / "worlds" / "amr_empty.sdf")),
        DeclareLaunchArgument("world_name", default_value="amr_empty"),
        DeclareLaunchArgument("map", description="D파트 담당자 저장 지도 .yaml (필수, 기본값 없음)"),
        DeclareLaunchArgument("params_file", default_value=str(NAV2_CFG / "amr_nav2_params.yaml")),
        DeclareLaunchArgument("docks", default_value=str(NAV2_CFG / "docks.yaml")),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        DeclareLaunchArgument("dock_detector", default_value="true",
                              description="true면 파레트 다리 인식기(detected_dock_pose)를 함께 띄움"),
        DeclareLaunchArgument("rail_detector", default_value="true",
                              description="true면 셀 내려놓기용 벨트 레일 인식기(파레트를 들었을 때만 detected_dock_pose)를 띄움"),
        DeclareLaunchArgument("pallet_scan", default_value="scan",
                              description="파레트 인식기 스캔 토픽(들기 전에만 돌아 원래 scan, B-19 ②)"),
        DeclareLaunchArgument("rail_scan", default_value="scan",
                              description="레일 인식기 스캔 토픽. A 다리 지우기 필터가 생기면 scan_filtered (B-19 ②)"),
        DeclareLaunchArgument("nav_scan", default_value="",
                              description="충돌 감시 스캔 토픽. 비우면 설정 파일 값 scan_filtered(A 다리 지우기 필터, "
                                          "eyetoarm_amr launch가 띄움). 필터 없이 이 launch만 띄우면 scan (B-19)"),
        DeclareLaunchArgument("footprint_switcher", default_value="true",
                              description="true면 들기 상태(lift/load_state lifted)에 따라 Nav2 외곽을 바꾸는 노드를 띄움"),
        DeclareLaunchArgument("nav2_delay_s", default_value="5.0", description="로봇·브리지가 뜬 뒤 Nav2를 켜기까지 기다림"),
        spawn,
        ExecuteProcess(cmd=["python3", str(ROOT / "scripts" / "b_pallet_dock_detector.py"),
                            "--ns", LaunchConfiguration("namespace"), "--scan", LaunchConfiguration("pallet_scan")],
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
