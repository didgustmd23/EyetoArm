"""4~5주차 통합 실행: 분류 셀 + 이동 로봇(생성·Nav2·연결부) + 중앙 에이전트를 한 줄로 띄운다(창고 판).

저장소 최상위에서:

    source /opt/ros/jazzy/setup.bash && source robot_ws/install/setup.bash
    ros2 launch scripts/integration_stack.launch.py                 # 전부, 헤드리스, MQTT 1883(이미 떠 있는 브로커)
    ros2 launch scripts/integration_stack.launch.py gui:=true       # Gazebo 화면 함께
    ros2 launch scripts/integration_stack.launch.py broker:=true mqtt_port:=18830 agent_config_dir:=<포트 18830 설정 폴더>
    ros2 launch scripts/integration_stack.launch.py cell:=false     # 분류 셀(팔·A 인식·C) 없이 월드 + 이동 로봇 + 에이전트
    ros2 launch scripts/integration_stack.launch.py camera_rate_hz:=20 amr_joint_state_rate_hz:=50   # 부하 줄인 선택 프로필

이 launch는 실행을 시작하지 않는다. 다 뜬 뒤 E에 시작 명령을 보내고 C 분류 실행을 연다(README 「통합 실행」).

무엇을 띄우나(인자로 켜고 끔):
- cell(true): scripts/c_stack.launch.py(Gazebo 월드·UR5e·MoveIt·A 인식·C 분류·TCP·영상 중계). 에이전트를 함께 띄우면
  C를 물류 연동 판(--logistics, 구역 잠금)으로 띄운다. cell:=false면 sim_sort_cell.launch.py arm:=false(월드·/clock만).
- amr(true): scripts/amr_spawn.launch.py(로봇 생성) → scripts/amr_nav2.launch.py(spawn:=false, B 인식기·Nav2)
  + 전역 keepout 필터 서버 3개 + eyetoarm_amr.launch.py(배터리·들기·VDA 연결부·다리 지우기 필터).
  월드의 /world/<world_name>/create 서비스가 뜬 뒤에 띄운다.
- agent(true): central_agent agent_node(진짜 E). standalone.launch.py의 가짜 이동 로봇·가짜 상자 개수는 쓰지 않는다.
  설정 폴더 기본값은 창고 판 robot_ws/src/central_agent/config_warehouse(D 창고 후보 배치, 파레트 P1·P2).
  강의실 판으로 띄우려면 agent_config_dir:=robot_ws/src/central_agent/config와 그에 맞는 월드를 준다.
- broker(false): true면 이 PC 안(127.0.0.1)에서만 받는 mosquitto를 mqtt_port로 띄운다.

시작 전에 실행 폴더 logs/integration_<시각>/에 사본을 만든다(원본은 고치지 않음, scripts/integration_setup.py):
월드 사본(amr1 include를 빼고, 시작 부품이 없으면 C 분류 셀 월드의 시작 부품을 넣음), 이동 로봇 노드 설정 사본(MQTT 포트·도킹·파레트·구역 잠금), Nav2 설정 사본
(keepout·장애물 스캔 토픽·AMCL 프로필), keepout 서버 설정, 브로커 설정. 에이전트 상태·사건 기록·C 실행 상태도 이 폴더에 쓴다.

ROS_DOMAIN_ID·GZ_PARTITION은 셸에서 export해도 되고 ros_domain_id:=·gz_partition:=로 줘도 된다(비우면 셸 값 그대로).
"""

import importlib.util
import sys
from datetime import datetime
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    Shutdown,
)
from launch.conditions import evaluate_condition_expression
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parent.parent
SCRIPTS = ROOT / "scripts"
C_STACK = SCRIPTS / "c_stack.launch.py"
SIM_LAUNCH = SCRIPTS / "sim_sort_cell.launch.py"
AMR_SPAWN = SCRIPTS / "amr_spawn.launch.py"
AMR_NAV2 = SCRIPTS / "amr_nav2.launch.py"
BIN_OBSERVER = SCRIPTS / "b_color_bin_observer.py"
OVERVIEW_CAMERA = ROOT / "simulation" / "models" / "overview_camera"   # 창고 월드 model://overview_camera(전경 카메라)
AMR_LAUNCH = ROOT / "robot_ws" / "src" / "eyetoarm_amr" / "launch" / "eyetoarm_amr.launch.py"
AMR_CFG = ROOT / "robot_ws" / "src" / "eyetoarm_amr" / "config"
AGENT_CFG = ROOT / "robot_ws" / "src" / "central_agent" / "config_warehouse"   # E 창고 판 설정(E-20·E-21 회신)
D_WH = ROOT / "evaluation" / "logistics" / "map_coords" / "warehouse_slam_v1"   # D 창고 후보(지도·keepout·배치·도킹)
DDS_PROFILE = ROOT / "config" / "dds" / "fastdds_large_image.xml"
NS = "amr1"            # 이동 로봇 이름공간 = Gazebo 모델 이름 = 월드에서 뺄 include 이름

_spec = importlib.util.spec_from_file_location("eyetoarm_integration_setup", SCRIPTS / "integration_setup.py")
setup = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = setup
_spec.loader.exec_module(setup)

# A 인식 Python 고르기(#657, c_stack과 같은 규칙): 분류 셀을 띄우기 전에 여기서 먼저 확인한다
_spec = importlib.util.spec_from_file_location("eyetoarm_a_python_select", SCRIPTS / "a_python_select.py")
a_python_select = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(a_python_select)

# (이름, 기본값, 설명). 경로 기본값은 저장소 최상위 기준 상대 경로로 적고, 실행 때 절대 경로로 푼다.
ARGUMENTS = [
    # 무엇을 띄우나
    ("cell", "true", "분류 셀(c_stack: 팔·MoveIt·A 인식·C 분류·TCP·영상 중계). false면 월드와 /clock만"),
    ("amr", "true", "이동 로봇 생성·Nav2·keepout 서버·연결부"),
    ("agent", "true", "중앙 에이전트 agent_node(진짜 E)"),
    ("broker", "false", "true면 127.0.0.1 전용 mosquitto를 mqtt_port로 띄움(false면 이미 떠 있는 브로커 사용)"),
    ("gui", "false", "Gazebo 화면"),
    # 통신·격리
    ("mqtt_port", "1883", "MQTT 포트(연결부·브로커). 에이전트 설정 agent.yaml mqtt.port와 같아야 함"),
    ("ros_domain_id", "", "ROS_DOMAIN_ID. 비우면 셸 값 그대로"),
    ("gz_partition", "", "GZ_PARTITION. 비우면 셸 값 그대로"),
    # 분류 셀(c_stack에 넘김)
    ("world", "simulation/rack_preview/worlds/sort_warehouse_racks.sdf", "Gazebo 월드(D 창고). 실행 폴더에 사본을 만들어 씀(amr:=true면 amr1 include를 뺌)"),
    ("world_name", "sort_cell", "월드 SDF의 <world name>"),
    ("run_mode", "single", "c_stack 시작 전 정리: single(같은 도메인·파티션 정리) / multi(경고만)"),
    ("auto_sort", "true", "C 분류 실행기(sort_goal_receiver)"),
    ("start_parts", "simulation/worlds/sort_cell_pallets.sdf",
     "공급기 첫 부품용 시작 부품(part_*)을 가져올 월드. 월드에 part_ 모형이 없을 때만 사본에 넣음. 비우면 넣지 않음"),
    ("start_a", "true", "A AI 검출·영상 handoff"),
    ("start_b", "true", "A 안의 B 목록 처리"),
    ("log_handoff_frames", "false", "true면 A가 영상 한 장마다 [C handoff] RESULT·FRAME 줄을 찍음(기본: 약 1초에 요약 한 줄)"),
    ("a_python", "", "A 인식 Python. 비우면 저장소 .venv, 없으면 .venv-a. start_a:=true인데 없으면 아무것도 띄우지 않고 멈춤"),
    ("bin_layout", "config/robot/bin_layout_pallets.yaml", "C 상자 자리 표(파레트 판)"),
    ("place_layout", "config/logistics/layout.yaml",
     "B 놓는 점 계산용 D 자리 표(agent:=true일 때 c_stack --place-table). CELL 상자 중심이 bin_layout과 맞아야 함"),
    ("zone_lock", "true", "교대 구역 잠금(C 목표마다·연결부). agent:=true일 때만 C에 적용"),
    ("camera_rate_hz", "40", "카메라 셋(링크·그리퍼 RGB-D·전경) 주기(Hz), 시뮬 시작 전에 모두 같은 값으로. 40(기본, 이전 값) / 20. "
                             "해상도·화각·라이다 10 Hz는 그대로"),
    # 이동 로봇
    ("amr_x", "-2.975", "로봇 생성·AMCL 초기 x(map = world). 기본 = D mapping_start_pose"),
    ("amr_y", "1.0", "로봇 생성·AMCL 초기 y"),
    ("amr_yaw", "0.0", "로봇 생성·AMCL 초기 yaw(rad)"),
    ("pallets", "pallet_p1,pallet_p2", "붙이기 토픽을 만들 파레트 모델 이름(월드 이름과 같아야 함)"),
    ("map", str(D_WH.relative_to(ROOT) / "map" / "sort_warehouse_racks_v1.yaml"), "D 창고 지도"),
    ("keepout_mask", str(D_WH.relative_to(ROOT) / "keepout" / "sort_warehouse_racks_v1_keepout.yaml"),
     "D keepout 마스크(전역 비용 지도). 비우면 keepout 끔"),
    ("docks", str(D_WH.relative_to(ROOT) / "nav2" / "candidate_docks.yaml"), "Nav2 도킹 목록(D 후보)"),
    ("nav2_params", "config/nav2/amr_nav2_params.yaml", "B Nav2 설정 원본(사본에 창고 값을 덮어씀)"),
    ("nav2_scan", "scan_filtered", "비용 지도·충돌 감시 장애물 스캔 토픽(다리 지우기 필터 출력). AMCL은 scan 그대로"),
    ("amcl_profile", str(D_WH.relative_to(ROOT) / "nav2" / "amcl_profile_v1.yaml"), "AMCL 값 덮어쓰기(D 후보). 비우면 B 값 그대로"),
    ("amr_params", str(AMR_CFG.relative_to(ROOT) / "amr_nodes_warehouse.yaml"), "이동 로봇 노드 설정 원본(창고 판)"),
    ("connector_config", str(AMR_CFG.relative_to(ROOT) / "vda_connector_warehouse.yaml"), "연결부 자리·길 그래프 표(창고 판)"),
    ("route_layout", "", "길 그래프 node 좌표 layout. 비우면 amr_params의 route_layout_file"),
    ("dock_mode", "nav2", "도킹 방식(none / nav2). nav2면 들기 노드 dock_check는 topic"),
    ("amr_joint_state_rate_hz", "0", "이동 로봇 관절 상태 발행 주기(Hz, amr_spawn에 그대로 넘김). 0 = 매 물리 걸음(이전 동작)"),
    # 중앙 에이전트
    ("agent_config_dir", str(AGENT_CFG.relative_to(ROOT)), "E 설정 폴더(agent.yaml·slots.yaml·thresholds.yaml). 기본 = 창고 판. "
                         "강의실 판은 robot_ws/src/central_agent/config와 그에 맞는 월드"),
    ("agent_restore", "false", "true면 지난 상태 파일에서 이어 감(기본: 새로 시작)"),
]


def _value(context, name):
    """launch 인자 값(앞뒤 빈칸 제거)."""
    return LaunchConfiguration(name).perform(context).strip()


def _on(context, name):
    """참·거짓 launch 인자(IfCondition과 같게 true·false·1·0만 받고, 오타는 오류로 멈춤)."""
    return evaluate_condition_expression(context, [LaunchConfiguration(name)])


def _include(path, args):
    """다른 launch 파일을 범위를 막은 묶음 안에서 띄운다.

    IncludeLaunchDescription은 하위 launch의 인자(world·namespace·params_file·x 등)를 바깥으로 흘려서, 뒤에 오는 다른
    하위 launch가 그 값을 기본값 대신 받게 된다. GroupAction(scoped)으로 막고, 필요한 인자는 모두 명시해서 넘긴다.
    forwarding은 켜 둔다: 끄면 묶음이 환경 변수까지 launch 시작 때 값으로 되돌려(ResetEnvironment) 위에서 준
    ROS_DOMAIN_ID·GZ_PARTITION·DDS 설정이 하위 프로세스에 가지 않는다. 이 launch 인자 가운데 하위 launch 인자와
    이름이 같은 것(world·gui·map·docks·pallets 등)은 모두 명시해서 넘기므로 그대로 흘러들어도 값이 같다.
    """
    return GroupAction([IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                                 launch_arguments={k: str(v) for k, v in args.items()}.items())],
                       scoped=True, forwarding=True)


def _launch_process(path, args, name):
    """다른 launch 파일을 별도 `ros2 launch` 프로세스로 띄운다(환경 변수는 물려받음).

    묶음(scoped) 안의 인자는 묶음 동작이 끝나면 사라진다. amr_nav2는 TimerAction(nav2_delay_s)으로 Nav2를 늦게
    켜는데, 타이머가 돌 때는 인자가 이미 없어 SubstitutionFailure로 Nav2가 뜨지 않았다(12-09 Gazebo 확인).
    프로세스로 띄우면 인자가 그 launch 안에 남고 바깥으로 흐르지도 않는다.
    """
    return ExecuteProcess(cmd=["ros2", "launch", str(path), *[f"{k}:={v}" for k, v in args.items()]],
                          name=name, output="screen")


def plan(context, run_dir):
    """인자를 읽어 사본 파일을 만들고 띄울 동작 목록을 돌려준다(파일 검사는 Gazebo·노드보다 먼저)."""
    cell, amr, agent, broker = (_on(context, n) for n in ("cell", "amr", "agent", "broker"))
    port = int(_value(context, "mqtt_port"))
    camera_rate = setup.camera_rate(_value(context, "camera_rate_hz"))
    if amr:
        setup.joint_state_rate(_value(context, "amr_joint_state_rate_hz"))
    world_name = _value(context, "world_name")
    world = setup.require_file(_value(context, "world"), ROOT, "월드")
    parts_src = (setup.require_file(_value(context, "start_parts"), ROOT, "시작 부품 월드")
                 if cell and _value(context, "start_parts") else None)
    place_layout = (setup.require_file(_value(context, "place_layout"), ROOT, "B 놓는 자리 표")
                    if cell and agent else "")

    # 1) 저장소 파일 확인·에이전트 포트 확인: 하나라도 틀리면 아무것도 띄우지 않고 멈춘다
    if amr:
        map_yaml = setup.require_file(_value(context, "map"), ROOT, "지도")
        docks = setup.require_file(_value(context, "docks"), ROOT, "도킹 목록")
        nav2_src = setup.require_file(_value(context, "nav2_params"), ROOT, "Nav2 설정")
        amr_src = setup.require_file(_value(context, "amr_params"), ROOT, "이동 로봇 노드 설정")
        connector = setup.require_file(_value(context, "connector_config"), ROOT, "연결부 설정")
        mask = (setup.require_file(_value(context, "keepout_mask"), ROOT, "keepout 마스크")
                if _value(context, "keepout_mask") else None)
        profile = (setup.require_file(_value(context, "amcl_profile"), ROOT, "AMCL 프로필")
                   if _value(context, "amcl_profile") else None)
    if agent:
        agent_dir = setup.resolve(_value(context, "agent_config_dir"), ROOT)
        setup.check_agent_port(agent_dir, port)

    # A 인식 Python: c_stack도 같은 검사를 하지만 그때는 브로커가 이미 떠 있으므로 여기서 먼저 본다
    a_python, a_python_note = "", ""
    if cell and _on(context, "start_a"):
        found, a_python_note = a_python_select.resolve_a_python(_value(context, "a_python"), ROOT)
        a_python = str(found)

    run_dir.mkdir(parents=True, exist_ok=True)
    actions = [LogInfo(msg=f"통합 실행 폴더: {run_dir}")]
    if a_python_note:
        actions.append(LogInfo(msg=a_python_note))

    # 2) 환경: 모든 하위 launch·프로세스가 같은 도메인·파티션·DDS 설정을 보게 가장 먼저 준다
    for env, arg in (("ROS_DOMAIN_ID", "ros_domain_id"), ("GZ_PARTITION", "gz_partition")):
        if _value(context, arg):
            actions.append(SetEnvironmentVariable(env, _value(context, arg)))
    actions += [
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET"),
        SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", str(DDS_PROFILE)),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(ROOT / "simulation" / "rack_preview" / "models")),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(ROOT / "simulation" / "models")),
    ]

    # 3) 시험용 브로커(선택)
    if broker:
        conf = setup.broker_conf(run_dir / "mosquitto.conf", port)
        actions.append(ExecuteProcess(cmd=["mosquitto", "-c", str(conf)], output="screen", name="mqtt_broker"))

    # 4) 월드 사본(D 월드 원본은 그대로): 이동 로봇을 따로 생성하면 월드 안의 amr1 include를 빼고,
    #    분류 셀을 띄우면 공급기가 첫 부품을 만들 수 있게 시작 부품을 넣는다(월드에 이미 있으면 그대로)
    #    카메라 주기를 기본과 다르게 주면 전경 카메라 모델 사본(주기만 바꿈)을 가리키게 한다(팔 카메라는 xacro 인자)
    overview = None
    if camera_rate != setup.DEFAULT_CAMERA_RATE_HZ:
        overview = setup.overview_camera_copy(OVERVIEW_CAMERA, run_dir / "models" / setup.OVERVIEW_MODEL, camera_rate)
    if amr or parts_src is not None or overview is not None:
        world = setup.write_world_copy(world, run_dir / f"{world.stem}_integration.sdf",
                                       strip=NS if amr else None, parts_from=parts_src, overview_model=overview)
    if cell:
        actions.append(_include(C_STACK, {
            "world": world, "gui": _value(context, "gui"), "run_mode": _value(context, "run_mode"),
            "auto_sort": _value(context, "auto_sort"), "start_a": _value(context, "start_a"),
            "start_b": _value(context, "start_b"), "a_python": a_python,
            "log_handoff_frames": _value(context, "log_handoff_frames"),
            "bin_layout": _value(context, "bin_layout"),
            "logistics": str(agent).lower(), "zone_lock": str(agent and _on(context, "zone_lock")).lower(),
            "place_layout": place_layout,
            "bin_count_file": run_dir / "bin_counts.json", "run_state": run_dir / "sort_run.sqlite3",
            "camera_rate_hz": camera_rate,
        }))
        # 물류 연동이면 B 색 상자 관측기도 띄운다: B --place-table은 상자 관측(/b/bin_observations)이 있어야 놓는 점을
        # 정한다(없으면 PLACE_OBS_MISSING로 건너뜀). 관측기 카메라 자세는 sort_cell.sdf 값이고 창고 월드 overview_cam도 같다
        if agent:
            actions.append(ExecuteProcess(cmd=[sys.executable, str(BIN_OBSERVER), "--layout", str(place_layout)],
                                          name="b_bin_observer", output="screen"))
    else:
        actions.append(_include(SIM_LAUNCH, {"world": world, "gui": _value(context, "gui"), "arm": "false",
                                             "camera_rate_hz": camera_rate}))

    # 5) 월드가 뜬 뒤에 띄울 것: 이동 로봇·에이전트
    later = []
    if amr:
        later += _amr_actions(context, run_dir, world, world_name, map_yaml, docks, nav2_src, amr_src, connector, mask,
                              profile, port)
    if agent:
        later.append(Node(package="central_agent", executable="agent_node", output="screen",
                          parameters=[{"use_sim_time": True, "config_dir": str(agent_dir),
                                       "state_file": str(run_dir / "agent_state.json"),
                                       "event_log_dir": str(run_dir / "agent_events"),
                                       "restore": _on(context, "agent_restore")}]))
    if later:
        actions += _after_world(world_name, later)
    return actions


def _amr_actions(context, run_dir, world, world_name, map_yaml, docks, nav2_src, amr_src, connector, mask, profile,
                 port):
    """이동 로봇 생성·Nav2·keepout 서버·연결부 묶음."""
    x, y, yaw = _value(context, "amr_x"), _value(context, "amr_y"), _value(context, "amr_yaw")
    pallets = setup.parse_names(_value(context, "pallets"))
    dock_mode = _value(context, "dock_mode")

    # 설정 사본: Nav2(keepout·스캔 토픽·AMCL), 이동 로봇 노드(MQTT 포트·도킹·파레트·구역 잠금·layout 절대 경로)
    nav2 = setup.nav2_params_copy(nav2_src, run_dir / "amr_nav2_params.yaml", namespace=NS,
                                  scan_topic=_value(context, "nav2_scan"), keepout=mask is not None,
                                  amcl_profile=profile)
    nodes = setup.amr_params_copy(amr_src, run_dir / "amr_nodes.yaml", root=ROOT, mqtt_port=port, pallets=pallets,
                                  dock_mode=dock_mode, dock_check="topic" if dock_mode == "nav2" else "distance",
                                  zone_lock=_on(context, "agent") and _on(context, "zone_lock"),
                                  route_layout=_value(context, "route_layout"))

    # world는 start_world:=false라 쓰이지 않지만, 바깥 world 인자가 흘러들지 않게 같은 값을 명시한다
    actions = [
        _include(AMR_SPAWN, {"namespace": NS, "start_world": "false", "world": world, "world_name": world_name,
                             "x": x, "y": y, "yaw": yaw, "pallets": ",".join(pallets),
                             "amr_joint_state_rate_hz": _value(context, "amr_joint_state_rate_hz")}),
        # Nav2는 타이머로 늦게 켜지므로 별도 프로세스(_launch_process 설명 참고)
        _launch_process(AMR_NAV2, {"namespace": NS, "spawn": "false", "start_world": "false", "world": world,
                                   "world_name": world_name, "map": map_yaml, "params_file": nav2, "docks": docks,
                                   "x": x, "y": y, "yaw": yaw}, name="amr_nav2"),
        _include(AMR_LAUNCH, {"namespace": NS, "params_file": nodes, "connector_config": connector,
                              "use_sim_time": "true", "scan_filter": "true"}),
    ]

    # 전역 keepout: 마스크 서버·필터 정보 서버·수명 관리자(D 마스크, 토픽은 /amr1/… 절대 이름)
    if mask is not None:
        servers = setup.keepout_server_params(run_dir / "keepout_filter_servers.yaml", namespace=NS, mask_yaml=mask)
        for package, executable, name in (("nav2_map_server", "map_server", "filter_mask_server"),
                                          ("nav2_map_server", "costmap_filter_info_server", "costmap_filter_info_server"),
                                          ("nav2_lifecycle_manager", "lifecycle_manager", "lifecycle_manager_filters")):
            actions.append(Node(package=package, executable=executable, name=name, namespace=NS, output="screen",
                                parameters=[str(servers)]))
    return actions


def _after_world(world_name, actions, timeout_s=180):
    """월드의 생성 서비스가 뜨기를 기다렸다가 actions를 띄운다. 시간 안에 안 뜨면 이 launch 전체를 끝낸다."""
    service = f"/world/{world_name}/create"
    wait = ExecuteProcess(
        cmd=["timeout", str(timeout_s), "bash", "-c",
             f"until timeout 5 gz service -l 2>/dev/null | grep -qx '{service}'; do sleep 2; done"],
        name="wait_world", output="log")

    def on_exit(event, _context):
        """기다림이 성공하면 actions, 실패하면 오류를 남기고 끝낸다."""
        if event.returncode == 0:
            return [LogInfo(msg=f"월드 {service} 확인, 이동 로봇·에이전트 시작"), *actions]
        return [LogInfo(msg=f"월드 생성 서비스 {service}가 {timeout_s} s 안에 안 뜸(종료 코드 {event.returncode})"),
                Shutdown(reason="월드가 뜨지 않음")]

    return [wait, RegisterEventHandler(OnProcessExit(target_action=wait, on_exit=on_exit))]


def generate_launch_description():
    run_dir = ROOT / "logs" / f"integration_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=default, description=text) for name, default, text in ARGUMENTS],
        OpaqueFunction(function=lambda context: plan(context, run_dir)),
    ])
