"""4~5주차 통합 실행: 분류 셀 + 이동 로봇(생성·Nav2·연결부) + 중앙 에이전트를 한 줄로 띄운다(창고 판).

저장소 최상위에서:

    source /opt/ros/jazzy/setup.bash && source robot_ws/install/setup.bash
    ros2 launch scripts/integration_stack.launch.py                 # 전부, 헤드리스, MQTT 1883(이미 떠 있는 브로커)
    ros2 launch scripts/integration_stack.launch.py gui:=true       # Gazebo 화면 함께
    ros2 launch scripts/integration_stack.launch.py broker:=true mqtt_port:=18830 agent_config_dir:=<포트 18830 설정 폴더>
    ros2 launch scripts/integration_stack.launch.py cell:=false     # 분류 셀(팔·A 인식·C) 없이 월드 + 이동 로봇 + 에이전트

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
- amr_count(1): 이동 로봇 대수(1 또는 2). 2면 둘째 로봇 amr2(VDA 일련번호 amr_2)를 같은 방식(생성·Nav2·keepout 서버·
  연결부, 모두 이름공간 amr2)으로 더 띄우고, 에이전트를 함께 띄우면 E 설정 폴더 사본(amr.serials [amr_1, amr_2])을 쓴다.
  시작 자세 기본은 1대면 D mapping_start_pose, 2대면 amr1 = 대기 자리 PARK_A, amr2 = PARK_B(START_POSES). 1이면 예전과 똑같다.
- gui(false): Gazebo 화면. amr:=true면 월드 launch에서는 화면을 끄고 이동 로봇 생성(create)이 끝난 뒤 띄운다(#741,
  먼저 뜬 화면이 생성 정보를 놓쳐 amr1이 화면에 안 보이던 문제). amr:=false면 전처럼 월드 launch가 띄운다.

시작 전에 실행 폴더 logs/integration_<시각>/에 사본을 만든다(원본은 고치지 않음, scripts/integration_setup.py):
월드 사본(amr1 include를 빼고, 시작 부품이 없으면 C 분류 셀 월드의 시작 부품을 넣음), 이동 로봇 노드 설정 사본(MQTT 포트·도킹·파레트·구역 잠금), Nav2 설정 사본
(keepout·장애물 스캔 토픽·AMCL 프로필), keepout 서버 설정, 브로커 설정. amr_count:=2면 둘째 로봇 사본(amr2_*)과
E 설정 폴더 사본(agent_config/)도 만든다. 에이전트 상태·사건 기록·C 실행 상태도 이 폴더에 쓴다.

ROS_DOMAIN_ID·GZ_PARTITION은 셸에서 export해도 되고 ros_domain_id:=·gz_partition:=로 줘도 된다(비우면 셸 값 그대로).

부하 줄이기 기본값(#808): /clock 솎기 clock_rate_hz:=100, C 시계 한 번 받기 c_single_clock:=true,
이동 로봇 노드 시계 줄이기 amr_trim_sim_time:=true, E 편지함 메시지 때만 깨우기 agent_inbox_wakeup:=event.
앞의 셋은 #752에서 쟀다(실시간 비율 0.44 → 0.48, 부하 평균 17.6 → 11.0, 분류 실패 늘지 않음).
agent_inbox_wakeup event는 아직 재지 않았고, 밤 측정 기준 조건에서 확인한다. 예전 동작으로 되돌리려면
clock_rate_hz:=0 c_single_clock:=false amr_trim_sim_time:=false agent_inbox_wakeup:=timer 를 준다. 물리 걸음 sim_step_ms는 1 그대로.

Mesa 우회(#765): 기본으로 MESA_EXTENSION_OVERRIDE에 multi-draw-indirect 두 확장 숨김을 넣어 Gazebo 메모리 누수를 피한다.
셸에 이미 값이 있으면 그대로 두고, mesa_mdi_workaround:=false면 건드리지 않는다.
"""

import importlib.util
import os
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
AMR_LAUNCH = ROOT / "robot_ws" / "src" / "eyetoarm_amr" / "launch" / "eyetoarm_amr.launch.py"
AMR_CFG = ROOT / "robot_ws" / "src" / "eyetoarm_amr" / "config"
AGENT_CFG = ROOT / "robot_ws" / "src" / "central_agent" / "config_warehouse"   # E 창고 판 설정(E-20·E-21 회신)
D_WH = ROOT / "evaluation" / "logistics" / "map_coords" / "warehouse_slam_v1"   # D 창고 후보(지도·keepout·배치·도킹)
DDS_PROFILE = ROOT / "config" / "dds" / "fastdds_large_image.xml"
GUI_CMD = ("gz", "sim", "-g", "--force-version", "8")   # sim_sort_cell.launch.py gazebo_gui와 같은 명령
# #758 이동 로봇 생성 뒤 서버 장면에 들어오기를 기다리는 벽시계 상한(초). 넘기면 오류 줄을 남기고 화면은 띄움
GUI_WAIT_S = 60
# BA-25(B 요청, 2026-12-15) 끌 때 `ros2 launch` 하위 프로세스(B Nav2)를 기다리는 시간(초).
# - Ctrl+C 뒤 SIGTERM까지 15 s, 그 뒤 SIGKILL까지 5 s. launch 기본값(5+5 s)이면 5 s에 SIGTERM이 가고,
#   SIGTERM을 받은 B launch는 자식 노드를 남겨 둔 채 끝나 고아가 생긴다.
# - B launch는 안쪽 노드를 8+2 s 기다리므로 바깥(여기)이 10 s보다 길어야 B가 먼저 정리를 끝낸다.
# - 운반 중에는 Nav2 수명 관리 정리에 약 5.2 s가 걸린다(B 12-15 실행 기록). 15 s면 이를 넉넉히 덮는다.
# launch 인자는 문자열(substitution)로 받으므로 글자로 둔다.
SUBLAUNCH_SIGTERM_TIMEOUT_S = "15"
SUBLAUNCH_SIGKILL_TIMEOUT_S = "5"
NS = "amr1"            # 이동 로봇 이름공간 = Gazebo 모델 이름 = 월드에서 뺄 include 이름
# 이동 로봇 대수별 (이름공간, VDA 일련번호). 첫째는 월드 include·E 원본 설정·연결부 원본 설정과 같은 이름
ROBOTS = ((NS, "amr_1"), ("amr2", "amr_2"))
# 대수별 시작 자세 기본값 (x, y, yaw), 시작 자세 인자를 비웠을 때 쓴다(map = world).
# - 1대: D mapping_start_pose(예전 기본값 그대로).
# - 2대: 대기 자리 PARK_A (−0.30, 3.85)·PARK_B (−1.05, 3.85), 앞이 벽 쪽(+π/2). 2026-12-13 확정 자리(#797 안 2).
#   지도 빈 칸까지 0.65 m·keepout까지 1.08 m(PARK_A)·1.57 m(PARK_B)로 로봇 꼭짓점 반경 0.25 m보다 넉넉함(#804 잼).
#   D 배치·길 그래프의 대기 자리(D-21, A 반영 2026-12-15)지만 연결부는 시작할 때 서 있는 node를 모르므로
#   처음에는 가까운 통로 node로 들어간다(route_graph.aisle_entry).
START_POSES = {
    1: (("-2.975", "1.0", "0.0"),),
    2: (("-0.30", "3.85", "1.5708"), ("-1.05", "3.85", "1.5708")),
}

_spec = importlib.util.spec_from_file_location("eyetoarm_integration_setup", SCRIPTS / "integration_setup.py")
setup = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = setup
_spec.loader.exec_module(setup)

# #765 Mesa 우회: 분류 셀 단독 실행(sim_sort_cell.launch.py)과 같은 처리를 함께 쓴다(근거는 그 모듈 설명)
_spec = importlib.util.spec_from_file_location("eyetoarm_mesa_workaround", SCRIPTS / "mesa_workaround.py")
mesa_workaround = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(mesa_workaround)

# A 인식 Python 고르기(#657, c_stack과 같은 규칙): 분류 셀을 띄우기 전에 여기서 먼저 확인한다
_spec = importlib.util.spec_from_file_location("eyetoarm_a_python_select", SCRIPTS / "a_python_select.py")
a_python_select = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(a_python_select)

# #752a /clock 솎기 중계기: 인자 검사를 분류 셀·월드보다 먼저 여기서 한다
_spec = importlib.util.spec_from_file_location("eyetoarm_gz_clock_relay", SCRIPTS / "gz_clock_relay.py")
gz_clock_relay = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(gz_clock_relay)

# 이동 로봇 카메라 토픽 이름(amr_spawn과 같은 모듈): 영상 중계 표를 만든다
_spec = importlib.util.spec_from_file_location("eyetoarm_amr_sdf", SCRIPTS / "amr_sdf.py")
amr_sdf = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(amr_sdf)

# (이름, 기본값, 설명). 경로 기본값은 저장소 최상위 기준 상대 경로로 적고, 실행 때 절대 경로로 푼다.
ARGUMENTS = [
    # 무엇을 띄우나
    ("cell", "true", "분류 셀(c_stack: 팔·MoveIt·A 인식·C 분류·TCP·영상 중계). false면 월드와 /clock만"),
    ("amr", "true", "이동 로봇 생성·Nav2·keepout 서버·연결부"),
    ("agent", "true", "중앙 에이전트 agent_node(진짜 E)"),
    ("broker", "false", "true면 127.0.0.1 전용 mosquitto를 mqtt_port로 띄움(false면 이미 떠 있는 브로커 사용)"),
    ("gui", "false", "Gazebo 화면"),
    (mesa_workaround.ARG_NAME, "true", mesa_workaround.ARG_DESCRIPTION + ". 분류 셀(sim_sort_cell)에도 같은 값을 넘김"),
    # 통신·격리
    ("mqtt_port", "1883", "MQTT 포트(연결부·브로커). 에이전트 설정 agent.yaml mqtt.port와 같아야 함"),
    ("ros_domain_id", "", "ROS_DOMAIN_ID. 비우면 셸 값 그대로"),
    ("gz_partition", "", "GZ_PARTITION. 비우면 셸 값 그대로"),
    # 분류 셀(c_stack에 넘김)
    ("world", "simulation/rack_preview/worlds/sort_warehouse_racks.sdf", "Gazebo 월드(D 창고). 실행 폴더에 사본을 만들어 씀(amr:=true면 amr1 include를 뺌)"),
    ("world_name", "sort_cell", "월드 SDF의 <world name>"),
    ("run_mode", "single", "c_stack 시작 전 정리: single(같은 도메인·파티션 정리) / multi(경고만)"),
    ("auto_sort", "true", "C 분류 실행기(sort_goal_receiver)"),
    ("init_command_log", "false",
     "true면 C TCP 서버보다 먼저 명령 로그가 없을 때만 빈 로그를 만듦(이미 있으면 손상 포함 건드리지 않음). 새 작업 폴더·새 PC 최초 실행용"),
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
    ("c_single_clock", "true",
     "#752b: true면 C 실행 관리자가 /clock을 한 번만 받음(c_stack single_clock, agent:=true일 때). "
     "기본 켬(#808), false = 예전처럼 매번 받음"),
    ("aux_camera_lazy", "false", "#747: true면 그리퍼 RGB·고정 관전 영상 다리를 lazy로(구독자 없으면 Gazebo 토픽 안 받음)"),
    ("clock_rate_hz", "100",
     "#752a: 0보다 크면 /clock을 다리 대신 gz_clock_relay가 초당 이 횟수까지 솎아 냄. 기본 100(#808), "
     "0 = 예전처럼 다리가 그대로 냄"),
    ("relay_aux_cameras", "on-demand", "#747: 영상 중계 그리퍼·고정 카메라 구독. on-demand(D 접속 중에만) / always(이전 동작)"),
    ("sim_shadows", "true", "#752: false면 월드 사본의 모든 빛에서 그림자를 끔(카메라마다 그림자 그리기가 빠짐). 원본 월드는 그대로"),
    ("sim_step_ms", "1", "#752: 월드 사본의 물리 걸음(ms, 0.5~10). 2면 max_step_size 0.002. 잡기·놓기 접촉에 영향, 원본 월드는 그대로"),
    ("sim_max_contacts", "0",
     "#754: 0이 아니면 월드 사본 <physics>에 <max_contacts>N</max_contacts>(1~100)를 넣음. 0 = 넣지 않음(지금 그대로). "
     "4로 서버 단독 벨트 측정 실시간 비율 0.712→0.784, 2는 너트가 벨트를 뚫음. 원본 월드는 그대로"),
    # 이동 로봇
    ("amr_count", "1", "이동 로봇 대수(1 또는 2). 2면 amr2(VDA amr_2)를 더 띄우고 E 설정 사본 amr.serials를 [amr_1, amr_2]로"),
    ("amr_x", "", "amr1 생성·AMCL 초기 x(map = world). 비우면 1대 = D mapping_start_pose −2.975, 2대 = PARK_A −0.30"),
    ("amr_y", "", "amr1 생성·AMCL 초기 y. 비우면 1대 = 1.0, 2대 = PARK_A 3.85"),
    ("amr_yaw", "", "amr1 생성·AMCL 초기 yaw(rad). 비우면 1대 = 0.0, 2대 = PARK_A 1.5708(벽 쪽)"),
    ("amr2_x", "", "amr_count:=2일 때 amr2 생성·AMCL 초기 x. 비우면 PARK_B −1.05"),
    ("amr2_y", "", "amr_count:=2일 때 amr2 생성·AMCL 초기 y. 비우면 PARK_B 3.85"),
    ("amr2_yaw", "", "amr_count:=2일 때 amr2 생성·AMCL 초기 yaw(rad). 비우면 PARK_B 1.5708(벽 쪽)"),
    ("amr_trim_sim_time", "true",
     "#752b: true면 시뮬 시계가 필요 없는 이동 로봇 노드(다리·센서 고정 TF·들기 서비스 노드)의 /clock 구독을 끔. "
     "기본 켬(#808), false = 예전처럼 모두 구독"),
    ("amr_camera", "false",
     "true면 이동 로봇마다 앞 범퍼 RGB-D 카메라(lazy 다리)를 넣고, 영상 중계가 대시보드 요청(SET_AMR_VIEW)에 따라 "
     "한 대·한 영상만 구독해 amr 채널로 보냄. false = 지금과 같음(카메라·다리·TF·중계 표 없음)"),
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
    # 중앙 에이전트
    ("agent_config_dir", str(AGENT_CFG.relative_to(ROOT)), "E 설정 폴더(agent.yaml·slots.yaml·thresholds.yaml). 기본 = 창고 판. "
                         "강의실 판은 robot_ws/src/central_agent/config와 그에 맞는 월드"),
    ("agent_restore", "false", "true면 지난 상태 파일에서 이어 감(기본: 새로 시작)"),
    ("agent_inbox_wakeup", "event",
     "#752b: E MQTT 편지함 비우기. event(메시지가 올 때만 깨움, 기본 #808, 부하 효과는 아직 안 잼) / "
     "timer(예전처럼 시뮬 0.05 s마다)"),
    ("agent_clock_topic", "/clock",
     "#752b: E가 시뮬 시각을 받을 토픽. /clock이 아니면 그 토픽으로 바꿔 받음(예: 줄인 빈도의 시계 중계)"),
]


def _value(context, name):
    """launch 인자 값(앞뒤 빈칸 제거)."""
    return LaunchConfiguration(name).perform(context).strip()


def _on(context, name):
    """참·거짓 launch 인자(IfCondition과 같게 true·false·1·0만 받고, 오타는 오류로 멈춤)."""
    return evaluate_condition_expression(context, [LaunchConfiguration(name)])


def _amr_count(context):
    """amr_count 인자(1 또는 2). 그 밖의 값은 ValueError로 아무것도 띄우지 않고 멈춘다."""
    text = _value(context, "amr_count")
    if text not in ("1", "2"):
        raise ValueError(f"amr_count는 1 또는 2여야 합니다: 받은 값 {text!r}")
    return int(text)


def _robots(context):
    """띄울 이동 로봇 목록: [(이름공간, VDA 일련번호, x, y, yaw, 사본 파일 앞글자)].

    첫째 로봇은 인자 amr_x·amr_y·amr_yaw와 예전 사본 이름(amr_nav2_params.yaml 등)을 쓴다.
    둘째부터는 인자 <이름공간>_x… 와 사본 앞글자 <이름공간>_ 를 쓴다. 비운 자세 인자는 START_POSES의 대수별 값.
    """
    count = _amr_count(context)
    out = []
    for i, (ns, serial) in enumerate(ROBOTS[:count]):
        arg = "amr" if i == 0 else ns
        pose = [_value(context, f"{arg}_{key}") or default
                for key, default in zip(("x", "y", "yaw"), START_POSES[count][i])]
        out.append((ns, serial, *pose, "" if i == 0 else f"{ns}_"))
    return out


def _relay_aux_cameras(context):
    """영상 중계 보조 카메라 구독 방식(#747). 오타는 중계기만 죽지 않게 여기서 멈춘다."""
    value = _value(context, "relay_aux_cameras")
    if value not in ("on-demand", "always"):
        raise ValueError(f"relay_aux_cameras는 on-demand 또는 always여야 함: {value!r}")
    return value


def _mesa_actions(context):
    """Mesa 우회 환경 동작과 시작 기록 한 줄(#765, 공통 처리 scripts/mesa_workaround.py).

    인자가 참이고 실행 셸에 MESA_EXTENSION_OVERRIDE가 없을 때만 우회 값을 넣는다. 셸 값이 있으면(빈 값 포함) 덮지 않고
    (사용자가 정한 값 우선), 인자가 거짓이면 변수를 건드리지 않는다.
    """
    return mesa_workaround.mesa_actions(_on(context, mesa_workaround.ARG_NAME))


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
    끌 때는 하위 launch가 자기 노드를 다 정리할 때까지 기다린다(SUBLAUNCH_SIGTERM_TIMEOUT_S 설명, BA-25).
    """
    return ExecuteProcess(cmd=["ros2", "launch", str(path), *[f"{k}:={v}" for k, v in args.items()]],
                          name=name, output="screen",
                          sigterm_timeout=SUBLAUNCH_SIGTERM_TIMEOUT_S, sigkill_timeout=SUBLAUNCH_SIGKILL_TIMEOUT_S)


def plan(context, run_dir):
    """인자를 읽어 사본 파일을 만들고 띄울 동작 목록을 돌려준다(파일 검사는 Gazebo·노드보다 먼저)."""
    cell, amr, agent, broker = (_on(context, n) for n in ("cell", "amr", "agent", "broker"))
    # #747 영상 부하 인자: 오타면 사본을 만들기 전에 멈춘다
    aux_lazy, relay_aux = _on(context, "aux_camera_lazy"), _relay_aux_cameras(context)
    # #765 Mesa 우회 인자: 오타면 사본을 만들기 전에 멈춘다(환경 동작은 아래 2)에서 넣음)
    mesa_actions = _mesa_actions(context)
    # 분류 셀(c_stack → sim_sort_cell)에도 같은 값을 넘긴다: false를 주면 안쪽에서도 꺼져야 실제로 꺼진다
    mesa_on = str(_on(context, mesa_workaround.ARG_NAME)).lower()
    # #752a /clock 중계기 빈도: 오타·음수면 사본을 만들기 전에 멈춘다. 하위 launch에는 읽은 값을 넘긴다
    clock_rate = str(gz_clock_relay.parse_rate_arg(_value(context, "clock_rate_hz")))
    # #752 월드 부하 인자: 오타·범위 밖이면 사본을 만들기 전에 멈춘다
    shadows, step_ms = _on(context, "sim_shadows"), setup.parse_sim_step_ms(_value(context, "sim_step_ms"))
    max_contacts = setup.parse_sim_max_contacts(_value(context, "sim_max_contacts"))
    sim_options = (not shadows or step_ms != setup.DEFAULT_SIM_STEP_MS
                   or max_contacts != setup.DEFAULT_SIM_MAX_CONTACTS)
    port = int(_value(context, "mqtt_port"))
    # 이동 로봇 카메라: 오타면 사본을 만들기 전에 멈춘다(amr:=false여도 검사)
    amr_camera = _on(context, "amr_camera")
    world_name = _value(context, "world_name")
    world = setup.require_file(_value(context, "world"), ROOT, "월드")
    parts_src = (setup.require_file(_value(context, "start_parts"), ROOT, "시작 부품 월드")
                 if cell and _value(context, "start_parts") else None)
    place_layout = (setup.require_file(_value(context, "place_layout"), ROOT, "B 놓는 자리 표")
                    if cell and agent else "")

    # 1) 저장소 파일 확인·에이전트 포트 확인: 하나라도 틀리면 아무것도 띄우지 않고 멈춘다
    # 이동 로봇 대수는 amr:=false여도 검사한다(오타를 조용히 넘기지 않게). 띄우는 건 amr:=true일 때만
    robots = _robots(context)
    if not amr:
        robots = []
    # 영상 중계가 구독할 (일련번호 → 카메라 토픽) 표. 카메라를 켜고 이동 로봇을 띄울 때만, 아니면 빈 값(예전 중계)
    relay_amr = amr_sdf.camera_relay_table((r[1], r[0]) for r in robots) if amr_camera else ""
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
        *mesa_actions,   # #765: Gazebo 서버·화면이 모두 같은 값을 받게 하위 launch보다 먼저
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(ROOT / "simulation" / "rack_preview" / "models")),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(ROOT / "simulation" / "models")),
    ]

    # 3) 시험용 브로커(선택)
    if broker:
        conf = setup.broker_conf(run_dir / "mosquitto.conf", port)
        actions.append(ExecuteProcess(cmd=["mosquitto", "-c", str(conf)], output="screen", name="mqtt_broker"))

    # 4) 월드 사본(D 월드 원본은 그대로): 이동 로봇을 따로 생성하면 월드 안의 amr1 include를 빼고,
    #    분류 셀을 띄우면 공급기가 첫 부품을 만들 수 있게 시작 부품을 넣는다(월드에 이미 있으면 그대로)
    #    #752·#754 그림자·물리 걸음·접촉 수 상한을 바꾸면 그것만으로도 사본을 만든다
    if amr or parts_src is not None or sim_options:
        world = setup.write_world_copy(world, run_dir / f"{world.stem}_integration.sdf",
                                       strip=NS if amr else None, parts_from=parts_src,
                                       shadows=shadows, step_ms=step_ms, max_contacts=max_contacts)

    # Gazebo 화면: 이동 로봇을 따로 생성하면 월드 launch에서는 화면을 끄고, 로봇 생성이 끝난 뒤 여기서 띄운다(#741).
    # 먼저 뜬 화면이 생성 정보를 놓치면 서버 장면에는 있는 amr1이 화면 Entity tree에 없다(run_163724)
    gui_after_amr = amr and _on(context, "gui")
    world_gui = "false" if gui_after_amr else _value(context, "gui")

    if cell:
        actions.append(_include(C_STACK, {
            "world": world, "gui": world_gui, "run_mode": _value(context, "run_mode"),
            "auto_sort": _value(context, "auto_sort"), "init_command_log": _value(context, "init_command_log"),
            "start_a": _value(context, "start_a"),
            "start_b": _value(context, "start_b"), "a_python": a_python,
            "log_handoff_frames": _value(context, "log_handoff_frames"),
            "aux_camera_lazy": str(aux_lazy).lower(), "relay_aux_cameras": relay_aux, "clock_rate_hz": clock_rate,
            "relay_amr_cameras": relay_amr,
            "bin_layout": _value(context, "bin_layout"),
            "logistics": str(agent).lower(), "zone_lock": str(agent and _on(context, "zone_lock")).lower(),
            "single_clock": str(agent and _on(context, "c_single_clock")).lower(),
            "place_layout": place_layout,
            "bin_count_file": run_dir / "bin_counts.json", "run_state": run_dir / "sort_run.sqlite3",
            # c_stack은 이 인자를 선언하지 않고, 범위 안 값이 c_stack이 포함하는 sim_sort_cell까지 그대로 간다
            mesa_workaround.ARG_NAME: mesa_on,
        }))
        # 물류 연동이면 B 색 상자 관측기도 띄운다: B --place-table은 상자 관측(/b/bin_observations)이 있어야 놓는 점을
        # 정한다(없으면 PLACE_OBS_MISSING로 건너뜀). 관측기 카메라 자세는 sort_cell.sdf 값이고 창고 월드 overview_cam도 같다
        if agent:
            actions.append(ExecuteProcess(cmd=[sys.executable, str(BIN_OBSERVER), "--layout", str(place_layout)],
                                          name="b_bin_observer", output="screen"))
    else:
        actions.append(_include(SIM_LAUNCH, {"world": world, "gui": world_gui, "arm": "false",
                                             "clock_rate_hz": clock_rate, mesa_workaround.ARG_NAME: mesa_on}))

    # 5) 월드가 뜬 뒤에 띄울 것: 이동 로봇·에이전트
    later = []
    if amr:
        # 화면 처리기는 로봇 생성보다 먼저 등록해야 생성 종료를 놓치지 않는다
        if gui_after_amr:
            later.append(_gui_after_amr_create(world_name, tuple(r[0] for r in robots)))
        for robot in robots:
            later += _amr_actions(context, run_dir, world, world_name, map_yaml, docks, nav2_src, amr_src, connector,
                                  mask, profile, port, robot)
    if agent:
        # 이동 로봇이 둘 이상이면 E 설정 폴더 사본에 일련번호 목록을 넣는다(E 원본은 그대로, 포트 검사는 원본으로 함)
        if len(robots) > 1:
            agent_dir = setup.agent_config_copy(agent_dir, run_dir / "agent_config", serials=[r[1] for r in robots])
        # #752b: 시계 토픽을 바꾸면 rclpy 시간 원본의 /clock 구독도 이름 바꾸기 규칙을 따른다(SIM 시각 뜻은 같음)
        clock_topic = _value(context, "agent_clock_topic")
        agent_params = {"use_sim_time": True, "config_dir": str(agent_dir),
                        "state_file": str(run_dir / "agent_state.json"),
                        "event_log_dir": str(run_dir / "agent_events"),
                        "restore": _on(context, "agent_restore")}
        if _value(context, "agent_inbox_wakeup") != "timer":
            agent_params["inbox_wakeup"] = _value(context, "agent_inbox_wakeup")
        later.append(Node(package="central_agent", executable="agent_node", output="screen",
                          parameters=[agent_params],
                          remappings=[("/clock", clock_topic)] if clock_topic != "/clock" else []))
    if later:
        actions += _after_world(world_name, later)
    return actions


def _amr_actions(context, run_dir, world, world_name, map_yaml, docks, nav2_src, amr_src, connector, mask, profile,
                 port, robot):
    """이동 로봇 하나의 생성·Nav2·keepout 서버·연결부 묶음.

    robot: _robots()의 한 줄(이름공간, 일련번호, x, y, yaw, 사본 앞글자).
    첫째 로봇은 일련번호를 덮어쓰지 않는다(연결부 원본 amr_1 그대로). 둘째부터 사본에 그 일련번호를 넣는다.
    """
    ns, serial, x, y, yaw, prefix = robot
    first = ns == NS
    pallets = setup.parse_names(_value(context, "pallets"))
    dock_mode = _value(context, "dock_mode")
    # #752b: amr_trim_sim_time:=true(기본, #808)면 시뮬 시계를 쓰지 않는 노드의 use_sim_time을 끈다. false면 모두 켬
    keep_sim = str(not _on(context, "amr_trim_sim_time")).lower()

    # 설정 사본: Nav2(keepout·스캔 토픽·AMCL), 이동 로봇 노드(MQTT 포트·도킹·파레트·구역 잠금·layout 절대 경로)
    nav2 = setup.nav2_params_copy(nav2_src, run_dir / f"{prefix}amr_nav2_params.yaml", namespace=ns,
                                  scan_topic=_value(context, "nav2_scan"), keepout=mask is not None,
                                  amcl_profile=profile)
    nodes = setup.amr_params_copy(amr_src, run_dir / f"{prefix}amr_nodes.yaml", root=ROOT, mqtt_port=port,
                                  pallets=pallets, dock_mode=dock_mode,
                                  dock_check="topic" if dock_mode == "nav2" else "distance",
                                  zone_lock=_on(context, "agent") and _on(context, "zone_lock"),
                                  route_layout=_value(context, "route_layout"),
                                  serial="" if first else serial)

    # world·clock_rate_hz는 start_world:=false라 쓰이지 않지만, 바깥 인자가 흘러들지 않게 같은 값을 명시한다
    actions = [
        _include(AMR_SPAWN, {"namespace": ns, "start_world": "false", "world": world, "world_name": world_name,
                             "x": x, "y": y, "yaw": yaw, "pallets": ",".join(pallets),
                             "clock_rate_hz": str(gz_clock_relay.parse_rate_arg(_value(context, "clock_rate_hz"))),
                             "bridge_sim_time": keep_sim, "static_tf_sim_time": keep_sim,
                             "amr_camera": str(_on(context, "amr_camera")).lower()}),
        # Nav2는 타이머로 늦게 켜지므로 별도 프로세스(_launch_process 설명 참고).
        # pallets는 spawn:=false라 쓰이지 않지만, 바깥 값과 같게 명시한다(B가 같은 이름 인자를 선언하므로)
        _launch_process(AMR_NAV2, {"namespace": ns, "spawn": "false", "start_world": "false", "world": world,
                                   "world_name": world_name, "map": map_yaml, "params_file": nav2, "docks": docks,
                                   "x": x, "y": y, "yaw": yaw, "pallets": ",".join(pallets)},
                        name="amr_nav2" if first else f"{ns}_nav2"),
        _include(AMR_LAUNCH, {"namespace": ns, "params_file": nodes, "connector_config": connector,
                              "use_sim_time": "true", "scan_filter": "true", "lift_service_sim_time": keep_sim}),
    ]

    # 전역 keepout: 마스크 서버·필터 정보 서버·수명 관리자(D 마스크, 토픽은 /<이름공간>/… 절대 이름). 로봇마다 따로 둔다
    if mask is not None:
        servers = setup.keepout_server_params(run_dir / f"{prefix}keepout_filter_servers.yaml", namespace=ns,
                                              mask_yaml=mask)
        for package, executable, name in (("nav2_map_server", "map_server", "filter_mask_server"),
                                          ("nav2_map_server", "costmap_filter_info_server", "costmap_filter_info_server"),
                                          ("nav2_lifecycle_manager", "lifecycle_manager", "lifecycle_manager_filters")):
            actions.append(Node(package=package, executable=executable, name=name, namespace=ns, output="screen",
                                parameters=[str(servers)]))
    return actions


def _amr_create_name(cmd, names=(NS,)):
    """끝난 프로세스 명령이 이동 로봇 생성(ros_gz_sim create … -name <names 중 하나>)이면 그 이름, 아니면 None.

    팔 생성(-name ur5e_2f85)은 아니다.
    """
    words = [str(word) for word in (cmd or [])]
    if not words or Path(words[0]).name != "create":
        return None

    return next((name for flag, name in zip(words, words[1:]) if flag == "-name" and name in names), None)


def _is_amr_create(cmd, names=(NS,)):
    """끝난 프로세스 명령이 이동 로봇 생성(기본 -name amr1)인지."""
    return _amr_create_name(cmd, names) is not None


def _gazebo_gui():
    """sim_sort_cell.launch.py의 gazebo_gui와 같은 Gazebo 화면(창을 닫으면 전체를 끔).

    월드 launch는 범위를 막은 묶음이라 그 안에서 더한 GZ_SIM_RESOURCE_PATH(robotiq·ur 메시)가 여기까지 오지 않는다.
    같은 경로를 이 묶음 안에서만 더해 팔 메시를 화면이 찾게 한다(저장소 모델 경로는 plan()이 이미 더함).
    """
    from ament_index_python.packages import get_package_share_directory

    meshes = sorted({str(Path(get_package_share_directory(p)).parent) for p in ("robotiq_description", "ur_description")})
    gui = ExecuteProcess(cmd=list(GUI_CMD), name="gazebo_gui", output="screen", on_exit=Shutdown())

    return GroupAction([*[AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", p) for p in meshes], gui],
                       scoped=True, forwarding=True)


def _gui_after_amr_create(world_name, names=(NS,)):
    """이동 로봇 생성 프로세스가 모두(names) 끝나면 서버 장면에 로봇들이 들어오기를 기다렸다가 Gazebo 화면을 한 번 띄우는 처리기.

    #758: 생성 프로세스는 서버 대기열에 넣고 곧 끝나서, 서버가 밀리면 실제 생성이 화면 첫 장면보다 늦어 화면에 로봇이
    안 나왔다. 그래서 장면 정보 서비스로 로봇을 확인한 뒤 띄운다(scripts/gz_scene_wait.py, 벽시계 GUI_WAIT_S 상한).
    로봇이 여럿이면 마지막 생성이 끝날 때까지 기다린다(먼저 띄우면 뒤에 생긴 로봇을 화면이 놓칠 수 있음).
    생성이 실패하거나 기다림이 상한을 넘겨도 화면은 띄운다: 운영자가 장면을 보고 판단할 수 있게 하고, 실패는 기록으로 남긴다.
    """
    started = []
    seen = {}   # 이름 → 생성 종료 코드

    def on_exit(event, _context):
        """이동 로봇 생성 종료에만 반응하고, 이름마다 처음 것만 세며, 화면 단계로 넘어간 뒤에는 무시한다."""
        name = _amr_create_name(event.cmd, names)
        if started or name is None or name in seen:
            return None
        seen[name] = event.returncode

        # 1) 아직 안 끝난 로봇이 있으면 기록만 남기고 기다린다
        rest = [n for n in names if n not in seen]
        if rest:
            return [LogInfo(msg=f"이동 로봇 {name} 생성 요청 끝남(종료 코드 {event.returncode}), "
                                f"{', '.join(rest)} 생성을 기다린 뒤 Gazebo 화면 시작")]
        started.append(True)

        # 2) 하나라도 실패했으면 장면 기다림 없이 화면을 바로 띄운다(실패한 로봇과 종료 코드를 남김)
        failed = [f"{n}(종료 코드 {code})" for n, code in seen.items() if code != 0]
        if failed:
            note = f"이동 로봇 {', '.join(failed)} 생성 실패, 장면 확인용으로 Gazebo 화면은 띄움"
            return [LogInfo(msg=note), _gazebo_gui()]

        # 3) 모두 성공: 서버 장면에 모두 들어오기를 기다린 뒤 화면
        return [LogInfo(msg=f"이동 로봇 {', '.join(names)} 생성 요청 끝남, 서버 장면에 들어오기를 기다린 뒤 Gazebo 화면 시작"),
                *_gui_after_scene_has_amr(world_name, names)]

    return RegisterEventHandler(OnProcessExit(on_exit=on_exit))


def _scene_wait_name(name):
    """장면 기다림 프로세스 이름. 첫째 로봇은 예전 이름(wait_amr_scene) 그대로."""
    return "wait_amr_scene" if name == NS else f"wait_{name}_scene"


def _gui_after_scene_has_amr(world_name, names=(NS,), timeout_s=None):
    """로봇마다 장면 기다림 프로세스 하나와, 그것들이 모두 끝나면(찾았든 못 찾았든) 화면을 띄우는 처리기.

    기다림은 로봇마다 동시에 돌린다(상한이 더해지지 않게). 못 찾은 로봇은 오류 줄로 하나씩 남긴다.
    """
    timeout_s = GUI_WAIT_S if timeout_s is None else timeout_s
    done = {}   # 이름 → 기다림 종료 코드
    out = []

    for name in names:
        wait = ExecuteProcess(
            cmd=[sys.executable, str(SCRIPTS / "gz_scene_wait.py"), "--world", world_name, "--model", name,
                 "--timeout-s", str(timeout_s)],
            name=_scene_wait_name(name), output="screen")

        def on_exit(event, _context, name=name):
            """이 로봇의 기다림 결과를 적고, 모두 끝났으면 기록 줄과 화면을 돌려준다."""
            if name in done:
                return None
            done[name] = event.returncode
            if len(done) < len(names):
                return None

            # 모두 끝남: 찾은 로봇은 한 줄로, 못 찾은 로봇은 하나씩 오류 줄로
            notes = []
            found = [n for n in names if done[n] == 0]
            if found:
                notes.append(LogInfo(msg=f"서버 장면에 {', '.join(found)} 확인, Gazebo 화면 시작"))
            for n in names:
                if done[n] != 0:
                    notes.append(LogInfo(msg=f"오류: {timeout_s} s 안에 서버 장면에서 {n}를 못 봄(종료 코드 {done[n]}), "
                                             "화면에 로봇이 안 보일 수 있음. Gazebo 화면은 띄움"))
            return [*notes, _gazebo_gui()]

        out += [wait, RegisterEventHandler(OnProcessExit(target_action=wait, on_exit=on_exit))]
    return out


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
