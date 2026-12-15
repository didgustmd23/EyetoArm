"""C stack launch: Gazebo, TCP server, video relay, and optional live A/B vision.

B is integrated into run_pipeline.py rather than started as a separate process.
start_a:=true start_b:=true runs A input, B list processing, and CenterOverlay publishing.
Set start_b:=false to run the live A path without the B consumer.
"""

from datetime import datetime
import importlib.util
import os
import subprocess
import sys
import uuid
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    ExecuteProcess,
    GroupAction,
    LogInfo,
    OpaqueFunction,
)
from launch.conditions import IfCondition, evaluate_condition_expression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution
from launch_ros.substitutions import FindPackageShare

ROOT = Path(__file__).resolve().parent.parent
SIM_LAUNCH = ROOT / "scripts" / "sim_sort_cell.launch.py"
# M2 live A input feeds the B list consumer; B publishes center overlays from this same process.
# 운영 모델(S1-08) 설정. ai_config 런처 옵션의 기본값이다.
# 90° 돌린 추론을 매 사진 돌리는 설정(rotate90_pass every_n 1)이 운영 기본이다(A 결정 2026-12-10, #694 Gazebo 합격 시험).
AI_CONFIG = ROOT / "config" / "vision" / "ai_s1_08_axis_m2_viewbias_rot90.json"
LIVE_CONFIG = ROOT / "config" / "vision" / "live_observation_test.json"
GUARD_SCRIPT = ROOT / "scripts" / "stack_guard.py"
_spec = importlib.util.spec_from_file_location("eyetoarm_stack_guard", GUARD_SCRIPT)
stack_guard = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = stack_guard          # dataclass가 모듈을 찾을 수 있게
_spec.loader.exec_module(stack_guard)

# A 인식 Python 고르기(#657): a_python을 주지 않으면 .venv → .venv-a 순서로 찾는다
_spec = importlib.util.spec_from_file_location("eyetoarm_a_python_select", ROOT / "scripts" / "a_python_select.py")
a_python_select = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(a_python_select)

# 명령 로그 초기화 인자(init_command_log, #719): TCP 서버를 띄우는 launch가 같이 쓴다
_spec = importlib.util.spec_from_file_location("eyetoarm_command_log_launch", ROOT / "scripts" / "command_log_launch.py")
command_log_launch = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(command_log_launch)


def _guard_and_watch(context, marker, stamp):
    """시작 전 처리(run_mode)와 종료 정리 감시 프로세스 실행.

    run_mode:=single(기본): 같은 ROS_DOMAIN_ID·GZ_PARTITION의 남은 gz sim·묶음 노드를 SIGINT → SIGTERM → SIGKILL로
    정리한 뒤 시작한다. 기본 포트(47090·47092·47093)를 다른 프로세스가 잡고 있거나 정리가 끝까지 안 되면
    예외로 launch를 멈춘다(뒤의 Gazebo·노드는 하나도 띄우지 않음). 다른 도메인·파티션은 건드리지 않는다.
    run_mode:=multi: 중복·포트 점유를 경고만 하고 시작한다.
    감시 프로세스는 따로 된 세션에서 이 launch가 끝나기를 기다렸다가 같은 표식의 프로세스만 정리한다
    (SIGTERM·SIGHUP으로 launch만 끝나 Gazebo·노드가 남는 경우 대비, scripts/stack_guard.py).
    """
    mode = LaunchConfiguration("run_mode").perform(context).strip().lower()
    domain, partition = os.environ.get("ROS_DOMAIN_ID"), os.environ.get("GZ_PARTITION")
    log = ROOT / "logs" / f"c_stack_guard_{stamp}.log"
    log.parent.mkdir(parents=True, exist_ok=True)

    with open(log, "a", encoding="utf-8") as f:
        def record(msg):
            """화면(표준 오류)과 기록 파일에 함께 남긴다."""
            line = f"[{datetime.now().isoformat(timespec='milliseconds')}] prestart: {msg}"
            print(f"[c_stack guard] {msg}", file=sys.stderr, flush=True)
            f.write(line + "\n")
            f.flush()

        record(f"run_mode={mode} ROS_DOMAIN_ID={stack_guard.norm_domain(domain)} "
               f"GZ_PARTITION={stack_guard.norm_partition(partition) or '(없음)'}")
        ok, _ = stack_guard.prestart(mode, domain, partition,
                                     exclude=stack_guard.ancestors(Path("/proc"), os.getpid()), log=record)
        if not ok:
            record("시작하지 않음")
            raise RuntimeError(f"c_stack 시작 전 확인 실패(run_mode={mode}) — 위 메시지와 {log} 참고")

    subprocess.Popen([sys.executable, str(GUARD_SCRIPT), "watch", "--launch-pid", str(os.getpid()),
                      "--marker", marker, "--log", str(log)],
                     stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                     start_new_session=True, close_fds=True)
    return [LogInfo(msg=f"종료 정리 감시 시작(표식 {marker}, 기록 {log})")]


def resolve_ai_config(value, root=ROOT):
    """ai_config 옵션 값을 실제 파일 경로로 바꾼다.

    상대 경로는 저장소 맨 위 폴더(root) 기준, 절대 경로는 그대로 쓴다. 값이 비었거나 파일이 없으면
    받은 값과 찾아본 경로를 담은 FileNotFoundError를 낸다. 가중치 sha 검사는 A가 시작 때 하므로 여기서 하지 않는다.
    """
    text = str(value).strip()
    if not text:
        raise FileNotFoundError("ai_config 값이 비어 있습니다")

    path = Path(text).expanduser()
    if not path.is_absolute():
        path = Path(root) / path

    if not path.is_file():
        raise FileNotFoundError(f"ai_config 파일이 없습니다: 받은 값 {text!r}, 찾아본 경로 {path}")
    return path


def _a_python_value(context):
    """a_python 인자 값. 인자 일부만 넣고 부르는 경우(시험 등)를 위해 없으면 빈 값(= 기본 후보)."""
    return context.launch_configurations.get("a_python", "")


def _check_ai_config(context):
    """start_a:=true일 때만 ai_config 파일과 A 인식 Python을 Gazebo·노드보다 먼저 확인하고, 무엇으로 띄우는지 남긴다.

    둘 중 하나라도 없으면 FileNotFoundError로 아무것도 띄우지 않고 멈춘다(#657: Python이 없으면 A만 조용히 빠졌음).
    """
    if LaunchConfiguration("start_a").perform(context).lower() != "true":
        return []

    path = resolve_ai_config(LaunchConfiguration("ai_config").perform(context))
    _python, note = a_python_select.resolve_a_python(_a_python_value(context), ROOT)
    return [LogInfo(msg=f"A AI 설정: {path}"), LogInfo(msg=note)]


def _live_pipeline_actions(context, root, live_config, ai_log, stamp):
    start_a = LaunchConfiguration("start_a").perform(context).lower() == "true"
    start_b = LaunchConfiguration("start_b").perform(context).lower() == "true"
    sorting = LaunchConfiguration('auto_sort').perform(context).lower() == 'true'
    if sorting and not (start_a and start_b):
        raise ValueError('auto_sort requires start_a and start_b')
    if sorting:
        live_config = root / 'config/vision/live_observation_sort_part_managed_test.json'
    if not start_a:
        if start_b:
            return [LogInfo(msg="start_b requires start_a:=true; B consumes live A candidates.")]
        return []

    python = str(a_python_select.resolve_a_python(_a_python_value(context), root)[0])
    ai_config = resolve_ai_config(LaunchConfiguration("ai_config").perform(context), root)
    cmd = [
        python, str(root / "scripts" / "run_pipeline_supervisor.py"), "--",
        python, str(root / "scripts" / "run_pipeline.py"),
        "--ros-link", "--detector", "ai",
        "--ai-config", str(ai_config),
        "--live-observation-out", str(root / "logs" / f"a_live_obs_{stamp}"),
        "--live-observation-config", str(live_config),
    ]
    if start_b:
        cmd.extend(["--b-input", "list", "--b-center-overlay"])
    if sorting:
        cmd.extend(["--live-sort-part", "--tracking", "--tracking-space", "world",
                    "--world-tracker-config", str(root / "config/vision/world_tracker_gripper_test.json"),
                    "--track-stream", str(root / "config/vision/track_stream_test.json"), "--gripper-handoff"])

    # 물류 연동이면 B도 C와 같은 놓을 상자 표로 놓는 점을 정한다(--place-table). 빠지면 B는 고정 상자 점을 보내고
    # 파레트 판 C는 맞는 상자가 없어 INVALID_TARGET으로 거절한다(12-09 통합 Gazebo 확인).
    # logistics·place_layout은 이 launch가 늘 선언하지만, 인자 일부만 넣고 부르는 경우를 위해 없으면 끈 것으로 본다
    logistics = context.launch_configurations.get("logistics", "false")
    if sorting and evaluate_condition_expression(context, [TextSubstitution(text=logistics)]):
        cmd.append("--place-table")
        place_layout = context.launch_configurations.get("place_layout", "").strip()
        if place_layout:
            cmd.extend(["--place-layout", place_layout])
    # 영상 한 장마다 [C handoff] 줄(#660). 기본 꺼짐이면 A가 약 1초에 요약 한 줄만 찍는다.
    # 인자 일부만 넣고 부르는 경우를 위해 없으면 끈 것으로 본다
    frame_log = context.launch_configurations.get("log_handoff_frames", "false")
    if evaluate_condition_expression(context, [TextSubstitution(text=frame_log)]):
        cmd.append("--log-handoff-frames")
    cmd.extend(["--log", str(ai_log)])
    return [ExecuteProcess(cmd=cmd, cwd=str(root), output="screen")]


def sort_receiver_command(context, executable, root=ROOT):
    """sort_goal_receiver 명령 인자 목록을 만든다(물류 연동 옵션은 인자를 켰을 때만 붙임).

    logistics:=true면 중앙 에이전트의 놓을 상자 표로 분류하고(--logistics), zone_lock:=true면 목표마다 교대 구역
    잠금을 잡는다(--zone-lock-enabled, --logistics 없이는 실행기가 경고만 하고 무시). bin_count_file은 상자별 개수
    저장 파일(비우면 실행 기록 옆 bin_counts.json). run_state 상대 경로는 저장소 맨 위 기준.
    """
    lc = lambda name: LaunchConfiguration(name).perform(context).strip()  # noqa: E731
    run_state = Path(lc("run_state")).expanduser()
    if not run_state.is_absolute():
        run_state = Path(root) / run_state

    cmd = [str(executable), "--gazebo-project-root", str(root), "--moving-belt",
           "--pose-source", "track", "--feed-parts", "--run-state", str(run_state),
           f"--bin-layout={lc('bin_layout')}"]

    # 참·거짓 해석은 IfCondition과 같게(true·false·1·0, 대소문자 무시, 그 밖의 값은 오류)
    if evaluate_condition_expression(context, [LaunchConfiguration("logistics")]):
        cmd.append("--logistics")
    if evaluate_condition_expression(context, [LaunchConfiguration("zone_lock")]):
        cmd.append("--zone-lock-enabled")
    # #752b: /clock을 실행 관리자 프로세스에서 한 번만 받기(SIM 시계 노드가 받아 팔 노드 시계까지 맞춤).
    # 실행 관리자는 --logistics에서만 SIM 시계를 만들므로 그때만 붙인다
    logistics = evaluate_condition_expression(context, [LaunchConfiguration("logistics")])
    if logistics and evaluate_condition_expression(context, [LaunchConfiguration("single_clock", default="false")]):
        cmd.append("--single-clock")
    if lc("bin_count_file"):
        cmd.append(f"--bin-count-file={lc('bin_count_file')}")
    return cmd


def _sort_receiver_actions(context, executable):
    """auto_sort:=true일 때 sort_goal_receiver 프로세스 하나."""
    if not evaluate_condition_expression(context, [LaunchConfiguration("auto_sort")]):
        return []

    # 이 entry point는 rclpy Node가 아니라 argparse 기반 프로세스이므로 launch_ros Node가 붙이는 --ros-args를 전달하지 않는다.
    return [ExecuteProcess(cmd=sort_receiver_command(context, executable), output="screen")]


def generate_launch_description():
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    marker = uuid.uuid4().hex
    ai_log = ROOT / "logs" / f"a_live_display_{stamp}.jsonl"
    gui = LaunchConfiguration("gui")
    start_moveit = LaunchConfiguration("start_moveit")
    moveit_gui = LaunchConfiguration("moveit_gui")
    move_group_launch = PathJoinSubstitution([
        FindPackageShare("ur5e_moveit_config"), "launch", "move_group.launch.py",
    ])
    moveit_rviz_launch = PathJoinSubstitution([
        FindPackageShare("ur5e_moveit_config"), "launch", "moveit_rviz.launch.py",
    ])
    c_executables = Path(get_package_prefix("robot_server_package")) / "lib" / "robot_server_package"
    python_site = Path("lib") / f"python{sys.version_info.major}.{sys.version_info.minor}" / "site-packages"
    ros_python = Path(get_package_prefix("rclpy")) / python_site
    interface_python = Path(get_package_prefix("eyetoarm_interfaces")) / python_site

    return LaunchDescription([
        DeclareLaunchArgument("auto_sort", default_value="true"),
        command_log_launch.declare_argument(),
        DeclareLaunchArgument("world", default_value=str(
            ROOT / "simulation" / "rack_preview" / "worlds" / "sort_warehouse_racks.sdf"),
                              description="Gazebo SDF world path (4-5 week warehouse layout)"),
        DeclareLaunchArgument("gui", default_value="false",
                              description="Gazebo GUI 실행 여부 (false면 headless)"),
        DeclareLaunchArgument("start_a", default_value="true",
                              description="A의 AI 검출·C 영상 handoff 실행 여부"),
        DeclareLaunchArgument("start_b", default_value="true",
                              description="Enable B list processing and center publisher inside the A pipeline (requires start_a=true)"),
        DeclareLaunchArgument("start_moveit", default_value="true",
                              description="MoveGroup 실행 여부"),
        DeclareLaunchArgument("moveit_gui", default_value="false",
                              description="MoveIt RViz GUI 실행 여부 (start_moveit:=true일 때만 적용)"),
        DeclareLaunchArgument("ai_config", default_value=str(AI_CONFIG),
                              description="A AI 설정 JSON(기본: 운영 모델 S1-08, 90° 돌린 추론 켬). 상대 경로는 저장소 맨 위 기준, "
                                          "start_a:=true일 때 파일이 없으면 아무것도 띄우지 않고 멈춤"),
        DeclareLaunchArgument("a_python", default_value="",
                              description="A 파이프라인에 사용할 Python 실행 파일. 비우면 저장소 .venv/bin/python, 없으면 "
                                          ".venv-a/bin/python. start_a:=true일 때 쓸 파일이 없으면 아무것도 띄우지 않고 멈춤"),
        DeclareLaunchArgument("bin_layout", default_value="",
                              description="C 상자 자리 표 YAML(#534). 예: config/robot/bin_layout_pallets.yaml(파레트 판), "
                                          "상대 경로는 저장소 맨 위 기준. 비우면 고정 상자 판(1~3주차)"),
        DeclareLaunchArgument("log_handoff_frames", default_value="false",
                              description="true면 A가 영상 한 장마다 [C handoff] RESULT·FRAME 줄을 찍음(기본: 약 1초에 요약 한 줄)"),
        DeclareLaunchArgument("run_mode", default_value="single",
                              description="single(기본): 같은 ROS_DOMAIN_ID·GZ_PARTITION의 남은 Gazebo·노드를 정리 후 시작, "
                                          "기본 포트를 남이 쓰면 거부 / multi: 경고만 하고 시작"),
        DeclareLaunchArgument("arm", default_value="true",
                              description="false면 UR5e·제어기·카메라 없이 월드와 /clock 다리만 띄움(sim_sort_cell에 그대로 넘김)"),
        DeclareLaunchArgument("aux_camera_lazy", default_value="false",
                              description="#747: true면 그리퍼 RGB·고정 관전 영상을 lazy 다리로(sim_sort_cell에 그대로 넘김)"),
        DeclareLaunchArgument("clock_rate_hz", default_value="0",
                              description="#752a: 0보다 크면 /clock을 gz_clock_relay가 초당 이 횟수까지 솎아 냄"
                                          "(sim_sort_cell에 그대로 넘김). 기본 0 = 이전과 같은 다리"),
        DeclareLaunchArgument("relay_aux_cameras", default_value="on-demand",
                              description="#747: 영상 중계 그리퍼·고정 카메라 구독. on-demand(D 접속 중에만) / always(이전 동작)"),
        DeclareLaunchArgument("relay_amr_cameras", default_value="",
                              description="이동 로봇 카메라 표(일련번호=카메라 토픽, 쉼표). 영상 중계 환경 변수 "
                                          "ETV_AMR_CAMERAS로 넘김. 비우면 예전 중계(이동 로봇 영상 없음)"),
        DeclareLaunchArgument("logistics", default_value="false",
                              description="true면 중앙 에이전트의 놓을 상자 표로 분류(sort_goal_receiver --logistics)"),
        DeclareLaunchArgument("zone_lock", default_value="false",
                              description="true면 목표마다 교대 구역 잠금을 잡음(--zone-lock-enabled, logistics:=true일 때만 유효)"),
        DeclareLaunchArgument("single_clock", default_value="false",
                              description="#752b: true면 sort_goal_receiver가 /clock을 한 번만 받음(--single-clock, "
                                          "logistics:=true일 때만 유효)"),
        DeclareLaunchArgument("place_layout", default_value="",
                              description="logistics:=true·auto_sort:=true일 때 B 놓는 점 계산에 쓸 D 자리 표(--place-layout). "
                                          "비우면 run_pipeline 기본값 config/logistics/layout.yaml"),
        DeclareLaunchArgument("bin_count_file", default_value="",
                              description="상자별 개수 저장 파일(--bin-count-file). 비우면 실행 기록 옆 bin_counts.json"),
        DeclareLaunchArgument("run_state", default_value=str(ROOT / "logs" / "sort_run.sqlite3"),
                              description="분류 실행 상태 SQLite(--run-state). 상대 경로는 저장소 맨 위 기준"),

        # AI 설정 파일이나 A 인식 Python이 없으면 남은 프로세스 정리·Gazebo보다 먼저 멈춘다.
        OpaqueFunction(function=_check_ai_config),

        # 이 실행이 띄우는 모든 프로세스에 표식을 물려주고, 시작 전 검사·종료 정리 감시를 가장 먼저 한다.
        SetEnvironmentVariable(stack_guard.MARKER_ENV, marker),
        OpaqueFunction(function=lambda context: _guard_and_watch(context, marker, stamp)),

        # A 파이프라인도 ROS 이미지 토픽을 읽으므로 시뮬레이션과 같은 DDS 설정을 사용한다.
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET"),
        SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE",
                              str(ROOT / "config" / "dds" / "fastdds_large_image.xml")),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(ROOT / "simulation" / "rack_preview" / "models")),
        AppendEnvironmentVariable("PYTHONPATH", str(ros_python)),
        AppendEnvironmentVariable("PYTHONPATH", str(interface_python)),
        AppendEnvironmentVariable("PYTHONPATH", str(ROOT / "src")),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(SIM_LAUNCH)),
            launch_arguments={"gui": gui, "world": LaunchConfiguration("world"),
                              "arm": LaunchConfiguration("arm"),
                              "aux_camera_lazy": LaunchConfiguration("aux_camera_lazy"),
                              "clock_rate_hz": LaunchConfiguration("clock_rate_hz")}.items(),
        ),

        GroupAction(actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(move_group_launch),
            ),
            GroupAction(actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(moveit_rviz_launch),
                ),
            ], condition=IfCondition(moveit_gui)),
        ], condition=IfCondition(start_moveit)),

        # 이 세 entry point는 rclpy Node가 아니라 argparse 기반 프로세스이므로
        # launch_ros Node가 붙이는 --ros-args를 전달하지 않는다.
        OpaqueFunction(function=lambda context: _sort_receiver_actions(
            context, c_executables / "sort_goal_receiver"
        )),
        # 서버(init_command_log:=true면 명령 로그가 없을 때만 먼저 초기화한 뒤 서버)
        command_log_launch.tcp_server_action([str(c_executables / "tcp_server")], output="screen"),
        # 이동 로봇 카메라 표는 명령줄이 아니라 환경 변수로 넘긴다: 비었을 때 명령이 예전과 같게
        ExecuteProcess(cmd=[str(c_executables / "display_relay"), "--aux-cameras", LaunchConfiguration("relay_aux_cameras")],
                       additional_env={"ETV_AMR_CAMERAS": LaunchConfiguration("relay_amr_cameras")},
                       output="screen"),
        OpaqueFunction(function=lambda context: _live_pipeline_actions(
            context, ROOT, LIVE_CONFIG, ai_log, stamp
        )),
    ])
