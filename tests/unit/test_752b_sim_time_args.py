"""#752b 시뮬 시계 비용 줄이기 인자 시험(launch 쪽).

- 기본값은 #808부터 줄이기를 켠다: C 한 번 받기, 이동 로봇 다리·고정 TF·들기 서비스 노드 use_sim_time 끔, E는 메시지 때만 깨움.
- 예전 값(c_single_clock:=false amr_trim_sim_time:=false agent_inbox_wakeup:=timer)을 주면 전과 같다: C 실행 관리자 /clock 둘,
  이동 로봇 세 노드 use_sim_time 켬, E는 0.05 s 타이머로 편지함을 비우고 /clock을 그대로 받는다.
- 인자를 켜면 그 값이 하위 launch·노드 인자로 그대로 간다.
ROS launch 패키지가 없으면 건너뛴다(건너뜀은 미검증으로 보고).
"""
import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_integration_stack_launch as base  # noqa: E402  (launch 모듈·인자 도우미를 같이 씀)

_ROOT = base._ROOT


def _flat_params(node):
    """launch_ros Node의 매개변수(정규화된 치환 묶음)를 {이름: 값} 사전 하나로 편다(글 값은 launch처럼 YAML로 읽음)."""
    flat = {}
    for group in node._Node__parameters or ():
        for key, value in group.items():
            flat[base._text(key)] = yaml.safe_load(base._text(value)) if isinstance(value, tuple) else value
    return flat


def _flat_remaps(node):
    """launch_ros Node의 이름 바꾸기 규칙을 [(원래, 바꾼 이름)] 목록으로."""
    return [(base._text(a), base._text(b)) for a, b in node._Node__remappings or ()]


def _plan(tmp_path, **overrides):
    """통합 launch 계획을 만들어 (바로 띄우는 하위 launch 인자, 월드 뒤 하위 launch 인자, E 노드)를 돌려준다."""
    mod = base._launch_module()
    actions = mod.plan(base._context(mod, **overrides), tmp_path)
    later = base._after_world_actions(actions)
    agent = [a for a in later if isinstance(a, mod.Node) and a.node_executable == "agent_node"]
    assert len(agent) == 1
    return base._includes(actions), base._includes(later), agent[0]


def test_defaults_trim_clock_808(tmp_path):
    """기본 인자(#808): C 한 번 받기 켬, 다리·고정 TF·들기 서비스 노드 시뮬 시각 끔, E는 메시지 때만 깨움·/clock 그대로."""
    inc, later_inc, agent = _plan(tmp_path)

    assert inc["c_stack.launch.py"]["single_clock"] == "true"
    spawn, amr = later_inc["amr_spawn.launch.py"], later_inc["eyetoarm_amr.launch.py"]
    assert spawn["bridge_sim_time"] == "false" and spawn["static_tf_sim_time"] == "false"
    assert amr["lift_service_sim_time"] == "false"
    assert amr["use_sim_time"] == "true"           # 배터리·연결부·들기 입력 노드는 시뮬 시각 그대로

    params = _flat_params(agent)
    assert params["use_sim_time"] is True and params["inbox_wakeup"] == "event"
    assert _flat_remaps(agent) == []                # 시계 토픽은 기본 /clock 그대로


def test_old_values_keep_every_clock_subscription(tmp_path):
    """예전 값을 주면: C 한 번 받기 끔, 다리·고정 TF·들기 서비스 노드 시뮬 시각 켬, E는 타이머·/clock 그대로(#808 전과 같음)."""
    inc, later_inc, agent = _plan(tmp_path, c_single_clock="false", amr_trim_sim_time="false",
                                  agent_inbox_wakeup="timer")

    assert inc["c_stack.launch.py"]["single_clock"] == "false"
    spawn, amr = later_inc["amr_spawn.launch.py"], later_inc["eyetoarm_amr.launch.py"]
    assert spawn["bridge_sim_time"] == "true" and spawn["static_tf_sim_time"] == "true"
    assert amr["lift_service_sim_time"] == "true" and amr["use_sim_time"] == "true"

    params = _flat_params(agent)
    assert params["use_sim_time"] is True
    assert "inbox_wakeup" not in params            # E 기본값(timer) 그대로, 매개변수를 넘기지 않음
    assert _flat_remaps(agent) == []


def test_switches_reach_sub_launches_and_agent(tmp_path):
    """켠 인자는 c_stack single_clock, 이동 로봇 세 곳의 false, E inbox_wakeup·/clock 이름 바꾸기로 간다."""
    inc, later_inc, agent = _plan(tmp_path, c_single_clock="true", amr_trim_sim_time="true",
                                  agent_inbox_wakeup="event", agent_clock_topic="/clock_slow")

    assert inc["c_stack.launch.py"]["single_clock"] == "true"
    spawn, amr = later_inc["amr_spawn.launch.py"], later_inc["eyetoarm_amr.launch.py"]
    assert spawn["bridge_sim_time"] == "false" and spawn["static_tf_sim_time"] == "false"
    assert amr["lift_service_sim_time"] == "false"
    assert amr["use_sim_time"] == "true"           # 배터리·연결부·들기 입력 노드는 시뮬 시각 그대로

    params = _flat_params(agent)
    assert params["use_sim_time"] is True and params["inbox_wakeup"] == "event"
    assert _flat_remaps(agent) == [("/clock", "/clock_slow")]


def test_single_clock_needs_agent(tmp_path):
    """agent:=false면 C가 물류 연동이 아니므로 c_single_clock을 켜도 c_stack에는 false로 간다."""
    mod = base._launch_module()
    inc = base._includes(mod.plan(base._context(mod, agent="false", c_single_clock="true"), tmp_path))

    assert inc["c_stack.launch.py"]["single_clock"] == "false"


def test_c_stack_single_clock_flag_only_with_logistics():
    """c_stack: single_clock은 logistics도 켰을 때만 --single-clock을 붙이고, 인자가 없으면 끈 것으로 본다."""
    launch, _ = base._ros()
    pytest.importorskip("ament_index_python.packages")
    c_stack = base._load("c_stack_752b_under_test", _ROOT / "scripts" / "c_stack.launch.py")

    def command(**values):
        """주어진 인자로 만든 sort_goal_receiver 명령."""
        context = launch.LaunchContext()
        context.launch_configurations.update({"bin_layout": "", "logistics": "false", "zone_lock": "false",
                                              "bin_count_file": "", "run_state": "logs/x.sqlite3", **values})
        return c_stack.sort_receiver_command(context, "sgr")

    assert "--single-clock" in command(logistics="true", single_clock="true")
    assert "--single-clock" not in command(logistics="true")                    # 인자 없음 = 끔(예전 명령)
    assert "--single-clock" not in command(logistics="true", single_clock="false")
    assert "--single-clock" not in command(logistics="false", single_clock="true")


@pytest.mark.parametrize("value, expected", [("true", True), ("false", False)])
def test_amr_spawn_bridge_and_static_tf_sim_time(monkeypatch, tmp_path, value, expected):
    """amr_spawn: bridge_sim_time·static_tf_sim_time 값이 다리·고정 TF 노드의 use_sim_time으로 간다."""
    launch, _ = base._ros()
    spawn = base._load(f"amr_spawn_752b_{value}", _ROOT / "scripts" / "amr_spawn.launch.py")
    # 임시 SDF·다리 설정 파일은 만들지 않게 가짜 경로를 돌려준다
    monkeypatch.setattr(spawn.amr_sdf, "make_robot_sdf", lambda ns, pallets=(): str(tmp_path / "r.sdf"))
    monkeypatch.setattr(spawn.amr_sdf, "write_bridge_yaml", lambda ns, pallets: str(tmp_path / "b.yaml"))
    context = launch.LaunchContext()
    context.launch_configurations.update({"namespace": "amr1", "world_name": "w", "pallets": "",
                                          "pallet_plugins_in_sdf": "false", "x": "0", "y": "0", "yaw": "0",
                                          "bridge_sim_time": value, "static_tf_sim_time": value})

    nodes = spawn.robot(context)

    bridge = [n for n in nodes if n.node_executable == "parameter_bridge"]
    static = [n for n in nodes if n.node_executable == "static_transform_publisher"]
    assert len(bridge) == 1 and len(static) == len(spawn.amr_sdf.SENSOR_FRAMES) >= 1
    for node in bridge + static:
        assert _flat_params(node)["use_sim_time"] is expected


def test_amr_launch_passes_lift_service_sim_time_as_bool():
    """eyetoarm_amr.launch: 들기 노드에만 service_use_sim_time(형 bool)을 넘기고 기본값은 true다."""
    text = (_ROOT / "robot_ws" / "src" / "eyetoarm_amr" / "launch" / "eyetoarm_amr.launch.py").read_text(encoding="utf-8")

    assert "DeclareLaunchArgument('lift_service_sim_time', default_value='true'" in text
    assert text.count("service_use_sim_time") == 1
    assert "LaunchConfiguration('lift_service_sim_time'),\n" in text and "value_type=bool)" in text
