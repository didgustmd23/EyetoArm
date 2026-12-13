"""#752a /clock 솎기 중계기(scripts/gz_clock_relay.py)와 launch 인자 clock_rate_hz 시험.

앞부분(시각 계산·인자 검사)은 ROS·gz 없이 돈다. 뒷부분(launch 구성)은 ROS launch 패키지가 있어야 하며,
없으면 건너뛴다(건너뜀은 미검증으로 보고). 실제 gz-transport 빈도 제한·첫 시각·일시정지·리셋 동작은
Gazebo 없는 재현(가짜 gz /clock 440/s)으로 확인했다(#752a).
"""
import importlib.util
import math
import re
import sys
from pathlib import Path

import pytest

_ROOT = Path(__file__).resolve().parents[2]
_CLOCK_BRIDGE = "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"


def _load(name, path):
    """파일 경로로 모듈을 불러 돌려준다."""
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


relay = _load("gz_clock_relay_under_test_752", _ROOT / "scripts" / "gz_clock_relay.py")


# ── 시각 계산·인자 검사(ROS 없이) ──────────────────────────────────────────

def test_sim_stamp_ns_combines_sec_and_nsec():
    """Gazebo (sec, nsec)를 정수 나노초로 합친다."""
    assert relay.sim_stamp_ns(0, 0) == 0
    assert relay.sim_stamp_ns(12, 345_000_000) == 12_345_000_000
    assert relay.sim_stamp_ns(1, 999_999_999) == 1_999_999_999


@pytest.mark.parametrize("sec, nsec", [(-1, 0), (0, -1), (0, 1_000_000_000), (1.5, 0), (0, 2.0), (True, 0), (0, None)])
def test_sim_stamp_ns_rejects_bad_values(sec, nsec):
    """음수·10억 이상 nsec·정수가 아닌 값(bool 포함)은 ValueError."""
    with pytest.raises(ValueError):
        relay.sim_stamp_ns(sec, nsec)


def test_forwarder_passes_times_unchanged_and_counts():
    """받은 시각을 그대로 (sec, nanosec)로 돌려주고 센다."""
    fwd = relay.ClockForwarder()

    assert fwd.on_sim(0, 1_000_000) == (0, 1_000_000)
    assert fwd.on_sim(2, 500) == (2, 500)

    forwarded, rewinds, rejected, last_ns = fwd.snapshot()
    assert (forwarded, rewinds, rejected, last_ns) == (2, 0, 0, 2_000_000_500)


def test_forwarder_repeats_same_time_while_paused():
    """일시정지 중 같은 시각이 다시 와도 되감기가 아니고 그대로 낸다."""
    fwd = relay.ClockForwarder()

    for _ in range(3):
        assert fwd.on_sim(5, 0) == (5, 0)

    assert fwd.snapshot()[:3] == (3, 0, 0)


def test_forwarder_forwards_reset_and_counts_rewind():
    """월드 리셋으로 시각이 뒤로 가도 버리지 않고 내며 되감기 수를 센다(다리와 같은 동작)."""
    fwd = relay.ClockForwarder()
    fwd.on_sim(10, 0)

    assert fwd.on_sim(0, 1_000_000) == (0, 1_000_000)
    assert fwd.on_sim(0, 2_000_000) == (0, 2_000_000)

    forwarded, rewinds, _rejected, last_ns = fwd.snapshot()
    assert (forwarded, rewinds, last_ns) == (3, 1, 2_000_000)


def test_forwarder_drops_bad_time_without_moving_last():
    """잘못된 시각은 None으로 버리고 센다. 마지막 시각·되감기 판단은 그대로다."""
    fwd = relay.ClockForwarder()
    fwd.on_sim(3, 0)

    assert fwd.on_sim(-1, 0) is None
    assert fwd.on_sim(3, 1) == (3, 1)

    forwarded, rewinds, rejected, last_ns = fwd.snapshot()
    assert (forwarded, rewinds, rejected, last_ns) == (2, 0, 1, 3_000_000_001)


@pytest.mark.parametrize("text, expected", [("0", 0.0), ("100", 100.0), (" 50.5 ", 50.5), (0, 0.0)])
def test_parse_rate_arg_accepts_zero_and_positive(text, expected):
    """launch 인자 clock_rate_hz: 0(끔)과 양수를 받는다."""
    assert relay.parse_rate_arg(text) == expected


@pytest.mark.parametrize("text", ["", "abc", "-1", "nan", "inf", "-inf"])
def test_parse_rate_arg_rejects_bad_values(text):
    """숫자 아님·음수·NaN·무한은 launch를 멈추는 ValueError."""
    with pytest.raises(ValueError, match="clock_rate_hz"):
        relay.parse_rate_arg(text)


@pytest.mark.parametrize("rate", [0, 0.0, -5, math.nan, math.inf])
def test_validate_rate_rejects_non_positive(rate):
    """중계기 노드 자신은 0 이하·NaN·무한 빈도로 뜨지 않는다."""
    with pytest.raises(ValueError, match="rate_hz"):
        relay.validate_rate(rate)


def test_relay_command_runs_this_script_with_rate():
    """실행 명령은 이 스크립트를 노드 이름 gz_clock_relay, 실수 rate_hz로 띄운다."""
    cmd = relay.relay_command(100, python="python3")

    assert cmd[0] == "python3"
    assert Path(cmd[1]) == _ROOT / "scripts" / "gz_clock_relay.py"
    assert cmd[2:] == ["--ros-args", "-r", "__node:=gz_clock_relay", "-p", "rate_hz:=100.0"]


def test_relay_node_does_not_use_sim_time():
    """중계기는 use_sim_time을 켜지 않는다(자기가 낸 /clock을 받으면 안 됨)."""
    text = (_ROOT / "scripts" / "gz_clock_relay.py").read_text(encoding="utf-8")

    assert '"use_sim_time"' not in text and "use_sim_time:=" not in text
    assert "use_sim_time" not in " ".join(relay.relay_command(1, python="python3"))


# ── launch 구성(ROS launch 필요) ───────────────────────────────────────────

def _ros():
    """ROS launch 모듈. 없으면 건너뛴다."""
    pytest.importorskip("launch_ros.actions")
    import launch
    import launch.actions
    import launch_ros.actions
    return launch, launch.actions, launch_ros.actions


def _text(value):
    """문자열·치환 목록을 한 문자열로."""
    if isinstance(value, str):
        return value
    if isinstance(value, (list, tuple)):
        return "".join(_text(v) for v in value)
    return value.text if hasattr(value, "text") else str(value)


def _sim():
    """sim_sort_cell.launch.py 모듈(ROS 패키지 환경이 없으면 건너뜀)."""
    _ros()
    from ament_index_python.packages import PackageNotFoundError
    try:
        return _load("sim_sort_cell_under_test_752", _ROOT / "scripts" / "sim_sort_cell.launch.py")
    except PackageNotFoundError as exc:
        pytest.skip(f"ROS 패키지 환경 없음: {exc}")


def _context(**values):
    """launch 인자 값을 넣은 LaunchContext."""
    launch, _acts, _ros_acts = _ros()
    context = launch.LaunchContext()
    context.launch_configurations.update(values)
    return context


def _split(actions):
    """다리 노드 인자 목록들과 중계기 명령들로 나눈다."""
    _launch, acts, ros_acts = _ros()
    bridges, relays = [], []
    for action in actions:
        if isinstance(action, ros_acts.Node):
            bridges.append([_text(a) for a in action._Node__arguments])
        elif isinstance(action, acts.ExecuteProcess):
            relays.append([_text(part) for part in action.cmd])
    return bridges, relays


@pytest.mark.parametrize("arm, lazy", [(True, False), (True, True), (False, False), (False, True)])
def test_bridge_specs_without_relay_keep_clock(arm, lazy):
    """중계기를 끄면(기본) 어느 조합이든 /clock 항목이 첫 다리 맨 앞에 그대로 있다."""
    mod = _sim()

    specs = mod.bridge_specs(arm, lazy)

    assert specs[0][0][0] == _CLOCK_BRIDGE
    assert specs == mod.bridge_specs(arm, lazy, clock_relay=False)


@pytest.mark.parametrize("arm, lazy", [(True, False), (True, True)])
def test_bridge_specs_with_relay_drop_only_clock(arm, lazy):
    """중계기를 켜면 /clock 항목만 빠지고 카메라 항목·lazy 나눔은 그대로다."""
    mod = _sim()

    before = mod.bridge_specs(arm, lazy)
    after = mod.bridge_specs(arm, lazy, clock_relay=True)

    assert [(tuple(i for i in items if i != _CLOCK_BRIDGE), flag) for items, flag in before] == after
    assert all(_CLOCK_BRIDGE not in items for items, _flag in after)


def test_bridge_specs_arm_off_with_relay_has_no_bridge():
    """팔을 끄고 중계기를 켜면 남는 다리 항목이 없어 다리를 만들지 않는다."""
    mod = _sim()

    assert mod.bridge_specs(False, False, clock_relay=True) == []


def test_bridge_actions_default_has_no_relay():
    """clock_rate_hz 기본(0, 또는 인자 없음)은 이전과 같은 다리 하나이고 중계기가 없다."""
    mod = _sim()

    for extra in ({}, {"clock_rate_hz": "0"}):
        bridges, relays = _split(mod._bridge_actions(_context(arm="true", aux_camera_lazy="false", **extra)))
        assert relays == []
        assert len(bridges) == 1 and bridges[0][0] == _CLOCK_BRIDGE


def test_bridge_actions_with_rate_start_relay_without_clock_bridge():
    """clock_rate_hz 100이면 다리에서 /clock이 빠지고 중계기 하나가 rate_hz 100.0으로 뜬다."""
    mod = _sim()

    bridges, relays = _split(mod._bridge_actions(_context(arm="true", aux_camera_lazy="true", clock_rate_hz="100")))

    assert all(_CLOCK_BRIDGE not in b for b in bridges) and len(bridges) == 2
    assert len(relays) == 1
    assert relays[0][1].endswith("gz_clock_relay.py") and "rate_hz:=100.0" in relays[0]


def test_bridge_actions_arm_off_with_rate_only_relay():
    """팔을 끄고 clock_rate_hz를 주면 다리 없이 중계기만 뜬다."""
    mod = _sim()

    bridges, relays = _split(mod._bridge_actions(_context(arm="false", aux_camera_lazy="false", clock_rate_hz="50")))

    assert bridges == [] and len(relays) == 1


def test_bridge_actions_bad_rate_stops():
    """clock_rate_hz 오타·음수는 launch를 멈춘다."""
    mod = _sim()

    for bad in ("fast", "-1"):
        with pytest.raises(ValueError, match="clock_rate_hz"):
            mod._bridge_actions(_context(arm="true", aux_camera_lazy="false", clock_rate_hz=bad))


def test_sim_and_c_stack_declare_rate_default_zero_and_c_stack_forwards():
    """sim_sort_cell·c_stack은 clock_rate_hz를 기본 0으로 선언하고 c_stack은 sim_sort_cell에 그대로 넘긴다."""
    for name in ("sim_sort_cell", "c_stack"):
        text = (_ROOT / "scripts" / f"{name}.launch.py").read_text(encoding="utf-8")
        assert re.search(r'DeclareLaunchArgument\("clock_rate_hz", default_value="0"', text), name

    c_stack = (_ROOT / "scripts" / "c_stack.launch.py").read_text(encoding="utf-8")
    assert '"clock_rate_hz": LaunchConfiguration("clock_rate_hz")' in c_stack


def _amr_spawn():
    """amr_spawn.launch.py 모듈."""
    _ros()
    return _load("amr_spawn_under_test_752", _ROOT / "scripts" / "amr_spawn.launch.py")


def test_amr_spawn_clock_default_is_previous_bridge():
    """amr_spawn: start_world이고 clock_rate_hz 0이면 이전과 같은 amr_clock_bridge 다리 하나."""
    mod = _amr_spawn()
    _launch, _acts, ros_acts = _ros()

    actions = mod.clock_actions(_context(start_world="true", clock_rate_hz="0"))

    assert len(actions) == 1 and isinstance(actions[0], ros_acts.Node)
    assert [_text(a) for a in actions[0]._Node__arguments] == [_CLOCK_BRIDGE]
    assert _text(actions[0]._Node__node_name) == "amr_clock_bridge"


def test_amr_spawn_clock_with_rate_uses_relay_and_none_without_world():
    """amr_spawn: clock_rate_hz > 0이면 중계기, start_world false면 /clock을 잇지 않는다."""
    mod = _amr_spawn()

    bridges, relays = _split(mod.clock_actions(_context(start_world="true", clock_rate_hz="100")))
    assert bridges == [] and len(relays) == 1

    for rate in ("0", "100"):
        assert mod.clock_actions(_context(start_world="false", clock_rate_hz=rate)) == []


def _integration():
    """integration_stack.launch.py 모듈과 기본 인자 문맥 함수."""
    _ros()
    mod = _load("integration_stack_under_test_752", _ROOT / "scripts" / "integration_stack.launch.py")

    def context(**overrides):
        """기본 인자 값(+덮어쓰기) LaunchContext. A Python은 PATH의 python3."""
        values = {name: default for name, default, _t in mod.ARGUMENTS}
        values["a_python"] = "python3"
        values.update(overrides)
        return _context(**values)

    return mod, context


def _include_args(actions, file_name):
    """plan 결과 안 범위 묶음 include 중 file_name에 넘긴 인자 사전."""
    _launch, acts, _ros_acts = _ros()
    for action in actions:
        if isinstance(action, acts.GroupAction):
            for inner in action.get_sub_entities():
                if isinstance(inner, acts.IncludeLaunchDescription):
                    location = _text(inner.launch_description_source._LaunchDescriptionSource__location)
                    if Path(location).name == file_name:
                        return {_text(k): _text(v) for k, v in inner.launch_arguments}
    raise AssertionError(f"{file_name} include 없음")


def test_integration_default_rate_100_reaches_c_stack(tmp_path):
    """통합 실행 기본값(#808)은 clock_rate_hz 100.0을 c_stack에 넘긴다(중계기가 솎아 냄)."""
    mod, context = _integration()

    args = _include_args(mod.plan(context(), tmp_path), "c_stack.launch.py")

    assert args["clock_rate_hz"] == "100.0"


def test_integration_rate_zero_restores_bridge(tmp_path):
    """clock_rate_hz:=0을 주면 예전처럼 0.0을 c_stack에 넘긴다(다리가 /clock을 그대로 냄)."""
    mod, context = _integration()

    args = _include_args(mod.plan(context(clock_rate_hz="0"), tmp_path), "c_stack.launch.py")

    assert args["clock_rate_hz"] == "0.0"


def test_integration_rate_reaches_c_stack_and_cell_off_world(tmp_path):
    """clock_rate_hz는 분류 셀이면 c_stack에, cell:=false면 sim_sort_cell(arm false)에 넘어간다."""
    mod, context = _integration()

    on = _include_args(mod.plan(context(clock_rate_hz="100"), tmp_path / "on"), "c_stack.launch.py")
    off = _include_args(mod.plan(context(clock_rate_hz="100", cell="false"), tmp_path / "off"), "sim_sort_cell.launch.py")

    assert on["clock_rate_hz"] == "100.0"
    assert off["clock_rate_hz"] == "100.0" and off["arm"] == "false"


def test_integration_bad_rate_stops_before_anything(tmp_path):
    """clock_rate_hz 오타면 실행 폴더·사본을 만들기 전에 멈춘다."""
    mod, context = _integration()
    run_dir = tmp_path / "run"

    with pytest.raises(ValueError, match="clock_rate_hz"):
        mod.plan(context(clock_rate_hz="-3"), run_dir)

    assert not run_dir.exists()
