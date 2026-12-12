"""#765-2 Mesa 우회 공통 처리(scripts/mesa_workaround.py)와 분류 셀 단독 실행(sim_sort_cell.launch.py) 시험.

ROS launch 모듈이 있어야 한다(없으면 건너뜀). ROS Python으로 돌린다:
    source /opt/ros/jazzy/setup.bash; PYTHONPATH=src:$PYTHONPATH /usr/bin/python3 -m pytest tests/unit/test_mesa_workaround_launch.py
"""

import importlib.util
import sys
import textwrap
from pathlib import Path

import pytest

_ROOT = Path(__file__).resolve().parents[2]
_SCRIPTS = _ROOT / "scripts"
ENV = "MESA_EXTENSION_OVERRIDE"
WORKAROUND = "-GL_ARB_multi_draw_indirect -GL_ARB_draw_indirect"


def _ros():
    """ROS launch 모듈들. 없으면 이 시험을 건너뛴다."""
    pytest.importorskip("launch_ros.actions")
    import launch
    import launch.actions
    return launch, launch.actions


def _load(name, path):
    """파일 경로로 모듈을 읽는다(launch 파일은 패키지가 아니므로)."""
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


def _sim_module():
    """분류 셀 launch 모듈(ament 패키지 조회가 필요해 없으면 건너뜀)."""
    _ros()
    pytest.importorskip("ament_index_python.packages")
    return _load("sim_sort_cell_under_test", _SCRIPTS / "sim_sort_cell.launch.py")


def _integration_module():
    """통합 launch 모듈."""
    _ros()
    return _load("integration_stack_mesa_under_test", _SCRIPTS / "integration_stack.launch.py")


def _context(**configs):
    """launch 인자 값을 넣은 LaunchContext."""
    launch, _ = _ros()
    context = launch.LaunchContext()
    for name, value in configs.items():
        context.launch_configurations[name] = value
    return context


def _text(value):
    """문자열·치환 목록을 한 문자열로."""
    if isinstance(value, str):
        return value
    if isinstance(value, (list, tuple)):
        return "".join(_text(v) for v in value)
    return value.text


def _mesa_env(actions):
    """동작 목록에서 MESA_EXTENSION_OVERRIDE를 넣는 값들."""
    _, acts = _ros()
    return [_text(a.value) for a in actions if isinstance(a, acts.SetEnvironmentVariable) and _text(a.name) == ENV]


def _logs(actions):
    """동작 목록의 LogInfo 글 모음."""
    _, acts = _ros()
    return [_text(a.msg) for a in actions if isinstance(a, acts.LogInfo)]


def _sim_entities(mod):
    """분류 셀 launch 설명의 맨 위 동작 목록."""
    return list(mod.generate_launch_description().entities)


# ── 분류 셀 단독 실행 ─────────────────────────────────────────────

def test_sim_sort_cell_declares_workaround_default_true():
    """분류 셀 launch는 mesa_mdi_workaround를 기본 true로 선언한다."""
    mod = _sim_module()
    _, acts = _ros()

    declared = {a.name: a.default_value for a in _sim_entities(mod) if isinstance(a, acts.DeclareLaunchArgument)}

    assert _text(declared["mesa_mdi_workaround"]) == "true"


def test_sim_sort_cell_sets_workaround_before_gazebo():
    """우회 동작(OpaqueFunction)이 Gazebo 서버·화면 프로세스보다 앞에 있다."""
    mod = _sim_module()
    _, acts = _ros()
    entities = _sim_entities(mod)

    mesa_index = next(i for i, a in enumerate(entities)
                      if isinstance(a, acts.OpaqueFunction) and a._OpaqueFunction__function is mod._mesa_actions)
    gazebo = [i for i, a in enumerate(entities)
              if isinstance(a, acts.ExecuteProcess) and _text(a.name or "") in ("gazebo_server", "gazebo_gui")]

    assert len(gazebo) == 2 and mesa_index < min(gazebo)


def test_sim_sort_cell_default_sets_env(monkeypatch):
    """셸 값이 없고 기본값(true)이면 우회 값을 넣고 켰다는 기록을 한 줄 남긴다."""
    monkeypatch.delenv(ENV, raising=False)
    mod = _sim_module()

    actions = mod._mesa_actions(_context(mesa_mdi_workaround="true"))

    assert _mesa_env(actions) == [WORKAROUND]
    assert sum("Mesa 우회 켬" in m for m in _logs(actions)) == 1


def test_sim_sort_cell_keeps_shell_value(monkeypatch):
    """셸에 값이 있으면(빈 값 포함) 덮지 않고 그대로 뒀다고 기록한다."""
    mod = _sim_module()
    for shell_value in ("-GL_ARB_foo", ""):
        monkeypatch.setenv(ENV, shell_value)

        actions = mod._mesa_actions(_context(mesa_mdi_workaround="true"))

        assert _mesa_env(actions) == []
        assert sum("셸의 값" in m and "그대로 둠" in m for m in _logs(actions)) == 1


def test_sim_sort_cell_false_leaves_env(monkeypatch):
    """mesa_mdi_workaround:=false면 변수를 넣지 않고 껐다는 기록만 남긴다."""
    monkeypatch.delenv(ENV, raising=False)
    mod = _sim_module()

    actions = mod._mesa_actions(_context(mesa_mdi_workaround="false"))

    assert _mesa_env(actions) == []
    assert sum("Mesa 우회 끔" in m for m in _logs(actions)) == 1


def test_sim_sort_cell_typo_stops():
    """mesa_mdi_workaround 오타는 오류로 멈춘다."""
    mod = _sim_module()

    with pytest.raises(Exception, match="ture"):
        mod._mesa_actions(_context(mesa_mdi_workaround="ture"))


def test_inner_launch_after_outer_keeps_value(monkeypatch):
    """바깥 launch가 이미 우회 값을 넣었으면 안쪽은 덮지 않고, 바깥 값이라고 기록한다(두 번 불려도 결과가 같음)."""
    mod = _sim_module()
    monkeypatch.setenv(ENV, WORKAROUND)

    actions = mod._mesa_actions(_context(mesa_mdi_workaround="true"))

    assert _mesa_env(actions) == []
    assert sum("바깥 launch 또는 셸이 넣은 우회 값" in m for m in _logs(actions)) == 1


# ── 통합 실행 → 분류 셀 전달 ─────────────────────────────────────

def _integration_context(mod, **overrides):
    """통합 launch 기본 인자(+덮어쓰기)를 넣은 LaunchContext."""
    configs = {name: default for name, default, _t in mod.ARGUMENTS}
    configs["a_python"] = "python3"   # 저장소 .venv에 기대지 않게(#657)
    configs.update(overrides)
    return _context(**configs)


def _includes(actions):
    """plan 결과의 묶음 include: {파일 이름: 넘긴 인자 사전}."""
    _, acts = _ros()
    found = {}
    for action in actions:
        if isinstance(action, acts.GroupAction):
            for inner in action.get_sub_entities():
                if isinstance(inner, acts.IncludeLaunchDescription):
                    name = Path(_text(inner.launch_description_source._LaunchDescriptionSource__location)).name
                    found[name] = {_text(k): _text(v) for k, v in inner.launch_arguments}
    return found


@pytest.mark.parametrize("value", ["true", "false"])
def test_integration_passes_value_to_cell(tmp_path, monkeypatch, value):
    """통합 실행은 받은 mesa_mdi_workaround 값을 c_stack(→ sim_sort_cell)과 cell:=false의 sim_sort_cell에 그대로 넘긴다."""
    monkeypatch.delenv(ENV, raising=False)
    mod = _integration_module()

    with_cell = _includes(mod.plan(_integration_context(mod, mesa_mdi_workaround=value), tmp_path / "a"))
    without_cell = _includes(mod.plan(_integration_context(mod, mesa_mdi_workaround=value, cell="false"),
                                      tmp_path / "b"))

    assert with_cell["c_stack.launch.py"]["mesa_mdi_workaround"] == value
    assert without_cell["sim_sort_cell.launch.py"]["mesa_mdi_workaround"] == value


def _run_launch(description):
    """launch 설명을 실제로 돌린다(짧은 셸 프로세스만 띄움)."""
    launch, _ = _ros()
    service = launch.LaunchService()
    service.include_launch_description(description)
    assert service.run() == 0


@pytest.mark.parametrize("outer, want, want_logs", [
    ("true", WORKAROUND, ["Mesa 우회 켬", "바깥 launch 또는 셸이 넣은 우회 값"]),
    ("false", "<없음>", ["Mesa 우회 끔", "Mesa 우회 끔"]),
])
def test_nested_launch_reaches_child_process(tmp_path, monkeypatch, outer, want, want_logs):
    """통합 실행과 같은 짜임(범위 막은 묶음 → 선언 없는 중간 → 안쪽 launch)으로 실제로 돌려, 안쪽 프로세스가 받는 값을 본다.

    바깥에서 켜면 바깥이 넣은 값이 안쪽 프로세스에 가고 안쪽은 덮지 않으며, 바깥에서 끄면 안쪽에도 false가 가서
    아무도 넣지 않는다.
    """
    launch, acts = _ros()
    # 바깥 launch가 이 시험 프로세스의 환경을 바꾸므로, 끝나면 되돌리게 먼저 등록해 둔다
    monkeypatch.setenv(ENV, "")
    monkeypatch.delenv(ENV)
    mesa = _load("mesa_workaround_under_test", _SCRIPTS / "mesa_workaround.py")
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    logs = []
    monkeypatch.setattr(acts.LogInfo, "execute", lambda self, context: logs.append(_text(self.msg)))

    # 1) 안쪽(sim_sort_cell 대역): 인자 선언(기본 true) → 우회 처리 → 프로세스가 받은 값을 파일에 씀
    out = tmp_path / "env.txt"
    inner = tmp_path / "inner.launch.py"
    inner.write_text(textwrap.dedent(f"""
        import importlib.util
        from launch import LaunchDescription
        from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
        from launch.conditions import evaluate_condition_expression
        from launch.substitutions import LaunchConfiguration
        spec = importlib.util.spec_from_file_location("mesa_inner", {str(_SCRIPTS / "mesa_workaround.py")!r})
        mesa = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mesa)

        def generate_launch_description():
            return LaunchDescription([
                DeclareLaunchArgument("mesa_mdi_workaround", default_value="true"),
                OpaqueFunction(function=lambda c: mesa.mesa_actions(
                    evaluate_condition_expression(c, [LaunchConfiguration("mesa_mdi_workaround")]))),
                ExecuteProcess(cmd=["sh", "-c", 'printf %s "${{{ENV}-<없음>}}" > {out}']),
            ])
    """), encoding="utf-8")

    # 2) 중간(c_stack 대역): 이 인자를 선언하지 않고 안쪽을 그냥 포함
    middle = tmp_path / "middle.launch.py"
    middle.write_text(textwrap.dedent(f"""
        from launch import LaunchDescription
        from launch.actions import IncludeLaunchDescription
        from launch.launch_description_sources import PythonLaunchDescriptionSource

        def generate_launch_description():
            return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource({str(inner)!r}))])
    """), encoding="utf-8")

    # 3) 바깥(integration_stack 대역): 우회 처리 뒤 범위 막은 묶음으로 중간을 포함하며 같은 값을 넘김
    outer_actions = mesa.mesa_actions(outer == "true")
    include = acts.IncludeLaunchDescription(PythonLaunchDescriptionSource(str(middle)),
                                            launch_arguments={"mesa_mdi_workaround": outer}.items())
    _run_launch(launch.LaunchDescription([
        acts.DeclareLaunchArgument("mesa_mdi_workaround", default_value="true"),
        *outer_actions,
        acts.GroupAction([include], scoped=True, forwarding=True),
    ]))

    assert out.read_text(encoding="utf-8") == want
    assert [next(w for w in want_logs if w in m) for m in logs if "Mesa 우회" in m] == want_logs
