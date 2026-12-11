"""scripts/command_log_launch.py 단위시험(#719): init_command_log 인자가 TCP 서버 앞에 초기화 명령을 끼우는지 확인한다.

- 끔(기본): 서버 명령 하나, 지금 동작 그대로.
- 켬: 같은 명령 + `--initialize-command-log-if-missing`을 먼저 돌리고, 끝난 뒤(성공·실패 모두) 서버를 띄운다.
- c_stack·dashboard_stack 두 launch가 이 처리를 쓰고 인자 기본값이 false인지.
실제 순서는 가짜 실행 파일(받은 인자를 기록하고 끝남)로 LaunchService를 돌려 확인한다. ROS launch가 없으면 건너뛴다.
"""
import importlib.util
import sys
from pathlib import Path

import pytest

_actions = pytest.importorskip("launch.actions")   # 다른 시험이 넣어 둔 가짜 launch 모듈이면 여기서 건너뜀
try:
    from launch import LaunchContext, LaunchDescription, LaunchService  # noqa: E402
    from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,  # noqa: E402
                                RegisterEventHandler, SetLaunchConfiguration)
    from launch.event_handlers import OnProcessExit  # noqa: E402
    from ament_index_python.packages import PackageNotFoundError  # noqa: E402
except ImportError:
    pytest.skip("ROS launch 패키지가 온전하지 않음", allow_module_level=True)

_ROOT = Path(__file__).resolve().parents[2]
_FLAG = "--initialize-command-log-if-missing"


def _load(name, path):
    """scripts 아래 파일을 모듈로 불러온다."""
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


def _helper():
    """scripts/command_log_launch.py 모듈."""
    return _load("command_log_launch_under_test", _ROOT / "scripts" / "command_log_launch.py")


def _context(value):
    """init_command_log 값만 넣은 LaunchContext."""
    ctx = LaunchContext()
    ctx.launch_configurations["init_command_log"] = value
    return ctx


def _cmd(action):
    """ExecuteProcess 명령을 문자열 목록으로."""
    return [t.text if hasattr(t, "text") else str(t) for part in action.cmd for t in part]


def test_argument_defaults_to_false():
    """인자 이름은 init_command_log, 기본값 false(운영자가 명시해야 켜짐, 명세서 §7.8)."""
    arg = _helper().declare_argument()

    assert arg.name == "init_command_log"
    assert [t.text for t in arg.default_value] == ["false"]


def test_off_returns_only_the_server_unchanged():
    """끔: 서버 ExecuteProcess 하나만, 명령에 초기화 옵션이 붙지 않는다(지금 동작)."""
    acts = _helper().tcp_server_actions(_context("false"), ["tcp_server"], output="screen")

    assert len(acts) == 1 and isinstance(acts[0], ExecuteProcess)
    assert _cmd(acts[0]) == ["tcp_server"]


def test_on_runs_init_first_then_server_on_exit():
    """켬: 초기화 명령(같은 실행 파일 + 옵션)을 먼저 두고, 그 프로세스가 끝나면 서버를 띄우는 처리기를 둔다."""
    acts = _helper().tcp_server_actions(_context("true"), ["ros2", "run", "robot_server_package", "tcp_server"],
                                        cwd="/somewhere", output="screen")

    init, handler = acts
    assert isinstance(init, ExecuteProcess) and isinstance(handler, RegisterEventHandler)
    assert _cmd(init) == ["ros2", "run", "robot_server_package", "tcp_server", _FLAG]
    assert isinstance(handler.event_handler, OnProcessExit)   # 실제 순서는 아래 LaunchService 시험에서 본다


@pytest.mark.parametrize("bad", ["ture", "yes", ""])
def test_typo_value_stops_launch(bad):
    """true/false가 아닌 값은 조용히 끄지 않고 오류로 멈춘다."""
    with pytest.raises(Exception):
        _helper().tcp_server_actions(_context(bad), ["tcp_server"])


def _fake_exe(tmp_path, exit_code):
    """받은 인자를 기록 파일에 한 줄씩 덧붙이고 exit_code로 끝나는 가짜 서버 명령."""
    record = tmp_path / "calls.txt"
    script = tmp_path / "fake_server.py"
    script.write_text(
        "import sys\n"
        f"open({str(record)!r}, 'a').write(' '.join(sys.argv[1:]) + '\\n')\n"
        f"sys.exit({exit_code} if '{_FLAG}' in sys.argv else 0)\n",
        encoding="utf-8")
    return [sys.executable, str(script)], record


def _run(helper, value, cmd):
    """init_command_log 값을 주고 LaunchService로 실제 실행해 종료 코드를 돌려준다."""
    # 명령 줄의 init_command_log:=값과 같게, 선언 뒤에 값을 넣는다
    ld = LaunchDescription([helper.declare_argument(), SetLaunchConfiguration("init_command_log", value),
                            helper.tcp_server_action(cmd, output="log")])
    service = LaunchService()
    service.include_launch_description(ld)
    return service.run()


@pytest.mark.parametrize("init_exit", [0, 2])
def test_launch_runs_init_then_server_in_order(tmp_path, init_exit):
    """켬: 실제 실행에서 초기화 명령이 먼저 끝나고 서버가 그 뒤 한 번 뜬다. 초기화가 실패(2)해도 서버는 뜬다(§7.8)."""
    helper = _helper()
    cmd, record = _fake_exe(tmp_path, init_exit)

    _run(helper, "true", cmd)

    assert record.read_text(encoding="utf-8").splitlines() == [_FLAG, ""]


def test_launch_off_runs_server_only(tmp_path):
    """끔: 실제 실행에서 서버만 한 번 뜨고 초기화 명령은 돌지 않는다."""
    helper = _helper()
    cmd, record = _fake_exe(tmp_path, 0)

    _run(helper, "false", cmd)

    assert record.read_text(encoding="utf-8").splitlines() == [""]


def _declared(entities):
    """LaunchDescription의 인자 선언 {이름: 기본값}."""
    return {e.name: [t.text for t in e.default_value] for e in entities if isinstance(e, DeclareLaunchArgument)}


def test_dashboard_stack_declares_argument_and_has_no_bare_tcp_server():
    """dashboard_stack: 인자 기본 false, tcp_server를 직접 띄우는 ExecuteProcess가 남아 있지 않고 시작 전 검사가 먼저 온다."""
    mod = _load("dashboard_stack_719_under_test", _ROOT / "scripts" / "dashboard_stack.launch.py")
    ents = mod.generate_launch_description().entities

    assert _declared(ents)["init_command_log"] == ["false"]
    bare = [e for e in ents if isinstance(e, ExecuteProcess) and "tcp_server" in _cmd(e)]
    assert bare == []
    opaque = [i for i, e in enumerate(ents) if isinstance(e, OpaqueFunction)]
    assert len(opaque) >= 2                     # 0번 = 시작 전 검사, 그 뒤 = TCP 서버


def test_c_stack_declares_argument_and_has_no_bare_tcp_server():
    """c_stack: 인자 기본 false, tcp_server를 직접 띄우는 ExecuteProcess가 남아 있지 않다(모두 공통 처리를 거침)."""
    mod = _load("c_stack_719_under_test", _ROOT / "scripts" / "c_stack.launch.py")
    try:
        ents = mod.generate_launch_description().entities
    except PackageNotFoundError as exc:
        pytest.skip(f"robot_ws 환경 없음: {exc}")

    assert _declared(ents)["init_command_log"] == ["false"]
    bare = [e for e in ents if isinstance(e, ExecuteProcess) and any("tcp_server" in c for c in _cmd(e))]
    assert bare == []


def test_no_other_launch_starts_tcp_server_directly():
    """scripts/의 launch 파일 중 tcp_server를 띄우는 곳은 공통 처리(command_log_launch)를 쓴다."""
    users = []
    for path in sorted((_ROOT / "scripts").glob("*.launch.py")):
        text = path.read_text(encoding="utf-8")
        if '"tcp_server"' in text:
            users.append(path.name)
            assert "command_log_launch.tcp_server_action(" in text, path.name

    assert users == ["c_stack.launch.py", "dashboard_stack.launch.py"]
