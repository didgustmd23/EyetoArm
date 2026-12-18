"""scripts/integration_recorder.py·integration_measure.sh 단위시험: ROS·Gazebo 없이 되는 부분만.

HOME 거리 계산, 기록 솎기, 포트 검사, 에이전트 설정 사본(포트 바꾸기·layout_file 절대 경로), 측정 스크립트의
시작 전 멈춤(인자 오류·logs 남음·포트 사용 중)을 확인한다. 실제 기록(record)과 기동은 통합 측정에서 확인한다.
"""
import importlib.util
import socket
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

_ROOT = Path(__file__).resolve().parents[2]
_spec = importlib.util.spec_from_file_location("integration_recorder", _ROOT / "scripts" / "integration_recorder.py")
ir = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = ir
_spec.loader.exec_module(ir)

MEASURE = _ROOT / "scripts" / "integration_measure.sh"

AGENT_YAML = """\
# 위 주석
amr:
  serials: [amr_1]
mqtt:                              # VDA 블록
  host: localhost
  port: 1883                       # 기본 브로커
  interface_name: vda5050
dashboard:
  port: 8080
"""

SLOTS_YAML = """\
# 자리 설정
layout_file: maps/layout.yaml
slots: {}
"""


@pytest.fixture
def agent_src(tmp_path):
    """작은 에이전트 설정 폴더(위 폴더에 maps/layout.yaml이 있음)."""
    (tmp_path / "maps").mkdir()
    (tmp_path / "maps" / "layout.yaml").write_text("zones: {}\n", encoding="utf-8")
    src = tmp_path / "pkg" / "config"
    src.mkdir(parents=True)
    (src / "agent.yaml").write_text(AGENT_YAML, encoding="utf-8")
    (src / "slots.yaml").write_text(SLOTS_YAML, encoding="utf-8")
    (src / "thresholds.yaml").write_text("# 문턱\nlow_battery: 25\n", encoding="utf-8")
    return src


@pytest.fixture
def listening_port():
    """127.0.0.1의 빈 포트 하나를 받고 있는 소켓(시험 동안 '사용 중')."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.bind(("127.0.0.1", 0))
    sock.listen(1)
    yield sock.getsockname()[1]
    sock.close()


def _free_port():
    """잠깐 열었다 닫아 지금 비어 있는 포트 번호를 얻는다."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def test_home_deviation_zero_at_home():
    """팔이 HOME이면 거리 0."""
    names = list(ir.HOME_RAD)
    assert ir.home_deviation_rad(names, [ir.HOME_RAD[n] for n in names]) == pytest.approx(0.0)


def test_home_deviation_is_max_joint_error_and_ignores_others():
    """HOME과 가장 많이 다른 관절의 차를 쓰고, 팔 밖 관절(그리퍼 등)은 보지 않는다."""
    names = list(ir.HOME_RAD) + ["finger_joint"]
    positions = [ir.HOME_RAD[n] for n in ir.HOME_RAD] + [5.0]
    positions[1] += 0.2
    positions[4] -= 0.05

    assert ir.home_deviation_rad(names, positions) == pytest.approx(0.2)


def test_home_deviation_none_when_joint_missing():
    """팔 관절 하나라도 없으면 None(잘못된 0을 쓰지 않음)."""
    names = list(ir.HOME_RAD)[:-1]
    assert ir.home_deviation_rad(names, [0.0] * len(names)) is None


def test_throttle_passes_first_then_waits_period():
    """처음은 통과, 간격 안은 막고, 간격이 지나면 다시 통과."""
    gate = ir.Throttle(0.2)

    assert gate.due(10.0)
    assert not gate.due(10.1)
    assert gate.due(10.25)


def test_throttle_peek_does_not_consume():
    """peek은 차례만 보고 기록 시각을 잡지 않는다(관절이 빠진 메시지가 다음 기록을 막지 않음)."""
    gate = ir.Throttle(0.05)

    assert gate.peek(1.0)
    assert gate.peek(1.0)
    assert gate.due(1.0)
    assert not gate.peek(1.01)


def test_port_free_detects_listener(listening_port):
    """누가 받고 있는 포트는 사용 중."""
    assert not ir.port_free(listening_port)


def test_port_free_true_for_unused_port():
    """아무도 안 쓰는 포트는 비었다."""
    assert ir.port_free(_free_port())


def test_agent_config_changes_only_mqtt_port(agent_src, tmp_path):
    """mqtt.port만 바뀌고 다른 블록의 port·주석은 그대로다."""
    out = ir.agent_config_with_port(agent_src, tmp_path / "copy", 18830)
    text = (out / "agent.yaml").read_text(encoding="utf-8")
    data = yaml.safe_load(text)

    assert data["mqtt"]["port"] == 18830
    assert data["dashboard"]["port"] == 8080
    assert "# 기본 브로커" in text and "# 위 주석" in text
    assert text.replace("18830", "1883") == AGENT_YAML


def test_agent_config_makes_layout_absolute(agent_src, tmp_path):
    """slots.yaml의 상대 layout_file은 원본 폴더에서 위로 찾은 절대 경로가 되고, 문턱 파일은 그대로 복사된다."""
    out = ir.agent_config_with_port(agent_src, tmp_path / "copy", 18830)
    slots = yaml.safe_load((out / "slots.yaml").read_text(encoding="utf-8"))

    assert Path(slots["layout_file"]) == (tmp_path / "maps" / "layout.yaml").resolve()
    assert slots["slots"] == {}
    assert (out / "thresholds.yaml").read_text(encoding="utf-8") == "# 문턱\nlow_battery: 25\n"


def test_agent_config_keeps_absolute_layout(agent_src, tmp_path):
    """이미 절대 경로인 layout_file은 건드리지 않는다."""
    text = f"layout_file: {tmp_path / 'maps' / 'layout.yaml'}\n"
    (agent_src / "slots.yaml").write_text(text, encoding="utf-8")

    out = ir.agent_config_with_port(agent_src, tmp_path / "copy", 18830)

    assert (out / "slots.yaml").read_text(encoding="utf-8") == text


def test_agent_config_missing_layout_raises(agent_src, tmp_path):
    """위로 올라가도 layout_file이 없으면 FileNotFoundError(사본이 조용히 깨지지 않음)."""
    (agent_src / "slots.yaml").write_text("layout_file: nowhere/layout.yaml\n", encoding="utf-8")

    with pytest.raises(FileNotFoundError):
        ir.agent_config_with_port(agent_src, tmp_path / "copy", 18830)


def test_agent_config_without_mqtt_port_raises(agent_src, tmp_path):
    """mqtt 블록에 port 줄이 없으면 ValueError(다른 블록의 port를 잘못 바꾸지 않음)."""
    (agent_src / "agent.yaml").write_text("mqtt:\n  host: localhost\ndashboard:\n  port: 8080\n", encoding="utf-8")

    with pytest.raises(ValueError):
        ir.agent_config_with_port(agent_src, tmp_path / "copy", 18830)


def test_main_usage_and_port_free_codes(listening_port, capsys):
    """명령 줄: 모르는 명령은 2, 사용 중 포트는 1, 빈 포트는 0."""
    assert ir.main(["nope"]) == 2
    assert ir.main(["port-free", str(listening_port)]) == 1
    assert ir.main(["port-free", str(_free_port())]) == 0
    assert "in use" in capsys.readouterr().out


def _run_measure(*args):
    """측정 스크립트를 돌려 결과를 돌려준다(시작 전에 멈추는 경우만 씀, 10 s 한도)."""
    return subprocess.run(["bash", str(MEASURE), *map(str, args)], capture_output=True, text=True, timeout=10)


def test_measure_rejects_bad_arguments(tmp_path):
    """인자 수가 틀리거나 숫자 자리에 글자가 오면 종료 코드 2."""
    assert _run_measure(tmp_path).returncode == 2
    assert _run_measure("--domain", "x", tmp_path, tmp_path / "out", "t").returncode == 2
    assert _run_measure("--bogus", tmp_path, tmp_path / "out", "t").returncode == 2


def test_measure_stops_when_logs_not_empty(tmp_path):
    """worktree logs에 지난 기록이 있으면 기동하지 않고 종료 코드 3."""
    (tmp_path / "wt" / "logs").mkdir(parents=True)
    (tmp_path / "wt" / "logs" / "old.jsonl").write_text("{}\n", encoding="utf-8")

    result = _run_measure(tmp_path / "wt", tmp_path / "out", "t")

    assert result.returncode == 3
    assert not (tmp_path / "out" / "launch.log").exists()


def test_measure_stops_when_broker_port_in_use(tmp_path, listening_port):
    """전용 브로커 포트를 이미 누가 쓰면 기동하지 않고 종료 코드 5, meta에 PORT_IN_USE."""
    (tmp_path / "wt").mkdir()

    result = _run_measure("--broker-port", listening_port, tmp_path / "wt", tmp_path / "out", "t")

    assert result.returncode == 5
    assert "result=PORT_IN_USE" in (tmp_path / "out" / "meta.env").read_text(encoding="utf-8")
    assert not (tmp_path / "out" / "launch.log").exists()
    assert not (tmp_path / "wt" / "logs").exists()


def test_measure_sends_agent_commands_to_run_broker():
    """중앙 에이전트 START·STOP(agent_cmd)은 이번 실행의 브로커 포트로 보낸다(기본 1883으로 가면 전용 브로커 E가 못 받음)."""
    lines = [line for line in MEASURE.read_text(encoding="utf-8").splitlines()
             if "agent_cmd" in line and not line.lstrip().startswith("#")]

    assert lines == ['AGENT_CMD=(ros2 run central_agent agent_cmd --host 127.0.0.1 --port "$PORT")']
    assert '"${AGENT_CMD[@]}" START' in MEASURE.read_text(encoding="utf-8")
    assert '"${AGENT_CMD[@]}" STOP' in MEASURE.read_text(encoding="utf-8")
