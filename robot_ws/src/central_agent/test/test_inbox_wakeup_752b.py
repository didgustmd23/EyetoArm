"""#752b MQTT 받은 편지함 비우기 방식(`inbox_wakeup`) 시험. rclpy 필요.

- timer(기본, 전과 같음): 시뮬 시계 0.05 s 타이머가 늘 편지함을 확인한다.
- event: 0.05 s 타이머를 만들지 않고, paho 스레드가 메시지를 넣을 때 가드 조건으로 실행기를 깨워 비운다.
판단 시각(`_now`)은 두 방식 모두 노드 시계(시뮬이면 SIM 시간) 그대로다.
MQTT 브로커는 쓰지 않는다(paho를 없는 것으로 둠). 시계는 벽시계(use_sim_time 끔)로 둔다.
"""
import threading
import time
from pathlib import Path

import pytest

rclpy = pytest.importorskip('rclpy')

from rclpy.executors import SingleThreadedExecutor  # noqa: E402

from central_agent import agent_node  # noqa: E402
from central_agent.agent_node import CentralAgentNode  # noqa: E402
from central_agent.config import ConfigError  # noqa: E402

CONFIG_DIR = Path(__file__).resolve().parent.parent / 'config'


@pytest.fixture
def make(monkeypatch):
    """매개변수(실행 인자)를 준 에이전트 노드를 만드는 함수. 시험마다 rclpy 맥락을 새로 열고 닫는다.
    paho를 없는 것으로 두어 브로커에 연결하지 않는다(_start_mqtt가 경고만 하고 MQTT 없이 돈다)."""
    monkeypatch.setattr(agent_node, 'mqtt', None)
    nodes = []

    def _make(**params):
        """상태 파일·사건 기록 없이 벽시계로 도는 에이전트 노드."""
        values = {'config_dir': str(CONFIG_DIR), 'state_file': "''", 'event_log_dir': "''", 'restore': 'false',
                  **params}
        args = ['--ros-args'] + [x for k, v in values.items() for x in ('-p', f'{k}:={v}')]
        rclpy.init(args=args)
        node = CentralAgentNode()
        nodes.append(node)
        return node

    yield _make
    for node in nodes:
        node.destroy_node()
    rclpy.try_shutdown()


def _short_timers(node):
    """주기 0.05 s 타이머 수(편지함 타이머)."""
    return sum(1 for t in node.timers if t.timer_period_ns == 50_000_000)


def test_default_timer_mode_keeps_50ms_timer(make):
    """기본(timer): 0.05 s 편지함 타이머가 있고 가드 조건은 없다(전과 같음)."""
    node = make()

    assert node._inbox_wakeup == 'timer'
    assert _short_timers(node) == 1
    assert node._inbox_guard is None


def test_event_mode_drains_on_message_without_timer(make):
    """event: 0.05 s 타이머가 없고, paho 스레드가 넣은 명령을 가드 조건으로 깨어 실행기 스레드에서 처리한다."""
    node = make(inbox_wakeup='event')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        assert _short_timers(node) == 0
        assert node._inbox_guard is not None

        handled = threading.Event()
        original = node.core.on_command

        def on_command(msg, now, wall):
            """원래 처리를 그대로 하고, 실행기 스레드에서 불렸는지 남긴다."""
            handled.thread = threading.current_thread()
            handled.set()
            return original(msg, now, wall)

        node.core.on_command = on_command
        # paho 스레드 흉내: 다른 스레드에서 받은 명령을 넣는다
        sender = threading.Thread(target=node._on_mqtt_message,
                                  args=(node.core.command_topic, b'{"cmd": "status"}'))
        sender.start()
        sender.join()

        assert handled.wait(2.0)
        assert handled.thread is thread
        deadline = time.monotonic() + 2.0
        while not node._inbox.empty() and time.monotonic() < deadline:
            time.sleep(0.01)
        assert node._inbox.empty()
    finally:
        executor.shutdown()
        thread.join(2.0)


def test_unknown_inbox_wakeup_is_config_error(make):
    """timer·event 밖의 값은 조용히 기본으로 바꾸지 않고 설정 오류로 멈춘다."""
    with pytest.raises(ConfigError, match='inbox_wakeup'):
        make(inbox_wakeup='poll')
