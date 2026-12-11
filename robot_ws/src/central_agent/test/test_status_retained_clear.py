"""EF-05: E가 끝나면 브로커의 retained 상태를 지워, 다음 실행 시작 때 옛 실행 상태가 보이지 않게 한다."""

import os

import pytest

from test_fakes import CONFIG_DIR


class _Info:
    rc = 0

    def wait_for_publish(self, timeout=None):
        pass


class FakeClient:
    def __init__(self, *a, **kw):
        self.will, self.published, self.connected = None, [], True

    def will_set(self, topic, payload=None, qos=0, retain=False):
        self.will = (topic, payload, qos, retain)

    def publish(self, topic, payload=None, qos=0, retain=False):
        self.published.append((topic, payload, qos, retain))
        return _Info()

    def is_connected(self):
        return self.connected

    def reconnect_delay_set(self, **kw): pass
    def connect_async(self, *a, **kw): pass
    def loop_start(self): pass
    def loop_stop(self): pass
    def disconnect(self): pass
    def subscribe(self, *a, **kw): pass


def test_will_and_shutdown_clear_retained_status(tmp_path, monkeypatch):
    rclpy = pytest.importorskip('rclpy')
    from central_agent import agent_node
    monkeypatch.setattr(agent_node.mqtt, 'Client', FakeClient)
    os.environ['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 100)
    rclpy.init(args=['--ros-args', '-p', f'config_dir:={CONFIG_DIR}', '-p', f'event_log_dir:={tmp_path}',
                     '-p', f'state_file:={tmp_path / "state.json"}', '-p', 'restore:=false'])
    try:
        node = agent_node.CentralAgentNode()
        client = node._mqtt
        topic = node.core.status_topic
        assert client.will == (topic, b'', 1, True)          # 비정상 종료: 브로커가 지움
        node.destroy_node()
        assert client.published[-1] == (topic, b'', 1, True)  # 정상 종료: 직접 지움
    finally:
        if rclpy.ok():
            rclpy.shutdown()
