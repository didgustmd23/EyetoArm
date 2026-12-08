"""연결부 주기 state 타이머 시험: 노드 시계가 모의 시간(use_sim_time)이어도 state가 실제 시간 약 1 s마다 나가는지.

/clock을 내지 않거나 한 번만 내고 멈춘 경우를 본다(Gazebo가 멈추거나 RTF가 낮을 때, E 연결 끊김 판정). rclpy 필요.
MQTT는 닿지 않는 포트(1)로 두고, 노드의 MQTT 발행 함수를 가로채 state 발행 시각만 센다(공용 중개기 안 씀).
"""
import threading
import time
import uuid

import pytest

rclpy = pytest.importorskip('rclpy')

from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy  # noqa: E402

PERIOD_S = 1.0
WATCH_S = 4.5


@pytest.fixture
def sim_time_node():
    """use_sim_time 켠 연결부 노드를 다른 스레드 실행기로 돌리고, state 발행의 벽시계 시각을 모은다."""
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true', '-p', 'mqtt_port:=1',
                     '-p', f'state_period_s:={PERIOD_S}', '-p', 'nav_server_wait_s:=0.5',
                     '-p', f'nav_action:=/state_timer_test_{uuid.uuid4().hex[:8]}'])
    from eyetoarm_amr.vda_connector_node import VdaConnectorNode
    node = VdaConnectorNode()
    stamps = []
    original = node._mqtt.publish

    def record(topic, payload, qos=0, retain=False):
        """state 발행이면 벽시계 시각을 남기고 원래 발행을 부른다."""
        if topic.endswith('/state'):
            stamps.append(time.monotonic())
        return original(topic, payload, qos=qos, retain=retain)

    node._mqtt.publish = record
    helper = rclpy.create_node(f'clock_pub_{uuid.uuid4().hex[:8]}')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.add_node(helper)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    yield node, helper, stamps

    node.shutdown_connection()
    executor.shutdown()
    node.destroy_node()
    helper.destroy_node()
    rclpy.try_shutdown()


def check_regular(stamps, since):
    """since 뒤 state 발행이 약 1 s 간격으로 이어졌는지(간격 0.5~1.6 s, 개수 3 이상)."""
    seen = [t for t in stamps if t >= since]
    gaps = [b - a for a, b in zip(seen, seen[1:])]
    assert len(seen) >= 3, f'state {len(seen)}개뿐(모의 시간에 묶인 타이머로 보임)'
    assert all(0.5 <= g <= 1.6 for g in gaps), f'간격 {gaps}'


def test_state_keeps_period_without_clock(sim_time_node):
    """모의 시간인데 /clock이 한 번도 오지 않아도 state가 약 1 s마다 나간다."""
    node, _helper, stamps = sim_time_node
    assert node.get_clock().now().nanoseconds == 0          # 노드 시계는 정말 멈춰 있음
    start = time.monotonic()

    time.sleep(WATCH_S)

    check_regular(stamps, start)


def test_state_keeps_period_after_clock_stops(sim_time_node):
    """/clock이 한 번 오고 멈춰(Gazebo 멈춤) 노드 시계가 서 있어도 state가 약 1 s마다 나간다."""
    from rosgraph_msgs.msg import Clock as ClockMsg
    node, helper, stamps = sim_time_node
    pub = helper.create_publisher(ClockMsg, '/clock', QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
    msg = ClockMsg()
    msg.clock.sec = 100
    deadline = time.monotonic() + 5.0
    while node.get_clock().now().nanoseconds == 0 and time.monotonic() < deadline:
        pub.publish(msg)
        time.sleep(0.05)
    assert node.get_clock().now().nanoseconds == 100 * 10**9
    start = time.monotonic()

    time.sleep(WATCH_S)

    assert node.get_clock().now().nanoseconds == 100 * 10**9   # 그동안 모의 시간은 멈춰 있었음
    check_regular(stamps, start)
