"""들기 노드가 서비스 안에서 기다리는 동안에도 /clock을 받아 시뮬 시간으로 세는지 보는 시험(#710). rclpy 필요.

use_sim_time이면 rclpy가 /clock을 노드 기본 콜백 그룹에서 받는다. 서비스 기다림이 그 수신을 막으면 시계가
안 흘러 모든 기다림이 「시계 멈춤」으로 끝난다. 가짜 시계를 발행하며 pick을 불러 정상 시간 초과 글이 나오는지,
시계를 발행하지 않으면 「시계 멈춤」이 나오는지 본다. Gazebo 붙이기 호출은 가짜로 바꾼다.
"""
import threading
import time

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('rosgraph_msgs.msg')

from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from eyetoarm_amr import gz_attach  # noqa: E402
from eyetoarm_amr.lift_node import LiftNode  # noqa: E402

PALLET = 'pallet_bolt_a'
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def call_pick(publish_clock: bool, monkeypatch) -> tuple[str, float]:
    """use_sim_time 들기 노드에 pick을 부르고 (응답 글, 걸린 벽시계 초)를 돌려준다. 붙음 상태는 보내지 않는다."""
    monkeypatch.setattr(gz_attach, 'first_attach', lambda *a, **k: (True, '가짜 붙이기'))
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true', '-p', 'dock_check:=topic',
                     '-p', 'attach_timeout_s:=0.5', '-p', 'detach_timeout_s:=0.5',
                     '-p', 'clock_stall_timeout_s:=2.0'])
    lift = LiftNode()
    helper = rclpy.create_node('lift_clock_helper', use_global_arguments=False)   # 도우미 타이머는 벽시계
    lift_exec, helper_exec = MultiThreadedExecutor(), SingleThreadedExecutor()
    lift_exec.add_node(lift)
    helper_exec.add_node(helper)
    threads = [threading.Thread(target=e.spin, daemon=True) for e in (lift_exec, helper_exec)]
    try:
        # 1) 시뮬 시계: 벽시계 10 ms마다 5 ms(RTF 0.5)
        if publish_clock:
            clock_pub = helper.create_publisher(Clock, '/clock', 10)
            sim = {'ns': 1_000_000_000}

            def tick():
                """시뮬 시각을 5 ms 올려 낸다."""
                sim['ns'] += 5_000_000
                msg = Clock()
                msg.clock.sec, msg.clock.nanosec = divmod(sim['ns'], 1_000_000_000)
                clock_pub.publish(msg)

            helper.create_timer(0.01, tick)

        # 2) 도킹 신호 → 들기 노드가 받을 때까지
        dock_pub = helper.create_publisher(String, 'dock/state', LATCHED)
        dock_pub.publish(String(data=PALLET))
        for t in threads:
            t.start()
        end = time.monotonic() + 10.0
        while lift._docked != PALLET and time.monotonic() < end:
            time.sleep(0.01)
        assert lift._docked == PALLET
        time.sleep(0.3)                                   # 시계가 몇 번 흐른 뒤 시작

        # 3) pick 호출(붙음 확인 0.5 + 떼기 확인 0.5 시뮬 초 뒤 실패해야 함)
        client = helper.create_client(Trigger, f'lift/{PALLET}/pick')
        assert client.wait_for_service(timeout_sec=5.0)
        start = time.monotonic()
        future = client.call_async(Trigger.Request())
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        assert done.wait(15.0)
        return future.result().message, time.monotonic() - start
    finally:
        lift_exec.shutdown()
        helper_exec.shutdown()
        lift.destroy_node()
        helper.destroy_node()
        rclpy.try_shutdown()


def test_lift_wait_counts_sim_time_while_clock_runs(monkeypatch):
    """/clock이 흐르면 pick 기다림이 막히지 않고 시뮬 시간으로 세어 정상 시간 초과 글로 끝난다(시계 멈춤 아님)."""
    text, wall = call_pick(True, monkeypatch)

    assert text.startswith('붙음 확인 시간 초과(0.5 s)'), text
    assert '시계 멈춤' not in text
    assert wall >= 1.5                     # 시뮬 1.0 s = RTF 0.5에서 벽시계 약 2 s(벽시계로 셌으면 1 s)


def test_lift_wait_reports_stall_without_clock(monkeypatch):
    """/clock이 오지 않으면 pick 기다림은 멈춤 한도(2 s) 뒤 「시계 멈춤」을 붙여 실패한다."""
    text, wall = call_pick(False, monkeypatch)

    assert text.startswith('붙음 확인 시간 초과(0.5 s)'), text
    assert '시계 멈춤' in text
    assert wall >= 2.0
