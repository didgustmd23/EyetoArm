"""#752b C 실행 관리자 /clock 한 번 받기(`--single-clock`, `SimClock(share_clock=True)`) 시험.

- 기본(끔): SIM 시계 노드와 팔 노드가 각각 /clock을 구독한다(전과 같음).
- 켬: SIM 시계 노드만 rclpy 공개 `TimeSource`로 /clock을 구독하고, use_sim_time 없이 만든 팔 노드 시계를 붙인다.
  팔 노드를 아무도 돌리지 않아도 그 시계가 /clock 시각을 따른다.
실제 /clock 발행 노드로 본다(Gazebo 없음). 구독 수는 이 시험이 만든 노드 이름으로만 센다(같은 도메인의 남의 노드 무시).
"""
from __future__ import annotations

import time
import uuid

import pytest

rclpy = pytest.importorskip("rclpy")

from robot_server_package import sort_manager as SM  # noqa: E402

SEC = 1_000_000_000


@pytest.fixture
def ros():
    """시그널 처리기 없는 rclpy 맥락."""
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    yield
    rclpy.try_shutdown()


def _name(prefix):
    """겹치지 않는 노드 이름."""
    return f"{prefix}_{uuid.uuid4().hex[:8]}"


def _clock_publisher():
    """/clock 발행 노드와 sec 시각을 한 번 내는 함수."""
    from builtin_interfaces.msg import Time
    from rosgraph_msgs.msg import Clock

    node = rclpy.create_node(_name("clock_pub_752b"))
    pub = node.create_publisher(Clock, "/clock", 10)
    return node, lambda sec: pub.publish(Clock(clock=Time(sec=sec)))


def _wait(predicate, publish=None, sec=0, limit_s=5.0):
    """predicate가 참이 될 때까지 기다림(벽시계 상한). publish가 있으면 그 사이 /clock을 sec로 계속 낸다."""
    deadline = time.monotonic() + limit_s
    while time.monotonic() < deadline:
        if publish is not None:
            publish(sec)
        if predicate():
            return True
        time.sleep(0.02)
    return False


def _clock_subscribers(graph_node, names):
    """/clock 구독자 중 이 시험이 만든 노드(names)의 수."""
    return sum(1 for info in graph_node.get_subscriptions_info_by_topic("/clock") if info.node_name in names)


def _arm_node(use_sim_time):
    """팔 노드 흉내(실행기에 넣지 않음 = 목표 사이 팔 노드와 같음)."""
    from rclpy.node import Node
    from rclpy.parameter import Parameter

    return Node(_name("c_sort_gazebo_arm_752b"), parameter_overrides=[Parameter("use_sim_time", value=use_sim_time)])


def test_shared_clock_drives_unspun_arm_clock_with_one_subscription(ros):
    """켬: /clock 구독은 SIM 시계 노드 하나뿐이고, 돌리지 않는 팔 노드 시계도 /clock 시각을 따라간다."""
    from robot_server_package.sim_clock import SimClock

    pub_node, publish = _clock_publisher()
    sim_name = _name("c_sort_sim_clock_752b")
    clock = SimClock(sim_name, share_clock=True)
    arm = _arm_node(use_sim_time=False)
    clock.attach_clock(arm.get_clock())
    try:
        assert clock.shares_clock
        assert clock.now_ns() == 0 and arm.get_clock().now().nanoseconds == 0   # 받기 전 = 시각 모름

        names = {sim_name, arm.get_name()}
        assert _wait(lambda: _clock_subscribers(pub_node, names) == 1)
        assert [i.node_name for i in pub_node.get_subscriptions_info_by_topic("/clock")
                if i.node_name in names] == [sim_name]

        for sec in (10, 30):
            assert _wait(lambda sec=sec: clock.now_ns() == sec * SEC == arm.get_clock().now().nanoseconds,
                         publish, sec)
        assert arm.get_parameter("use_sim_time").value is False
    finally:
        arm.destroy_node()
        clock.close()
        pub_node.destroy_node()


def test_default_clock_keeps_two_subscriptions(ros):
    """끔(기본): SIM 시계 노드와 use_sim_time 팔 노드가 각각 /clock을 구독한다(전과 같음)."""
    from robot_server_package.sim_clock import SimClock

    pub_node, _publish = _clock_publisher()
    sim_name = _name("c_sort_sim_clock_752b")
    clock = SimClock(sim_name)
    arm = _arm_node(use_sim_time=True)
    try:
        assert not clock.shares_clock
        assert _wait(lambda: _clock_subscribers(pub_node, {sim_name, arm.get_name()}) == 2)
    finally:
        arm.destroy_node()
        clock.close()
        pub_node.destroy_node()


def test_attach_clock_needs_share_mode(ros):
    """기본 모드에서 attach_clock을 부르면 조용히 무시하지 않고 오류를 낸다."""
    from robot_server_package.sim_clock import SimClock

    clock = SimClock(_name("c_sort_sim_clock_752b"))
    arm = _arm_node(use_sim_time=False)
    try:
        with pytest.raises(RuntimeError, match="share_clock"):
            clock.attach_clock(arm.get_clock())
    finally:
        arm.destroy_node()
        clock.close()


def test_close_releases_shared_clock_subscription(ros):
    """켬 모드 close는 공개 시간 원본의 /clock 구독을 풀고 노드를 닫는다(남는 구독 없음)."""
    from robot_server_package.sim_clock import SimClock

    pub_node, _publish = _clock_publisher()
    sim_name = _name("c_sort_sim_clock_752b")
    clock = SimClock(sim_name, share_clock=True)
    try:
        assert _wait(lambda: _clock_subscribers(pub_node, {sim_name}) == 1)
        clock.close()
        assert _wait(lambda: _clock_subscribers(pub_node, {sim_name}) == 0)
    finally:
        pub_node.destroy_node()


@pytest.mark.parametrize("argv", [
    ["--single-clock"],
    ["--single-clock", "--logistics"],
    ["--single-clock", "--gazebo-project-root", "/tmp"],
])
def test_single_clock_option_needs_logistics_and_gazebo(argv, capsys):
    """--single-clock은 --logistics·--gazebo-project-root가 함께 있어야 한다(없으면 시작 전에 인자 오류)."""
    with pytest.raises(SystemExit) as exc:
        SM.main(argv)

    assert exc.value.code == 2
    assert "--single-clock requires --logistics and --gazebo-project-root" in capsys.readouterr().err


def test_main_attaches_arm_clock_only_in_single_clock_mode():
    """main: 켬이면 팔 노드를 use_sim_time 없이 만들고 SIM 시계에 붙이며, 끔이면 예전처럼 SimClock()만 만든다."""
    import inspect

    source = inspect.getsource(SM.main)

    assert 'Parameter("use_sim_time", value=not parsed.single_clock)' in source
    assert "sim_clock = SimClock(share_clock=True)" in source
    assert "sim_clock.attach_clock(arm_node.get_clock())" in source
    assert "sim_clock = SimClock()" in source
