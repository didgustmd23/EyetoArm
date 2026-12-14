"""BA-18: 들기 노드가 도킹 신호(`dock/state`)를 최대 DOCK_SIGNAL_WAIT_S 기다린 뒤 판정하는지 보는 시험. rclpy 필요.

연결부는 도킹 신호를 낸 바로 뒤 pick을 부르는데, 들기 노드는 신호를 입력 실행기에서, 서비스를 다른 실행기에서
받아(#750) 신호가 늦게 닿을 수 있다. 앞 넷은 노드 없이 `_dock_from_topic`·`_on_dock`만 가짜 자기(self)로 부르고,
뒤 둘은 실제 두 실행기로 토픽 발행 직후 서비스를 부른다. Gazebo 붙이기 호출은 가짜로 바꾼다.
"""
import threading
import time

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('rosgraph_msgs.msg')

from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from eyetoarm_amr import gz_attach  # noqa: E402
from eyetoarm_amr.lift_node import DOCK_SIGNAL_WAIT_S, LiftNode, make_service_executor  # noqa: E402
from test_lift_two_executors_ros import LIFT_ARGS, NS, PALLET, FakeRobot, call  # noqa: E402

OTHER = 'pallet_other'


class FakeLogger:
    """INFO 기록을 모은다."""

    def __init__(self):
        """빈 기록."""
        self.infos: list[str] = []

    def info(self, text: str) -> None:
        """INFO 한 줄을 남긴다."""
        self.infos.append(text)


class FakeLift:
    """`_dock_from_topic`·`_on_dock`·`_stop_dock_wait`가 쓰는 속성만 가진 가짜 들기 노드."""

    def __init__(self, docked=None):
        """도킹 신호 초기값을 넣는다."""
        self._docked_cond = threading.Condition()
        self._docked = docked
        self._closing = False
        self.logger = FakeLogger()

    def get_logger(self):
        """가짜 기록기."""
        return self.logger

    def dock(self, name: str) -> None:
        """입력 노드 콜백처럼 도킹 신호를 받는다."""
        LiftNode._on_dock(self, String(data=name))

    def check(self, pallet: str = PALLET):
        """도킹 확인을 부르고 (결과, 글, 걸린 벽시계 초)를 돌려준다."""
        start = time.monotonic()
        ok, why = LiftNode._dock_from_topic(self, pallet)
        return ok, why, time.monotonic() - start


def later(delay_s: float, fn) -> threading.Thread:
    """delay_s 뒤 다른 스레드에서 fn을 한 번 부른다."""
    t = threading.Thread(target=lambda: (time.sleep(delay_s), fn()), daemon=True)
    t.start()
    return t


def test_signal_already_there_confirms_at_once():
    """(가) 신호가 이미 그 파레트면 기다리지 않고 바로 확인하고 INFO를 남기지 않는다."""
    lift = FakeLift(docked=PALLET)

    ok, why, wall = lift.check()

    assert ok and why == '도킹 신호 확인'
    assert wall < 0.05
    assert lift.logger.infos == []


def test_signal_arriving_late_is_confirmed_before_limit():
    """(나) 신호가 0.1 s 뒤 오면 그때 깨어나 확인하고, 기다린 시간을 INFO 한 줄로 남긴다."""
    lift = FakeLift()
    later(0.1, lambda: lift.dock(PALLET))

    ok, why, wall = lift.check()

    assert ok and why == '도킹 신호 확인'
    assert 0.09 <= wall < 0.5 < DOCK_SIGNAL_WAIT_S
    assert len(lift.logger.infos) == 1
    assert lift.logger.infos[0].startswith(f'도킹 신호 {PALLET} 확인(') and 'ms 기다린 뒤' in lift.logger.infos[0]


def test_no_signal_refuses_after_limit():
    """(다) 신호가 끝내 안 오면 약 DOCK_SIGNAL_WAIT_S 뒤 예전 거절 글에 기다린 시간을 붙여 거절한다."""
    lift = FakeLift()

    ok, why, wall = lift.check()

    assert not ok
    assert why.startswith('도킹 신호 None(') and why.endswith('ms 기다림)'), why
    assert DOCK_SIGNAL_WAIT_S - 0.05 <= wall < DOCK_SIGNAL_WAIT_S + 0.5


def test_other_pallet_signal_refuses_after_limit():
    """(라) 다른 파레트 신호면(중간에 다시 와도) 끝까지 기다린 뒤 거절한다."""
    lift = FakeLift(docked=OTHER)
    later(0.1, lambda: lift.dock(OTHER))                 # 다른 파레트 신호가 또 와서 깨워도 계속 기다림

    ok, why, wall = lift.check()

    assert not ok
    assert why.startswith(f'도킹 신호 {OTHER!r}('), why
    assert wall >= DOCK_SIGNAL_WAIT_S - 0.05


def test_stop_ends_wait_at_once():
    """끄는 중이 되면(destroy_node·컨텍스트 종료) 기다리던 확인이 바로 깨어나 「끄는 중」으로 거절한다."""
    lift = FakeLift()
    later(0.1, lambda: LiftNode._stop_dock_wait(lift))

    ok, why, wall = lift.check()

    assert not ok
    assert '끄는 중' in why, why
    assert wall < 0.5


@pytest.fixture
def lift_other_signal(monkeypatch):
    """두 실행기로 들기 노드와 가짜 로봇을 띄우고, 도킹 신호를 다른 파레트로 바꿔 둔 뒤 (노드, 도우미, 도킹 발행기)를 준다."""
    attach_seen = threading.Event()

    def fake_first_attach(*_a, **_k):
        """Gazebo 대신: 불렸다는 표시만 남긴다."""
        attach_seen.set()
        return True, '가짜 붙이기'

    monkeypatch.setattr(gz_attach, 'first_attach', fake_first_attach)
    rclpy.init(args=LIFT_ARGS)
    lift = LiftNode()
    helper = rclpy.create_node('lift_fake_robot', use_global_arguments=False)
    robot = FakeRobot(helper, attach_seen)
    robot._dock.publish(String(data=OTHER))              # 시작 신호(PALLET)를 다른 파레트로 덮음
    lift_exec, helper_exec = make_service_executor(), SingleThreadedExecutor()
    lift_exec.add_node(lift)
    helper_exec.add_node(helper)
    threads = [threading.Thread(target=e.spin, daemon=True) for e in (lift_exec, helper_exec)]
    for t in threads:
        t.start()
    try:
        end = time.monotonic() + 10.0
        while lift._docked != OTHER and time.monotonic() < end:
            time.sleep(0.01)
        assert lift._docked == OTHER
        time.sleep(0.3)                                   # 시계가 몇 번 흐른 뒤 시작
        yield lift, helper, robot._dock
    finally:
        lift_exec.shutdown()
        helper_exec.shutdown()
        lift.destroy_node()
        helper.destroy_node()
        rclpy.try_shutdown()


def test_pick_right_after_dock_signal_succeeds_ros(lift_other_signal):
    """(마) 실제 두 실행기: 도킹 신호를 발행한 바로 뒤 pick을 불러도 붙이기·올림까지 성공한다."""
    _lift, helper, dock_pub = lift_other_signal

    dock_pub.publish(String(data=PALLET))
    ok, text, wall = call(helper, 'pick')

    assert ok, text
    assert text.startswith(f'{PALLET} 붙임·올림'), text
    assert wall < DOCK_SIGNAL_WAIT_S


def test_pick_waits_for_signal_sent_after_call_ros(lift_other_signal):
    """(마) 실제 두 실행기: pick을 부른 0.3 s 뒤 신호가 와도 서비스가 막힌 채 입력 실행기가 받아 성공한다."""
    _lift, helper, dock_pub = lift_other_signal

    ok, text, wall = call(helper, 'pick',
                          before_wait=lambda: later(0.3, lambda: dock_pub.publish(String(data=PALLET))))

    assert ok, text
    assert 0.3 <= wall < DOCK_SIGNAL_WAIT_S, wall
