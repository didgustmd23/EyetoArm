"""#752b 들기 서비스 노드만 /clock 끄기(`service_use_sim_time:=false`) 시험. rclpy 필요.

서비스 노드는 자기 시계를 쓰지 않는다(시간 한도는 입력 노드 시계, 발행에 시각 없음). 그래서 이 매개변수를 끄면
서비스 노드의 /clock 구독만 없어지고, 입력 노드는 그대로 시뮬 시각으로 기다림·시계 멈춤을 판단해야 한다.
가짜 로봇·Gazebo 붙이기 가짜는 #750 시험(test_lift_two_executors_ros.py)의 것을 그대로 쓴다.
"""
import threading

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('rosgraph_msgs.msg')

import test_lift_two_executors_ros as two  # noqa: E402
from test_lift_two_executors_ros import lift_env  # noqa: E402,F401  (fixture를 이 파일에서도 씀)

PALLET = two.PALLET


@pytest.fixture
def _service_wall_args(monkeypatch):
    """lift_env가 쓰는 실행 인자에 service_use_sim_time:=false를 더한다(lift_env보다 먼저 돌아야 함)."""
    monkeypatch.setattr(two, 'LIFT_ARGS', two.LIFT_ARGS + ['-p', 'service_use_sim_time:=false'])


@pytest.fixture
def lift_wall(_service_wall_args, lift_env):  # noqa: F811
    """서비스 노드만 use_sim_time을 끈 들기 노드 환경."""
    return lift_env


def test_default_keeps_service_node_on_sim_time(lift_env):  # noqa: F811
    """기본(매개변수 없음 = true): 서비스 노드도 use_sim_time이고 /clock을 구독한다(전과 같음)."""
    lift, _robot, _helper = lift_env

    assert lift.get_parameter('service_use_sim_time').value is True
    assert lift.get_parameter('use_sim_time').value is True
    assert '/clock' in {s.topic_name for s in lift.subscriptions}


def test_service_node_drops_clock_but_inputs_keep_sim_time(lift_wall):
    """끔: 서비스 노드는 use_sim_time False·/clock 구독 없음, 입력 노드는 use_sim_time True·/clock 구독 그대로."""
    lift, _robot, _helper = lift_wall

    assert lift.get_parameter('use_sim_time').value is False
    assert '/clock' not in {s.topic_name for s in lift.subscriptions}
    assert lift._inputs.get_parameter('use_sim_time').value is True
    assert '/clock' in {s.topic_name for s in lift._inputs.subscriptions}


def test_pick_still_waits_on_sim_time(lift_wall):
    """끔이어도 pick은 입력 노드 시뮬 시계로 기다려 붙이기·올림을 끝낸다."""
    _lift, _robot, helper = lift_wall

    ok, text, wall = two.call(helper, 'pick')

    assert ok, text
    assert text.startswith(f'{PALLET} 붙임·올림'), text
    assert wall < 1.0


def test_stall_still_reported_with_service_on_wall_clock(lift_wall):
    """끔이어도 pick 도중 /clock이 멈추면 입력 노드 시계로 「시계 멈춤」을 붙여 실패한다(멈춤 한도 2 s)."""
    _lift, robot, helper = lift_wall
    robot._attach_seen = threading.Event()               # 붙이기 호출을 봐도 attached를 내지 않음

    def stop_clock():
        """pick을 부른 직후 시계를 끈다."""
        robot.clock_on = False

    ok, text, wall = two.call(helper, 'pick', before_wait=stop_clock)

    assert not ok
    assert '시계 멈춤' in text, text
    assert wall >= 2.0
