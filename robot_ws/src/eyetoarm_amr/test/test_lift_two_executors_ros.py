"""들기 노드를 입력 노드·서비스 노드로 나눈 구조(#750)를 보는 시험. rclpy 필요.

다중 스레드 실행기는 입력이 많으면 혼자 코어 하나를 썼다(#744). 그래서 서비스 노드와 입력 노드에 단일 스레드
실행기를 하나씩 둔다. 서비스가 시뮬 시간으로 기다리는 동안 입력 노드가 /clock·joint_states·붙음 상태를 받아
기다림이 끝나는지, 시계가 멈추면 예전처럼 「시계 멈춤」을 알리는지, 실행기가 둘 다 단일 스레드인지 본다.
Gazebo 붙이기 호출은 가짜로 바꾼다.
"""
import threading
import time

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('rosgraph_msgs.msg')

from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Float64, String  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from eyetoarm_amr import gz_attach  # noqa: E402
from eyetoarm_amr.lift_node import INPUTS_NODE_NAME, LiftNode, make_service_executor  # noqa: E402

PALLET = 'pallet_bolt_a'
NS = '/amr9'
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
LIFT_ARGS = ['--ros-args', '-r', f'__ns:={NS}', '-r', '__node:=lift', '-p', 'use_sim_time:=true',
             '-p', 'dock_check:=topic', '-p', 'attach_timeout_s:=0.5', '-p', 'detach_timeout_s:=0.5',
             '-p', 'lift_timeout_s:=0.5', '-p', 'clock_stall_timeout_s:=2.0']


class FakeRobot:
    """가짜 Gazebo 쪽: /clock, joint_states(마지막 cmd_pos를 그대로 되돌림), 붙음 상태, 도킹 신호를 낸다.

    모든 값은 도우미 실행기 스레드 하나에서만 읽고 쓴다(시험 스레드는 `clock_on`·`_attach_seen`을 한 번 대입만 함).
    """

    def __init__(self, node, attach_seen: threading.Event):
        """발행기·구독·10 ms 타이머를 만든다."""
        self.clock_on = True
        self._attach_seen = attach_seen
        self._sim_ns = 1_000_000_000
        self._lift_m = 0.0

        self._clock = node.create_publisher(Clock, '/clock', 10)
        self._joints = node.create_publisher(JointState, f'{NS}/joint_states', 10)
        self._state = node.create_publisher(String, f'{NS}/pallet/{PALLET}/state', 10)
        node.create_subscription(Float64, f'{NS}/lift/cmd_pos', self._on_cmd, 10)
        self._dock = node.create_publisher(String, f'{NS}/dock/state', LATCHED)
        self._dock.publish(String(data=PALLET))
        node.create_timer(0.01, self._tick)

    def _on_cmd(self, msg: Float64) -> None:
        """들기 판 명령을 받으면 그 위치에 바로 간 것으로 친다."""
        self._lift_m = msg.data

    def _tick(self) -> None:
        """시뮬 시각 5 ms(RTF 0.5)와 관절 위치를 내고, 붙이기 호출을 봤으면 attached를 낸다."""
        if self.clock_on:
            self._sim_ns += 5_000_000
            msg = Clock()
            msg.clock.sec, msg.clock.nanosec = divmod(self._sim_ns, 1_000_000_000)
            self._clock.publish(msg)
        self._joints.publish(JointState(name=['lift_joint'], position=[self._lift_m]))
        if self._attach_seen.is_set():
            self._state.publish(String(data='attached'))


@pytest.fixture
def lift_env(monkeypatch):
    """들기 노드(서비스 실행기는 make_service_executor)와 가짜 로봇을 띄우고 (노드, 가짜 로봇, 도우미 노드)를 준다."""
    attach_seen = threading.Event()

    def fake_first_attach(*_a, **_k):
        """Gazebo 대신: 불렸다는 표시만 남긴다."""
        attach_seen.set()
        return True, '가짜 붙이기'

    monkeypatch.setattr(gz_attach, 'first_attach', fake_first_attach)
    rclpy.init(args=LIFT_ARGS)
    lift = LiftNode()
    helper = rclpy.create_node('lift_fake_robot', use_global_arguments=False)   # 도우미 타이머는 벽시계
    robot = FakeRobot(helper, attach_seen)
    lift_exec, helper_exec = make_service_executor(), SingleThreadedExecutor()
    lift_exec.add_node(lift)
    helper_exec.add_node(helper)
    threads = [threading.Thread(target=e.spin, daemon=True) for e in (lift_exec, helper_exec)]
    for t in threads:
        t.start()
    try:
        end = time.monotonic() + 10.0
        while lift._docked != PALLET and time.monotonic() < end:
            time.sleep(0.01)
        assert lift._docked == PALLET
        time.sleep(0.3)                                   # 시계가 몇 번 흐른 뒤 시작
        yield lift, robot, helper
    finally:
        lift_exec.shutdown()
        helper_exec.shutdown()
        lift.destroy_node()
        helper.destroy_node()
        rclpy.try_shutdown()


def call(helper, service: str, before_wait=None) -> tuple[bool, str, float]:
    """서비스를 부르고 (성공, 글, 걸린 벽시계 초)를 돌려준다. before_wait는 부른 직후 시험 스레드에서 한 번 실행."""
    client = helper.create_client(Trigger, f'{NS}/lift/{PALLET}/{service}')
    assert client.wait_for_service(timeout_sec=5.0)
    start = time.monotonic()
    future = client.call_async(Trigger.Request())
    done = threading.Event()
    future.add_done_callback(lambda _f: done.set())
    if before_wait is not None:
        before_wait()
    assert done.wait(15.0)
    res = future.result()
    return res.success, res.message, time.monotonic() - start


def test_pick_finishes_while_service_waits_on_inputs(lift_env):
    """(a) pick이 시뮬 시간으로 기다리는 동안 입력 노드가 /clock·붙음 상태·joint_states를 받아 붙이기·올림을 끝낸다."""
    _lift, _robot, helper = lift_env

    ok, text, wall = call(helper, 'pick')

    assert ok, text
    assert text.startswith(f'{PALLET} 붙임·올림'), text
    assert wall < 1.0                      # 한도(0.5 시뮬 초 = 벽시계 약 1 s)보다 먼저 입력으로 끝남


def test_pick_reports_stall_when_clock_stops(lift_env):
    """(b) pick 도중 /clock이 멈추면(joint_states는 계속 옴) 멈춤 한도(2 s) 뒤 「시계 멈춤」을 붙여 실패한다."""
    _lift, robot, helper = lift_env
    robot._attach_seen = threading.Event()               # 붙이기 호출을 봐도 attached를 내지 않음(켜지지 않는 표시)

    def stop_clock():
        """pick을 부른 직후 시계를 끈다."""
        robot.clock_on = False

    ok, text, wall = call(helper, 'pick', before_wait=stop_clock)

    assert not ok
    assert text.startswith('붙음 확인 시간 초과(0.5 s)'), text
    assert '시계 멈춤' in text
    assert wall >= 2.0


def test_both_executors_single_threaded_and_inputs_on_input_node(lift_env):
    """(c) 서비스·입력 실행기가 둘 다 단일 스레드이고, 구독은 입력 노드에, 서비스는 서비스 노드에 있다."""
    lift, _robot, _helper = lift_env

    assert isinstance(make_service_executor(), SingleThreadedExecutor)
    assert isinstance(lift._inputs_executor, SingleThreadedExecutor)

    assert lift.get_name() == 'lift' and lift.get_namespace() == NS
    assert lift._inputs.get_name() == INPUTS_NODE_NAME and lift._inputs.get_namespace() == NS
    assert lift._inputs.get_parameter('use_sim_time').value is True

    inputs_topics = {s.topic_name for s in lift._inputs.subscriptions}
    assert {f'{NS}/joint_states', f'{NS}/dock/state', f'{NS}/pallet/{PALLET}/state', '/clock'} <= inputs_topics
    service_node_topics = {s.topic_name for s in lift.subscriptions}
    assert service_node_topics <= {'/clock', '/parameter_events'}, service_node_topics
    assert f'lift/{PALLET}/pick' in {s.srv_name for s in lift.services}          # 서비스 이름은 상대로 남음
    assert not [s for s in lift._inputs.services if 'lift/' in s.srv_name]
