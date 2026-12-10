"""연결부 노드를 한 스레드 실행기로 돌려도 되는지 지키는 시험(#666·#671). rclpy 필요.

main()은 SingleThreadedExecutor를 쓴다(/clock·odom 같은 잦은 입력에 여러 스레드 실행기는 코어 하나 가까이 씀).
이것이 되려면 실행기 콜백 안에서 기다리면 안 된다. 노드를 한 스레드 실행기에 올리고(가짜 Nav2·들기 서비스는
다른 실행기) order 실행, 주행 중 cancelOrder, 주행 중 ~/clear_under_pallet 응답이 되는지 본다.
"""
import json
import threading
import time
import uuid

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('nav2_msgs.action')

import rclpy.executors  # noqa: E402
from nav2_msgs.action import NavigateToPose  # noqa: E402
from rclpy.action import ActionServer, CancelResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from test_docking import P, move_pallet_order  # noqa: E402
from test_instant_actions import Bus, act, instant  # noqa: E402
from test_under_pallet_ros import FakeRobotServers, pallet_order  # noqa: E402

WAIT_S = 10.0


class FakeServers:
    """가짜 Nav2(hold면 취소 요청까지 붙잡음)와 들기 서비스(늘 성공)."""

    def __init__(self, node, prefix):
        """이름은 prefix 아래."""
        group = ReentrantCallbackGroup()
        self.hold = False
        self.got_goal = threading.Event()
        self.canceled = threading.Event()
        self.lift_calls = []
        self._nav = ActionServer(node, NavigateToPose, f'{prefix}/nav', self._execute, callback_group=group,
                                 cancel_callback=lambda _g: CancelResponse.ACCEPT)
        self._lift = [node.create_service(Trigger, f'{prefix}/lift/{P}/{kind}', self._lift_cb(kind),
                                          callback_group=group) for kind in ('pick', 'drop')]

    def _execute(self, handle):
        """hold가 아니면 바로 도착, hold면 취소 요청까지 기다림(상한 WAIT_S, 넘으면 abort)."""
        self.got_goal.set()
        if not self.hold:
            handle.succeed()
            return NavigateToPose.Result()
        deadline = time.monotonic() + WAIT_S
        while not handle.is_cancel_requested and time.monotonic() < deadline:
            time.sleep(0.01)
        if handle.is_cancel_requested:
            self.canceled.set()
            handle.canceled()
        else:
            handle.abort()
        return NavigateToPose.Result()

    def _lift_cb(self, kind):
        """들기 서비스 콜백(부른 종류 기록, 성공)."""
        def call(_req, res):
            """기록하고 성공."""
            self.lift_calls.append(kind)
            res.success, res.message = True, 'ok'
            return res
        return call


@pytest.fixture
def single(tmp_path):
    """연결부 노드는 SingleThreadedExecutor, 가짜 서버·시험 클라이언트는 다른 실행기에서."""
    prefix = f'/vse_{uuid.uuid4().hex[:8]}'
    cfg = tmp_path / 'connector.yaml'
    cfg.write_text(json.dumps({'action_map': {'pick': f'{prefix}/lift/{{loadId}}/pick',
                                              'drop': f'{prefix}/lift/{{loadId}}/drop'}}))
    node_name = f'vda_se_{uuid.uuid4().hex[:8]}'
    rclpy.init(args=['--ros-args', '-r', f'__node:={node_name}', '-p', f'config_file:={cfg}',
                     '-p', 'mqtt_port:=1', '-p', 'nav_server_wait_s:=3.0', '-p', f'nav_action:={prefix}/nav'])
    from eyetoarm_amr.vda_connector_node import VdaConnectorNode
    node = VdaConnectorNode()
    node._core._publish = Bus().publish                  # 가짜 MQTT 발행
    other = rclpy.create_node(f'fake_se_{uuid.uuid4().hex[:8]}')
    servers = FakeServers(other, prefix)

    node_executor = SingleThreadedExecutor()
    node_executor.add_node(node)
    other_executor = MultiThreadedExecutor()
    other_executor.add_node(other)
    for ex in (node_executor, other_executor):
        threading.Thread(target=ex.spin, daemon=True).start()

    yield node, servers, other, f'/{node_name}/clear_under_pallet'

    node.shutdown_connection()
    node_executor.shutdown()
    other_executor.shutdown()
    node.destroy_node()
    other.destroy_node()
    rclpy.try_shutdown()


@pytest.fixture
def single_dock(tmp_path):
    """dock_mode nav2 연결부 노드는 SingleThreadedExecutor, 가짜 주행·도킹·빠져나오기·들기 서버는 다른 실행기에서.

    빠져나오기는 두 번 실패하고(파레트 밑) 그 뒤로는 성공한다."""
    prefix = f'/vsd_{uuid.uuid4().hex[:8]}'
    cfg = tmp_path / 'connector.yaml'
    cfg.write_text(json.dumps({'action_map': {'pick': f'{prefix}/lift/{{loadId}}/pick',
                                              'drop': f'{prefix}/lift/{{loadId}}/drop'}}))
    node_name = f'vda_sd_{uuid.uuid4().hex[:8]}'
    rclpy.init(args=['--ros-args', '-r', f'__node:={node_name}', '-p', f'config_file:={cfg}',
                     '-p', 'mqtt_port:=1', '-p', 'nav_server_wait_s:=3.0', '-p', 'dock_mode:=nav2',
                     '-p', f'nav_action:={prefix}/nav', '-p', f'dock_action:={prefix}/dock',
                     '-p', f'undock_action:={prefix}/undock', '-p', f'dock_topic:={prefix}/dock_state'])
    from eyetoarm_amr.vda_connector_node import VdaConnectorNode
    node = VdaConnectorNode()
    node._core._publish = Bus().publish                  # 가짜 MQTT 발행
    other = rclpy.create_node(f'fake_sd_{uuid.uuid4().hex[:8]}')
    servers = FakeRobotServers(other, prefix, [False, False, True])

    node_executor = SingleThreadedExecutor()
    node_executor.add_node(node)
    other_executor = MultiThreadedExecutor()
    other_executor.add_node(other)
    for ex in (node_executor, other_executor):
        threading.Thread(target=ex.spin, daemon=True).start()

    yield node, servers, other, f'/{node_name}/clear_under_pallet'

    node.shutdown_connection()
    node_executor.shutdown()
    other_executor.shutdown()
    node.destroy_node()
    other.destroy_node()
    rclpy.try_shutdown()


def wait_until(pred, timeout=WAIT_S):
    """조건이 참이 될 때까지(상한 timeout)."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(0.02)
    return False


def test_order_runs_to_end_on_single_thread_executor(single):
    """한 스레드 실행기: 주행 → pick → 주행 → drop order가 SUCCEEDED로 끝나고 들기 서비스를 차례로 부른다."""
    node, servers, _, _ = single
    core = node._core

    assert core.on_order_payload(json.dumps(move_pallet_order('o1')))
    assert wait_until(lambda: not core.runner.active)
    assert core.runner.result == 'SUCCEEDED'
    assert servers.lift_calls == ['pick', 'drop']


def test_cancel_order_while_driving_on_single_thread_executor(single):
    """한 스레드 실행기: 주행 중 cancelOrder가 Nav2 목표 취소로 닿고 order가 CANCELLED로 끝난다."""
    node, servers, _, _ = single
    core = node._core
    servers.hold = True

    assert core.on_order_payload(json.dumps(move_pallet_order('o1')))
    assert servers.got_goal.wait(WAIT_S)
    core.on_instant_actions_payload(json.dumps(instant(act('c1', 'cancelOrder'))))

    assert servers.canceled.wait(WAIT_S)
    assert wait_until(lambda: not core.runner.active)
    assert core.runner.result == 'CANCELLED'


def test_clear_service_answers_while_driving_on_single_thread_executor(single):
    """한 스레드 실행기: order 스레드가 주행 결과를 기다리는 동안에도 ~/clear_under_pallet이 응답한다."""
    node, servers, other, clear = single
    core = node._core
    servers.hold = True

    assert core.on_order_payload(json.dumps(move_pallet_order('o1')))
    assert servers.got_goal.wait(WAIT_S)

    assert call_clear(other, clear).success is False       # 응답이 옴(파레트 밑 상태가 아니므로 바꾼 것 없음)
    assert core.runner.active                               # 주행은 아직 붙잡힌 채
    core.on_instant_actions_payload(json.dumps(instant(act('c1', 'cancelOrder'))))
    assert wait_until(lambda: not core.runner.active)


def call_clear(other, service):
    """시험 쪽 노드(다른 실행기)에서 풀기 서비스를 부르고 응답을 돌려준다."""
    client = other.create_client(Trigger, service)
    assert client.wait_for_service(timeout_sec=WAIT_S)
    future = client.call_async(Trigger.Request())
    assert wait_until(future.done)
    return future.result()


def test_dock_order_and_under_pallet_clear_on_single_thread_executor(single_dock):
    """한 스레드 실행기: 도킹 order에서 빠져나오기 두 번 실패 → 파레트 밑 → 풀기 서비스 성공 → 다음 도킹 order 끝까지."""
    node, servers, other, clear = single_dock
    core = node._core

    assert core.on_order_payload(json.dumps(pallet_order('o1')))
    assert wait_until(lambda: not core.runner.active)
    assert core.runner.result == 'FAILED'
    assert servers.dock_ids == ['CELL_1'] and servers.undocks == 2
    assert core.under_pallet.active

    assert call_clear(other, clear).success
    assert not core.under_pallet.active
    assert core.on_order_payload(json.dumps(pallet_order('o2')))
    assert wait_until(lambda: not core.runner.active)
    assert core.runner.result == 'SUCCEEDED'
    assert servers.dock_ids == ['CELL_1', 'CELL_1']


def test_main_spins_single_thread_executor(monkeypatch):
    """main()이 SingleThreadedExecutor로 돈다(여러 스레드 실행기로 되돌리면 실패)."""
    from eyetoarm_amr import vda_connector_node as mod
    used = []

    class FakeNode(rclpy.node.Node):
        """MQTT에 닿지 않는 대역 노드."""

        def __init__(self):
            """이름만 있는 노드."""
            super().__init__(f'vda_main_{uuid.uuid4().hex[:8]}')

        def shutdown_connection(self):
            """끊을 연결 없음."""

    def fake_spin(self, *_args, **_kwargs):
        """돈 실행기 종류를 적고 바로 Ctrl+C처럼 끝낸다."""
        used.append(type(self))
        raise KeyboardInterrupt

    monkeypatch.setattr(mod, 'VdaConnectorNode', FakeNode)
    for cls in (rclpy.executors.SingleThreadedExecutor, rclpy.executors.MultiThreadedExecutor):
        monkeypatch.setattr(cls, 'spin', fake_spin)

    mod.main()

    assert used == [rclpy.executors.SingleThreadedExecutor]
