"""길 그래프 주행 ROS 시험(#582): 연결부 노드(drive_mode graph)가 가짜 NavigateToPose·BackUp·DriveOnHeading·Spin 서버에
보내는 목표 필드(거리 부호, 속도, 시간 여유, 상대 각)와 cancelOrder 취소 전달, drive_mode direct는 지금 그대로.
#608: 정밀 도착을 켜면 정밀 대상 order node로 가는 길의 마지막 navigate_to_pose에만 behavior_tree가 들어가는지.
#612: spin 전 기다림 — 가짜 odom(멈춤)을 주제로 내고, 가짜 AMCL 갱신 서비스가 불리면 마지막 자세를 새 stamp로 다시 넣는다.
갱신 서비스가 없으면 spin 없이 order 실패. rclpy 필요."""
import json
import math
import os
import threading
import time
import uuid
from pathlib import Path

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('nav2_msgs.action')

from geometry_msgs.msg import PoseWithCovarianceStamped  # noqa: E402
from nav2_msgs.action import BackUp, DriveOnHeading, NavigateToPose, Spin  # noqa: E402
from nav2_msgs.msg import Costmap  # noqa: E402
from nav2_msgs.srv import ClearEntireCostmap  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.action import ActionServer, CancelResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from std_msgs.msg import Header  # noqa: E402
from std_srvs.srv import Empty  # noqa: E402

from test_instant_actions import act, instant  # noqa: E402

WAIT_S = 10.0
REPO = Path(__file__).resolve().parents[4]
LAYOUT = REPO / 'config' / 'logistics' / 'layout.yaml'
CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'vda_connector.yaml'
PRECISE_BT = str(REPO / 'config' / 'nav2' / 'bt' / 'b_nav_to_pose_precise.xml')
NO_AMCL_UPDATE = 'graph-no-amcl-update'   # fixture param: graph 주행인데 AMCL 갱신 서비스를 띄우지 않음(#612)
NO_MODE_ARGS = 'no-mode-args'              # fixture param: drive_mode·route_layout_file 인자를 아예 주지 않음(기본값 확인)
LAST_POSE = {}                            # set_pose가 넣은 마지막 자세(가짜 AMCL 갱신이 새 stamp로 다시 넣음)


class FakeServer:
    """가짜 액션 서버 하나: 받은 목표를 기록한다. hold면 취소될 때까지 붙잡고(취소면 canceled), 아니면 바로 성공."""

    def __init__(self, node, action_type, name):
        """서버 하나."""
        self.goals = []
        self.goal_times = []           # 목표를 받은 벽시계 시각(#727: 지우기가 그 앞인지)
        self.hold = False
        self.abort_bt = False          # 참이면 behavior_tree가 든 목표는 중단(BT를 못 읽은 Nav2와 같은 모양)
        self.on_success = None         # 성공으로 끝내기 직전에 목표로 부를 함수(가짜 spin이 자세를 돌림, BA-11)
        self.got_goal = threading.Event()
        self.canceled = threading.Event()
        self._type = action_type
        self._server = ActionServer(node, action_type, name, self._execute, callback_group=ReentrantCallbackGroup(),
                                    cancel_callback=lambda _g: CancelResponse.ACCEPT)

    def _execute(self, handle):
        """기록 → (붙잡기) → 결과."""
        self.goals.append(handle.request)
        self.goal_times.append(time.monotonic())
        self.got_goal.set()
        if self.abort_bt and getattr(handle.request, 'behavior_tree', ''):
            handle.abort()
            return self._type.Result()
        if self.hold:
            deadline = time.monotonic() + WAIT_S
            while not handle.is_cancel_requested and time.monotonic() < deadline:
                time.sleep(0.01)
            if handle.is_cancel_requested:
                self.canceled.set()
                handle.canceled()
                return self._type.Result()
            handle.abort()
            return self._type.Result()
        if self.on_success is not None:
            self.on_success(handle.request)
        handle.succeed()
        return self._type.Result()


@pytest.fixture
def connector(request):
    """연결부 노드(MQTT는 닿지 않는 포트, drive_mode는 매개변수)와 가짜 Nav2 서버 넷을 다른 스레드에서 돌린다.

    param: drive_mode 문자열, (drive_mode, precise_arrival_bt) 짝, NO_AMCL_UPDATE(graph, 갱신 서비스 없음),
    또는 NO_MODE_ARGS(drive_mode·route_layout_file 인자 없음 = 길 그래프 주행이 없던 때와 같은 실행 인자).
    #721 주문 길: 사전 {'broker': True}면 graph로, MQTT를 시험 브로커(route_broker 고정 장치, 18830~18832)에 붙이고,
    {'route': False}면 order_route_enabled false.
    #612: 가짜 odom(멈춤, 0.05 s마다)을 내고, 가짜 AMCL 갱신 서비스는 불리면 마지막 set_pose 자세를 새 stamp로 넣는다.
    #727 줄 지도 지우기: 사전 {'lane': True}면 graph로, 가짜 지우기 서비스(불린 시각을 servers['lane_clears']에 남기고
    응답 뒤 새 costmap_raw 한 장을 냄)를 띄운다. {'lane': False}면 lane_costmap_clear false.
    그 밖(기본)은 지우기 서비스 이름을 없는 이름으로 두어 「서비스 없음 → 경고 뒤 진행」을 지난다.
    """
    param = getattr(request, 'param', 'graph')
    mqtt_port = 1                                 # 닿지 않는 포트(브로커 연결 실패)
    route_args = []
    lane = None
    if isinstance(param, dict):
        if param.get('broker'):
            mqtt_port = request.getfixturevalue('route_broker')
        if param.get('route') is False:
            route_args = ['-p', 'order_route_enabled:=false']
        lane = param.get('lane')
        if lane is False:
            route_args += ['-p', 'lane_costmap_clear:=false']
        param = 'graph'
    amcl_update = param != NO_AMCL_UPDATE
    param = 'graph' if param == NO_AMCL_UPDATE else param
    mode, bt = param if isinstance(param, tuple) else (param, '')
    mode_args = [] if mode == NO_MODE_ARGS else ['-p', f'drive_mode:={mode}', '-p', f'route_layout_file:={LAYOUT}']
    tag = f'{os.getpid()}_{uuid.uuid4().hex[:8]}'
    names = {k: f'/graph_test_{k}_{tag}' for k in ('nav', 'backup', 'drive', 'spin', 'odom', 'amcl_update',
                                                   'clear', 'costmap', 'footprint')}
    route_args += ['-p', f'lane_clear_service:={names["clear"]}', '-p', f'lane_costmap_topic:={names["costmap"]}',
                   '-p', f'lane_footprint_topic:={names["footprint"]}']
    rclpy.init(args=['--ros-args', '-p', f'nav_action:={names["nav"]}', '-p', f'backup_action:={names["backup"]}',
                     '-p', f'drive_on_heading_action:={names["drive"]}', '-p', f'spin_action:={names["spin"]}',
                     '-p', f'mqtt_port:={mqtt_port}', '-p', 'nav_server_wait_s:=2.0', *mode_args, *route_args,
                     '-p', f'config_file:={CONFIG}',
                     '-p', f'odom_topic:={names["odom"]}', '-p', f'amcl_update_service:={names["amcl_update"]}',
                     '-p', 'settle_timeout_s:=3.0']
               + (['-p', f'precise_arrival_bt:={bt}'] if bt else []))     # 빈 값은 ROS 인자로 못 넘김(기본 '')
    from eyetoarm_amr.vda_connector_node import VdaConnectorNode
    node = VdaConnectorNode()
    server_node = rclpy.create_node(f'fake_nav2_graph_{uuid.uuid4().hex[:8]}')
    servers = {'nav': FakeServer(server_node, NavigateToPose, names['nav']),
               'backup': FakeServer(server_node, BackUp, names['backup']),
               'drive': FakeServer(server_node, DriveOnHeading, names['drive']),
               'spin': FakeServer(server_node, Spin, names['spin'])}
    servers['amcl_updates'] = []
    servers['lane_clears'] = []
    if lane:
        costmap_pub = server_node.create_publisher(Costmap, names['costmap'], 1)

        def on_clear(_req, resp):
            """가짜 지우기: 불린 시각(벽시계)을 남기고, 응답 뒤 지금 stamp의 costmap 한 장을 낸다."""
            servers['lane_clears'].append(time.monotonic())
            threading.Timer(0.05, lambda: costmap_pub.publish(
                Costmap(header=Header(stamp=server_node.get_clock().now().to_msg())))).start()
            return resp
        server_node.create_service(ClearEntireCostmap, names['clear'], on_clear,
                                   callback_group=ReentrantCallbackGroup())

    def turn(goal):
        """가짜 spin 성공: 마지막 자세를 target_yaw만큼 돌려 두고, 도는 odom 하나를 낸다(BA-11 방향 검사).

        다음 AMCL 갱신이 돈 방향을 내고, 도는 odom이 멈춤 시작 시각을 spin 뒤로 옮겨 spin 전 위치를 받지 않게 한다
        (실제 로봇도 도는 동안 odom 각속도가 멈춤 기준을 넘음).
        """
        if node in LAST_POSE:
            x, y, yaw = LAST_POSE[node]
            LAST_POSE[node] = (x, y, math.atan2(math.sin(yaw + goal.target_yaw), math.cos(yaw + goal.target_yaw)))
        msg = Odometry()
        now = time.monotonic()
        msg.header.stamp.sec, msg.header.stamp.nanosec = int(now), int((now % 1.0) * 1e9)
        msg.twist.twist.angular.z = 0.5
        odom_pub.publish(msg)
    servers['spin'].on_success = turn

    if amcl_update:
        def on_update(_req, resp):
            """가짜 AMCL 갱신: 마지막 자세를 지금 stamp(odom과 같은 시계)로 다시 넣는다."""
            servers['amcl_updates'].append(time.monotonic())
            if node in LAST_POSE:
                set_pose(node, *LAST_POSE[node], stamp=time.monotonic())
            return resp
        server_node.create_service(Empty, names['amcl_update'], on_update, callback_group=ReentrantCallbackGroup())
    odom_pub = server_node.create_publisher(Odometry, names['odom'], 10)
    feeding = threading.Event()

    def feed_odom():
        """멈춘 odom을 0.05 s마다(stamp = time.monotonic)."""
        while not feeding.is_set():
            msg = Odometry()
            now = time.monotonic()
            msg.header.stamp.sec, msg.header.stamp.nanosec = int(now), int((now % 1.0) * 1e9)
            odom_pub.publish(msg)
            time.sleep(0.05)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.add_node(server_node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    feeder = threading.Thread(target=feed_odom, daemon=True)
    feeder.start()

    yield node, servers

    feeding.set()
    feeder.join(1.0)
    LAST_POSE.pop(node, None)
    node.shutdown_connection()
    executor.shutdown()
    node.destroy_node()
    server_node.destroy_node()
    rclpy.try_shutdown()


def set_pose(node, x, y, yaw, stamp=0.0):
    """AMCL 자세를 연결부에 넣는다(구독 콜백을 바로 부름). stamp: 메시지 시각(s, 기본 0 = 옛 값)."""
    LAST_POSE[node] = (x, y, yaw)
    msg = PoseWithCovarianceStamped()
    msg.header.stamp.sec, msg.header.stamp.nanosec = int(stamp), int((stamp % 1.0) * 1e9)
    msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    node._on_pose(msg)


def go(node_id, order_id):
    """node 하나로 가는 order(action 없음)."""
    return json.dumps({'headerId': 1, 'timestamp': '2026-12-04T00:00:00.000Z', 'version': '3.0.0',
                       'manufacturer': 'eyetoarm', 'serialNumber': 'amr_1', 'orderId': order_id, 'orderUpdateId': 0,
                       'edges': [], 'nodes': [{'nodeId': node_id, 'sequenceId': 0, 'released': True, 'actions': []}]})


def wait_until(pred, timeout=WAIT_S):
    """조건이 참이 될 때까지(상한 timeout)."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(0.02)
    return False


def seconds(duration):
    """builtin_interfaces/Duration → 초."""
    return duration.sec + duration.nanosec * 1e-9


def test_graph_goals_have_right_fields(connector):
    """위치 모름 → 가까운 통로 node AISLE_L_B로 navigate → TP_CELL_2로 navigate → spin(상대 각 = 줄 방향 − AMCL 방향) →
    drive_on_heading 4.15 m(양수, 0.10 m/s, 83 s). 다음 order(→ SHIP_1)는 셀 접근점에서 backup 4.15 m(양수 거리·속도)부터,
    통로를 지나 TP_SHIP에서 출하 줄 전진 0.20 m로 끝난다(PRE_SHIP_1로 navigate하지 않음). TP_SHIP에서는 AMCL 방향이 이미
    줄 방향(−y)이라 spin을 생략한다(2° 미만은 돌지 않음)."""
    node, servers = connector
    core = node._core
    set_pose(node, -6.8, 5.2, 0.2)                # AISLE_L_B 가까이(위치 모를 때 회전 지점은 진입 후보 아님)

    # 1) CELL_2로
    assert core.on_order_payload(go('CELL_2', 'o1'))
    assert wait_until(lambda: not core.runner.active) and core.runner.result == 'SUCCEEDED'
    nav = servers['nav'].goals[0].pose
    assert (nav.header.frame_id, round(nav.pose.position.x, 3), round(nav.pose.position.y, 3)) == ('map', -6.865, 5.3)
    nav = servers['nav'].goals[1].pose
    assert (round(nav.pose.position.x, 3), round(nav.pose.position.y, 3)) == (0.16, 5.3)
    spin = servers['spin'].goals[0]
    assert spin.target_yaw == pytest.approx(-math.pi / 2 - 0.2, abs=1e-5) and seconds(spin.time_allowance) == 20.0
    drive = servers['drive'].goals[0]
    assert (round(drive.target.x, 3), drive.target.y, round(drive.speed, 3)) == (4.15, 0.0, 0.1)
    assert seconds(drive.time_allowance) == pytest.approx(83.0)
    assert core.build_state()['lastNodeId'] == 'CELL_2'

    # 2) SHIP_1로: 셀 접근점(−y를 봄, 회전 금지)에서 직선 후진부터
    set_pose(node, 0.16, 1.15, -math.pi / 2)
    assert core.on_order_payload(go('SHIP_1', 'o2'))
    assert wait_until(lambda: not core.runner.active) and core.runner.result == 'SUCCEEDED', core.runner.result
    backup = servers['backup'].goals[0]
    assert (round(backup.target.x, 3), round(backup.speed, 3)) == (4.15, 0.1)
    assert seconds(backup.time_allowance) == pytest.approx(83.0)
    last = servers['nav'].goals[-1].pose.pose.position
    assert (round(last.x, 3), round(last.y, 3)) == (-7.425, 1.65)          # TP_SHIP
    assert len(servers['nav'].goals) == 2 + 3                 # 처음 2 + 통로 AISLE_L_B·AISLE_M_B·TP_SHIP
    assert len(servers['spin'].goals) == 1                    # TP_CELL_2의 spin 하나, TP_SHIP은 생략
    assert round(servers['drive'].goals[-1].target.x, 3) == 0.2
    assert core.build_state()['lastNodeId'] == 'SHIP_1'
    assert [g.behavior_tree for g in servers['nav'].goals] == [''] * 5      # 정밀 도착 꺼짐(기본): 모두 기본 BT


def test_cancel_order_cancels_running_straight_drive(connector):
    """직선 전진 중 cancelOrder → 그 drive_on_heading 목표가 취소되고 order CANCELLED, 그 뒤 동작 없음."""
    node, servers = connector
    core = node._core
    set_pose(node, -6.8, 5.2, 0.0)                # AISLE_L_B 가까이(회전 지점은 진입 후보 아님)
    servers['drive'].hold = True

    assert core.on_order_payload(go('CELL_2', 'o1'))
    assert servers['drive'].got_goal.wait(WAIT_S)
    core.on_instant_actions_payload(json.dumps(instant(act('c1', 'cancelOrder'))))

    assert servers['drive'].canceled.wait(WAIT_S)
    assert wait_until(lambda: not core.runner.active)
    assert core.runner.result == 'CANCELLED'
    assert core.build_state()['lastNodeId'] == ''


@pytest.mark.parametrize('connector', ['direct'], indirect=True)
def test_direct_mode_is_one_navigate(connector):
    """drive_mode direct(기본): order node 좌표로 navigate_to_pose 한 번, 다른 동작 없음."""
    node, servers = connector
    core = node._core
    assert core.on_order_payload(go('CELL_2', 'o1'))
    assert wait_until(lambda: not core.runner.active) and core.runner.result == 'SUCCEEDED'
    assert len(servers['nav'].goals) == 1
    assert not servers['backup'].goals and not servers['drive'].goals and not servers['spin'].goals
    pos = servers['nav'].goals[0].pose.pose.position
    assert (round(pos.x, 3), round(pos.y, 3)) == (0.16, 1.15)


@pytest.mark.parametrize('connector', [NO_MODE_ARGS], indirect=True)
def test_no_mode_args_is_direct_drive_like_before(connector):
    """drive_mode 인자가 없으면 direct: 그래프·동작 클라이언트를 만들지 않고 order node로 navigate_to_pose 한 번만 보낸다."""
    node, servers = connector
    core = node._core

    # 1) 기본값과 길 그래프 주행 준비물
    assert node.get_parameter('drive_mode').value == 'direct'
    assert node.get_parameter('route_layout_file').value == ''
    assert getattr(node, '_motion', None) is None and getattr(node, '_settler', None) is None

    # 2) 주행: 직접 주행과 같은 목표 하나, 다른 동작 없음
    assert core.on_order_payload(go('CELL_2', 'o1'))
    assert wait_until(lambda: not core.runner.active) and core.runner.result == 'SUCCEEDED'
    assert len(servers['nav'].goals) == 1
    assert not servers['backup'].goals and not servers['drive'].goals and not servers['spin'].goals
    pos = servers['nav'].goals[0].pose.pose.position
    assert (round(pos.x, 3), round(pos.y, 3)) == (0.16, 1.15)
    assert servers['nav'].goals[0].behavior_tree == ''
    assert not servers['amcl_updates']


def nav_goals(servers):
    """받은 navigate_to_pose 목표를 (x, y, behavior_tree) 꼴로."""
    return [(round(g.pose.pose.position.x, 3), round(g.pose.pose.position.y, 3), g.behavior_tree)
            for g in servers['nav'].goals]


@pytest.mark.parametrize('connector', [('graph', PRECISE_BT)], indirect=True)
def test_precise_on_puts_bt_only_on_last_navigate(connector):
    """정밀 도착 켬(#608): CELL_2는 회전 지점 TP_CELL_2, SHIP_1은 TP_SHIP, CHARGER_1은 PRE_CHARGER_1 목표에만 BT.
    통로 중간·위치 모를 때 가까운 통로 node·정밀 대상이 아닌 PARK 목표는 빈 값(기본 BT)."""
    node, servers = connector
    core = node._core

    # 1) 위치 모름 → AISLE_L_B('') → TP_CELL_2(BT) → spin → 직선 4.15 m
    set_pose(node, -6.8, 5.2, 0.0)
    assert core.on_order_payload(go('CELL_2', 'o1'))
    assert wait_until(lambda: not core.runner.active) and core.runner.result == 'SUCCEEDED', core.runner.result
    assert nav_goals(servers) == [(-6.865, 5.3, ''), (0.16, 5.3, PRECISE_BT)]
    assert len(servers['spin'].goals) == 1 and round(servers['drive'].goals[-1].target.x, 3) == 4.15

    # 2) SHIP_1: 셀 접근점에서 후진 → 통로 둘('') → TP_SHIP(BT) → spin → 0.20 m
    set_pose(node, 0.16, 1.15, -math.pi / 2)
    assert core.on_order_payload(go('SHIP_1', 'o2'))
    assert wait_until(lambda: not core.runner.active) and core.runner.result == 'SUCCEEDED', core.runner.result
    assert nav_goals(servers)[2:] == [(-6.865, 5.3, ''), (-6.865, 1.65, ''), (-7.425, 1.65, PRECISE_BT)]

    # 3) PARK: 출하 줄에서 TP_SHIP까지 후진 → PRE_PARK(정밀 대상 아님, '')
    set_pose(node, -7.425, 1.45, -math.pi / 2)
    assert core.on_order_payload(go('PARK', 'o3'))
    assert wait_until(lambda: not core.runner.active) and core.runner.result == 'SUCCEEDED', core.runner.result
    assert nav_goals(servers)[5:] == [(-7.425, 4.85, '')]

    # 4) CHARGER_1: PRE_PARK와 같은 자리라 움직이지 않음 → 다시 SHIP_1을 거쳐 CHARGER_1로 가면 PRE_CHARGER_1(BT)
    set_pose(node, -7.425, 4.85, math.pi / 2)
    assert core.on_order_payload(go('SHIP_1', 'o4'))
    assert wait_until(lambda: not core.runner.active) and core.runner.result == 'SUCCEEDED', core.runner.result
    set_pose(node, -7.425, 1.45, -math.pi / 2)
    assert core.on_order_payload(go('CHARGER_1', 'o5'))
    assert wait_until(lambda: not core.runner.active) and core.runner.result == 'SUCCEEDED', core.runner.result
    assert nav_goals(servers)[-1] == (-7.425, 4.85, PRECISE_BT)
    assert [g[2] for g in nav_goals(servers)].count(PRECISE_BT) == 4      # CELL_2·SHIP_1·SHIP_1·CHARGER_1


@pytest.mark.parametrize('connector', [('graph', PRECISE_BT)], indirect=True)
def test_precise_goal_abort_fails_order_without_retry(connector):
    """정밀 BT 목표(TP_CELL_2)를 Nav2가 중단 → order 실패, 그 목표 한 번뿐(기본 BT로 다시 안 감), 뒤 spin·직선 없음,
    오류 설명에 edge와 「정밀 도착 BT」."""
    node, servers = connector
    core = node._core
    servers['nav'].abort_bt = True
    set_pose(node, -6.8, 5.2, 0.0)

    assert core.on_order_payload(go('CELL_2', 'o1'))
    assert wait_until(lambda: not core.runner.active) and core.runner.result == 'FAILED'

    assert nav_goals(servers) == [(-6.865, 5.3, ''), (0.16, 5.3, PRECISE_BT)]
    assert not servers['spin'].goals and not servers['drive'].goals
    desc = core.build_state()['errors'][-1]['errorDescription']
    assert 'AISLE_L_B→TP_CELL_2 navigate 실패' in desc and f'정밀 도착 BT {PRECISE_BT}' in desc


def test_graph_spin_waits_for_amcl_update_after_stop(connector):
    """spin 앞에서 가짜 odom으로 멈춤을 확인한 뒤 AMCL 갱신을 한 번 요청하고, 그 뒤 위치로 각을 센다(#612).
    spin 뒤 직진 전 방향 검사(BA-11)에서 갱신을 한 번 더 요청하고, 줄 방향이 맞으므로 다시 돌지 않는다."""
    node, servers = connector
    core = node._core
    set_pose(node, -6.8, 5.2, 0.2)                # AISLE_L_B 가까이(회전 지점은 진입 후보 아님)

    assert core.on_order_payload(go('CELL_2', 'o1'))
    assert wait_until(lambda: not core.runner.active) and core.runner.result == 'SUCCEEDED', core.runner.result

    assert len(servers['amcl_updates']) == 2 and len(servers['spin'].goals) == 1
    assert servers['spin'].goals[0].target_yaw == pytest.approx(-math.pi / 2 - 0.2, abs=1e-5)


@pytest.mark.parametrize('connector', [NO_AMCL_UPDATE], indirect=True)
def test_graph_spin_fails_without_amcl_update_service(connector):
    """AMCL 갱신 서비스가 없으면 spin·직선 없이 order 실패(옛 AMCL 값으로 돌지 않음, #612)."""
    node, servers = connector
    core = node._core
    set_pose(node, -6.8, 5.2, 0.2)                # AISLE_L_B 가까이(회전 지점은 진입 후보 아님)

    assert core.on_order_payload(go('CELL_2', 'o1'))
    assert wait_until(lambda: not core.runner.active) and core.runner.result == 'FAILED', core.runner.result

    assert not servers['spin'].goals and not servers['drive'].goals
    errors = core.build_state()['errors']
    assert any('AMCL 갱신 요청 실패' in e['errorDescription'] for e in errors), errors
