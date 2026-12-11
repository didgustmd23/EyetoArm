"""길 그래프 주행 + 정밀 도착 잇기 순수 시험(#608, A 결정 2026-12-08: 셀은 회전 지점 TP_CELL_n에 정밀 도착).

- 마지막 navigate 표시: order node로 가는 길의 마지막 `navigate_to_pose`에만 order nodeId를 넘기고(연결부가 그 이름으로
  정밀 BT를 고름), 통로 중간 node·위치 모를 때 가까운 통로 node로 가는 목표는 ''를 넘긴다.
- 합친 뒤 잠금 반납(#590·#595): 그래프 주행이 실패한 order 뒤 다른 곳에 도착하면 쥔 교대 구역 잠금을 반납하고,
  반납 호출이 예상 밖 예외로 끝나도 order는 이어지고 다음 도착 때 다시 반납한다.

그래프·node 표는 test_graph_drive와 같은 실제 layout·설정. Nav2 동작과 잠금 서비스는 가짜.
"""
import pytest

from eyetoarm_amr.order_runner import OrderRunner, Ports

from test_graph_drive import HALF_PI, NODES, SETTINGS, FakeMotion, driver, graph
from test_zone_lock_after_stop import srv_steps
from test_zone_lock_client import ACTION_MAP, World
from test_zone_lock_unexpected_error import BoomWorld

TP_CELL_2 = ('nav', 0.16, 5.3, round(-HALF_PI, 4))
TP_SHIP = (-7.425, 1.65)


def nav_targets(motion):
    """navigate 호출만 (x, y, 넘긴 order nodeId) 꼴로."""
    navs = [c for c in motion.calls if c[0] == 'nav']
    return [(c[1], c[2], node) for c, node in zip(navs, motion.nav_nodes)]


# ---------------------------------------------------------------- 마지막 navigate 표시

def test_cell_destination_marks_only_turn_point():
    """CELL_2(SHIP_1 pick 뒤): 통로 두 곳은 '', 회전 지점 TP_CELL_2만 CELL_2. 그 뒤 직선 4.15 m는 그대로.
    TP_CELL_2 navigate가 이미 셀 줄 방향으로 세우므로 spin은 생략(2° 미만은 돌지 않음)."""
    motion = FakeMotion(docked='SHIP_1', pose=(-7.425, 0.80, -HALF_PI))

    out = driver(motion).navigate('CELL_2', NODES['CELL_2'])

    assert out.ok, out.detail
    assert nav_targets(motion) == [(-6.865, 1.65, ''), (-6.865, 5.3, ''), (0.16, 5.3, 'CELL_2')]
    assert [c[0] for c in motion.calls] == ['backup', 'nav', 'nav', 'nav', 'drive']
    assert motion.calls[-1] == ('drive', 4.15, 0.10, 83.0)


@pytest.mark.parametrize('dest', ['SHIP_1', 'SHIP_2'])
def test_ship_destination_marks_only_ship_turn_point(dest):
    """SHIP_1·SHIP_2(CELL_1 pick 뒤): 마지막 navigate는 TP_SHIP이고 그것만 order nodeId, 뒤 직선 전진은 그대로."""
    motion = FakeMotion(docked='CELL_1', pose=(0.16, -0.50, HALF_PI))

    out = driver(motion).navigate(dest, NODES[dest])

    assert out.ok, out.detail
    targets = nav_targets(motion)
    assert [t[2] for t in targets] == ['', '', dest]
    assert targets[-1][:2] == TP_SHIP


@pytest.mark.parametrize('dest', ['CHARGER_1', 'PARK'])
def test_charger_and_park_mark_the_approach_pose(dest):
    """CHARGER_1·PARK: 마지막 navigate가 접근 자세(order node 좌표) 그 자체이고 그것만 order nodeId.
    PARK는 정밀 대상이 아니므로 연결부가 기본 BT를 고른다(ROS 시험에서 확인)."""
    motion = FakeMotion(docked='CELL_2', pose=(0.16, 0.50, -HALF_PI))

    out = driver(motion).navigate(dest, NODES[dest])

    assert out.ok, out.detail
    targets = nav_targets(motion)
    assert [t[2] for t in targets] == ['', '', '', dest]
    assert targets[-1][:2] == (NODES[dest].x, NODES[dest].y)


def test_route_without_navigate_passes_no_order_node():
    """PRE_SHIP_1 → SHIP_2: 직선 전진 1.15 m뿐, navigate가 없으니 order nodeId를 넘길 곳도 없다(오류 아님)."""
    pre_ship_1 = NODES['SHIP_1']
    motion = FakeMotion(pose=(pre_ship_1.x, pre_ship_1.y, pre_ship_1.theta))

    out = driver(motion, at='PRE_SHIP_1').navigate('SHIP_2', NODES['SHIP_2'])

    assert out.ok, out.detail
    assert motion.calls == [('drive', 1.15, 0.10, 23.0)] and motion.nav_nodes == []


def test_unknown_position_first_navigate_is_not_marked():
    """위치 모름: 가까운 통로 node AISLE_L_B로 가는 목표는 '', 그 뒤 TP_CELL_2만 CELL_2."""
    motion = FakeMotion(pose=(-6.8, 5.2, 0.0))

    out = driver(motion).navigate('CELL_2', NODES['CELL_2'])

    assert out.ok, out.detail
    assert nav_targets(motion) == [(-6.865, 5.3, ''), (0.16, 5.3, 'CELL_2')]


def test_only_last_navigate_step_is_marked_arrival():
    """steps(): 단계 표시 arrival은 마지막 navigate 하나뿐이고 backup·spin·drive에는 없다."""
    g = graph()
    route = g.shortest('CELL_2', g.destination_of('CELL_1'))
    steps = g.steps(route, NODES['CELL_1'].theta, (NODES['CELL_1'].x, NODES['CELL_1'].y))

    marked = [i for i, s in enumerate(steps) if s.arrival]
    navs = [i for i, s in enumerate(steps) if s.kind == 'navigate']
    assert marked == [navs[-1]]
    assert steps[-1].kind == 'drive' and not steps[-1].arrival


def test_failed_marked_navigate_is_not_retried_and_stops_the_route():
    """정밀 대상 마지막 navigate(TP_CELL_2) 실패: 그 목표 한 번만, 뒤 spin·직선 없음, 설명에 edge와 원래 설명."""
    motion = FakeMotion(docked='SHIP_1', fail={3}, pose=(-7.425, 0.80, -HALF_PI))
    d = driver(motion)

    out = d.navigate('CELL_2', NODES['CELL_2'])

    assert not out.ok
    assert motion.calls[-1] == TP_CELL_2 and motion.nav_nodes.count('CELL_2') == 1
    assert 'AISLE_L_B→TP_CELL_2 navigate 실패' in out.detail and 'COLLISION_AHEAD' in out.detail
    assert d.at is None


# ---------------------------------------------------------------- 합친 뒤 잠금 반납(#590·#595)

def table_order(order_id, node_id, action=None):
    """nodePosition 없이 node 표 좌표를 쓰는 node 하나 order(action은 선택)."""
    actions = [] if action is None else [{'actionId': f'{order_id}-a', 'actionType': action, 'blockingType': 'HARD',
                                          'actionParameters': []}]
    return {'headerId': 1, 'timestamp': '2026-12-08T00:00:00.000Z', 'version': '3.0.0', 'manufacturer': 'e',
            'serialNumber': 'amr_1', 'orderId': order_id, 'orderUpdateId': 0, 'edges': [],
            'nodes': [{'nodeId': node_id, 'sequenceId': 0, 'released': True, 'actions': actions}]}


def graph_runner(world, motion):
    """그래프 주행(GraphDriver.navigate)을 주행 함수로 쓰고 world의 잠금 클라이언트를 쓰는 OrderRunner."""
    d = driver(motion)
    return OrderRunner(Ports(d.navigate, world.run_action, world.client), ACTION_MAP, NODES), d


def test_graph_drive_failure_then_arrival_elsewhere_releases_the_zone():
    """CELL_2(구역 HZ_CELL_2)로 가다 회전 지점 정밀 navigate 실패 → order 실패, 직후엔 잠금을 쥠 →
    다음 order로 CHARGER_1(구역 밖)에 도착하면 HZ_CELL_2를 반납한다(#590 규칙이 그래프 주행에서도 그대로)."""
    w = World(SETTINGS.zone_of_node)
    motion = FakeMotion(docked='SHIP_1', fail={3}, pose=(-7.425, 0.80, -HALF_PI))
    runner, _ = graph_runner(w, motion)

    assert runner.receive(table_order('o1', 'CELL_2')) and runner.run() == 'FAILED'
    err = runner.snapshot()['errors'][-1]
    assert err['errorType'] == 'NODE_UNREACHABLE' and 'TP_CELL_2' in err['errorDescription']
    assert set(w.client.held()) == {'HZ_CELL_2'}

    assert motion.docked == ''                    # 그래프 주행이 자리를 떠날 때 도킹 자리 기억을 지움(BA-12)
    assert runner.receive(table_order('o2', 'CHARGER_1')) and runner.run() == 'SUCCEEDED'
    assert w.client.held() == {}
    assert srv_steps(w) == ['ACQUIRE HZ_CELL_2', 'RELEASE HZ_CELL_2']


def test_graph_drive_exception_then_arrival_elsewhere_releases_the_zone():
    """직선 4.15 m 동작 함수가 예외를 내도 그래프 주행이 실패로 바꿔 order가 끝나고(실행 스레드 안 끊김),
    다음 도착 때 HZ_CELL_2를 반납한다."""
    w = World(SETTINGS.zone_of_node)
    motion = FakeMotion(docked='SHIP_1', pose=(-7.425, 0.80, -HALF_PI))
    runner, d = graph_runner(w, motion)
    ports = d._ports

    def boom(*_args):
        """rclpy 내부 오류 흉내."""
        raise RuntimeError('rclpy 내부 오류')
    real_drive = ports.drive_on_heading
    ports.drive_on_heading = boom

    assert runner.receive(table_order('o1', 'CELL_2')) and runner.run() == 'FAILED'
    assert 'RuntimeError' in runner.snapshot()['errors'][-1]['errorDescription']
    assert set(w.client.held()) == {'HZ_CELL_2'}

    ports.drive_on_heading = real_drive
    assert motion.docked == ''                    # 첫 단계 직전에 지웠고, 실패해도 다시 채우지 않음(BA-12)
    motion.pose_value = (-6.8, 5.2, 0.0)          # 실패 뒤 위치 모름: 가까운 통로 node부터
    assert runner.receive(table_order('o2', 'CHARGER_1')) and runner.run() == 'SUCCEEDED'
    assert w.client.held() == {}


def test_release_exception_after_graph_arrival_keeps_lease_and_retries_next_arrival():
    """#595: CELL_2 도착 뒤 CHARGER_1로 갈 때 HZ_CELL_2 반납 호출이 예외 → order는 성공하고 잠금은 쥔 채 남음 →
    다음 주행 도착(PARK)에서 다시 반납한다."""
    w = BoomWorld(SETTINGS.zone_of_node)
    motion = FakeMotion(docked='SHIP_1', pose=(-7.425, 0.80, -HALF_PI))
    runner, _ = graph_runner(w, motion)
    assert runner.receive(table_order('o1', 'CELL_2')) and runner.run() == 'SUCCEEDED'

    w.boom[('RELEASE', 'HZ_CELL_2')] = RuntimeError('rclpy 내부 오류')
    motion.docked = 'CELL_2'
    cell_2 = NODES['CELL_2']
    motion.pose_value = (cell_2.x, 0.50, cell_2.theta)
    assert runner.receive(table_order('o2', 'CHARGER_1')) and runner.run() == 'SUCCEEDED'
    assert set(w.client.held()) == {'HZ_CELL_2'}

    assert motion.docked == ''                    # CELL_2 자리에서 떠날 때 지움(BA-12)
    motion.pose_value = (-6.8, 5.2, 0.0)
    assert runner.receive(table_order('o3', 'SHIP_1')) and runner.run() == 'SUCCEEDED'
    assert w.client.held() == {}
    assert srv_steps(w)[-1] == 'RELEASE HZ_CELL_2'
