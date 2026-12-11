"""출하 칸 안까지 들어가 내려놓기 시험(A 결정 2026-12-09, 길 그래프 주행 + 도킹 nav2).

출하 칸(설정 직선 줄 끝 자리)의 drop: 접근점 → 칸 중심 직선 전진 → 들기 drop → 도킹 신호 풂 → 칸 → 접근점 직선 후진.
제자리 회전·undock_robot 없음. 들어가기 실패면 내리지 않고(파레트 든 채 멈춤), 나오기 실패면 파레트 밑 표시.
셀 자리 drop·출하 칸 pick·직접 주행(enter_slot 없음)은 지금 그대로.

그래프는 test_graph_drive와 같이 실제 D `config/logistics/layout.yaml` v0와 패키지 설정 `config/vda_connector.yaml`로 만든다.
"""
import math
from dataclasses import replace

import pytest

from eyetoarm_amr.docking import (DROP_OUTSIDE_ZONE, PLACE_DOCK_FAILED, UNDER_PALLET, DockConfig, DockedSlot, DockPorts,
                                  UnderPallet, with_docking)
from eyetoarm_amr.drop_zone import DropZone
from eyetoarm_amr.graph_drive import GraphDriveConfig, GraphDriver
from eyetoarm_amr.order_runner import OrderRunner, Outcome, Ports
from eyetoarm_amr.settings import DEFAULT_ACTION_MAP
from test_graph_drive import NODES, FakeMotion, graph

P = 'pallet_bolt_a'
HALF_PI = math.pi / 2
PRE_SHIP_2 = (-7.425, 0.30, -HALF_PI)         # 강의실 판 layout v0 출하 칸 2 접근점(−y를 봄)


# ---------------------------------------------------------------- 그래프

def test_drive_in_slots_are_ship_slots_after_their_approach():
    """칸까지 들어가는 자리는 설정 출하 줄에서 접근점 바로 다음 자리(SHIP_1·SHIP_2)뿐이고 셀은 넣지 않는다."""
    g = graph()
    assert g.drive_in_slots == {'SHIP_1': 'PRE_SHIP_1', 'SHIP_2': 'PRE_SHIP_2'}


def test_route_destination_is_still_the_approach():
    """길 찾기 도착은 그대로 접근점이다(같은 자리의 pick은 접근점에서 도킹하므로 길에 칸을 넣지 않음)."""
    g = graph()
    assert g.destination_of('SHIP_2') == 'PRE_SHIP_2'
    assert not any(e.end in ('SHIP_1', 'SHIP_2') for edges in g.edges.values() for e in edges)


# ---------------------------------------------------------------- GraphDriver.enter_slot·leave_slot

def driver_at(motion, at):
    """가짜 동작을 쓰는 GraphDriver, 지난 도착 node = at."""
    d = GraphDriver(graph(), motion.ports(), GraphDriveConfig())
    d._set_at(at)
    return d


def test_enter_then_leave_drives_straight_in_and_backs_straight_out():
    """접근점에서 칸 중심까지 곧게 0.65 m 전진, 내린 뒤 곧게 0.65 m 후진해 접근점. spin 없음, 위치 기록이 따라감."""
    motion = FakeMotion(pose=PRE_SHIP_2)
    d = driver_at(motion, 'PRE_SHIP_2')

    entered = d.enter_slot('SHIP_2')
    assert entered.ok, entered.detail
    assert d.at == 'SHIP_2'
    left = d.leave_slot('SHIP_2')
    assert left.ok, left.detail
    assert d.at == 'PRE_SHIP_2'

    assert motion.calls == [('drive', 0.65, 0.10, 13.0), ('backup', 0.65, 0.10, 13.0)]
    x, y, yaw = motion.pose_value
    assert (round(x, 3), round(y, 3), round(yaw, 4)) == (-7.425, 0.30, round(-HALF_PI, 4))


def test_after_graph_route_to_ship_enter_follows_without_spin():
    """그래프 주행으로 PRE_SHIP_2에 닿은 뒤 들어가기: 마지막 동작은 전진 0.65 m이고 그 사이 spin이 없다."""
    motion = FakeMotion(docked='CELL_1', pose=(0.16, -0.50, HALF_PI))
    d = GraphDriver(graph(), motion.ports(), GraphDriveConfig())
    assert d.navigate('SHIP_2', NODES['SHIP_2']).ok
    assert motion.docked == ''                    # 그래프 주행이 CELL_1 자리를 떠날 때 지움(BA-12)
    n = len(motion.calls)

    assert d.enter_slot('SHIP_2').ok
    assert motion.calls[n:] == [('drive', 0.65, 0.10, 13.0)]
    assert 'spin' not in [c[0] for c in motion.calls]
    assert (round(motion.pose_value[0], 3), round(motion.pose_value[1], 3)) == (-7.425, -0.35)   # SHIP_2 중심


def test_enter_drive_failure_reports_failure_and_forgets_position():
    """직선 전진이 실패하면 실패를 돌려주고(설명에 edge·동작) 위치를 모름으로 둔다."""
    motion = FakeMotion(pose=PRE_SHIP_2, fail={0})
    d = driver_at(motion, 'PRE_SHIP_2')
    out = d.enter_slot('SHIP_2')
    assert not out.ok
    assert 'PRE_SHIP_2→SHIP_2' in out.detail and 'drive_on_heading' in out.detail and '714' in out.detail
    assert d.at is None


def test_enter_refused_when_not_at_the_approach():
    """그래프 위치가 그 접근점이 아니면(모름 포함) 움직이지 않고 실패."""
    for at in (None, 'PRE_SHIP_1', 'TP_SHIP'):
        motion = FakeMotion(pose=PRE_SHIP_2)
        out = driver_at(motion, at).enter_slot('SHIP_2')
        assert not out.ok and motion.calls == []


def test_enter_refused_when_heading_is_off_the_lane():
    """접근점에서는 돌 수 없으므로 줄 방향에서 크게 어긋나 있으면(약 30°) 움직이지 않고 실패."""
    motion = FakeMotion(pose=(PRE_SHIP_2[0], PRE_SHIP_2[1], -HALF_PI + math.radians(30)))
    out = driver_at(motion, 'PRE_SHIP_2').enter_slot('SHIP_2')
    assert not out.ok and '어긋남' in out.detail
    assert motion.calls == []


def test_enter_refused_when_cancelled():
    """취소됐으면 들어가지 않는다."""
    motion = FakeMotion(pose=PRE_SHIP_2)
    motion.is_cancelled = True
    out = driver_at(motion, 'PRE_SHIP_2').enter_slot('SHIP_2')
    assert not out.ok and 'cancelOrder' in out.detail and motion.calls == []


def test_enter_exception_is_failure():
    """동작 함수 예외도 실패로 돌려준다(그 자리에 내리지 않게)."""
    motion = FakeMotion(pose=PRE_SHIP_2)
    ports = replace(motion.ports(), drive_on_heading=lambda *_a: (_ for _ in ()).throw(RuntimeError('끊김')))
    d = GraphDriver(graph(), ports, GraphDriveConfig())
    d._set_at('PRE_SHIP_2')
    out = d.enter_slot('SHIP_2')
    assert not out.ok and 'RuntimeError' in out.detail and d.at is None


def test_leave_backup_failure_reports_failure():
    """후진이 실패하면 실패를 돌려주고 위치를 모름으로 둔다."""
    motion = FakeMotion(pose=PRE_SHIP_2, fail={1})
    d = driver_at(motion, 'PRE_SHIP_2')
    assert d.enter_slot('SHIP_2').ok
    out = d.leave_slot('SHIP_2')
    assert not out.ok and 'backup' in out.detail and d.at is None


def test_leave_refused_when_not_in_the_slot():
    """그래프 위치가 그 칸이 아니면 움직이지 않고 실패."""
    motion = FakeMotion(pose=PRE_SHIP_2)
    out = driver_at(motion, 'PRE_SHIP_2').leave_slot('SHIP_2')
    assert not out.ok and motion.calls == []


@pytest.mark.parametrize('node', ['CELL_1', 'CELL_2', 'CHARGER_1', 'PRE_SHIP_2', 'NOWHERE'])
def test_not_a_drive_in_slot_returns_none(node):
    """칸까지 들어가는 자리가 아니면 None(연결부가 하던 대로), 움직이지 않음."""
    motion = FakeMotion(pose=PRE_SHIP_2)
    d = driver_at(motion, 'PRE_SHIP_2')
    assert d.enter_slot(node) is None and d.leave_slot(node) is None
    assert motion.calls == []


# ---------------------------------------------------------------- drop 순서(docking.with_docking)

class ShipRobot:
    """GraphDriver(가짜 Nav2 동작) + 도킹 가짜를 한 기록으로 남긴다. 로봇은 CELL_1에 도킹해 파레트를 든 채 시작."""

    def __init__(self, motion_fail=(), drop_ok=True, use_graph=True, zone=None, drop_pose=None):
        """motion_fail: 실패시킬 Nav2 동작 차례(0부터). use_graph False면 enter_slot·leave_slot을 넣지 않음(직접 주행).

        zone: DockConfig.drop_zone. drop_pose: 바닥 구역 검사용 자세 함수(없으면 가짜 동작의 지금 자세).
        """
        self.zone = zone
        self.drop_pose = drop_pose
        self.log = []
        self.drop_ok = drop_ok
        self.under_pallet = UnderPallet()
        self.slot = DockedSlot()
        self.slot.set('CELL_1')
        self.motion = FakeMotion(pose=(0.16, -0.50, HALF_PI), fail=motion_fail)
        ports = replace(self.motion.ports(), docked_slot=lambda: self.slot.node_id, leave_docked=self.slot.clear)
        self.driver = GraphDriver(graph(), ports, GraphDriveConfig())
        self.use_graph = use_graph
        self.runner = None

    def run_action(self, service, action_type, params):
        """들기 서비스 기록."""
        self.log.append(('srv', service))
        ok = self.drop_ok if action_type == 'drop' else True
        return Outcome(ok, '서비스 성공' if ok else '서비스 실패')

    def undock(self):
        """undock_robot 기록."""
        self.log.append(('undock',))
        return Outcome(True, 'undock 성공')

    def _enter(self, node_id):
        """칸 들어가기 기록."""
        self.log.append(('enter', node_id))
        return self.driver.enter_slot(node_id)

    def _leave(self, node_id):
        """칸 나오기 기록."""
        self.log.append(('leave', node_id))
        return self.driver.leave_slot(node_id)

    def make_runner(self):
        """그래프 주행·도킹을 끼운 OrderRunner."""
        dock = DockPorts(dock=lambda d: Outcome(True, 'dock'), undock=self.undock,
                         announce=lambda p: self.log.append(('dock_state', p)),
                         node_id=lambda: self.runner.action_node_id, under_pallet=self.under_pallet,
                         attached=lambda: False, slot=self.slot)
        if self.use_graph:
            dock.enter_slot, dock.leave_slot = self._enter, self._leave
            dock.drop_pose = self.drop_pose or (lambda: (self.motion.pose_value, ''))
        navigate = self.driver.navigate if self.use_graph else (lambda n, t: Outcome(True, f'{n} 도착'))
        ports = Ports(navigate=navigate, run_action=with_docking(self.run_action, DockConfig('nav2', drop_zone=self.zone), dock),
                      order_block=self.under_pallet.order_block)
        self.runner = OrderRunner(ports, DEFAULT_ACTION_MAP, NODES)
        return self.runner


def drop_order(order_id='o1', node='SHIP_2'):
    """node 하나에 drop(loadId = 파레트) 하나인 order(좌표는 설정 표)."""
    return {'headerId': 0, 'timestamp': '2026-12-09T00:00:00.000Z', 'version': '3.0.0',
            'manufacturer': 'EyetoArm', 'serialNumber': 'amr1', 'orderId': order_id, 'orderUpdateId': 0,
            'nodes': [{'nodeId': node, 'sequenceId': 0, 'released': True,
                       'actions': [{'actionId': 'd', 'actionType': 'drop', 'blockingType': 'HARD',
                                    'actionParameters': [{'key': 'loadId', 'value': P}]}]}],
            'edges': []}


def run_drop(robot, node='SHIP_2'):
    """drop order 하나를 끝까지 돌린다."""
    runner = robot.make_runner()
    assert runner.receive(drop_order(node=node))
    return runner.run(), runner.snapshot()


def test_ship_drop_enters_drops_then_backs_out_without_undock():
    """출하 칸 drop: 들어가기 → 들기 drop → 신호 풂 → 나오기 순서, undock_robot 없음, 끝나면 접근점·자리 기록 비움."""
    robot = ShipRobot()
    result, snap = run_drop(robot)

    assert result == 'SUCCEEDED', snap['errors']
    assert robot.log == [('enter', 'SHIP_2'), ('srv', f'lift/{P}/drop'), ('dock_state', ''), ('leave', 'SHIP_2')]
    assert [c[0] for c in robot.motion.calls][-2:] == ['drive', 'backup']
    assert robot.motion.calls[-2:] == [('drive', 0.65, 0.10, 13.0), ('backup', 0.65, 0.10, 13.0)]
    assert 'spin' not in [c[0] for c in robot.motion.calls]
    assert robot.driver.at == 'PRE_SHIP_2' and robot.slot.node_id == ''
    assert snap['actionStates'][0]['actionStatus'] == 'FINISHED'


def test_ship_drop_pallet_lands_at_slot_center():
    """들기 drop을 부를 때 로봇(= 든 파레트) 위치가 칸 중심(SHIP_2)이다."""
    robot = ShipRobot()
    seen = []
    original = robot.run_action

    def run_action(service, action_type, params):
        """drop 때 로봇 자세를 남긴다."""
        seen.append(robot.motion.pose_value)
        return original(service, action_type, params)
    robot.run_action = run_action
    result, _ = run_drop(robot)

    assert result == 'SUCCEEDED'
    x, y, _yaw = seen[0]
    assert (round(x, 3), round(y, 3)) == (-7.425, -0.35)


def test_ship_drop_enter_failure_does_not_drop_and_stops_holding():
    """칸 들어가기(직선 전진)가 실패하면 들기 drop을 부르지 않고 order 실패, 파레트 든 채 멈춤(FATAL, 새 order 거부)."""
    # Nav2 동작 차례: backup(자리 → TP_CELL_1) 0, navigate 1~3, drive 0.20 m 4, drive 1.15 m 5, 칸 들어가기 6
    robot = ShipRobot(motion_fail={6})
    result, snap = run_drop(robot)

    assert result == 'FAILED'
    assert robot.log == [('enter', 'SHIP_2')]
    assert robot.under_pallet.active
    assert robot.under_pallet.errors()[0]['errorType'] == PLACE_DOCK_FAILED
    assert snap['actionStates'][0]['actionStatus'] == 'FAILED'
    assert 'drop 안 함' in snap['actionStates'][0]['actionResult']
    assert robot.driver.at is None
    assert not robot.runner.receive(drop_order('o2'))       # 사용자 확인 전 새 order 거부


def test_ship_drop_route_failure_never_reaches_drop():
    """출하장으로 가는 직선 주행이 실패하면 기존 주행 실패(NODE_UNREACHABLE)로 끝나고 들어가기·drop 모두 없음."""
    robot = ShipRobot(motion_fail={5})
    result, snap = run_drop(robot)

    assert result == 'FAILED'
    assert robot.log == []
    assert snap['errors'][-1]['errorType'] == 'NODE_UNREACHABLE'


def test_ship_drop_leave_failure_marks_under_pallet():
    """내린 뒤 칸에서 나오기(후진)가 실패하면 drop 실패, 파레트 밑 표시(UNDER_PALLET), 다시 시도하지 않음."""
    robot = ShipRobot(motion_fail={7})
    result, snap = run_drop(robot)

    assert result == 'FAILED'
    assert robot.log == [('enter', 'SHIP_2'), ('srv', f'lift/{P}/drop'), ('dock_state', ''), ('leave', 'SHIP_2')]
    assert [c[0] for c in robot.motion.calls].count('backup') == 2      # 자리 → TP_CELL_1 1번 + 나오기 1번(재시도 없음)
    assert robot.under_pallet.errors()[0]['errorType'] == UNDER_PALLET
    assert robot.slot.node_id == 'SHIP_2'                               # 아직 칸 안


def test_ship_drop_lift_failure_does_not_back_out():
    """칸 안에서 들기 drop이 실패하면 나오지 않고 파레트 밑 표시(지금 drop 실패 규칙 그대로)."""
    robot = ShipRobot(drop_ok=False)
    result, _ = run_drop(robot)

    assert result == 'FAILED'
    assert robot.log == [('enter', 'SHIP_2'), ('srv', f'lift/{P}/drop')]
    assert robot.under_pallet.errors()[0]['errorType'] == UNDER_PALLET
    assert robot.driver.at == 'SHIP_2'


def test_ship_drop_enter_exception_is_failure_without_drop():
    """들어가기 함수가 예외를 내도 drop을 부르지 않고 파레트 든 채 멈춤."""
    robot = ShipRobot()
    robot._enter = lambda node_id: (_ for _ in ()).throw(RuntimeError('끊김'))
    result, snap = run_drop(robot)

    assert result == 'FAILED'
    assert ('srv', f'lift/{P}/drop') not in robot.log
    assert robot.under_pallet.errors()[0]['errorType'] == PLACE_DOCK_FAILED
    assert 'RuntimeError' in snap['actionStates'][0]['actionResult']


def test_direct_mode_ship_drop_is_unchanged():
    """직접 주행(enter_slot·leave_slot 없음): 지금처럼 그 자리에서 drop → 신호 풂 → undock_robot."""
    robot = ShipRobot(use_graph=False)
    result, _ = run_drop(robot)

    assert result == 'SUCCEEDED'
    assert robot.log == [('srv', f'lift/{P}/drop'), ('dock_state', ''), ('undock',)]
    assert robot.motion.calls == []


def test_graph_mode_drop_at_non_ship_node_keeps_undock():
    """길 그래프 주행이라도 칸까지 들어가는 자리가 아닌 곳(충전소 앞 PARK)의 drop은 지금처럼 undock_robot."""
    robot = ShipRobot()
    result, _ = run_drop(robot, node='PARK')

    assert result == 'SUCCEEDED'
    assert robot.log[-3:] == [('srv', f'lift/{P}/drop'), ('dock_state', ''), ('undock',)]
    assert robot.log[0] == ('enter', 'PARK')                      # 물어봤지만 None(움직이지 않음)
    assert robot.driver.at == 'PRE_PARK'                          # 주행 도착 뒤 더 움직이지 않음


# ---------------------------------------------------------------- 바닥 구역 검사(A 결정 2026-12-09)

SHIP_2_CENTER = (-7.425, -0.35)
# 강의실 판에는 출하 바닥 구역이 없어 시험용으로 SHIP_2 중심 둘레 1.0 × 1.0 m 구역을 둔다
TEST_ZONE = DropZone(((-7.925, -0.85), (-6.925, -0.85), (-6.925, 0.15), (-7.925, 0.15)), ('SHIP_1', 'SHIP_2'))


def test_drop_inside_zone_succeeds_and_reports_margin():
    """칸 중심에 들어가면 구역 안: 내리고 나오며, 결과 설명에 검사 결과가 남는다."""
    robot = ShipRobot(zone=TEST_ZONE)
    seen = []
    original = robot.run_action
    robot.run_action = lambda *a: (seen.append(a), original(*a))[1]
    result, snap = run_drop(robot)

    assert result == 'SUCCEEDED', snap['errors']
    assert robot.log == [('enter', 'SHIP_2'), ('srv', f'lift/{P}/drop'), ('dock_state', ''), ('leave', 'SHIP_2')]
    assert '바닥 구역 검사' in snap['actionStates'][0].get('actionResult', '')


def test_drop_outside_zone_does_not_drop_and_blocks_new_orders():
    """칸 안 추정 자세가 구역에 걸치면 내리지 않고 파레트를 든 채 멈춤: DROP_OUTSIDE_ZONE(FATAL), 새 order 거부."""
    robot = ShipRobot(zone=TEST_ZONE, drop_pose=lambda: ((-7.0, -0.35, -HALF_PI), ''))
    result, snap = run_drop(robot)

    assert result == 'FAILED'
    assert robot.log == [('enter', 'SHIP_2')]                 # 들기 drop·나오기 없음
    errors = robot.under_pallet.errors()
    assert [(e['errorType'], e['errorLevel']) for e in errors] == [(DROP_OUTSIDE_ZONE, 'FATAL')]
    assert '밖으로' in errors[0]['errorDescription']
    assert '바닥 구역 밖' in robot.under_pallet.order_block()
    assert robot.slot.node_id == 'SHIP_2'                     # 칸 안에 있음


def test_drop_with_unknown_pose_does_not_drop():
    """자세를 못 얻으면 판정 못 함: 안으로 치지 않고 내리지 않는다."""
    robot = ShipRobot(zone=TEST_ZONE, drop_pose=lambda: (None, '10.0 s 안에 새 위치 없음'))
    result, _snap = run_drop(robot)

    assert result == 'FAILED'
    assert robot.log == [('enter', 'SHIP_2')]
    assert '판정 못 함' in robot.under_pallet.errors()[0]['errorDescription']


def test_drop_pose_exception_does_not_drop():
    """자세 함수 예외도 판정 못 함으로 보고 내리지 않는다."""
    def broken():
        """자세 함수가 예외를 낸다."""
        raise RuntimeError('끊김')

    robot = ShipRobot(zone=TEST_ZONE, drop_pose=broken)
    result, _snap = run_drop(robot)
    assert result == 'FAILED' and robot.log == [('enter', 'SHIP_2')]
    assert 'RuntimeError' in robot.under_pallet.errors()[0]['errorDescription']


def test_drop_without_zone_skips_the_check():
    """구역 설정이 없으면 검사 없이 하던 대로 내린다(자세 함수를 부르지 않음)."""
    calls = []
    robot = ShipRobot(zone=None, drop_pose=lambda: (calls.append(1), ((-7.0, -0.35, 0.0), ''))[1])
    result, snap = run_drop(robot)

    assert result == 'SUCCEEDED', snap['errors']
    assert calls == []
    assert '바닥 구역' not in snap['actionStates'][0].get('actionResult', '')


def test_zone_check_only_for_listed_nodes():
    """구역의 자리 목록에 없는 칸은 검사하지 않는다."""
    only_ship_1 = replace(TEST_ZONE, nodes=('SHIP_1',))
    robot = ShipRobot(zone=only_ship_1, drop_pose=lambda: ((-7.0, -0.35, -HALF_PI), ''))
    result, snap = run_drop(robot)
    assert result == 'SUCCEEDED', snap['errors']


def test_center_mode_accepts_the_overlap():
    """같은 걸친 자세라도 「중심」 판정이면 내린다."""
    robot = ShipRobot(zone=replace(TEST_ZONE, require='center'), drop_pose=lambda: ((-7.0, -0.35, -HALF_PI), ''))
    result, snap = run_drop(robot)
    assert result == 'SUCCEEDED', snap['errors']


def test_direct_mode_ignores_zone():
    """직접 주행(칸까지 들어가지 않음)에서는 구역이 있어도 지금 그대로 내리고 undock_robot."""
    robot = ShipRobot(use_graph=False, zone=TEST_ZONE)
    result, snap = run_drop(robot)
    assert result == 'SUCCEEDED', snap['errors']
    assert robot.log == [('srv', f'lift/{P}/drop'), ('dock_state', ''), ('undock',)]


def test_clear_service_releases_drop_outside_zone():
    """구역 밖으로 멈춘 뒤 사용자 확인(clear)으로 풀리면 새 order를 다시 받는다."""
    robot = ShipRobot(zone=TEST_ZONE, drop_pose=lambda: ((-7.0, -0.35, -HALF_PI), ''))
    run_drop(robot)
    assert robot.under_pallet.clear()
    assert robot.under_pallet.order_block() == '' and robot.under_pallet.errors() == []
