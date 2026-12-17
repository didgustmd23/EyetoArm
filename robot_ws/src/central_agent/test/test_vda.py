"""VDA 매핑 시험 (작업계획 12/5 vda.py, 상세설계 §5.4): order 만들기, state 읽기·작업 판정, headerId."""

import sys
from dataclasses import replace
from pathlib import Path

import pytest

from central_agent import tasks
from central_agent.config import ConfigError, load_config
from central_agent.model import AmrView, PalletState as P, Task, TaskKind, TaskState as T
from central_agent.planner import Avail, Params, availability
from central_agent.registry import build_world, set_state
from central_agent.vda import (
    UINT32_MAX, HeaderIds, OrderBuildError, OrderHeader, StateError, apply_connection, apply_state,
    build_order, build_stop_charging, iso_timestamp, update_tasks,
)

CONFIG_DIR = Path(__file__).resolve().parent.parent / 'config'
HEADER = OrderHeader(manufacturer='eyetoarm', serial_number='amr_1')
TS = iso_timestamp(1796187600.5)

# 로봇 쪽 연결부(담당자 A, eyetoarm_amr)의 순수 함수로 교차 검사. 소스 트리에 있을 때만.
_AMR_SRC = Path(__file__).resolve().parents[2] / 'eyetoarm_amr'
if _AMR_SRC.is_dir():
    sys.path.insert(0, str(_AMR_SRC))
amr_vm = pytest.importorskip('eyetoarm_amr.vda_messages')
amr_runner = pytest.importorskip('eyetoarm_amr.order_runner')
AMR_ACTION_MAP = {'pick': 'lift/{loadId}/pick', 'drop': 'lift/{loadId}/drop',
                  'startCharging': 'battery/start_charging'}


@pytest.fixture
def world():
    return build_world(load_config(CONFIG_DIR))


def slots_text() -> str:
    """E slots.yaml 글을 다른 폴더에서 읽히게(layout_file을 절대 경로로)."""
    layout = load_config(CONFIG_DIR).layout_path
    return (CONFIG_DIR / 'slots.yaml').read_text().replace(
        'layout_file: config/logistics/layout.yaml', f'layout_file: {layout}')


def move(pallet_id='P1', frm='CELL_1', to='SHIP_1'):
    return Task('T3', TaskKind.MOVE_PALLET, 1, 0, pallet_id=pallet_id, from_slot=frm, to_slot=to,
                target_state=P.AT_DRAIN, robot='amr_1', order_id='T3#1', attempts=1)


def params(action):
    return {p['key']: p['value'] for p in action.get('actionParameters', [])}


def robot_accepts(order):
    """로봇 쪽이 받는지: 형식 검사 + action마다 서비스 이름을 만들 수 있는지(loadId 검사)."""
    amr_vm.validate_order(order)
    for n in order['nodes']:
        for a in n['actions']:
            amr_runner.resolve_service(AMR_ACTION_MAP[a['actionType']], params(a))


def test_move_pallet_order_has_pick_and_drop_with_load_id(world):
    order = build_order(world, move(), HEADER, 7, TS)
    assert (order['orderId'], order['orderUpdateId'], order['headerId']) == ('T3#1', 0, 7)
    assert (order['version'], order['serialNumber'], order['timestamp']) == \
        ('3.0.0', 'amr_1', '2026-12-02T05:00:00.500Z')
    start, end = order['nodes']
    assert (start['nodeId'], end['nodeId']) == ('CELL_1', 'SHIP_1')
    assert [a['actionType'] for a in start['actions']] == ['pick']
    assert [a['actionType'] for a in end['actions']] == ['drop']
    for a in start['actions'] + end['actions']:
        assert params(a) == {'loadId': 'pallet_p1'} and a['blockingType'] == 'HARD'
    assert [e['sequenceId'] for e in order['edges']] == [1]
    robot_accepts(order)


def test_keep_load_order_has_pick_only_and_return_has_drop_only(world):
    """BA-24 안 2: 든 채 출하장으로 가는 order는 출하장에 동작 없음, 비운 뒤 가져가는 order는 drop만(로봇 쪽도 받음)."""
    go = replace(move(to='SHIP_2'), keep_load=True)
    order = build_order(world, go, HEADER, 1, TS)
    assert [(n['nodeId'], [a['actionType'] for a in n['actions']]) for n in order['nodes']] == [
        ('CELL_1', ['pick']), ('SHIP_2', [])]
    robot_accepts(order)

    back = Task('T4', TaskKind.MOVE_PALLET, 3, 0, pallet_id='P1', from_slot='SHIP_2', to_slot='CELL_1',
                target_state=P.STAGED, robot='amr_1', order_id='T4#1', attempts=1, attached=True)
    order = build_order(world, back, HEADER, 2, TS)
    assert [(n['nodeId'], [a['actionType'] for a in n['actions']]) for n in order['nodes']] == [
        ('CELL_1', ['drop'])]
    robot_accepts(order)


def test_pallet_without_load_id_uses_pallet_id(tmp_path):
    for name in ('agent.yaml', 'thresholds.yaml'):
        (tmp_path / name).write_text((CONFIG_DIR / name).read_text())
    (tmp_path / 'slots.yaml').write_text(slots_text().replace(', load_id: pallet_p3}', '}'))
    w = build_world(load_config(tmp_path))
    assert w.pallets['P3'].load_id == 'P3'
    order = build_order(w, move('P3', 'STORE_1', 'SHIP_2'), HEADER, 0, TS)
    assert params(order['nodes'][0]['actions'][0]) == {'loadId': 'P3'}
    robot_accepts(order)


def test_charge_and_go_to_orders(world):
    charge = Task('T9', TaskKind.CHARGE, 4, 0, to_slot='CHARGER_1', order_id='T9#1')
    order = build_order(world, charge, HEADER, 1, TS)
    assert [a['actionType'] for a in order['nodes'][0]['actions']] == ['startCharging']
    assert order['edges'] == []
    robot_accepts(order)
    park = Task('T10', TaskKind.GO_TO, 6, 0, to_slot='PARK', order_id='T10#1')
    robot_accepts(build_order(world, park, HEADER, 2, TS))


def test_bad_load_id_is_not_sent(world):
    world.pallets['P1'].load_id = 'pallet-p1'          # 로봇 쪽이 거부할 글자
    with pytest.raises(OrderBuildError):
        build_order(world, move(), HEADER, 0, TS)


def test_order_needs_order_id_and_known_slots(world):
    with pytest.raises(OrderBuildError):
        build_order(world, Task('T1', TaskKind.GO_TO, 6, 0, to_slot='PARK'), HEADER, 0, TS)
    with pytest.raises(OrderBuildError):
        build_order(world, move(to='NOWHERE'), HEADER, 0, TS)


def test_config_rejects_bad_or_duplicate_load_id(tmp_path):
    for name in ('agent.yaml', 'thresholds.yaml'):
        (tmp_path / name).write_text((CONFIG_DIR / name).read_text())
    text = slots_text()
    (tmp_path / 'slots.yaml').write_text(text.replace('load_id: pallet_p2', 'load_id: pallet_p1'))
    with pytest.raises(ConfigError, match='load_id 중복'):
        load_config(tmp_path)
    (tmp_path / 'slots.yaml').write_text(text.replace('load_id: pallet_p3', 'load_id: pallet p3'))
    with pytest.raises(ConfigError, match='영문'):
        load_config(tmp_path)


# ---- headerId·instantActions ----

def test_header_ids_count_per_topic_and_wrap():
    h = HeaderIds()
    assert [h.next('order'), h.next('order'), h.next('instantActions')] == [0, 1, 0]
    h._next['order'] = UINT32_MAX
    assert [h.next('order'), h.next('order')] == [UINT32_MAX, 0]


def test_stop_charging_instant_action():
    msg = build_stop_charging(HEADER, 4, TS, 'stop/1')
    assert (msg['headerId'], msg['serialNumber'], msg['version']) == (4, 'amr_1', '3.0.0')
    assert msg['actions'] == [{'actionId': 'stop/1', 'actionType': 'stopCharging',
                               'blockingType': 'NONE'}]


# ---- state 읽기와 작업 판정 (§5.4) ----
# 시험용 state는 로봇 쪽(담당자 A) build_state로 만들어 실제 형식과 맞는지 함께 본다.

SEC = 1_000_000_000
ACCEPT_NS, GRACE_NS = 10 * SEC, 5 * SEC
BASE = amr_vm.BaseInfo('3.0.0', 'eyetoarm', 'amr_1')


def state(order_id='', last_node='', actions=None, errors=(), loads=(), soc=0.8, charging=False,
          estop='NONE', localized=True):
    snap = {'orderId': order_id, 'orderUpdateId': 0, 'lastNodeId': last_node,
            'lastNodeSequenceId': 0, 'nodeStates': [], 'edgeStates': [], 'driving': False,
            'actionStates': [{'actionId': k, 'actionType': k.split('/')[-1], 'actionStatus': v}
                             for k, v in (actions or {}).items()],
            'errors': list(errors)}
    return amr_vm.build_state(
        0, TS, BASE, snap, loads=[{'loadId': x} for x in loads],
        power=amr_vm.power_supply(soc, charging),
        position=amr_vm.mobile_robot_position(1.0, 2.0, 0.5, 'map', localized),
        emergency_stop=estop)


@pytest.fixture
def robot_world(world):
    world.amrs['amr_1'] = AmrView('amr_1')
    set_state(world, 'P1', P.FULL_WAITING)          # 꽉 차서 빼기를 기다림(빼기 작업의 출발 상태)
    return world


def sent(world, task, now=0):
    """작업을 만들어 로봇에 보낸 상태(DISPATCHED)로."""
    world.tasks[task.task_id] = task
    task.state, task.order_id, task.robot, task.attempts = T.PENDING, '', '', 0
    tasks.assign(world, task, 'amr_1', now)
    tasks.dispatch(task, now)
    return task


def step(world, msg, now):
    apply_state(world, msg, now)
    return [(e.kind, e.reason) for e in update_tasks(world, now, ACCEPT_NS, GRACE_NS)]


def test_apply_state_fills_robot_view(robot_world):
    v = apply_state(robot_world, state('T1#1', 'PARK', soc=0.42, charging=True, estop='MANUAL',
                                       loads=['pallet_p1']), 7)
    assert (v.order_id, v.last_node_id, v.soc, v.charging, v.estop) == \
        ('T1#1', 'PARK', 42.0, True, True)
    assert (v.x, v.y, v.localized, v.last_seen_ns) == (1.0, 2.0, True, 7)
    assert v.loads == ['pallet_p1']
    assert v.connection == 'ONLINE'


def test_bad_or_unknown_state_is_rejected_without_change(robot_world):
    msg = state('T1#1')
    del msg['actionStates']
    with pytest.raises(StateError, match='actionStates'):
        apply_state(robot_world, msg, 1)
    other = state()
    other['serialNumber'] = 'amr_9'
    with pytest.raises(StateError, match='모르는 로봇'):
        apply_state(robot_world, other, 1)
    assert robot_world.amrs['amr_1'].last_seen_ns is None


def test_connection_broken_makes_robot_offline(robot_world):
    apply_state(robot_world, state(), 1)
    assert availability(robot_world, 'amr_1', 1, Params()) == Avail.IDLE
    apply_connection(robot_world, amr_vm.build_connection(0, TS, BASE, 'CONNECTION_BROKEN'), 2)
    assert availability(robot_world, 'amr_1', 2, Params()) == Avail.OFFLINE


def test_vda_error_disconnect_and_reconnect_are_reflected_in_status(robot_world):
    from central_agent.core import AgentCore

    core = AgentCore(load_config(CONFIG_DIR), robot_world)
    state_topic = 'vda5050/v3/eyetoarm/amr_1/state'
    connection_topic = 'vda5050/v3/eyetoarm/amr_1/connection'

    first = state('T3#1', 'CELL_1', soc=0.72)
    assert core.on_vda(state_topic, first, SEC) == ''

    rejected = state('T3#1', 'SHIP_1')
    del rejected['mobileRobotPosition']['x']
    problem = core.on_vda(state_topic, rejected, 2 * SEC)
    assert problem.startswith('VDA 메시지 버림: state: 형식이 틀림')
    robot = core.status(4 * SEC + 1, 0)['robots'][0]
    assert (robot['order_id'], robot['last_node_id'], robot['x'], robot['stale']) == \
        ('T3#1', 'CELL_1', 1.0, True)

    error = amr_vm.make_error('NODE_UNREACHABLE', 'WARNING', 'navigation',
                              [('orderId', 'T3#1')])
    faulted = state('T3#1', 'CELL_1', errors=[error])
    assert core.on_vda(state_topic, faulted, 5 * SEC) == ''
    robot = core.status(5 * SEC, 0)['robots'][0]
    assert robot['error_types'] == ['NODE_UNREACHABLE']
    assert robot['error_levels'] == ['WARNING']

    broken = amr_vm.build_connection(1, TS, BASE, 'CONNECTION_BROKEN')
    assert core.on_vda(connection_topic, broken, 6 * SEC) == ''
    assert core.status(6 * SEC, 0)['robots'][0]['connection'] == 'CONNECTION_BROKEN'

    recovered = state('T3#1', 'SHIP_1', soc=0.68)
    assert core.on_vda(state_topic, recovered, 7 * SEC) == ''
    robot = core.status(7 * SEC, 0)['robots'][0]
    assert (robot['connection'], robot['order_id'], robot['last_node_id'], robot['stale']) == \
        ('ONLINE', 'T3#1', 'SHIP_1', False)
    assert robot['error_types'] == robot['error_levels'] == []


def test_move_pallet_success_flow(robot_world):
    w = robot_world
    t = sent(w, move())
    pick, drop = 'T3#1/pick', 'T3#1/drop'
    assert step(w, state('T3#1', '', {pick: 'WAITING', drop: 'WAITING'}), 1) == [('RUNNING', '')]
    assert step(w, state('T3#1', 'CELL_1', {pick: 'FINISHED', drop: 'WAITING'},
                         loads=['pallet_p1']), 2) == [('ATTACHED', '')]
    assert w.pallets['P1'].on_robot == 'amr_1' and w.pallets['P1'].state == P.IN_TRANSIT
    assert step(w, state('T3#1', 'SHIP_1', {pick: 'FINISHED', drop: 'FINISHED'}), 3) == \
        [('SUCCEEDED', '')]
    assert t.state == T.SUCCEEDED and w.pallets['P1'].slot_id == 'SHIP_1'


def test_rejected_order_fails_with_robot_error(robot_world):
    w = robot_world
    t = sent(w, move())
    err = amr_vm.make_error('INVALID_ORDER_ACTION', 'WARNING', 'loadId', [('orderId', 'T3#1')])
    assert step(w, state('OLD#1', 'PARK', errors=[err]), 1) == \
        [('FAILED', 'INVALID_ORDER_ACTION')]
    assert t.state == T.FAILED and not t.attached


def test_warning_about_other_order_is_ignored(robot_world):
    sent(robot_world, move())
    t = robot_world.tasks['T3']
    err = amr_vm.make_error('OTHER_ORDER_ACTIVE', 'WARNING', 'x', [('orderId', 'T99#1')])
    assert step(robot_world, state('OLD#1', 'PARK', errors=[err]), 1) == []
    assert t.state == T.DISPATCHED


def test_pick_failed_before_attach_can_be_retried(robot_world):
    w = robot_world
    t = sent(w, move())
    err = amr_vm.make_error('ACTION_FAILED', 'CRITICAL', 'pick 실패', [('actionId', 'T3#1/pick')])
    events = step(w, state('T3#1', 'CELL_1',
                           {'T3#1/pick': 'FAILED', 'T3#1/drop': 'FAILED'}, errors=[err]), 1)
    assert events == [('RUNNING', ''), ('FAILED', 'ACTION_FAILED')]
    assert not t.attached and w.pallets['P1'].slot_id == 'CELL_1'   # 들지 않음 확인
    tasks.retry(w, t, 2)                                                 # 자동 재시도 대상(§8.2)


def test_failure_after_attach_keeps_pallet_on_robot(robot_world):
    w = robot_world
    t = sent(w, move())
    err = amr_vm.make_error('NODE_UNREACHABLE', 'CRITICAL', 'nav', [('nodeId', 'SHIP_1')])
    step(w, state('T3#1', 'CELL_1', {'T3#1/pick': 'FINISHED', 'T3#1/drop': 'WAITING'},
                  loads=['pallet_p1']), 1)
    acts = {'T3#1/pick': 'FINISHED', 'T3#1/drop': 'FAILED'}
    msg = state('T3#1', 'CELL_1', acts, errors=[err], loads=['pallet_p1'])
    events = step(w, msg, 2)
    assert events == [('FAILED', 'NODE_UNREACHABLE')]
    assert t.attached and w.pallets['P1'].on_robot == 'amr_1'


def test_go_to_drive_failure_without_actions(robot_world):
    w = robot_world
    sent(w, Task('T5', TaskKind.GO_TO, 6, 0, to_slot='PARK'))
    err = amr_vm.make_error('NODE_UNREACHABLE', 'CRITICAL', 'nav', [('nodeId', 'PARK')])
    assert step(w, state('T5#1', 'SHIP_1', errors=[err]), 1) == \
        [('RUNNING', ''), ('FAILED', 'NODE_UNREACHABLE')]


def test_go_to_success_without_actions(robot_world):
    t = sent(robot_world, Task('T5', TaskKind.GO_TO, 6, 0, to_slot='PARK'))
    assert step(robot_world, state('T5#1', 'PARK'), 1) == [('RUNNING', ''), ('SUCCEEDED', '')]
    assert robot_world.slots['PARK'].reserved_by is None and t.state == T.SUCCEEDED


def test_accept_timeout(robot_world):
    t = sent(robot_world, move(), now=0)
    assert step(robot_world, state('OLD#1', 'PARK'), ACCEPT_NS) == []
    assert step(robot_world, state('OLD#1', 'PARK'), ACCEPT_NS + 1) == \
        [('FAILED', 'ACCEPT_TIMEOUT')]
    assert t.state == T.FAILED


def test_connection_lost_while_running(robot_world):
    w = robot_world
    t = sent(w, move())
    step(w, state('T3#1', '', {'T3#1/pick': 'RUNNING', 'T3#1/drop': 'WAITING'}), SEC)
    assert update_tasks(w, SEC + GRACE_NS, ACCEPT_NS, GRACE_NS) == []      # 아직 허용 시간 안
    events = update_tasks(w, SEC + GRACE_NS + 1, ACCEPT_NS, GRACE_NS)
    assert [(e.kind, e.reason) for e in events] == [('FAILED', 'CONNECTION_LOST')]
    assert t.state == T.FAILED


# ---- #262: 형식이 틀린 state·connection 한 건에 노드가 죽지 않음 ----

def _break_refs(m):
    m['errors'] = [{'errorType': 'X', 'errorLevel': 'WARNING', 'errorReferences': ['orderId']}]


@pytest.mark.parametrize('name,breaks', [
    ('loads 원소가 문자열', lambda m: m.__setitem__('loads', ['pallet_p1'])),
    ('orderUpdateId null', lambda m: m.__setitem__('orderUpdateId', None)),
    ('mobileRobotPosition에 x 없음', lambda m: m['mobileRobotPosition'].pop('x')),
    ('errorReferences가 문자열 목록', _break_refs),
    ('serialNumber가 목록', lambda m: m.__setitem__('serialNumber', ['amr_1'])),
    ('orderId가 목록', lambda m: m.__setitem__('orderId', ['T1#1'])),
])
def test_issue_262_bad_state_is_dropped_and_view_unchanged(robot_world, name, breaks):
    import dataclasses
    from central_agent.core import AgentCore
    core = AgentCore(load_config(CONFIG_DIR), robot_world)
    apply_state(robot_world, state('T0#1', 'PARK'), 1)          # 정상 사본 하나
    before = dataclasses.asdict(robot_world.amrs['amr_1'])
    msg = state('T1#1', 'SHIP_1', {'T1#1/pick': 'FINISHED'}, loads=['pallet_p1'])
    breaks(msg)
    problem = core.on_vda('vda5050/v3/eyetoarm/amr_1/state', msg, 2)  # 예외가 밖으로 안 나감
    assert problem.startswith('VDA 메시지 버림: state: 형식이 틀림'), name
    assert dataclasses.asdict(robot_world.amrs['amr_1']) == before, name   # 일부도 안 바뀜


@pytest.mark.parametrize('value', [['ONLINE'], 7, 'SOMETHING'])
def test_issue_262_bad_connection_is_dropped(robot_world, value):
    msg = amr_vm.build_connection(0, TS, BASE, 'ONLINE')
    msg['connectionState'] = value
    with pytest.raises(StateError, match='connection'):
        apply_connection(robot_world, msg, 1)
    assert robot_world.amrs['amr_1'].connection == 'OFFLINE'
