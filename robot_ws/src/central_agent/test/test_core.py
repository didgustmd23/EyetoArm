"""노드 핵심(core.py) 시험: 화면 명령, VDA·C 입력, tick 출력, 상태 스냅샷 (작업계획 12/5)."""

import datetime as dt
import json
import re
import sys
from pathlib import Path

import pytest

from central_agent.config import load_config
from central_agent.core import AgentCore
from central_agent.model import AgentMode as M, AmrView, TaskKind, TaskState as T
from central_agent.registry import build_world
from central_agent import tasks

PKG = Path(__file__).resolve().parent.parent
CONFIG_DIR = PKG / 'config'
EXAMPLES = PKG.parents[2] / 'docs' / 'protocol' / 'examples' / 'agent_status'
SEC = 1_000_000_000
WALL = 1796187600.0

_AMR_SRC = PKG.parent / 'eyetoarm_amr'
if _AMR_SRC.is_dir():
    sys.path.insert(0, str(_AMR_SRC))
amr_vm = pytest.importorskip('eyetoarm_amr.vda_messages')
BASE = amr_vm.BaseInfo('3.0.0', 'eyetoarm', 'amr_1')
ORDER_TOPIC = 'vda5050/v3/eyetoarm/amr_1/order'


@pytest.fixture
def core():
    cfg = load_config(CONFIG_DIR)
    world = build_world(cfg)
    world.amrs['amr_1'] = AmrView('amr_1')
    return AgentCore(cfg, world)


def cmd(core, command, now=0, **kw):
    return core.on_command({'request_id': kw.pop('rid', ''), 'command': command, **kw}, now, WALL)


def robot_state(order_id='', last_node='PARK', actions=None, loads=(), soc=0.9,
                charging=False):
    snap = {'orderId': order_id, 'orderUpdateId': 0, 'lastNodeId': last_node,
            'lastNodeSequenceId': 0, 'nodeStates': [], 'edgeStates': [], 'driving': False,
            'actionStates': [{'actionId': k, 'actionType': k.split('/')[-1], 'actionStatus': v}
                             for k, v in (actions or {}).items()], 'errors': []}
    return amr_vm.build_state(0, '2026-12-02T00:00:00.000Z', BASE, snap,
                              loads=[{'loadId': x} for x in loads],
                              power=amr_vm.power_supply(soc, charging),
                              position=amr_vm.mobile_robot_position(0.0, -3.0, 0.0, 'map', True))


def alive(core, now, **state_kw):
    """분류 팔 조회·로봇 state가 막 들어온 것처럼."""
    core.on_get_run({'active': True, 'locked': False}, now)
    assert core.on_vda('vda5050/v3/eyetoarm/amr_1/state', robot_state(**state_kw), now) == ''


def count(core, pallet_id, n, seq, pc='BOLT_A'):
    b = core.world.pallets[pallet_id].bins[pc]
    return core.on_bin_count({'bin_id': b.bin_id, 'part_class': pc, 'count': n,
                              'seq': seq, 'place_table_generation':
                              core.world.place_table[pc].generation, 'run_epoch': 1})


# ---- 화면 명령 (EC-01) ----

def test_mode_commands_and_bad_state(core):
    r = cmd(core, 'START', rid='a')
    assert (r['accepted'], r['mode']) == (True, M.RUNNING)
    assert r['run_id'] == 'RUN-' + dt.datetime.fromtimestamp(WALL).strftime('%Y%m%d-%H%M%S')
    assert cmd(core, 'START')['reason'] == 'BAD_STATE'
    assert cmd(core, 'PAUSE')['mode'] == M.PAUSED
    assert cmd(core, 'PAUSE')['reason'] == 'BAD_STATE'
    assert cmd(core, 'RESUME')['mode'] == M.RUNNING
    assert cmd(core, 'STOP')['mode'] == M.STOPPING
    assert cmd(core, 'NOPE')['reason'] == 'BAD_COMMAND'
    assert core.on_command('not json object', 0, WALL)['reason'] == 'BAD_COMMAND'


def test_same_request_id_runs_once(core):
    first = cmd(core, 'START', rid='gui-1')
    cmd(core, 'STOP')
    again = cmd(core, 'START', rid='gui-1')           # 다시 보냄: 실행하지 않고 처음 응답
    assert again == first and core.world.agent.mode == M.STOPPING


def test_set_max_count_and_auto_recovery(core):
    assert cmd(core, 'SET_MAX_COUNT', part_class='BOLT_A', max_count=8)['accepted']
    assert core.world.thresholds['BOLT_A'].max_count == 8
    assert cmd(core, 'SET_MAX_COUNT', part_class='BOLT_A', max_count=0)['reason'] == 'BAD_VALUE'
    assert cmd(core, 'SET_MAX_COUNT', part_class='SCREW',
               max_count=5)['reason'] == 'UNKNOWN_PART_CLASS'
    assert cmd(core, 'SET_MAX_COUNT', part_class='NUT',
               max_count='5')['reason'] == 'BAD_COMMAND'
    assert cmd(core, 'SET_AUTO_RECOVERY', flag=True)['accepted'] and core.world.agent.auto_recovery
    assert cmd(core, 'SET_AUTO_RECOVERY', flag='yes')['reason'] == 'BAD_COMMAND'


def test_empty_bin_resets_fixed_nut_bin(core):
    # N3·안건 #21: 너트 상자는 옮기지 않음 → 사람이 비운 뒤 EMPTY_BIN으로 0부터(세대 +1)
    cmd(core, 'START')
    alive(core, SEC)
    count(core, 'PN', 10, 1, pc='NUT')
    core.tick(2 * SEC, WALL + 2)
    pn = core.world.pallets['PN']
    assert pn.state == 'FULL_WAITING' and not core.world.place_table['NUT'].active
    assert cmd(core, 'EMPTY_BIN', part_class='BOLT_A')['reason'] == 'NOT_FIXED_BIN'
    assert cmd(core, 'EMPTY_BIN', part_class='SCREW')['reason'] == 'UNKNOWN_PART_CLASS'
    assert cmd(core, 'EMPTY_BIN', part_class='NUT')['accepted']
    e = core.world.place_table['NUT']
    assert (pn.state, pn.bins['NUT'].count, e.active, e.generation) == ('ACTIVE', 0, True, 3)
    assert count(core, 'PN', 1, 2, pc='NUT').applied


def test_retry_and_cancel_blocked_tasks(core):
    w = core.world
    a = tasks.new_task(w, TaskKind.GO_TO, 6, 0, to_slot='PARK', state=T.BLOCKED)
    b = tasks.new_task(w, TaskKind.GO_TO, 6, 0, to_slot='PARK', state=T.BLOCKED)
    assert cmd(core, 'RETRY', task_id=a.task_id)['accepted'] and a.state == T.PENDING
    assert cmd(core, 'CANCEL', task_id=b.task_id)['accepted'] and b.state == T.CANCELED
    assert cmd(core, 'RETRY', task_id=b.task_id)['reason'] == 'BAD_STATE'
    assert cmd(core, 'RETRY', task_id='T99')['reason'] == 'UNKNOWN_TASK'


# ---- 입력 ----

def test_bad_vda_message_is_logged_not_applied(core):
    assert 'actionStates' in core.on_vda('vda5050/v3/eyetoarm/amr_1/state',
                                         {'serialNumber': 'amr_1'}, 1)
    assert core.world.amrs['amr_1'].last_seen_ns is None


def test_zone_lock_service(core):
    r = core.on_zone_lock({'zone_id': 'HZ_CELL_1', 'requester': 'ARM', 'action': 'ACQUIRE'}, SEC)
    assert r.reason == 'AGENT_OFF'                    # 물류 연동이 꺼져 있으면 허가 안 함
    cmd(core, 'START')
    r = core.on_zone_lock({'zone_id': 'HZ_CELL_1', 'requester': 'ARM', 'action': 'ACQUIRE'}, SEC)
    assert r.granted
    r2 = core.on_zone_lock({'zone_id': 'HZ_CELL_1', 'requester': 'ARM', 'action': 'RELEASE',
                            'lease_id': r.lease_id}, SEC)
    assert r2.granted and core.world.zone_locks['HZ_CELL_1'].holder == 'NONE'


# ---- tick: 꽉 참 → 대기 파레트로 넘김 → 빼기 order → state로 성공 ----

def test_full_bin_switches_to_standby_and_valid_order_then_succeeds(core):
    cmd(core, 'START')
    now = SEC
    alive(core, now)
    assert count(core, 'P1', 10, 1).applied
    sent, plans = [], []
    for i in range(1, 6):
        now = (1 + i) * SEC
        alive(core, now)
        out = core.tick(now, WALL + i)
        sent += [m for t, m in out.mqtt if t == ORDER_TOPIC]
        plans += out.sort_plan
    assert plans == []                                # 셀의 대기 파레트가 있어 HOLD 없음(§12.3)
    assert core.world.place_table['BOLT_B'].pallet_id == 'P2'
    first = sent[0]
    assert [n['nodeId'] for n in first['nodes']] == ['CELL_1', 'SHIP_2']
    amr_vm.validate_order(first)                      # 로봇 쪽 형식 검사 통과
    oid = first['orderId']
    task = core.world.tasks[oid.split('#')[0]]
    assert task.state == T.DISPATCHED and first['headerId'] == 0
    nodes = [n['nodeId'] for n in first['nodes']]
    acts = {a['actionId']: 'FINISHED' for n in first['nodes'] for a in n['actions']}
    now += SEC
    alive(core, now, order_id=oid, last_node=nodes[-1], actions=acts)
    out = core.tick(now, WALL + 10)
    assert task.state == T.SUCCEEDED
    assert any(f'작업 {task.task_id} SUCCEEDED' in e for e in out.events)


def test_no_standby_pallet_sends_hold_for_both_bolt_classes(core):
    # 셀에 대기 파레트가 없을 때 차면 볼트 A·B 두 종류 모두 HOLD(그 뒤 세대), 너트는 그대로
    cmd(core, 'START')
    alive(core, SEC)
    count(core, 'P1', 10, 1)
    alive(core, 2 * SEC)
    core.tick(2 * SEC, WALL + 2)                      # P1 → P2로 넘김(세대 3)
    count(core, 'P2', 10, 2, pc='BOLT_B')
    alive(core, 3 * SEC)
    plans = core.tick(3 * SEC, WALL + 3).sort_plan     # CELL_1은 아직 비어 있음
    assert sorted((p['part_class'], p['action'], p['place_table_generation']) for p in plans) \
        == [('BOLT_A', 'HOLD', 4), ('BOLT_B', 'HOLD', 4)]


def test_order_build_error_fails_task(core):
    cmd(core, 'START')
    core.world.pallets['P1'].load_id = 'bad id'       # 빼기 대상 파레트
    alive(core, SEC)
    count(core, 'P1', 10, 1)                          # 꽉 참 → P1을 출하장으로
    events = []
    for i in range(2, 5):
        alive(core, i * SEC)
        events += core.tick(i * SEC, WALL + i).events
    t = next(t for t in core.world.tasks.values() if t.pallet_id == 'P1')
    assert t.fail_reason == 'ORDER_BUILD_ERROR' and t.state in (T.FAILED, T.BLOCKED)
    assert any('order 못 만듦' in e for e in events)


def test_stop_charging_is_not_resent_every_tick(core):
    cmd(core, 'START')
    core.world.amr_low['amr_1'] = True
    count(core, 'P1', 10, 1)
    topics = []
    for i in range(1, 7):                            # 로봇이 아직 충전 중이라고 계속 알림
        alive(core, i * SEC, soc=0.45, charging=True, last_node='CHARGER_1')
        topics += [t for t, _ in core.tick(i * SEC, WALL + i).mqtt]
    stops = [t for t in topics if t.endswith('/instantActions')]
    assert len(stops) == 2                            # t=2 s에 보내고, 3 s 뒤(t=5 s)에 다시


# ---- 상태 스냅샷 (#244 예시와 같은 모양) ----

def same_shape(a, b, where='status'):
    """키·값 형이 같은지. 빈 목록은 어떤 목록과도 같다고 본다."""
    if isinstance(a, dict) and isinstance(b, dict):
        assert a.keys() == b.keys(), where
        for k in a:
            same_shape(a[k], b[k], f'{where}.{k}')
    elif isinstance(a, list) and isinstance(b, list):
        if a and b:
            same_shape(a[0], b[0], f'{where}[0]')
    else:
        assert type(a) is type(b), where


def test_status_snapshot_matches_published_example(core):
    cmd(core, 'START')
    alive(core, SEC)
    count(core, 'P1', 10, 1)
    for i in range(2, 5):
        alive(core, i * SEC)
        core.tick(i * SEC, WALL + i)
    snap = core.status(5 * SEC, int((WALL + 5) * 1e9))
    example = json.loads((EXAMPLES / 'status_running.json').read_text())
    same_shape(snap, example)
    assert snap['status_seq'] == 1 and core.status(5 * SEC, 0)['status_seq'] == 2
    json.dumps(snap)                                  # JSON으로 보낼 수 있음


# ---- #263: 문자열이 아닌 request_id·task_id 등은 BAD_COMMAND(노드가 죽지 않음) ----

@pytest.mark.parametrize('msg', [
    {'request_id': ['a'], 'command': 'START'},
    {'request_id': 'r2', 'command': 'RETRY', 'task_id': ['T1']},
    {'request_id': {'x': 1}, 'command': 'PAUSE'},
    {'request_id': 'r3', 'command': ['START']},
    {'request_id': 'r4', 'command': 'SET_MAX_COUNT', 'part_class': ['NUT'], 'max_count': 5},
    {'request_id': 'r5', 'command': 'START', 'requester': 7},
])
def test_issue_263_non_string_fields_are_bad_command(core, msg):
    reply = core.on_command(msg, 0, WALL)                 # 예외가 밖으로 안 나감
    assert (reply['accepted'], reply['reason']) == (False, 'BAD_COMMAND')
    assert core.world.agent.mode == M.OFF
    json.dumps(reply)                                     # 응답은 그대로 보낼 수 있음


def test_issue_263_bad_request_is_not_remembered(core):
    bad = core.on_command({'request_id': 'r2', 'command': 'START', 'requester': ['GUI']},
                          0, WALL)
    assert bad['reason'] == 'BAD_COMMAND'
    good = core.on_command({'request_id': 'r2', 'command': 'START'}, 0, WALL)   # 고쳐 다시 보냄
    assert good['accepted'] and core.world.agent.mode == M.RUNNING


# ---- #265: MQTT로 실제로 못 보낸 order·stopCharging을 잃지 않음 ----

class FakeClient:
    def __init__(self, connected=True, rc=0):
        self.connected, self.rc, self.sent = connected, rc, []

    def is_connected(self):
        return self.connected

    def publish(self, topic, text, qos=0, retain=False):
        self.sent.append((topic, json.loads(text), qos, retain))
        return type('Info', (), {'rc': self.rc})()


def test_issue_265_publish_reports_not_sent():
    from central_agent.mqtt_send import publish
    assert publish(None, 't', {}) is False                        # paho 없음 → 보내지 않음
    off = FakeClient(connected=False)
    assert publish(off, 't', {'a': 1}) is False and off.sent == []
    assert publish(FakeClient(rc=4), 't', {'a': 1}) is False      # MQTT_ERR_NO_CONN
    ok = FakeClient()
    assert publish(ok, 't', {'a': 1}, qos=1) is True and ok.sent == [('t', {'a': 1}, 1, False)]


def _first_order(core):
    cmd(core, 'START')
    alive(core, SEC)
    count(core, 'P1', 10, 1)
    for i in range(2, 8):
        alive(core, i * SEC)
        orders = [m for t, m in core.tick(i * SEC, WALL + i).mqtt if t == ORDER_TOPIC]
        if orders:
            return i, orders[0]
    raise AssertionError('order가 나오지 않음')


def test_issue_265_unsent_order_goes_back_and_is_resent_with_same_order_id(core):
    i, order = _first_order(core)
    task = core.world.tasks[order['orderId'].split('#')[0]]
    reserved = core.world.slots[task.to_slot].reserved_by
    note = core.on_unsent(ORDER_TOPIC, order, i * SEC)            # 연결이 없어 못 보냄
    assert '다시 보냄' in note
    assert task.state in (T.ASSIGNED, T.WAIT_LOCK) and (task.attempts, task.order_id) == (0, '')
    assert core.world.slots[task.to_slot].reserved_by == reserved == task.task_id
    alive(core, (i + 1) * SEC)
    again = [m for t, m in core.tick((i + 1) * SEC, WALL + i + 1).mqtt if t == ORDER_TOPIC]
    assert [m['orderId'] for m in again] == [order['orderId']]  # 같은 orderId로 다시
    assert again[0]['headerId'] == order['headerId'] + 1
    assert task.state == T.DISPATCHED and task.attempts == 1
    assert core.world.agent.auto_recovery_used == 0 and not task.fail_reason


def test_issue_265_lost_order_after_reconnect_swap_finishes_without_user():
    """이슈 재현을 메모리 루프로: 첫 order가 연결 없음으로 사라짐 → 다음 tick 다시 → 교체 끝까지."""
    from test_fakes import Loop, swapped
    loop = Loop()
    loop.cmd('START')
    dropped = []
    real_on_order = loop.amr.on_order

    def flaky(msg):                                    # 첫 order만 「연결 없음」으로 못 보냄
        if not dropped:
            dropped.append(msg['orderId'])
            loop.core.on_unsent(ORDER_TOPIC, msg, loop.t * SEC)
            return
        real_on_order(msg)
    loop.amr.on_order = flaky
    loop.run(150, until=swapped)                       # 든 채 출하장 → 비운 뒤 셀로(BA-24 안 2)
    assert dropped and swapped(loop)
    assert not [t for t in loop.world.tasks.values() if t.state == T.BLOCKED]
    assert all(t.attempts == 1 for t in loop.world.tasks.values() if t.state == T.SUCCEEDED)


def test_issue_265_unsent_stop_charging_is_resent_next_tick(core):
    cmd(core, 'START')
    core.world.amr_low['amr_1'] = True
    count(core, 'P1', 10, 1)
    sent = []
    for i in range(1, 5):
        alive(core, i * SEC, soc=0.45, charging=True, last_node='CHARGER_1')
        for t, m in core.tick(i * SEC, WALL + i).mqtt:
            if t.endswith('/instantActions'):
                sent.append(i)
                core.on_unsent(t, m, i * SEC)                  # 연결이 없어 못 보냄
    assert sent == [2, 3, 4]                                   # 3 s 막음 없이 다음 tick에 다시


# ---- #269: 다시 켜도(상태 파일 없이) run_id가 겹치지 않음 ----

def _start(core, wall):
    core._n = getattr(core, '_n', 0) + 1                  # 요청마다 새 request_id
    return core.on_command({'request_id': f'start-{core._n}', 'command': 'START'}, 0,
                           wall)['run_id']


def test_issue_269_restart_without_state_gives_new_run_id():
    cfg = load_config(CONFIG_DIR)
    first = _start(AgentCore(cfg, build_world(cfg)), WALL)
    again = _start(AgentCore(cfg, build_world(cfg)), WALL + 3600)      # 같은 날 다시 켬
    assert first != again
    assert all(re.fullmatch(r'RUN-\d{8}-\d{6}', x) for x in (first, again))


def test_issue_269_same_second_starts_get_suffix(core):
    ids = []
    for _ in range(3):
        ids.append(_start(core, WALL))
        cmd(core, 'STOP')
        core.world.agent.mode = M.OFF
    assert ids[1:] == [ids[0] + '-2', ids[0] + '-3'] and len(set(ids)) == 3


def test_issue_269_restored_core_continues_after_last_run_id():
    cfg = load_config(CONFIG_DIR)
    a = AgentCore(cfg, build_world(cfg))
    first = _start(a, WALL)
    b = AgentCore(cfg, build_world(cfg))
    b.restore_from(a.state_snapshot(), SEC)
    b.world.agent.mode = M.OFF
    assert _start(b, WALL) == first + '-2'                            # 같은 초여도 겹치지 않음
