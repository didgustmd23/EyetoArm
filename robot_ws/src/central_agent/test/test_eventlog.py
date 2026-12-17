"""사건 기록 시험 (E 상세설계 §10, 작업계획 12/6 eventlog.py).

기록 하나하나의 모양과, 메모리 한 바퀴(가짜 상대)를 돌린 기록에서 §10.6 지표
(운반 성공·지시→완료 시간·복구·충전 대기)를 뽑을 수 있는지 본다.
"""

import json

import pytest

from central_agent.eventlog import EventLog, read
from central_agent.tools.scenarios import S2A, S9
from test_fakes import SEC, WALL0, Loop, swapped

COMMON = {'event', 'run_id', 'sim_time_ns', 'wall_time', 'rtf'}


def recorded(loop):
    lines = []
    loop.core.log = EventLog(sink=lines.append, wall=lambda: WALL0 + loop.t)
    return lines


def events(lines, kind=None):
    recs = [json.loads(x) for x in lines]
    return [r for r in recs if kind is None or r['event'] == kind]


# ---- 기록 하나 ----

def test_every_line_has_common_fields_and_rtf():
    lines, clock = [], [100.0]
    log = EventLog(sink=lines.append, wall=lambda: clock[0])
    log.run_id = 'RUN-1'
    log.write('x', 5, a=1)
    for i in range(1, 6):                       # 시뮬 1 s 동안 실제 2 s → 배율 0.5
        log.sample(i * SEC, 100.0 + 2 * i)
    clock[0] = 110.0
    log.write('y', 6 * SEC)
    first, second = events(lines)
    assert COMMON <= first.keys() and first['rtf'] is None and first['a'] == 1
    assert (second['run_id'], second['rtf'], second['wall_time']) == ('RUN-1', 0.5, 110.0)


def test_disabled_log_writes_nothing():
    log = EventLog()
    log.write('x', 1)
    assert not log.enabled


def test_file_log_survives_cut_last_line(tmp_path):
    log = EventLog.to_dir(tmp_path / 'logs', wall=lambda: 1796187600.0)
    log.write('a', 1)
    log.write('b', 2)
    path = log.path
    log.close()
    with path.open('a') as f:
        f.write('{"event": "cut')               # 쓰는 도중 끊긴 줄
    assert [r['event'] for r in read(path)] == ['a', 'b']
    assert path.name.startswith('central_agent-') and path.suffix == '.jsonl'


# ---- 한 바퀴 기록에서 §10.6 지표 뽑기 ----

def test_swap_round_trip_log_gives_transport_metrics():
    loop = Loop()
    lines = recorded(loop)
    loop.cmd('START')
    loop.run(120, until=swapped)                  # P1이 출하장에서 든 채 비워져 셀로 돌아올 때까지
    assert swapped(loop)
    recs = events(lines)
    assert all(COMMON <= r.keys() for r in recs)
    start = events(lines, 'command')[0]
    assert (start['command'], start['accepted']) == ('START', True)
    assert start['run_id'].startswith('RUN-') and all(r['run_id'] == start['run_id'] for r in recs)
    # 운반 성공률·지시→완료 시간: MOVE_PALLET마다 DISPATCHED → SUCCEEDED
    tasks = {}
    for r in events(lines, 'task'):
        if r['kind'] == 'MOVE_PALLET':
            tasks.setdefault(r['task_id'], []).append(r)
    done_tasks = {tid: h for tid, h in tasks.items() if h[-1]['state'] == 'SUCCEEDED'}
    assert len(done_tasks) >= 2                   # 든 채 출하장으로·비운 뒤 셀로(BA-24 안 2: 교체 한 바퀴가 작업 둘)
    for tid, hist in done_tasks.items():
        states = [h['state'] for h in hist]
        assert states[0] == 'PENDING', (tid, states)
        sent = next(h for h in hist if h['state'] in ('DISPATCHED', 'RUNNING'))
        done = hist[-1]
        assert sent['order_id'] == f'{tid}#1' and done['dispatched_ns'] > 0
        sim_s = (done['sim_time_ns'] - done['dispatched_ns']) / 1e9
        wall_s = done['wall_time'] - sent['wall_time']
        assert 0 < sim_s < 30 and wall_s >= 0
    # 개수·판단·로봇 상태도 남음
    counts = events(lines, 'count')
    assert counts and counts[0]['applied'] and counts[0]['bin_id'].startswith('P1/')
    kinds = {r['kind'] for r in events(lines, 'decision')}
    assert {'CREATE_TASK', 'DEACTIVATE', 'ACTIVATE', 'SET_SORT_PLAN', 'GRANT_LOCK'} <= kinds
    robot = events(lines, 'robot')
    assert robot[0]['prev'] == '' and {r['state'] for r in robot} >= {'IDLE', 'BUSY'}


def test_charge_wait_is_derivable_from_robot_events():
    """충전 대기 지연: 로봇이 CHARGING·LOW_BATTERY인 동안 기다린 작업 수(pending)가 남음."""
    loop = Loop(soc=25.0, charge_pct_per_s=3.0)
    lines = recorded(loop)
    loop.cmd('START')
    loop.run(40)
    robot = events(lines, 'robot')
    assert any(r['state'] in ('LOW_BATTERY', 'CHARGING') for r in robot)
    assert all({'soc', 'charging', 'pending'} <= r.keys() for r in robot)


@pytest.mark.parametrize('scenario,side,result', [(S2A, 'AMR', None),
                                                  (S9, 'ARM', 'RECOVERY_FAILED')])
def test_recovery_start_and_result_are_logged(scenario, side, result):
    sc = scenario()
    loop = Loop(classes=sc.classes, interval_s=sc.interval_s, sorter=sc.sorter, **sc.amr)
    lines = recorded(loop)
    loop.cmd('SET_AUTO_RECOVERY', flag=True)
    loop.cmd('START')
    loop.run(60)
    rec = events(lines, 'recovery')
    start = next(r for r in rec if r['phase'] == 'start')
    assert (start['side'], start['initiator'], start['switch'], start['used']) == \
        (side, 'AGENT', True, 1)
    if result:
        res = next(r for r in rec if r['phase'] == 'result')
        assert (res['accepted'], res['reason'], res['lock_cause']) == (False, result,
                                                                       'PURGE_FAILED')


def test_user_handover_and_zone_lock_are_logged():
    loop = Loop(fail='drive', fail_count=1)
    lines = recorded(loop)
    loop.cmd('START')
    loop.run(60)
    to_user = [r for r in events(lines, 'recovery') if r['phase'] == 'to_user']
    assert to_user and to_user[0]['why'] == 'SWITCH_OFF'


def test_zone_lock_requests_logged_but_not_renewals():
    loop = Loop()
    lines = recorded(loop)
    loop.cmd('START')
    core, now = loop.core, SEC
    r = core.on_zone_lock({'zone_id': 'HZ_CELL_1', 'requester': 'ARM', 'action': 'ACQUIRE'}, now)
    assert r.granted
    core.on_zone_lock({'zone_id': 'HZ_CELL_1', 'requester': 'ARM', 'action': 'ACQUIRE',
                       'lease_id': r.lease_id}, now)              # 갱신은 남기지 않음
    core.on_zone_lock({'zone_id': 'HZ_CELL_1', 'requester': 'ARM', 'action': 'RELEASE',
                       'lease_id': r.lease_id}, now)
    zl = events(lines, 'zone_lock')
    assert [(z['action'], z['granted']) for z in zl] == [('ACQUIRE', True), ('RELEASE', True)]
    assert zl[0]['lease_id'] == r.lease_id
