"""상태 파일 저장·복원 시험 (E 상세설계 §9, 작업계획 12/6 persistence.py).

저장 → 새 E로 복원했을 때 등록부·세대·작업·기준이 그대로인지, 켜진 뒤 규칙(PAUSED로, 보내기 전
작업은 PENDING으로, 보낸 작업은 로봇과 맞춤)이 맞는지, 파일이 깨지거나 설정과 다를 때를 본다.
"""

import json

import pytest

from central_agent import persistence, tasks
from central_agent.config import load_config
from central_agent.core import AgentCore
from central_agent.model import AgentMode, AmrView, PalletState as P, TaskKind, TaskState as T
from central_agent.persistence import RestoreError, Store
from central_agent.registry import build_world
from test_fakes import CONFIG_DIR, SEC, Loop


def fresh_core(store=None):
    cfg = load_config(CONFIG_DIR)
    return AgentCore(cfg, build_world(cfg), store=store)


def mid_swap_loop():
    """빼기 운반(셀 → 출하장 SHIP)이 로봇 위에서 진행 중인 순간까지 돌린 메모리 루프."""
    loop = Loop()
    loop.cmd('START')
    loop.cmd('SET_MAX_COUNT', part_class='NUT', max_count=8)
    loop.run(60, until=lambda lp: any(t.to_slot.startswith('SHIP') and t.state == T.RUNNING
                                      for t in lp.world.tasks.values()))
    return loop


# ---- 저장 → 복원 ----

def test_round_trip_keeps_registry_generations_tasks_and_settings():
    loop = mid_swap_loop()
    before = loop.core.state_snapshot()
    core = fresh_core()
    note = core.restore_from(json.loads(json.dumps(before)), loop.t * SEC)   # 파일을 거친 것처럼
    w, old = core.world, loop.world
    assert '복원' in note
    assert w.agent.mode == AgentMode.PAUSED and w.agent.run_id == old.agent.run_id
    for pid, p in old.pallets.items():
        q = w.pallets[pid]
        assert (q.state, q.slot_id, q.on_robot, q.bins) == (p.state, p.slot_id, p.on_robot, p.bins)
    assert {pc: e.generation for pc, e in w.place_table.items()} == \
        {pc: e.generation for pc, e in old.place_table.items()}
    assert w.thresholds['NUT'].max_count == 8                    # 대시보드 최대 개수도 남음
    assert {t.task_id: t.state for t in w.tasks.values()} == \
        {t.task_id: t.state for t in old.tasks.values() if t.state in T.OPEN}
    assert (w.task_seq, w.last_count_seq, w.lease_seq) == (old.task_seq, old.last_count_seq,
                                                           old.lease_seq)
    assert core.status_seq > loop.core.status_seq                 # 화면이 버리지 않게
    assert persistence.dump(w)['slots'] == persistence.dump(old)['slots']


def test_drain_wait_start_survives_restart():
    """BA-24 안 2: 출하장에서 든 채 기다리기 시작한 시각이 저장·복원되어, 다시 켜도 처음부터 기다리지 않음."""
    loop = Loop()
    loop.cmd('START')
    loop.run(60, until=lambda lp: lp.world.drain_wait_since)
    since = dict(loop.world.drain_wait_since)
    assert list(since) == ['P1'] and loop.world.pallets['P1'].on_robot == 'amr_1'

    core = fresh_core()
    core.restore_from(json.loads(json.dumps(loop.core.state_snapshot())), loop.t * SEC)
    assert core.world.drain_wait_since == since
    assert core.world.pallets['P1'].on_robot == 'amr_1'


def test_battery_refused_robot_survives_restart():
    """E-29 8번: 배터리 부족으로 거절한 로봇 기록이 저장·복원되어, 다시 켜도 그 로봇에 바로 다시 주지 않음."""
    loop = Loop()
    w = loop.world
    t = tasks.new_task(w, TaskKind.MOVE_PALLET, 3, 0, pallet_id='P3', from_slot='STORE_1',
                       to_slot='SHIP_2', target_state=P.EMPTY_READY)
    t.battery_refused = 'amr_1'

    core = fresh_core()
    core.restore_from(json.loads(json.dumps(loop.core.state_snapshot())), SEC)

    assert core.world.tasks[t.task_id].battery_refused == 'amr_1'


def test_assigned_but_unsent_task_goes_back_to_pending():
    loop = Loop()
    w = loop.world
    t = tasks.new_task(w, TaskKind.MOVE_PALLET, 3, 0, pallet_id='P3', from_slot='STORE_1',
                       to_slot='SHIP_2', target_state=P.EMPTY_READY)
    tasks.assign(w, t, 'amr_1', 0)
    core = fresh_core()
    core.restore_from(loop.core.state_snapshot(), SEC)
    r = core.world.tasks[t.task_id]
    assert (r.state, r.robot) == (T.PENDING, '')
    assert core.world.slots['SHIP_2'].reserved_by is None


def test_lost_arm_recovery_reply_goes_to_user():
    core = fresh_core()
    core.world.arm_recovery_pending = '1/5'
    data = core.state_snapshot()
    again = fresh_core()
    again.restore_from(data, SEC)
    assert again.world.arm_recovery_pending == '' and '1/5' in again.world.arm_recovery_tried


# ---- 켜진 뒤 로봇과 맞추기 ----

def restarted_mid_swap():
    loop = mid_swap_loop()
    loop.restart_agent()
    return loop, next(t for t in loop.world.tasks.values() if t.to_slot.startswith('SHIP'))


def test_robot_still_has_the_order_so_task_continues():
    loop, t = restarted_mid_swap()
    assert loop.cmd('RESUME')['accepted']
    loop.run(1)
    assert any('KEPT' in e for e in loop.events)
    loop.run(20, until=lambda lp: lp.world.tasks[t.task_id].state == T.SUCCEEDED)
    assert loop.world.tasks[t.task_id].state == T.SUCCEEDED


def test_robot_without_the_order_means_user_decides():
    loop, t = restarted_mid_swap()
    loop.amr.order_id, loop.amr._plan = 'OTHER#1', []          # 로봇이 그 order를 모름
    loop.run(2)
    r = loop.world.tasks[t.task_id]
    assert (r.state, r.fail_reason) == (T.BLOCKED, persistence.MISMATCH)


def test_robot_silent_after_restart_is_connection_lost():
    loop, t = restarted_mid_swap()
    loop.amr_alive = False
    loop.run(3)
    assert loop.world.tasks[t.task_id].state == T.RUNNING        # 허용 시간(5 s) 안
    loop.run(4)
    r = loop.world.tasks[t.task_id]
    assert (r.state, r.fail_reason) == (T.BLOCKED, 'CONNECTION_LOST')


# ---- 파일 ----

def test_store_writes_atomically_and_only_on_change(tmp_path):
    store = Store(tmp_path / 'sub' / 'state.json')
    assert store.load() is None
    assert store.write({'a': 1}) and not store.write({'a': 1}) and store.write({'a': 2})
    assert json.loads(store.path.read_text()) == {'a': 2}
    assert [x.name for x in store.path.parent.iterdir()] == ['state.json']   # 임시 파일 없음


def test_corrupt_file_is_moved_aside(tmp_path):
    store = Store(tmp_path / 'state.json')
    store.path.write_text('{"version": 1, "agent": {')
    with pytest.raises(RestoreError, match='깨짐'):
        store.load()
    assert not store.path.exists()
    assert [x.name.startswith('state.json.bad-') for x in tmp_path.iterdir()] == [True]


def test_config_mismatch_starts_fresh_and_moves_file(tmp_path):
    store = Store(tmp_path / 'state.json')
    core = fresh_core(store)
    core.world.agent.mode = AgentMode.RUNNING
    data = core.state_snapshot()
    data['pallets']['P9'] = data['pallets']['P1']               # 설정에 없는 파레트
    store.write(data)
    again = fresh_core(Store(tmp_path / 'state.json'))
    note = again.restore(SEC)
    assert '복원 안 함' in note and '파레트' in note
    assert again.world.agent.mode == AgentMode.OFF and isinstance(
        again.world.amrs['amr_1'], AmrView)
    assert any(x.name.startswith('state.json.bad-') for x in tmp_path.iterdir())


def test_old_one_bin_state_file_starts_fresh(tmp_path):
    # 판 1(파레트 하나에 상자 하나) 상태 파일은 읽지 않고 옮겨 둔 뒤 새로 시작(12/2 팀 회의 모델 변경)
    store = Store(tmp_path / 'state.json')
    data = fresh_core().state_snapshot()
    data['version'] = 1
    store.write(data)
    again = fresh_core(Store(tmp_path / 'state.json'))
    assert '판이 다름' in again.restore(SEC)
    assert any(x.name.startswith('state.json.bad-') for x in tmp_path.iterdir())


def test_bins_other_than_config_start_fresh():
    data = fresh_core().state_snapshot()
    data['pallets']['P1']['bins'].pop('BOLT_B')
    assert '상자 종류가 설정과 다름' in fresh_core().restore_from(data, SEC)


def test_core_saves_after_tick_and_command(tmp_path):
    store = Store(tmp_path / 'state.json')
    core = fresh_core(store)
    core.on_command({'request_id': 'r', 'command': 'START'}, SEC, 0.0)
    assert json.loads(store.path.read_text())['agent']['mode'] == AgentMode.RUNNING
    core.on_command({'request_id': 'm', 'command': 'SET_MAX_COUNT', 'part_class': 'BOLT_B',
                     'max_count': 6}, SEC, 0.0)
    saved = json.loads(store.path.read_text())
    assert saved['thresholds']['BOLT_B']['max_count'] == 6
    again = fresh_core(Store(tmp_path / 'state.json'))
    assert '운전 PAUSED' in again.restore(2 * SEC)
