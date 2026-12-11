"""복구 판단 시험 (E 상세설계 §8, 작업계획 12/6 recovery.py).

이동 로봇: 주행·동작 실패는 자동 재시도 3회(든 뒤 실패도, 같은 로봇에 drop만), 나머지는 사용자.
분류 팔: 스위치·C 판정·잠금당 1회·실행 전체 상한·교대 구역에 로봇 없음일 때만 ~/recover_run 1회.
"""

import pytest

from central_agent import recovery, tasks
from central_agent.config import load_config
from central_agent.core import AgentCore
from central_agent.model import AgentMode, Holder, Priority, TaskKind, TaskState as T
from central_agent.planner import D, apply, decide
from central_agent.registry import build_world
from test_planner import CONFIG_DIR, PRM, SEC, Sim


def failed_task(sim, reason='ACTION_FAILED', attach=False, attempts_before=0):
    """빈 파레트 P3을 출하장 SHIP_2로 옮기는 작업(구역 밖)을 로봇에 보내 실패시킨다
    (attempts_before번 이미 실패)."""
    w = sim.world
    t = tasks.new_task(w, TaskKind.MOVE_PALLET, Priority.RETURN_EMPTY, sim.now, pallet_id='P3',
                       from_slot='STORE_1', to_slot='SHIP_2', target_state='EMPTY_READY')
    for _ in range(attempts_before + 1):
        tasks.assign(w, t, 'amr_1', sim.now)
        tasks.dispatch(t, sim.now)
        tasks.mark_running(t, sim.now)
        if attach:
            tasks.mark_attached(w, t)
        tasks.fail(w, t, sim.now, reason)
        if t.attempts <= attempts_before:
            tasks.retry(w, t, sim.now)
    return t


def decisions(sim):
    sim.world.amrs['amr_1'].last_seen_ns = sim.now
    sim.world.arm.last_seen_ns = sim.now
    return decide(sim.world, sim.now, PRM)


def one(ds, task_id):
    return next(d for d in ds if d.task_id == task_id and d.kind in (D.AUTO_RETRY, D.BLOCK_TASK))


@pytest.fixture
def sim():
    s = Sim()
    s.world.agent.auto_recovery = True
    return s


# ---- 이동 로봇 (§8.2) ----

@pytest.mark.parametrize('reason', ['ACTION_FAILED', 'NODE_UNREACHABLE'])
def test_failure_before_attach_is_retried(sim, reason):
    t = failed_task(sim, reason)
    ds = decisions(sim)
    assert one(ds, t.task_id).kind == D.AUTO_RETRY
    apply(sim.world, ds, sim.now, PRM)
    assert t.state == T.PENDING and sim.world.agent.auto_recovery_used == 1


@pytest.mark.parametrize('setup,why', [
    (dict(reason='CONNECTION_LOST'), recovery.USER_REASON),
    (dict(reason='ACCEPT_TIMEOUT'), recovery.USER_REASON),
    (dict(reason='INVALID_ORDER_ACTION'), recovery.USER_REASON),
    (dict(attempts_before=3), recovery.USER_SECOND),             # 재시도 3회를 다 씀
])
def test_user_only_failures(sim, setup, why):
    t = failed_task(sim, **setup)
    d = one(decisions(sim), t.task_id)
    assert (d.kind, d.note, d.value) == (D.BLOCK_TASK, why, t.fail_reason)


def test_third_retry_is_allowed(sim):
    t = failed_task(sim, attempts_before=2)                      # 첫 시도 + 재시도 2회 실패
    assert one(decisions(sim), t.task_id).kind == D.AUTO_RETRY


def test_failure_after_attach_is_retried_on_same_robot_with_drop_only(sim):
    """2026-12-11: 든 채 주행 실패 → 자동 재시도, 파레트를 든 그 로봇에 도착 자리 drop만 보냄."""
    from central_agent import vda
    from test_vda import HEADER
    t = failed_task(sim, 'NODE_UNREACHABLE', attach=True)
    ds = decisions(sim)
    assert one(ds, t.task_id).kind == D.AUTO_RETRY
    apply(sim.world, ds, sim.now, PRM)
    assert (t.state, t.robot, t.attached) == (T.PENDING, 'amr_1', True)
    assign = [d for d in decisions(sim) if d.kind == D.ASSIGN and d.task_id == t.task_id]
    assert [d.serial for d in assign] == ['amr_1']
    apply(sim.world, assign, sim.now, PRM)
    tasks.dispatch(t, sim.now)
    order = vda.build_order(sim.world, t, HEADER, 1, 'ts')
    assert [n['nodeId'] for n in order['nodes']] == ['SHIP_2'] and order['edges'] == []
    assert [a['actionType'] for a in order['nodes'][0]['actions']] == ['drop']


def test_switch_off_goes_to_user(sim):
    sim.world.agent.auto_recovery = False
    t = failed_task(sim)
    assert one(decisions(sim), t.task_id).note == recovery.USER_SWITCH_OFF


def test_run_limit_is_shared(sim):
    sim.world.agent.auto_recovery_used = PRM.auto_recovery_limit
    t = failed_task(sim)
    assert one(decisions(sim), t.task_id).note == recovery.USER_LIMIT


@pytest.mark.parametrize('break_robot', [
    lambda v: setattr(v, 'estop', True),
    lambda v: setattr(v, 'localized', False),
    lambda v: v.errors.append(('x', 'FATAL')),
    lambda v: setattr(v, 'connection', 'CONNECTION_BROKEN'),
])
def test_robot_not_ok_goes_to_user(sim, break_robot):
    t = failed_task(sim)
    break_robot(sim.world.amrs['amr_1'])
    assert one(decisions(sim), t.task_id).note == recovery.USER_ROBOT


def test_paused_failure_goes_to_user(sim):
    t = failed_task(sim)
    sim.world.agent.mode = AgentMode.PAUSED
    assert one(decisions(sim), t.task_id).note == recovery.USER_MODE


# ---- 분류 팔 잠금 (§8.1) ----

def lock_arm(sim, lock_id=7, allowed=True, epoch=1):
    a = sim.world.arm
    a.locked, a.lock_id, a.run_epoch, a.auto_recovery_allowed = True, lock_id, epoch, allowed
    a.lock_cause = 'PURGE_FAILED'


def recovers(sim):
    return [d for d in decisions(sim) if d.kind == D.RECOVER_ARM]


def test_arm_switch_off_waits_for_user(sim):
    sim.world.agent.auto_recovery = False
    lock_arm(sim)
    assert recovers(sim) == []
    assert recovery.arm_waiting_user(sim.world, PRM.auto_recovery_limit)


def test_arm_recovered_once_per_lock_then_user(sim):
    lock_arm(sim)
    ds = recovers(sim)
    assert [(d.value, d.generation) for d in ds] == [('1/7', 7)]
    apply(sim.world, ds, sim.now, PRM)
    assert sim.world.agent.auto_recovery_used == 1
    assert not recovery.arm_waiting_user(sim.world, PRM.auto_recovery_limit)   # 응답 기다림
    assert recovers(sim) == []                                                  # 두 번 안 보냄
    sim.world.arm_recovery_pending = ''          # 응답 옴. 그런데 같은 잠금이 남음 = 실패
    assert recovers(sim) == []
    assert recovery.arm_waiting_user(sim.world, PRM.auto_recovery_limit)
    lock_arm(sim, lock_id=8)                     # 새 잠금은 다시 1회
    assert [d.value for d in recovers(sim)] == ['1/8']


def test_arm_not_allowed_by_c_waits_for_user(sim):
    lock_arm(sim, allowed=False)
    assert recovers(sim) == []
    assert recovery.arm_waiting_user(sim.world, PRM.auto_recovery_limit)


def test_arm_waits_while_robot_in_zone(sim):
    lock_arm(sim)
    zl = sim.world.zone_locks['HZ_CELL_1']
    zl.holder, zl.holder_serial = Holder.AMR, 'amr_1'
    assert recovers(sim) == []
    zl.holder, zl.holder_serial = Holder.NONE, ''
    assert len(recovers(sim)) == 1


def test_arm_limit_shared_with_robot(sim):
    sim.world.agent.auto_recovery_used = PRM.auto_recovery_limit
    lock_arm(sim)
    assert recovers(sim) == []
    assert recovery.arm_waiting_user(sim.world, PRM.auto_recovery_limit)


# ---- core: 서비스 요청·응답, 화면 상태 ----

def test_core_sends_recover_run_and_handles_reply():
    cfg = load_config(CONFIG_DIR)
    core = AgentCore(cfg, build_world(cfg))
    w = core.world
    w.agent.mode, w.agent.auto_recovery = AgentMode.RUNNING, True
    core.on_get_run({'active': True, 'locked': True, 'lock_id': 4, 'run_epoch': 2,
                     'lock_cause': 'PURGE_FAILED', 'auto_recovery_allowed': True}, SEC)
    out = core.tick(SEC, 0.0)
    assert out.recover_run == [{'key': '2/4', 'lock_id': 4, 'initiator': 'AGENT',
                                'auto_recovery_switch': True}]
    assert core.status(SEC, 0)['arm_lock_waiting_user'] is False
    assert '거부 LOCK_CHANGED' in core.on_recover_result('2/4', False, 'LOCK_CHANGED')
    assert w.agent.auto_recovery_used == 0 and w.arm_recovery_pending == ''   # 세지 않음
    assert core.status(SEC, 0)['arm_lock_waiting_user'] is True    # 같은 잠금은 다시 안 함


def test_accepted_recovery_waits_for_fresh_get_run():
    """받아들임 응답 직후(사본은 아직 잠김)에는 사용자 대기로 보이지 않음."""
    cfg = load_config(CONFIG_DIR)
    core = AgentCore(cfg, build_world(cfg))
    w = core.world
    w.agent.mode, w.agent.auto_recovery = AgentMode.RUNNING, True
    locked = {'active': True, 'locked': True, 'lock_id': 4, 'run_epoch': 2,
              'lock_cause': 'PURGE_FAILED', 'auto_recovery_allowed': True}
    core.on_get_run(locked, SEC)
    core.tick(SEC, 0.0)
    core.on_recover_result('2/4', True, 'RECOVERED')
    assert core.status(SEC, 0)['arm_lock_waiting_user'] is False
    core.on_get_run({**locked, 'locked': False, 'lock_id': 0, 'lock_cause': ''}, 2 * SEC)
    assert w.arm_recovery_pending == ''
    assert core.status(2 * SEC, 0)['arm_lock_waiting_user'] is False
    core.on_get_run(locked, 3 * SEC)                        # 같은 잠금이 다시 보이면 사용자로
    assert core.status(3 * SEC, 0)['arm_lock_waiting_user'] is True
