"""실행 전체 자동 복구 상한은 실패한 자동 복구만 센다 (A 요청 E-28, E 회신 2026-12-15).

- 결정할 때 1을 잡아 두고(결과를 기다리는 동안 다른 자동 복구가 상한을 넘겨 시작되지 않게),
  성공으로 판정되면 되돌린다. 실패면 그대로 둔다.
- 분류 팔: 받아들인 뒤 다음 get_run에서 같은 잠금(run_epoch/lock_id)이 풀렸으면 성공, 남았으면 실패.
  거부·응답 없음은 실패. LOCK_CHANGED는 세지 않는다.
- 이동 로봇: 다시 보낸 그 작업이 끝나면 성공, 다시 실패하면 실패.
"""

import pytest

from central_agent import persistence, recovery, tasks
from central_agent.config import load_config
from central_agent.core import AgentCore
from central_agent.model import AgentMode, TaskKind, TaskState as T
from central_agent.planner import D, apply, decide
from central_agent.registry import build_world
from test_planner import CONFIG_DIR, PRM, SEC, Sim

LIMIT = PRM.auto_recovery_limit


# ---- 이동 로봇 자동 재시도 ----

@pytest.fixture
def sim():
    s = Sim()
    s.world.agent.auto_recovery = True
    return s


def _fail_once(sim, task):
    """작업을 amr_1에 보내 ACTION_FAILED로 실패시킨다."""
    w = sim.world
    tasks.assign(w, task, 'amr_1', sim.now)
    tasks.dispatch(task, sim.now)
    tasks.mark_running(task, sim.now)
    tasks.fail(w, task, sim.now, 'ACTION_FAILED')


def _auto_retry(sim, task):
    """판단을 돌려 이 작업의 자동 재시도 결정만 반영한다. 재시도했으면 True."""
    w = sim.world
    w.amrs['amr_1'].last_seen_ns = sim.now
    w.arm.last_seen_ns = sim.now
    ds = [d for d in decide(w, sim.now, PRM)
          if d.kind == D.AUTO_RETRY and d.task_id == task.task_id]
    apply(w, ds, sim.now, PRM)
    return bool(ds)


def _retried_task(sim):
    """한 번 실패하고 자동 재시도로 PENDING이 된 GO_TO 작업(자리 예약 없음)."""
    t = tasks.new_task(sim.world, TaskKind.GO_TO, 6, sim.now)
    _fail_once(sim, t)
    assert _auto_retry(sim, t)
    assert t.state == T.PENDING and t.auto_retry_held
    return t


def _finish(sim, task, ok):
    """다시 보낸 작업을 끝낸다: ok면 성공, 아니면 다시 실패(사용자 대기로 닫음)."""
    if ok:
        w = sim.world
        tasks.assign(w, task, 'amr_1', sim.now)
        tasks.dispatch(task, sim.now)
        tasks.mark_running(task, sim.now)
        tasks.succeed(w, task, sim.now)
    else:
        # 다시 실패한 작업은 사용자 결정 대기로 닫아 둔다(다음 판단에서 또 재시도 후보가 되지 않게)
        _fail_once(sim, task)
        tasks.block(task, sim.now)


def test_retry_holds_one_while_waiting(sim):
    """재시도를 결정하면 결과가 나기 전까지 상한 1을 쓴 것으로 잡아 둔다."""
    _retried_task(sim)
    assert sim.world.agent.auto_recovery_used == 1


def test_two_successes_one_failure_leaves_two(sim):
    """성공 2번 + 실패 1번 뒤 쓴 수는 1, 남은 횟수는 2(상한 3)."""
    for ok in (True, True, False):
        t = _retried_task(sim)
        _finish(sim, t, ok)
        assert not t.auto_retry_held
    assert sim.world.agent.auto_recovery_used == 1
    assert LIMIT - sim.world.agent.auto_recovery_used == 2
    assert recovery.limit_left(sim.world, LIMIT)


def test_successes_never_close_limit(sim):
    """성공한 재시도는 몇 번이든 상한을 닫지 않는다."""
    for _ in range(LIMIT + 2):
        _finish(sim, _retried_task(sim), True)
    assert sim.world.agent.auto_recovery_used == 0
    assert recovery.limit_left(sim.world, LIMIT)


def test_limit_closes_after_three_failures(sim):
    """상한 3은 실패 3번에서 닫히고, 그 뒤 실패는 사용자에게 넘어간다."""
    for i in range(LIMIT):
        assert recovery.limit_left(sim.world, LIMIT)
        _finish(sim, _retried_task(sim), False)
        assert sim.world.agent.auto_recovery_used == i + 1
    assert not recovery.limit_left(sim.world, LIMIT)

    t = tasks.new_task(sim.world, TaskKind.GO_TO, 6, sim.now)
    _fail_once(sim, t)
    assert not _auto_retry(sim, t)
    why = recovery.task_auto_retry(sim.world, t, sim.now, PRM.stale_ns, LIMIT)
    assert why == recovery.USER_LIMIT


def test_held_retries_block_new_ones_at_limit(sim):
    """결과를 기다리는 재시도 3건이 상한을 채우면 네 번째는 자동으로 하지 않는다(E-28 6번)."""
    for _ in range(LIMIT):
        _retried_task(sim)
    t = tasks.new_task(sim.world, TaskKind.GO_TO, 6, sim.now)
    _fail_once(sim, t)
    assert not _auto_retry(sim, t)


def test_canceled_retry_stays_counted(sim):
    """결과를 보기 전에 취소된 재시도는 성공이 아니므로 쓴 것으로 남는다."""
    t = _retried_task(sim)
    tasks.cancel(sim.world, t, sim.now, 'USER_CANCEL')
    assert sim.world.agent.auto_recovery_used == 1 and not t.auto_retry_held


def test_user_retry_does_not_touch_count(sim):
    """사용자 RETRY로 다시 한 작업이 성공해도 자동 복구 수는 바뀌지 않는다."""
    sim.world.agent.auto_recovery_used = 2
    t = tasks.new_task(sim.world, TaskKind.GO_TO, 6, sim.now)
    _fail_once(sim, t)
    tasks.retry(sim.world, t, sim.now)
    _finish(sim, t, True)
    assert sim.world.agent.auto_recovery_used == 2


# ---- 분류 팔 자동 복구 ----

LOCKED = {'active': True, 'locked': True, 'lock_id': 4, 'run_epoch': 2,
          'lock_cause': 'PURGE_FAILED', 'auto_recovery_allowed': True}


def _core():
    cfg = load_config(CONFIG_DIR)
    core = AgentCore(cfg, build_world(cfg))
    core.world.agent.mode, core.world.agent.auto_recovery = AgentMode.RUNNING, True
    return core


def _arm_attempt(core, now, lock_id=4):
    """잠김을 보여 주고 tick 한 번: 자동 복구 요청을 낸다. 요청 키를 돌려준다."""
    core.on_get_run({**LOCKED, 'lock_id': lock_id}, now)
    out = core.tick(now, 0.0)
    assert [r['key'] for r in out.recover_run] == [f'2/{lock_id}']
    return out.recover_run[0]['key']


def test_arm_success_is_returned():
    """받아들인 뒤 다음 get_run에서 잠금이 풀렸으면 성공 → 잡아 둔 1을 되돌린다."""
    core = _core()
    key = _arm_attempt(core, SEC)
    assert core.world.agent.auto_recovery_used == 1

    core.on_recover_result(key, True, 'RECOVERED')
    assert core.world.agent.auto_recovery_used == 1          # 아직 판정 전
    core.on_get_run({**LOCKED, 'locked': False, 'lock_id': 0, 'lock_cause': ''}, 2 * SEC)
    assert core.world.agent.auto_recovery_used == 0
    assert core.status(2 * SEC, 0)['auto_recovery_used'] == 0


def test_arm_same_lock_remains_is_failure():
    """받아들였는데 같은 잠금이 남으면 실패 → 그대로 센다."""
    core = _core()
    key = _arm_attempt(core, SEC)
    core.on_recover_result(key, True, 'RECOVERED')
    core.on_get_run(LOCKED, 2 * SEC)
    assert core.world.agent.auto_recovery_used == 1
    assert core.status(2 * SEC, 0)['arm_lock_waiting_user'] is True


def test_arm_new_lock_after_accept_is_success():
    """받아들인 뒤 다른 잠금(lock_id 바뀜)이 보이면 이전 잠금은 풀린 것 → 성공."""
    core = _core()
    key = _arm_attempt(core, SEC)
    core.on_recover_result(key, True, 'RECOVERED')
    core.on_get_run({**LOCKED, 'lock_id': 5}, 2 * SEC)
    assert core.world.agent.auto_recovery_used == 0


@pytest.mark.parametrize('reason', ['NO_REPLY', 'NO_SERVICE', 'NOT_ALLOWED'])
def test_arm_reject_or_no_reply_is_failure(reason):
    """거부·응답 없음은 실패 → 그대로 센다."""
    core = _core()
    key = _arm_attempt(core, SEC)
    core.on_recover_result(key, False, reason)
    assert core.world.agent.auto_recovery_used == 1
    core.on_get_run({**LOCKED, 'locked': False, 'lock_id': 0}, 2 * SEC)   # 뒤에 풀려도 그대로
    assert core.world.agent.auto_recovery_used == 1


def test_arm_lock_changed_not_counted_once():
    """LOCK_CHANGED는 세지 않는다. 같은 응답이 두 번 와도 한 번만 되돌린다."""
    core = _core()
    core.world.agent.auto_recovery_used = 1                   # 앞선 실패 1번
    key = _arm_attempt(core, SEC)
    assert core.world.agent.auto_recovery_used == 2
    core.on_recover_result(key, False, 'LOCK_CHANGED')
    core.on_recover_result(key, False, 'LOCK_CHANGED')
    assert core.world.agent.auto_recovery_used == 1


def test_arm_two_successes_one_failure_leaves_two():
    """분류 팔 성공 2번 + 실패 1번 뒤 남은 횟수 2."""
    core = _core()
    now = SEC
    for lock_id, ok in ((4, True), (5, True), (6, False)):
        key = _arm_attempt(core, now, lock_id)
        core.on_recover_result(key, True, 'RECOVERED')
        now += SEC
        after = {**LOCKED, 'lock_id': lock_id} if not ok else {**LOCKED, 'locked': False,
                                                              'lock_id': 0}
        core.on_get_run(after, now)
        now += SEC
    assert LIMIT - core.world.agent.auto_recovery_used == 2


# ---- 저장·복원, 새 실행 ----

def test_saved_value_matches_after_restore(sim):
    """저장한 값과 복원한 값이 같고, 기다리던 이동 로봇 재시도는 복원 뒤 성공하면 되돌린다."""
    t = _retried_task(sim)
    _finish(sim, _retried_task(sim), False)                   # 실패 1번
    assert sim.world.agent.auto_recovery_used == 2           # 실패 1 + 기다림 1

    data = persistence.dump(sim.world)
    assert data['agent']['auto_recovery_used'] == 2
    again = build_world(load_config(CONFIG_DIR))
    again.amrs = sim.world.amrs
    persistence.restore(again, data)
    assert again.agent.auto_recovery_used == 2
    assert persistence.dump(again)['agent']['auto_recovery_used'] == 2

    t2 = again.tasks[t.task_id]
    assert t2.auto_retry_held and t2.state == T.PENDING
    sim.world = again
    _finish(sim, t2, True)
    assert again.agent.auto_recovery_used == 1


def test_arm_pending_on_restart_stays_counted():
    """결과를 기다리던 분류 팔 복구는 다시 켜면 결과를 모르므로 쓴 것으로 남는다."""
    core = _core()
    key = _arm_attempt(core, SEC)
    data = core.state_snapshot()
    assert data['agent']['auto_recovery_used'] == 1

    again = _core()
    again.restore_from(data, 2 * SEC)
    assert again.world.agent.auto_recovery_used == 1
    assert key in again.world.arm_recovery_tried and not again.world.arm_recovery_held
    again.on_get_run({**LOCKED, 'locked': False, 'lock_id': 0}, 3 * SEC)
    assert again.world.agent.auto_recovery_used == 1


def test_start_drops_holds_from_previous_run():
    """새 실행(START)은 0부터 세고, 지난 실행의 재시도가 나중에 성공해도 줄이지 않는다."""
    core = _core()
    w = core.world
    t = tasks.new_task(w, TaskKind.GO_TO, 6, SEC)
    t.auto_retry_held = True
    w.arm_recovery_held = True
    w.agent.mode, w.agent.auto_recovery_used = AgentMode.OFF, 2

    core.on_command({'request_id': 'r1', 'command': 'START'}, SEC, 0.0)
    w.agent.auto_recovery_used = 1                            # 새 실행에서 실패 1번
    tasks.assign(w, t, 'amr_1', SEC)
    tasks.dispatch(t, SEC)
    tasks.mark_running(t, SEC)
    tasks.succeed(w, t, SEC)
    assert w.agent.auto_recovery_used == 1
    assert not w.arm_recovery_held
