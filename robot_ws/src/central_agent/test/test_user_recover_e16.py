"""분류 팔 사람 복구 명령 RECOVER_ARM 시험 (A 요청 E-15·E-16).

화면·명령 도구가 E에 RECOVER_ARM을 보내면 E가 C ~/recover_run을 initiator USER로 부른다.
자동 복구 수는 건드리지 않고, 같은 잠금에 자동 복구를 겹쳐 보내지 않는다.
"""

from central_agent.config import load_config
from central_agent.core import AgentCore
from central_agent.model import AgentMode
from central_agent.registry import build_world
from test_planner import CONFIG_DIR, SEC

LOCKED = {'active': True, 'locked': True, 'lock_id': 4, 'run_epoch': 2,
          'lock_cause': 'E_STOP', 'auto_recovery_allowed': False}


def _core(mode=AgentMode.RUNNING, auto=False):
    cfg = load_config(CONFIG_DIR)
    core = AgentCore(cfg, build_world(cfg))
    core.world.agent.mode, core.world.agent.auto_recovery = mode, auto
    return core


def _cmd(core, rid='r1', now=SEC):
    return core.on_command({'request_id': rid, 'command': 'RECOVER_ARM', 'requester': 't'},
                           now, 0.0)


def test_not_locked_is_refused():
    """잠기지 않았으면 ARM_NOT_LOCKED로 거절하고 아무것도 보내지 않는다."""
    core = _core()
    core.on_get_run({**LOCKED, 'locked': False, 'lock_id': 0}, SEC)
    reply = _cmd(core)
    assert (reply['accepted'], reply['reason']) == (False, 'ARM_NOT_LOCKED')
    assert core.tick(SEC, 0.0).recover_run == []


def test_sends_user_recover_for_current_lock():
    """잠겼으면 받고, 다음 tick에 지금 잠금으로 initiator USER 요청을 한 번 보낸다."""
    core = _core()
    core.on_get_run(LOCKED, SEC)
    reply = _cmd(core)
    assert reply['accepted'] and reply['reason'] == ''

    out = core.tick(SEC, 0.0)
    assert out.recover_run == [{'key': '2/4', 'lock_id': 4, 'initiator': 'USER',
                                'auto_recovery_switch': False}]
    assert core.tick(2 * SEC, 0.0).recover_run == []                # 두 번 안 보냄


def test_accepted_in_any_mode():
    """물류 연동이 꺼져 있어도(OFF) 분류 팔 사람 복구는 받는다."""
    core = _core(mode=AgentMode.OFF)
    core.on_get_run(LOCKED, SEC)
    assert _cmd(core)['accepted']
    assert [r['initiator'] for r in core.tick(SEC, 0.0).recover_run] == ['USER']


def test_second_command_waits_for_reply():
    """응답 전 같은 명령은 RECOVERY_IN_PROGRESS, 응답 뒤에는 다시 받는다."""
    core = _core()
    core.on_get_run(LOCKED, SEC)
    assert _cmd(core, 'r1')['accepted']
    assert _cmd(core, 'r2')['reason'] == 'RECOVERY_IN_PROGRESS'      # 아직 tick 전
    core.tick(SEC, 0.0)
    assert _cmd(core, 'r3')['reason'] == 'RECOVERY_IN_PROGRESS'      # 보냈고 응답 전

    assert '사람 복구 2/4: 거부 E_STOP_REQUIRED' in core.on_recover_result(
        '2/4', False, 'E_STOP_REQUIRED', 'USER')
    assert _cmd(core, 'r4')['accepted']                               # 실패하면 다시 할 수 있음


def test_refused_while_auto_recovery_pending():
    """자동 복구 응답을 기다리는 동안에는 사람 복구를 겹쳐 보내지 않는다."""
    core = _core(auto=True)
    core.on_get_run({**LOCKED, 'lock_cause': 'PURGE_FAILED', 'auto_recovery_allowed': True}, SEC)
    assert [r['initiator'] for r in core.tick(SEC, 0.0).recover_run] == ['AGENT']
    assert _cmd(core)['reason'] == 'RECOVERY_IN_PROGRESS'


def test_no_auto_recovery_on_same_lock_and_count_unchanged():
    """사람이 맡은 잠금에는 자동 복구를 겹쳐 보내지 않고, 결과와 상관없이 자동 복구 수는 그대로다."""
    core = _core(auto=True)
    core.world.agent.auto_recovery_used = 1
    core.on_get_run({**LOCKED, 'lock_cause': 'PURGE_FAILED', 'auto_recovery_allowed': True}, SEC)
    assert _cmd(core)['accepted']                                      # tick 전에 사람이 먼저

    out = core.tick(SEC, 0.0)
    assert [r['initiator'] for r in out.recover_run] == ['USER']
    core.on_recover_result('2/4', True, 'RECOVERED', 'USER')
    core.on_get_run({**LOCKED, 'locked': False, 'lock_id': 0, 'lock_cause': ''}, 2 * SEC)
    assert core.world.agent.auto_recovery_used == 1


def test_user_lock_changed_does_not_return_auto_count():
    """사람 복구가 LOCK_CHANGED로 거부돼도 자동 복구 수를 되돌리지 않는다."""
    core = _core()
    core.world.agent.auto_recovery_used = 2
    core.on_get_run(LOCKED, SEC)
    _cmd(core)
    core.tick(SEC, 0.0)
    core.on_recover_result('2/4', False, 'LOCK_CHANGED', 'USER')
    assert core.world.agent.auto_recovery_used == 2
