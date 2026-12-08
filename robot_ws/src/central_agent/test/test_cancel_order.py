"""STOP 때 로봇에 cancelOrder를 보내고 끝난 뒤 정리한다 (EA-08, 작업계획 12/8)."""

from central_agent import tasks, vda
from central_agent.model import AgentMode as M, AmrView, TaskKind, TaskState as T
from test_core import SEC, WALL, alive as _alive, cmd, core, robot_state  # noqa: F401 (core는 fixture)
from test_fakes import Loop

TOPIC = 'vda5050/v3/eyetoarm/amr_1/instantActions'
AWAY = 'ELSEWHERE'          # 도착 node(PARK) 전: 도착으로 판정되지 않게


def alive(core, now, **kw):
    kw.setdefault('last_node', AWAY)
    _alive(core, now, **kw)


def _running_goto(core, order_id='T1#1'):
    """로봇이 받아 돌고 있는 GO_TO 작업 하나(RUNNING)."""
    t = tasks.new_task(core.world, TaskKind.GO_TO, 6, 0, to_slot='PARK', state=T.RUNNING,
                       robot='amr_1', order_id=order_id)
    core.world.agent.mode = M.RUNNING
    return t


def _cancels(out):
    return [m for topic, m in out.mqtt if topic == TOPIC
            and m['actions'][0]['actionType'] == 'cancelOrder']


def _sent_id(core, serial='amr_1'):
    """보낸 cancelOrder의 actionId(켤 때마다 다른 앞붙임, #353)."""
    return core._cancels[serial][0]


def _state_with_instant(core, now, order_id, instant, **kw):
    kw.setdefault('last_node', AWAY)
    snap = robot_state(order_id=order_id, **kw)
    snap['instantActionStates'] = instant
    assert core.on_vda('vda5050/v3/eyetoarm/amr_1/state', snap, now) == ''


def test_build_cancel_order_carries_order_id():
    msg = vda.build_cancel_order(vda.OrderHeader('eyetoarm', 'amr_1'), 3, 'ts', 'cancelOrder/1',
                                 'T1#1')
    assert msg['actions'] == [{'actionId': 'cancelOrder/1', 'actionType': 'cancelOrder',
                               'blockingType': 'NONE',
                               'actionParameters': [{'key': 'orderId', 'value': 'T1#1'}]}]
    assert (msg['serialNumber'], msg['headerId']) == ('amr_1', 3)


def test_apply_state_reads_instant_action_states(core):
    _state_with_instant(core, SEC, 'T1#1',
                        [{'actionId': 'cancelOrder/1', 'actionStatus': 'RUNNING'}])
    assert core.world.amrs['amr_1'].instant_states == {'cancelOrder/1': 'RUNNING'}


def test_stop_sends_cancel_order_once_for_running_task(core):
    t = _running_goto(core)
    alive(core, SEC, order_id=t.order_id)
    assert cmd(core, 'STOP', SEC)['mode'] == M.STOPPING
    first = core.tick(2 * SEC, WALL + 2)
    sent = _cancels(first)
    assert len(sent) == 1
    act = sent[0]['actions'][0]
    assert act['actionParameters'] == [{'key': 'orderId', 'value': 'T1#1'}]
    alive(core, 3 * SEC, order_id=t.order_id)
    assert _cancels(core.tick(3 * SEC, WALL + 3)) == []          # 거듭 보내지 않음
    assert t.state == T.RUNNING                                     # 끝나기 전엔 판정 안 함


def test_no_cancel_when_not_stopping_or_nothing_running(core):
    t = _running_goto(core)
    alive(core, SEC, order_id=t.order_id)
    assert _cancels(core.tick(2 * SEC, WALL + 2)) == []            # RUNNING 모드
    t.state = T.PENDING
    t.robot = ''
    cmd(core, 'STOP', 3 * SEC)
    assert _cancels(core.tick(4 * SEC, WALL + 4)) == []            # 로봇에 보낸 작업 없음


def test_dispatched_task_waits_for_robot_to_accept_before_cancel(core):
    t = _running_goto(core)
    t.state = T.DISPATCHED
    alive(core, SEC, order_id='')                                   # 로봇은 아직 안 받음
    cmd(core, 'STOP', SEC)
    assert _cancels(core.tick(2 * SEC, WALL + 2)) == []


def test_actions_failing_during_cancel_do_not_fail_task_early(core):
    t = _running_goto(core)
    alive(core, SEC, order_id=t.order_id)
    cmd(core, 'STOP', SEC)
    core.tick(2 * SEC, WALL + 2)
    # 취소 중: 남은 action이 먼저 FAILED로 보이고 cancelOrder는 RUNNING
    _state_with_instant(core, 3 * SEC, t.order_id,
                        [{'actionId': _sent_id(core), 'actionStatus': 'RUNNING'}],
                        actions={f'{t.order_id}/drop': 'FAILED'})
    core.tick(3 * SEC, WALL + 3)
    assert t.state == T.RUNNING                                     # 아직 판정하지 않음


def test_cancel_finished_fails_task_then_stop_cancels_it_and_goes_off(core):
    t = _running_goto(core)
    alive(core, SEC, order_id=t.order_id)
    cmd(core, 'STOP', SEC)
    core.tick(2 * SEC, WALL + 2)
    _state_with_instant(core, 3 * SEC, t.order_id,
                        [{'actionId': _sent_id(core), 'actionStatus': 'FINISHED'}],
                        actions={f'{t.order_id}/drop': 'FAILED'})
    core.tick(3 * SEC, WALL + 3)
    assert (t.state, t.fail_reason) == (T.CANCELED, 'STOPPING')
    core.tick(4 * SEC, WALL + 4)
    assert core.world.agent.mode == M.OFF


def test_order_already_finished_before_cancel_is_a_success(core):
    t = _running_goto(core)
    alive(core, SEC, order_id=t.order_id)
    cmd(core, 'STOP', SEC)
    core.tick(2 * SEC, WALL + 2)
    _state_with_instant(core, 3 * SEC, t.order_id,
                        [{'actionId': _sent_id(core), 'actionStatus': 'FINISHED'}],
                        last_node='PARK')
    core.tick(3 * SEC, WALL + 3)
    assert t.state == T.SUCCEEDED


def test_refused_cancel_falls_back_to_normal_judgement_without_resending(core):
    t = _running_goto(core)
    alive(core, SEC, order_id=t.order_id)
    cmd(core, 'STOP', SEC)
    core.tick(2 * SEC, WALL + 2)
    _state_with_instant(core, 3 * SEC, t.order_id,
                        [{'actionId': _sent_id(core), 'actionStatus': 'FAILED'}],
                        last_node='PARK')
    out = core.tick(3 * SEC, WALL + 3)
    assert _cancels(out) == []
    assert t.state == T.SUCCEEDED                                    # 평소 판정(이미 끝난 order)


def test_cancel_timeout_falls_back_to_normal_judgement(core):
    t = _running_goto(core)
    alive(core, SEC, order_id=t.order_id)
    cmd(core, 'STOP', SEC)
    core.tick(2 * SEC, WALL + 2)
    late = 2 * SEC + core.cancel_timeout_ns + SEC
    alive(core, late, order_id=t.order_id, actions={f'{t.order_id}/x': 'FAILED'})
    core.tick(late, WALL + 100)
    assert t.state in (T.FAILED, T.CANCELED)                         # 더는 기다리지 않음
    assert core._cancels == {}


def test_unsent_cancel_is_sent_again_next_tick(core):
    t = _running_goto(core)
    alive(core, SEC, order_id=t.order_id)
    cmd(core, 'STOP', SEC)
    first = _cancels(core.tick(2 * SEC, WALL + 2))
    assert 'cancelOrder' in core.on_unsent(TOPIC, first[0], 2 * SEC)
    alive(core, 3 * SEC, order_id=t.order_id)
    assert len(_cancels(core.tick(3 * SEC, WALL + 3))) == 1


# ---- 가짜 로봇과 함께(하네스 회로) ----

def test_loop_stop_cancels_driving_robot_and_ends_off():
    loop = Loop()
    loop.cmd('START')
    loop.run(300, until=lambda lp: any(t.state == T.RUNNING for t in lp.world.tasks.values()))
    running = [t for t in loop.world.tasks.values() if t.state == T.RUNNING]
    assert running, '작업이 RUNNING까지 가지 않음'
    t = running[0]
    assert loop.cmd('STOP')['accepted']
    loop.run(60, until=lambda lp: lp.world.agent.mode == M.OFF)
    assert loop.world.agent.mode == M.OFF
    assert t.state in (T.CANCELED, T.BLOCKED, T.SUCCEEDED)
    assert any('cancelOrder' in line for line in loop.amr.log)
