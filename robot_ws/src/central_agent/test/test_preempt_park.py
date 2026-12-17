"""대기 자리로 가는 로봇을 상위 작업에 양보시킨다 (E-26 1번, A 결정 2026-12-17)."""

from central_agent import planner, tasks
from central_agent.model import AgentMode as M, AmrView, Priority, TaskKind, TaskState as T
from central_agent.planner import Avail, D
from test_cancel_order import TOPIC, _cancels, _state_with_instant, alive
from test_core import SEC, WALL, cmd, core  # noqa: F401 (core는 fixture)
from test_fakes import Loop

PARAMS_TICK = 2 * SEC


def _parking(core, order_id='T1#1', robot='amr_1'):
    """로봇이 받아 대기 자리로 가고 있는 GO_TO(순위 P6, RUNNING)."""
    t = tasks.new_task(core.world, TaskKind.GO_TO, Priority.PARK, 0, to_slot='PARK',
                       state=T.RUNNING, robot=robot, order_id=order_id)
    core.world.agent.mode = M.RUNNING
    return t


def _upper(core, **kw):
    """로봇이 정해지지 않은 상위 순위 대기 작업(충전, P4)."""
    return tasks.new_task(core.world, TaskKind.CHARGE, Priority.CHARGE, 0, to_slot='CHARGER_1',
                          **kw)


def _preempt_sent(core, now):
    """한 tick 돌리고 그 tick에 보낸 cancelOrder들을 돌려준다."""
    alive(core, now, order_id='T1#1')
    return _cancels(core.tick(now, WALL + now / SEC))


# ---- planner ----

def test_planner_preempts_park_once_per_robot_and_not_again(core):
    """상위 대기 작업이 있으면 그 로봇의 대기 자리 GO_TO에 PREEMPT_PARK 하나, 이미 정한 작업엔 다시 안 냄."""
    go = _parking(core)
    _upper(core)
    _upper(core)                                             # 상위 작업이 둘이어도 한 번
    avail = {'amr_1': Avail.BUSY}
    out = planner._preempt_park(core.world, avail, core.params)
    assert [(d.kind, d.task_id, d.serial) for d in out] == [(D.PREEMPT_PARK, go.task_id, 'amr_1')]

    planner.apply(core.world, out, SEC, core.params)
    assert planner._preempt_park(core.world, avail, core.params) == []


def test_planner_does_not_preempt_when_robot_cannot_take_upper_task(core):
    """상위 작업을 그 로봇이 맡을 수 없으면(배터리 부족 거절 뒤 미회복·다른 로봇 몫) 멈추지 않는다."""
    _parking(core)
    core.world.amrs['amr_1'].soc = 10.0
    _upper(core, battery_refused='amr_1')
    _upper(core, robot='amr_2')
    assert planner._preempt_park(core.world, {'amr_1': Avail.BUSY}, core.params) == []


def test_planner_does_not_preempt_lower_or_same_priority_or_when_idle_robot_can_take(core):
    """같은·낮은 순위 대기 작업이면, 또 놀고 있는 다른 로봇이 맡을 수 있으면 멈추지 않는다."""
    _parking(core)
    tasks.new_task(core.world, TaskKind.GO_TO, Priority.PARK, 0, to_slot='PARK')
    assert planner._preempt_park(core.world, {'amr_1': Avail.BUSY}, core.params) == []

    core.world.amrs['amr_2'] = AmrView('amr_2')
    _upper(core)
    avail = {'amr_1': Avail.BUSY, 'amr_2': Avail.IDLE}
    assert planner._preempt_park(core.world, avail, core.params) == []
    avail['amr_2'] = Avail.CHARGING                           # 충전 중이면 놀고 있는 로봇이 아님
    assert [d.serial for d in planner._preempt_park(core.world, avail, core.params)] == ['amr_1']


def test_planner_closes_preempted_goto_without_operator_or_auto_retry(core):
    """PREEMPTED로 실패한 대기 자리 GO_TO는 자동 복구를 켜 두어도 재시도·운영자 대기 없이 닫는다."""
    go = _parking(core)
    core.world.agent.auto_recovery = True
    tasks.fail(core.world, go, SEC, planner.PREEMPTED)
    out = planner.decide(core.world, SEC, core.params)
    mine = [d for d in out if d.task_id == go.task_id]
    assert [(d.kind, d.value) for d in mine] == [(D.CANCEL_TASK, planner.PREEMPTED)]
    planner.apply(core.world, out, SEC, core.params)
    assert go.state == T.CANCELED and core.world.agent.auto_recovery_used == 0


# ---- core: cancelOrder 보내기와 결과 ----

def test_core_sends_cancel_then_closes_goto_and_assigns_upper_task(core):
    """대기 자리로 가는 중 상위 작업이 생기면 cancelOrder → 끝나면 GO_TO 닫힘 → 상위 작업 배정."""
    go = _parking(core)
    up = _upper(core)
    sent = _preempt_sent(core, PARAMS_TICK)
    assert len(sent) == 1
    assert sent[0]['actions'][0]['actionParameters'] == [{'key': 'orderId', 'value': 'T1#1'}]
    assert go.task_id in core.world.park_preempted
    assert _preempt_sent(core, 3 * SEC) == []                     # 거듭 보내지 않음
    assert go.state == T.RUNNING                                   # 끝나기 전엔 판정 안 함

    _state_with_instant(core, 4 * SEC, 'T1#1',
                        [{'actionId': core._cancels['amr_1'][0], 'actionStatus': 'FINISHED'}])
    out = core.tick(4 * SEC, WALL + 4)
    assert (go.state, go.fail_reason) == (T.CANCELED, planner.PREEMPTED)
    assert any('대기 자리 양보: amr_1 cancelOrder T1#1 finished' in e for e in out.events)
    assert core.world.agent.auto_recovery_used == 0 and not core.world.park_preempted

    alive(core, 5 * SEC, order_id='T1#1')
    core.tick(5 * SEC, WALL + 5)
    assert up.robot == 'amr_1' and up.state in (T.ASSIGNED, T.DISPATCHED)


def test_core_cancel_refused_waits_for_arrival_without_block(core):
    """취소가 거절되면(이미 끝남) 다시 보내지 않고 GO_TO가 도착해 끝나기를 기다린다(막힘 아님)."""
    go = _parking(core)
    _upper(core)
    _preempt_sent(core, PARAMS_TICK)
    _state_with_instant(core, 3 * SEC, 'T1#1',
                        [{'actionId': core._cancels['amr_1'][0], 'actionStatus': 'FAILED'}])
    out = core.tick(3 * SEC, WALL + 3)
    assert any('대기 자리 양보 못 함: amr_1 T1#1 refused' in e for e in out.events)
    assert go.state == T.RUNNING and 'amr_1' not in core._cancels
    assert _preempt_sent(core, 4 * SEC) == []                     # 같은 order에 다시 안 보냄

    alive(core, 5 * SEC, order_id='T1#1', last_node='PARK')       # 대기 자리 도착
    core.tick(5 * SEC, WALL + 5)
    assert go.state == T.SUCCEEDED
    assert not [t for t in core.world.tasks.values() if t.state == T.BLOCKED]


def test_core_cancel_timeout_waits_for_arrival_without_block(core):
    """취소가 시간 안에 끝나지 않아도 막힘으로 가지 않고 도착을 기다린다(기존 취소 시간 한도)."""
    go = _parking(core)
    _upper(core)
    _preempt_sent(core, PARAMS_TICK)
    late = PARAMS_TICK + core.cancel_timeout_ns + SEC
    alive(core, late, order_id='T1#1')
    out = core.tick(late, WALL + late / SEC)
    assert any('대기 자리 양보 못 함: amr_1 T1#1 timeout' in e for e in out.events)
    assert go.state == T.RUNNING and core.world.agent.auto_recovery_used == 0
    assert not [t for t in core.world.tasks.values() if t.state == T.BLOCKED]


def test_core_does_not_preempt_while_paused_or_offline(core):
    """일시정지 중이거나 로봇이 끊겼으면 양보 취소를 보내지 않는다(끊긴 동안 거듭 시도하지도 않음)."""
    go = _parking(core)
    _upper(core)
    core.world.agent.mode = M.PAUSED
    assert _preempt_sent(core, PARAMS_TICK) == []

    core.world.agent.mode = M.RUNNING
    assert planner._preempt_park(core.world, {'amr_1': Avail.OFFLINE}, core.params) == []
    assert planner._preempt_park(core.world, {'amr_1': Avail.FAULT}, core.params) == []
    assert go.task_id not in core.world.park_preempted


def test_stop_during_preempt_cancel_still_goes_off(core):
    """양보 취소가 진행 중에 STOP하면, 취소가 끝난 뒤 그 GO_TO는 정지 규칙대로 닫히고 OFF로 간다."""
    go = _parking(core)
    _upper(core)
    _preempt_sent(core, PARAMS_TICK)
    assert cmd(core, 'STOP', 3 * SEC)['mode'] == M.STOPPING
    assert _preempt_sent(core, 3 * SEC) == []                     # STOP이 같은 로봇에 또 보내지 않음
    _state_with_instant(core, 4 * SEC, 'T1#1',
                        [{'actionId': core._cancels['amr_1'][0], 'actionStatus': 'FINISHED'}])
    core.tick(4 * SEC, WALL + 4)
    assert go.state == T.CANCELED
    core.tick(5 * SEC, WALL + 5)
    assert core.world.agent.mode == M.OFF


# ---- 가짜 로봇과 함께 ----

def test_fake_robot_heading_to_park_yields_to_upper_task():
    """가짜 로봇: 지도 밖에서 시작해 대기 자리로 가는 중 상위 작업이 생기면 멈추고 그 작업을 한다."""
    loop = Loop(start_node='n_park')
    loop.amr.s.drive_s = 30.0                                     # 대기 자리까지 오래 걸리게
    assert loop.cmd('START')['accepted']

    def going(lp):
        """대기 자리 GO_TO가 로봇에서 돌기 시작했는지."""
        return any(t.kind == TaskKind.GO_TO and t.state == T.RUNNING
                   for t in lp.core.world.tasks.values())

    loop.run(10, until=going)
    go = next(t for t in loop.core.world.tasks.values() if t.kind == TaskKind.GO_TO)
    assert go.state == T.RUNNING

    up = _upper(loop.core)
    loop.run(5)
    assert (go.state, go.fail_reason) == (T.CANCELED, planner.PREEMPTED)
    assert up.robot == 'amr_1' and up.state in (T.DISPATCHED, T.RUNNING, T.SUCCEEDED)
    assert loop.core.world.agent.auto_recovery_used == 0
    assert any('cancelOrder' in line and '끝' in line for line in loop.amr.log)


def test_topic_constant_is_instant_actions():
    """시험이 보는 토픽은 로봇의 instantActions다(STOP 취소 시험과 같은 토픽)."""
    assert TOPIC.endswith('/amr_1/instantActions')
