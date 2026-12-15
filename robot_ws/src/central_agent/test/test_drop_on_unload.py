"""파레트를 내린 순간 로봇 위 해제 시험(12-16): 위치만 먼저 도착 자리로, 상태 전이는 작업이 끝날 때.

내림 판정 = 붙인 작업 + lastNodeId가 도착 node + 이 order의 drop action이 RUNNING·FINISHED·FAILED +
loads에 이 파레트가 없음(vda._dropped). 로봇 쪽 drop action은 내림·뗌 뒤 칸에서 나오기까지 포함한다
(eyetoarm_amr docking.py), 그래서 FINISHED만 기다리면 다 나온 뒤가 된다.
"""

import dataclasses
import json

import pytest

from central_agent import persistence, tasks
from central_agent.config import load_config
from central_agent.core import AgentCore
from central_agent.eventlog import EventLog
from central_agent.model import AgentMode, AmrView, PalletState as P, TaskState as T
from central_agent.planner import D, Params, apply, decide
from central_agent.registry import build_world, place_table_entries
from central_agent.vda import apply_state, finish_cancel
from test_vda import CONFIG_DIR, amr_vm, move, robot_world, sent, state, step, world  # noqa: F401

PICK, DROP = 'T3#1/pick', 'T3#1/drop'


def carrying(w):
    """T3(P1 CELL_1 → SHIP_1)을 보내 붙인 뒤 도착 node 앞까지(운반 중) 진행한다."""
    t = sent(w, move())
    step(w, state('T3#1', '', {PICK: 'WAITING', DROP: 'WAITING'}), 1)
    step(w, state('T3#1', 'CELL_1', {PICK: 'FINISHED', DROP: 'WAITING'}, loads=['pallet_p1']), 2)
    assert t.attached and w.pallets['P1'].on_robot == 'amr_1'
    return t


def table(w):
    """놓을 상자 표를 비교할 수 있는 값으로."""
    return [dataclasses.astuple(e) for e in place_table_entries(w)]


def new_world():
    """재시작한 중앙 에이전트의 빈 world(robot_world와 같은 로봇 목록)."""
    w = build_world(load_config(CONFIG_DIR))
    w.amrs['amr_1'] = AmrView('amr_1')
    return w


def drop_failed_error():
    """drop action 실패 오류(로봇 쪽 order_runner가 내는 형태)."""
    return amr_vm.make_error('ACTION_FAILED', 'CRITICAL', 'drop 실패', [('actionId', DROP)])


def test_drop_running_and_load_gone_moves_pallet_to_slot_only(robot_world):
    """도착 node에서 drop이 도는 중 loads가 비면 DETACHED: 로봇 위 해제·자리 점유, 상태·표·작업 상태는 그대로."""
    w = robot_world
    t = carrying(w)
    before = table(w)

    events = step(w, state('T3#1', 'SHIP_1', {PICK: 'FINISHED', DROP: 'RUNNING'}), 3)

    assert events == [('DETACHED', '')]
    p = w.pallets['P1']
    assert (p.on_robot, p.slot_id, p.state) == (None, 'SHIP_1', P.IN_TRANSIT)
    assert w.slots['SHIP_1'].occupied_by == 'P1' and w.slots['SHIP_1'].reserved_by is None
    assert w.slots['CELL_1'].occupied_by != 'P1'
    assert t.state == T.RUNNING and t.dropped and not tasks.holding(t)
    assert table(w) == before


def test_success_after_drop_only_changes_state(robot_world):
    """내린 뒤 성공 state: 예외 없이 계획한 상태(AT_DRAIN)로만 바뀌고 위치는 그대로."""
    w = robot_world
    t = carrying(w)
    step(w, state('T3#1', 'SHIP_1', {PICK: 'FINISHED', DROP: 'RUNNING'}), 3)

    events = step(w, state('T3#1', 'SHIP_1', {PICK: 'FINISHED', DROP: 'FINISHED'}), 4)

    assert events == [('SUCCEEDED', '')]
    p = w.pallets['P1']
    assert (t.state, p.state, p.slot_id, p.on_robot) == (T.SUCCEEDED, P.AT_DRAIN, 'SHIP_1', None)
    assert w.slots['SHIP_1'].occupied_by == 'P1'


def test_same_message_drop_and_success_is_one_success_like_before(robot_world):
    """내림과 성공이 한 state에 오면 예전처럼 SUCCEEDED 하나(DETACHED 없음), 결과도 예전과 같음."""
    w = robot_world
    t = carrying(w)

    events = step(w, state('T3#1', 'SHIP_1', {PICK: 'FINISHED', DROP: 'FINISHED'}), 3)

    assert events == [('SUCCEEDED', '')]
    assert not t.dropped
    p = w.pallets['P1']
    assert (t.state, p.state, p.slot_id, p.on_robot) == (T.SUCCEEDED, P.AT_DRAIN, 'SHIP_1', None)


def test_load_gone_while_carrying_is_not_a_drop(robot_world):
    """운반 중(lastNode 출발 node, drop WAITING) loads가 비어도 내림이 아니다: 파레트는 로봇 위 그대로."""
    w = robot_world
    t = carrying(w)

    events = step(w, state('T3#1', 'CELL_1', {PICK: 'FINISHED', DROP: 'WAITING'}), 3)

    assert events == []
    assert not t.dropped and w.pallets['P1'].on_robot == 'amr_1'


def test_drop_not_started_at_target_node_is_not_a_drop(robot_world):
    """도착 node에 닿았어도 drop이 아직 WAITING이면 loads가 비어도 내림이 아니다."""
    w = robot_world
    t = carrying(w)

    events = step(w, state('T3#1', 'SHIP_1', {PICK: 'FINISHED', DROP: 'WAITING'}), 3)

    assert events == []
    assert not t.dropped and w.pallets['P1'].on_robot == 'amr_1'


def test_drop_failed_while_holding_pallet_stays_on_robot(robot_world):
    """파레트를 든 채 drop FAILED(바닥 구역 밖·들기 판 내림 실패): loads에 남아 내림 아님, 예전 실패 경로."""
    w = robot_world
    w.agent.mode = AgentMode.RUNNING
    t = carrying(w)

    events = step(w, state('T3#1', 'SHIP_1', {PICK: 'FINISHED', DROP: 'FAILED'},
                           errors=[drop_failed_error()], loads=['pallet_p1']), 3)

    assert events == [('FAILED', 'ACTION_FAILED')]
    p = w.pallets['P1']
    assert not t.dropped and tasks.holding(t)
    assert (p.on_robot, p.state) == ('amr_1', P.IN_TRANSIT)
    kinds = {d.kind for d in decide(w, 4, Params()) if d.task_id == 'T3'}
    assert D.CANCEL_TASK not in kinds and kinds & {D.AUTO_RETRY, D.BLOCK_TASK}


def test_exit_failure_after_drop_settles_pallet_and_closes_task(robot_world):
    """내린 뒤 칸에서 나오다 실패(drop FAILED, loads 빔): 파레트는 도착 자리 AT_DRAIN, 다시 내리러 보내지 않고 닫음."""
    w = robot_world
    w.agent.mode = AgentMode.RUNNING
    t = carrying(w)

    events = step(w, state('T3#1', 'SHIP_1', {PICK: 'FINISHED', DROP: 'FAILED'},
                           errors=[drop_failed_error()]), 3)

    assert events == [('DETACHED', ''), ('FAILED', 'ACTION_FAILED')]
    p = w.pallets['P1']
    assert (t.state, t.dropped, p.on_robot, p.slot_id, p.state) == \
        (T.FAILED, True, None, 'SHIP_1', P.AT_DRAIN)

    with pytest.raises(tasks.TaskError):
        tasks.retry(w, t, 4)

    decisions = [d for d in decide(w, 4, Params()) if d.task_id == 'T3']
    assert [(d.kind, d.value, d.note) for d in decisions] == \
        [(D.CANCEL_TASK, 'ACTION_FAILED', 'DROPPED')]
    apply(w, decisions, 4, Params())
    assert t.state == T.CANCELED and p.slot_id == 'SHIP_1' and p.state == P.AT_DRAIN


def test_user_retry_refused_and_cancel_allowed_after_drop(robot_world):
    """내린 뒤 실패한 작업: 사용자 RETRY는 BAD_STATE, CANCEL은 받음(파레트를 들고 있지 않음)."""
    w = robot_world
    t = carrying(w)
    step(w, state('T3#1', 'SHIP_1', {PICK: 'FINISHED', DROP: 'FAILED'},
                  errors=[drop_failed_error()]), 3)
    core = AgentCore(load_config(CONFIG_DIR), w)

    retry = core.on_command({'request_id': '', 'command': 'RETRY', 'task_id': 'T3'}, 4, 0.0)
    cancel = core.on_command({'request_id': '', 'command': 'CANCEL', 'task_id': 'T3'}, 5, 0.0)

    assert (retry['accepted'], retry['reason']) == (False, 'BAD_STATE')
    assert (cancel['accepted'], cancel['reason']) == (True, '')
    assert t.state == T.CANCELED and w.pallets['P1'].slot_id == 'SHIP_1'


def test_stop_cancel_after_drop_is_not_sent_again(robot_world):
    """STOP 취소가 내린 뒤 끝남(finish_cancel): 파레트는 도착 자리, STOPPING은 사용자 대기 없이 취소로 닫음."""
    w = robot_world
    t = carrying(w)
    apply_state(w, state('T3#1', 'SHIP_1', {PICK: 'FINISHED', DROP: 'FAILED'}), 3)

    events = [(e.kind, e.reason) for e in finish_cancel(w, 'amr_1', 'T3#1', 3)]

    assert events == [('DETACHED', ''), ('FAILED', 'CANCELED_BY_STOP')]
    p = w.pallets['P1']
    assert (t.state, p.on_robot, p.slot_id, p.state) == (T.FAILED, None, 'SHIP_1', P.AT_DRAIN)
    w.agent.mode = AgentMode.STOPPING
    decisions = [d for d in decide(w, 4, Params()) if d.task_id == 'T3']
    assert [d.kind for d in decisions] == [D.CANCEL_TASK]


def test_stop_cancel_while_holding_still_waits_for_user(robot_world):
    """STOP 취소 때 파레트를 아직 들고 있으면(loads에 있음) 예전처럼 사용자 결정 대기(BLOCK)."""
    w = robot_world
    t = carrying(w)
    apply_state(w, state('T3#1', 'SHIP_1', {PICK: 'FINISHED', DROP: 'FAILED'}, loads=['pallet_p1']), 3)

    finish_cancel(w, 'amr_1', 'T3#1', 3)

    assert t.state == T.FAILED and not t.dropped and w.pallets['P1'].on_robot == 'amr_1'
    w.agent.mode = AgentMode.STOPPING
    assert [d.kind for d in decide(w, 4, Params()) if d.task_id == 'T3'] == [D.BLOCK_TASK]


def test_save_and_restore_keep_dropped(robot_world):
    """내린 뒤 저장·복원: 작업의 dropped와 파레트 위치(도착 자리, IN_TRANSIT)가 그대로."""
    w = robot_world
    carrying(w)
    step(w, state('T3#1', 'SHIP_1', {PICK: 'FINISHED', DROP: 'RUNNING'}), 3)
    data = json.loads(json.dumps(persistence.dump(w)))

    fresh = new_world()
    persistence.restore(fresh, data)

    t, p = fresh.tasks['T3'], fresh.pallets['P1']
    assert t.dropped and t.attached
    assert (p.on_robot, p.slot_id, p.state) == (None, 'SHIP_1', P.IN_TRANSIT)
    assert fresh.slots['SHIP_1'].occupied_by == 'P1'


def test_old_save_without_dropped_field_loads(robot_world):
    """dropped 필드가 없는 예전 저장 파일도 읽히고 dropped는 False."""
    w = robot_world
    carrying(w)
    data = json.loads(json.dumps(persistence.dump(w)))
    for d in data['tasks']:
        d.pop('dropped')

    fresh = new_world()
    persistence.restore(fresh, data)

    assert fresh.tasks['T3'].attached and not fresh.tasks['T3'].dropped


def test_drop_is_written_to_event_log(robot_world):
    """내린 순간 이벤트 로그에 detached 한 줄(작업·파레트·도착 자리)과 작업 사건이 남는다."""
    w = robot_world
    carrying(w)
    lines = []
    core = AgentCore(load_config(CONFIG_DIR), w, log=EventLog(sink=lines.append, wall=lambda: 0.0))
    apply_state(w, state('T3#1', 'SHIP_1', {PICK: 'FINISHED', DROP: 'RUNNING'}), 3)

    out = core.tick(3, 0.0)

    recs = [json.loads(x) for x in lines if json.loads(x)['event'] == 'detached']
    assert len(recs) == 1
    r = recs[0]
    assert (r['task_id'], r['pallet_id'], r['to_slot'], r['robot']) == ('T3', 'P1', 'SHIP_1', 'amr_1')
    assert '작업 T3 DETACHED' in out.events
