"""작업 상태 기계 시험 (E 상세설계 §5.2, 작업계획 12/4)."""

from pathlib import Path

import pytest

from central_agent import tasks
from central_agent.config import load_config
from central_agent.model import PalletState as P, Priority, TaskKind, TaskState as T
from central_agent.registry import RegistryError, build_world, set_state
from central_agent.tasks import TaskError

CONFIG_DIR = Path(__file__).resolve().parent.parent / 'config'


@pytest.fixture
def world():
    return build_world(load_config(CONFIG_DIR))


def staging_task(world):
    """빈 파레트 P3: STORE_1 → SHIP_2 (교대 구역 밖, 상태 기계 시험용)."""
    return tasks.new_task(world, TaskKind.MOVE_PALLET, Priority.STAGE_EMPTY, 0, pallet_id='P3',
                          from_slot='STORE_1', to_slot='SHIP_2', target_state=P.EMPTY_READY)


def removal_task(world):
    """P1(꽉 참): CELL_1 → SHIP_1 (교대 구역 HZ_CELL_1 자리에서 나감)."""
    set_state(world, 'P1', P.FULL_WAITING)
    return tasks.new_task(world, TaskKind.MOVE_PALLET, Priority.SWAP, 0, pallet_id='P1',
                          from_slot='CELL_1', to_slot='SHIP_1', target_state=P.AT_DRAIN,
                          zone_id='HZ_CELL_1')


def test_new_task_numbering(world):
    a, b = staging_task(world), staging_task(world)
    assert (a.task_id, b.task_id) == ('T1', 'T2') and a.state == T.PENDING


def test_assign_reserves_target_and_waits_for_lock(world):
    t = removal_task(world)
    tasks.assign(world, t, 'amr_1', 1)
    assert t.state == T.WAIT_LOCK and t.robot == 'amr_1'
    assert world.slots['SHIP_1'].reserved_by == t.task_id
    s = staging_task(world)
    tasks.assign(world, s, 'amr_1', 1)
    assert s.state == T.ASSIGNED                       # 교대 구역 밖이면 바로 보낼 수 있음


@pytest.mark.parametrize('start,new', [(T.PENDING, T.RUNNING), (T.PENDING, T.SUCCEEDED),
                                       (T.DISPATCHED, T.SUCCEEDED), (T.SUCCEEDED, T.PENDING),
                                       (T.CANCELED, T.PENDING), (T.BLOCKED, T.RUNNING)])
def test_invalid_transitions_raise(world, start, new):
    t = staging_task(world)
    t.state = start
    with pytest.raises(TaskError, match='허용되지 않음'):
        tasks._move(t, new, 0)


def test_success_moves_pallet_and_clears_reservation(world):
    t = staging_task(world)
    tasks.assign(world, t, 'amr_1', 1)
    tasks.dispatch(t, 2)
    assert t.order_id == 'T1#1' and t.state == T.DISPATCHED
    tasks.mark_running(t, 3)
    tasks.mark_attached(world, t)
    assert world.pallets['P3'].state == P.IN_TRANSIT
    assert world.slots['STORE_1'].occupied_by is None
    tasks.succeed(world, t, 4)
    s = world.slots['SHIP_2']
    assert (s.occupied_by, s.reserved_by) == ('P3', None)
    assert world.pallets['P3'].state == P.EMPTY_READY and t.state == T.SUCCEEDED and t.finished_ns == 4


def test_fail_before_attach_then_retry_gets_new_order_id(world):
    t = staging_task(world)
    tasks.assign(world, t, 'amr_1', 1)
    tasks.dispatch(t, 2)
    tasks.fail(world, t, 3, 'DOCKING_FAILED')
    assert world.slots['SHIP_2'].reserved_by is None       # 도착 예약 해제
    assert world.pallets['P3'].slot_id == 'STORE_1'              # 파레트는 그대로
    tasks.retry(world, t, 4)
    tasks.assign(world, t, 'amr_1', 5)
    tasks.dispatch(t, 6)
    assert t.order_id == 'T1#2' and t.attempts == 2              # 재시도는 새 orderId


def test_fail_after_attach_keeps_pallet_on_robot(world):
    t = removal_task(world)
    tasks.assign(world, t, 'amr_1', 1)
    tasks.dispatch(t, 2)
    tasks.mark_running(t, 3)
    tasks.mark_attached(world, t)
    tasks.fail(world, t, 4, 'DRIVE_FAILED')
    p = world.pallets['P1']
    assert (p.state, p.on_robot, p.slot_id) == (P.IN_TRANSIT, 'amr_1', None)
    assert world.slots['SHIP_1'].reserved_by is None
    tasks.block(t, 5)
    with pytest.raises(TaskError, match='취소할 수 없음'):
        tasks.cancel(world, t, 6)
    tasks.retry(world, t, 7)                 # 2026-12-11: 든 채 실패도 다시 함, 로봇은 그대로
    assert (t.state, t.robot, t.attached) == (T.PENDING, 'amr_1', True)


def test_unassign_and_cancel_release_reservation(world):
    t = staging_task(world)
    tasks.assign(world, t, 'amr_1', 1)
    tasks.unassign(world, t, 2, 'FAULT')
    assert t.state == T.PENDING and t.robot == '' and t.fail_reason == 'FAULT'
    assert world.slots['SHIP_2'].reserved_by is None
    tasks.assign(world, t, 'amr_1', 3)
    tasks.cancel(world, t, 4, 'STOPPING')
    assert t.state == T.CANCELED and world.slots['SHIP_2'].reserved_by is None


def test_success_into_occupied_slot_raises(world):
    t = tasks.new_task(world, TaskKind.MOVE_PALLET, Priority.SWAP, 0, pallet_id='P3',
                       from_slot='STORE_1', to_slot='STORE_2', target_state=P.EMPTY_READY)
    with pytest.raises(RegistryError):
        tasks.assign(world, t, 'amr_1', 1)              # P4가 있는 자리는 예약도 안 됨


def test_charge_success_clears_reservation_for_next_charge(world):
    for _ in range(2):                                  # 두 번째 충전도 같은 자리를 예약할 수 있음
        t = tasks.new_task(world, TaskKind.CHARGE, Priority.CHARGE, 0, to_slot='CHARGER_1')
        tasks.assign(world, t, 'amr_1', 1)
        tasks.dispatch(t, 2)
        tasks.mark_running(t, 3)
        tasks.succeed(world, t, 4)
        assert world.slots['CHARGER_1'].reserved_by is None
        assert world.slots['CHARGER_1'].occupied_by is None


def test_failed_task_can_be_canceled_when_stopping(world):
    t = staging_task(world)
    tasks.assign(world, t, 'amr_1', 1)
    tasks.dispatch(t, 2)
    tasks.fail(world, t, 3, 'DOCKING_FAILED')
    tasks.cancel(world, t, 4, 'STOPPING')
    assert t.state == T.CANCELED and t.finished_ns == 4


def test_invalid_assign_does_not_leave_reservation(world):
    """#261: 취소된 작업을 배정하려 하면 예약하기 전에 거부."""
    t = staging_task(world)
    tasks.cancel(world, t, 1, 'X')
    with pytest.raises(TaskError, match='CANCELED → ASSIGNED'):
        tasks.assign(world, t, 'amr_1', 2)
    assert world.slots['SHIP_2'].reserved_by is None and t.robot == ''
