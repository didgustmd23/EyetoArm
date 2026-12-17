"""작업 상태 기계 (E 상세설계 §5.1·§5.2). ROS 의존 없음.

상태는 이 모듈의 함수로만 바꾼다. 작업이 끝날 때 등록부·자리를 §5.2 표대로 함께 바꾼다.
교대 구역 잠금 반납은 planner가 로봇이 구역 밖인지 보고 정한다(§5.2 표 「잠금」 열).
"""

from __future__ import annotations

from central_agent import registry
from central_agent.model import Task, TaskKind, TaskState as T, World

ALLOWED = {
    T.PENDING: {T.ASSIGNED, T.CANCELED},
    T.ASSIGNED: {T.WAIT_LOCK, T.DISPATCHED, T.PENDING, T.CANCELED},  # PENDING: 로봇이 못 쓰게 됨
    T.WAIT_LOCK: {T.DISPATCHED, T.PENDING, T.CANCELED},
    T.DISPATCHED: {T.RUNNING, T.FAILED, T.ASSIGNED, T.WAIT_LOCK},  # 뒤 둘: 못 보냄(#265)
    T.RUNNING: {T.SUCCEEDED, T.FAILED},
    T.FAILED: {T.PENDING, T.BLOCKED, T.CANCELED},                # CANCELED: 정지(STOPPING)
    T.BLOCKED: {T.PENDING, T.CANCELED},
}


class TaskError(ValueError):
    """허용되지 않는 작업 상태 변경."""


def new_task(world: World, kind: str, priority: int, now_ns: int, **fields) -> Task:
    """번호를 붙여 작업을 만들고 world.tasks에 넣는다. state를 주면 그 상태로 시작(예: BLOCKED)."""
    world.task_seq += 1
    task = Task(task_id=f'T{world.task_seq}', kind=kind, priority=priority, created_ns=now_ns,
                **fields)
    world.tasks[task.task_id] = task
    return task


def _move(task: Task, new: str, now_ns: int, reason: str = '') -> None:
    if new not in ALLOWED.get(task.state, set()):
        raise TaskError(f'{task.task_id}: {task.state} → {new} 전이는 허용되지 않음')
    task.state = new
    if reason:
        task.fail_reason = reason
    if new in (T.SUCCEEDED, T.CANCELED):
        task.finished_ns = now_ns


def assign(world: World, task: Task, serial: str, now_ns: int) -> None:
    """PENDING → ASSIGNED(→ 잠금이 필요하면 WAIT_LOCK). 도착 자리를 예약한다.

    전이를 먼저 검사한다: 허용되지 않으면 예약하기 전에 TaskError(예약이 남지 않게, #261).
    """
    if T.ASSIGNED not in ALLOWED.get(task.state, set()):
        raise TaskError(f'{task.task_id}: {task.state} → {T.ASSIGNED} 전이는 허용되지 않음')
    if task.to_slot:
        registry.reserve_slot(world, task.to_slot, task.task_id)
    _move(task, T.ASSIGNED, now_ns)
    task.robot = serial
    if task.needs_zone_lock:
        _move(task, T.WAIT_LOCK, now_ns)


def unassign(world: World, task: Task, now_ns: int, reason: str) -> None:
    """보내기 전에 로봇을 못 쓰게 됨: PENDING으로 되돌리고 예약을 푼다."""
    _release(world, task)
    _move(task, T.PENDING, now_ns, reason)
    task.robot = ''


def dispatch(task: Task, now_ns: int) -> None:
    """VDA order를 보냄. 재시도마다 새 orderId (§5.4)."""
    if task.state == T.WAIT_LOCK or task.state == T.ASSIGNED:
        task.attempts += 1
        task.order_id = f'{task.task_id}#{task.attempts}'
        task.dispatched_ns = now_ns
    _move(task, T.DISPATCHED, now_ns)


def undispatch(task: Task, now_ns: int) -> None:
    """order를 실제로 보내지 못함(MQTT 연결 없음, #265): 보내기 전 상태로 되돌린다.

    로봇·예약·잠금은 그대로 두고, 시도 횟수와 orderId도 되돌린다 — 다음 tick에 같은 orderId로
    다시 보낸다. 「못 보냄」은 실패가 아니므로 자동 재시도 1회(§8.2)를 쓰지 않는다.
    """
    if task.state != T.DISPATCHED:
        raise TaskError(f'{task.task_id}: {task.state}는 보내기 전으로 되돌릴 수 없음')
    _move(task, T.WAIT_LOCK if task.needs_zone_lock else T.ASSIGNED, now_ns)
    task.attempts = max(0, task.attempts - 1)
    task.order_id = f'{task.task_id}#{task.attempts}' if task.attempts else ''
    task.dispatched_ns = 0


def mark_running(task: Task, now_ns: int) -> None:
    """state.orderId가 내 order와 같아짐."""
    _move(task, T.RUNNING, now_ns)


def mark_attached(world: World, task: Task) -> None:
    """붙이기(pick) 성공: VDA loads에 파레트가 들어옴 → 파레트는 로봇 위, IN_TRANSIT."""
    if task.kind != TaskKind.MOVE_PALLET or task.attached:
        return
    if task.state not in (T.DISPATCHED, T.RUNNING):
        raise TaskError(f'{task.task_id}: {task.state}에서는 붙일 수 없음')
    registry.take_onto_robot(world, task.pallet_id, task.robot)
    task.attached = True


def mark_dropped(world: World, task: Task) -> bool:
    """내린 순간(도착 node에서 drop action 시작 뒤 loads에서 빠짐): 파레트 위치만 도착 자리로 옮긴다.

    상태 전이(target_state)는 작업이 끝날 때(succeed·fail) 한다. 내린 뒤에도 주문에는 셀 밖으로 나오는
    이동이 남아 있어, 그동안 지도가 파레트를 로봇 위에 그리던 것을 막는다(12-16). 바꿨으면 True.
    지금 내릴 수 없으면(자리·상태 검사 실패) 아무것도 바꾸지 않고 False — 예전처럼 succeed에서 한 번에 내린다.
    """
    if task.kind != TaskKind.MOVE_PALLET or not task.attached or task.dropped:
        return False
    if task.state not in (T.DISPATCHED, T.RUNNING):
        raise TaskError(f'{task.task_id}: {task.state}에서는 내릴 수 없음')

    try:
        registry.put_down_from_robot(world, task.pallet_id, task.to_slot, task.target_state,
                                     task.task_id)
    except registry.RegistryError:
        return False
    task.dropped = True
    return True


def succeed(world: World, task: Task, now_ns: int) -> None:
    """마지막 node 도달 + 모든 action FINISHED. MOVE_PALLET이면 도착 자리에 내리고 계획한 상태로.

    이미 내린 작업(dropped)이면 위치는 그대로 두고 상태 전이만 한다.
    든 채 기다리는 작업(keep_load, BA-24 안 2)이면 내리지 않는다: 파레트는 로봇 위(IN_TRANSIT)에 두고, 도착 자리
    (출하장) 예약은 풀고, 비우기를 기다리기 시작한 시각을 남긴다. 출하장은 그 로봇이 서 있는 동안 planner가 막는다.
    """
    if task.kind == TaskKind.MOVE_PALLET and task.keep_load:
        if not task.attached:
            mark_attached(world, task)
        _release(world, task)
        world.drain_wait_since[task.pallet_id] = now_ns
    elif task.kind == TaskKind.MOVE_PALLET:
        if task.dropped:
            registry.settle_dropped(world, task.pallet_id, task.to_slot, task.target_state)
        else:
            if not task.attached:
                mark_attached(world, task)
            registry.drop_from_robot(world, task.pallet_id, task.to_slot, task.target_state,
                                     task.task_id)
    else:
        _release(world, task)       # CHARGE·GO_TO: 자리를 차지하지 않으므로 예약만 푼다
    _move(task, T.SUCCEEDED, now_ns)

    # 자동 재시도가 성공함: 잡아 둔 상한 1을 되돌린다(E-28 1·3번)
    settle_auto_retry(world, task, succeeded=True)


def fail(world: World, task: Task, now_ns: int, reason: str) -> None:
    """실패. 붙인 뒤면 파레트는 로봇 위에 있다고 본다(IN_TRANSIT 유지). 도착 자리 예약은 푼다.

    내린 뒤 실패(셀을 나오다 실패·STOP 취소)면 파레트는 이미 도착 자리에 있으므로 운반은 끝난 것으로 보고
    계획한 상태로 바꾼다. 작업은 FAILED로 남고(이유 기록), planner가 다시 내리러 보내지 않고 닫는다.
    """
    _move(task, T.FAILED, now_ns, reason)

    # 자동 재시도가 다시 실패함: 잡아 둔 상한 1은 쓴 것으로 남긴다(E-28 3번)
    settle_auto_retry(world, task, succeeded=False)

    if task.dropped:
        registry.settle_dropped(world, task.pallet_id, task.to_slot, task.target_state)
    if task.to_slot:
        registry.release_slot(world, task.to_slot, task.task_id)


def block(task: Task, now_ns: int, reason: str = '') -> None:
    """사용자 결정 대기."""
    _move(task, T.BLOCKED, now_ns, reason or task.fail_reason)


def retry(world: World, task: Task, now_ns: int) -> None:
    """FAILED·BLOCKED → PENDING(자동 재시도 또는 사용자 RETRY).

    붙인 뒤 실패한 작업은 파레트가 그 로봇 위에 있으므로 로봇을 그대로 두고, 다시 보낼 때는 도착 자리
    `drop`만 보낸다(vda.build_order, 2026-12-11). 이미 내린 작업(dropped)은 다시 하지 않는다(TaskError).
    CHARGE·GO_TO는 그 로봇을 위한 작업이라 로봇을 그대로 둔다(비우면 그 로봇에 CHARGE가 하나
    더 생기고, 남은 작업이 다른 로봇에게 갈 수 있음, #267). MOVE_PALLET만 아무 로봇이나 맡게 비운다.
    """
    if task.dropped:
        raise TaskError(f'{task.task_id}: 이미 내린 작업은 다시 할 수 없음(파레트는 도착 자리)')
    _move(task, T.PENDING, now_ns)
    if task.kind == TaskKind.MOVE_PALLET and not task.attached:
        task.robot = ''


def requeue_battery(world: World, task: Task, now_ns: int) -> None:
    """로봇이 배터리 부족(`INSUFFICIENT_BATTERY`)으로 거절한 운반: FAILED → PENDING(E-29 8번).

    파레트를 들기 전이므로 예약을 풀고 로봇을 비운다. 거절한 로봇은 `battery_refused`에 남겨
    충전해 회복하기 전에는 같은 작업을 다시 맡지 않게 한다(planner._can_take). 운영자 결정 대기도,
    자동 복구 횟수도 쓰지 않는다.
    """
    if task.kind != TaskKind.MOVE_PALLET or task.attached or task.dropped:
        raise TaskError(f'{task.task_id}: 파레트를 들기 전 운반만 다시 계획할 수 있음')
    refused = task.robot
    _release(world, task)
    _move(task, T.PENDING, now_ns)
    task.robot = ''
    task.battery_refused = refused


def cancel(world: World, task: Task, now_ns: int, reason: str = '') -> None:
    if holding(task):
        raise TaskError(f'{task.task_id}: 파레트를 든 작업은 취소할 수 없음(사용자 복구)')
    _release(world, task)
    _move(task, T.CANCELED, now_ns, reason)

    # 결과를 보기 전에 취소됨(사용자 CANCEL·STOP): 성공이 아니므로 잡아 둔 1은 쓴 것으로 남긴다
    settle_auto_retry(world, task, succeeded=False)


def settle_auto_retry(world: World, task: Task, succeeded: bool) -> None:
    """자동 재시도의 결과가 났을 때 잡아 둔 상한을 정리한다(E-28).

    재시도할 때 planner.apply가 실행 전체 자동 복구 수를 1 올려 잡아 둔다. 그 작업이 성공하면
    되돌리고, 실패·취소면 쓴 것으로 남긴다. 잡아 둔 것이 없으면(첫 시도·사용자 RETRY) 아무것도 안 한다.
    """
    if not task.auto_retry_held:
        return

    task.auto_retry_held = False
    if succeeded:
        world.agent.auto_recovery_used = max(0, world.agent.auto_recovery_used - 1)


def holding(task: Task) -> bool:
    """파레트가 아직 이 작업의 로봇 위에 있다고 보는지(붙였고 아직 내리지 않음)."""
    return task.attached and not task.dropped


def _release(world: World, task: Task) -> None:
    if task.to_slot:
        registry.release_slot(world, task.to_slot, task.task_id)
