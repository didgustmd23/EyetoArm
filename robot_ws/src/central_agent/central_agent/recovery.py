"""복구 판단 (E 상세설계 §8, 계획 v2.5 §2.1 「복구 승인 규칙」). ROS 의존 없음.

planner.decide가 tick마다 부른다. 세계 상태는 바꾸지 않고 결정만 내며, 반영은 planner.apply.

분류 팔 잠금(§8.1) — C가 판정한 `auto_recovery_allowed`를 따른다(E가 원인 표를 따로 들지 않음):
- 스위치 꺼짐 → 사용자 대기(화면 `arm_lock_waiting_user`). 아무것도 보내지 않음.
- 켜짐 + 허용 + 이 잠금(run_epoch, lock_id)에서 아직 안 함 + 실행 전체 상한 미만
  → 교대 구역에 이동 로봇이 없을 때 `~/recover_run`(initiator AGENT) 1회.
- 자동 복구가 거부·실패(같은 잠금이 남음) → 스위치와 상관없이 사용자.

이동 로봇 작업 실패(§8.2) — 작업당 자동 재시도 최대 3회(2026-12-11 E 결정, 전에는 붙이기 전 1회):
- 이유가 주행 실패(NODE_UNREACHABLE)·동작 실패(ACTION_FAILED)이고 로봇이 정상(연결·위치 앎·비상 정지
  없음·FATAL 없음)이고 재시도 3회 전이고 상한 미만 → 재시도. 파레트를 든 뒤 실패(`attached`)도 재시도하되
  같은 로봇에게 도착 자리 `drop`만 다시 보낸다(tasks.retry·vda.build_order). 내려놓기 실패처럼 연결부가
  「파레트 밑」(FATAL)을 내면 로봇이 정상이 아니므로 사용자.
- 그 밖(거부, 수락 시간 초과, 끊김, 재시도 다 씀, 스위치 꺼짐, 운전 중 아님) → 사용자.
분류 팔·이동 로봇의 자동 시도는 실행 전체 상한(`recovery.run_auto_recovery_limit`)을 함께 쓴다.
"""

from __future__ import annotations

from central_agent.model import AgentMode, Holder, Task, TaskState as T, World

AUTO_RETRY_REASONS = ('NODE_UNREACHABLE', 'ACTION_FAILED')
MAX_ATTEMPTS = 4                 # 첫 시도 + 자동 재시도 3회(2026-12-11 E 결정)

# 결정 value(기록·화면용): 왜 사용자에게 넘겼는지
USER_SWITCH_OFF = 'SWITCH_OFF'
USER_LIMIT = 'RUN_LIMIT_REACHED'
USER_REASON = 'NOT_AUTO_REASON'
USER_SECOND = 'SECOND_FAILURE'      # 재시도를 다 씀(이름은 화면·기록 호환으로 그대로)
USER_ROBOT = 'ROBOT_NOT_OK'
USER_MODE = 'NOT_RUNNING'


def arm_lock_key(world: World) -> str:
    return f'{world.arm.run_epoch}/{world.arm.lock_id}'


def limit_left(world: World, limit: int) -> bool:
    return world.agent.auto_recovery_used < limit


def robot_ok(world: World, serial: str, now_ns: int, stale_ns: int) -> bool:
    v = world.amrs.get(serial)
    return (v is not None and not v.is_stale(now_ns, stale_ns) and v.connection == 'ONLINE'
            and v.localized and not v.estop and not any(lvl == 'FATAL' for _, lvl in v.errors))


def task_auto_retry(world: World, task: Task, now_ns: int, stale_ns: int,
                    limit: int) -> str:
    """실패한 작업을 자동으로 다시 해도 되면 '', 아니면 사용자에게 넘기는 이유."""
    if world.agent.mode != AgentMode.RUNNING:
        return USER_MODE
    if not world.agent.auto_recovery:
        return USER_SWITCH_OFF
    if task.fail_reason not in AUTO_RETRY_REASONS:
        return USER_REASON
    if task.attempts >= MAX_ATTEMPTS:
        return USER_SECOND
    if not robot_ok(world, task.robot, now_ns, stale_ns):
        return USER_ROBOT
    if not limit_left(world, limit):
        return USER_LIMIT
    return ''


def arm_waiting_user(world: World, limit: int) -> bool:
    """분류 팔이 잠겼고 E가 자동으로 풀지 않을 것 → 화면 「사용자 승인 대기」."""
    arm, agent = world.arm, world.agent
    if not arm.locked:
        return False
    key = arm_lock_key(world)
    if key == world.arm_recovery_pending:
        return False                                   # 자동 복구 응답을 기다리는 중
    if key in world.arm_recovery_tried:
        return True                                    # 해 봤는데 그대로 잠김 → 사용자
    return not (agent.auto_recovery and arm.auto_recovery_allowed and limit_left(world, limit))


def arm_zone_clear(world: World) -> bool:
    """이동 로봇이 교대 구역 잠금을 쥐지 않았고 구역 작업이 로봇 위에 없음."""
    if any(z.holder == Holder.AMR for z in world.zone_locks.values()):
        return False
    return not any(t.zone_id and t.state in T.ON_ROBOT for t in world.tasks.values())


def arm_should_recover(world: World, limit: int) -> bool:
    arm = world.arm
    return (world.agent.mode == AgentMode.RUNNING and arm.locked and world.agent.auto_recovery
            and arm.auto_recovery_allowed and limit_left(world, limit)
            and not world.arm_recovery_pending
            and arm_lock_key(world) not in world.arm_recovery_tried and arm_zone_clear(world))
