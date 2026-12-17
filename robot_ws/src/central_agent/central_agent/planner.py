"""판단 규칙 (E 상세설계 §5.3·§6·§7). ROS 의존 없음.

decide(world, now_ns, params) -> list[Decision]: 세계 상태를 바꾸지 않고 결정만 낸다.
apply(world, decisions, now_ns, params): 결정을 세계 상태에 반영한다. 밖으로 보내는 것
(VDA order, C ~/set_sort_plan, 충전 멈춤, 사용자 알림)은 노드가 같은 결정을 보고 보낸다.

한 tick 순서: 막는 조건 → 실패 작업 → 배터리 → 파레트 교체(§5.3) → 잠금 우선·넘김(§7)
→ 배정(로봇마다 새 작업 최대 1건, 순위·생긴 순서) → 보내기.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from central_agent import recovery, registry, tasks, zonelock
from central_agent.advisor import WAIT, Advice
from central_agent.config import AgentConfig
from central_agent.model import (
    PART_CLASSES, AgentMode, Fill, Holder, Pallet, PalletState as P, Priority, SlotKind, SortPlan,
    Task, TaskKind, TaskState as T, World,
)


# ---- 매개변수 ----

@dataclass(frozen=True)
class Params:
    stale_ns: int = 3_000_000_000
    lease_ns: int = 20_000_000_000
    battery_low: float = 30.0
    battery_recover: float = 60.0
    battery_critical: float = 15.0
    drive_pct_per_m: float = 0.15
    idle_pct_per_s: float = 0.01
    speed_mps: float = 0.3
    handling_s: float = 30.0
    auto_recovery_limit: int = 3          # 실행 전체 자동 복구 상한(분류 팔·이동 로봇 함께)
    drain_wait_ns: int = 10_000_000_000   # 출하장에서 든 채 비우기를 기다리는 시간(BA-24 안 2, 시뮬 비우기)

    @classmethod
    def from_config(cls, cfg: AgentConfig) -> 'Params':
        a, b = cfg.agent, cfg.agent.get('battery', {})
        return cls(
            stale_ns=int(float(a['stale_after_s']) * 1e9),
            lease_ns=int(float(a.get('zone_lock', {}).get('lease_s', 20.0)) * 1e9),
            battery_low=float(b.get('low_percent', 30.0)),
            battery_recover=float(b.get('recover_percent', 60.0)),
            battery_critical=float(b.get('critical_percent', 15.0)),
            drive_pct_per_m=float(b.get('drive_percent_per_m', 0.15)),
            idle_pct_per_s=float(b.get('idle_percent_per_s', 0.01)),
            speed_mps=float(b.get('est_speed_mps', 0.3)),
            handling_s=float(b.get('est_handling_s', 30.0)),
            auto_recovery_limit=int(a.get('recovery', {}).get('run_auto_recovery_limit', 3)),
            drain_wait_ns=int(float(a.get('swap', {}).get('drain_wait_s', 10.0)) * 1e9),
        )


# ---- 결정 ----

@dataclass(frozen=True)
class Decision:
    kind: str
    task_id: str = ''
    pallet_id: str = ''
    part_class: str = ''
    serial: str = ''
    zone_id: str = ''
    value: str = ''              # 결정마다 뜻이 다름(정렬 처리, 우선 쪽, 이유 등)
    generation: int = 0
    note: str = ''               # 기록용 덧말(예: 사용자에게 넘긴 이유)
    task: Task | None = field(default=None, compare=False)


class D:
    """결정 종류. ★ = 노드가 밖으로 보냄."""
    CREATE_TASK = 'CREATE_TASK'
    ASSIGN = 'ASSIGN'
    UNASSIGN = 'UNASSIGN'
    DISPATCH = 'DISPATCH'                    # ★ VDA order
    BLOCK_TASK = 'BLOCK_TASK'                # ★ 화면 「사용자 승인 대기」
    AUTO_RETRY = 'AUTO_RETRY'                # 자동 복구: 실패 작업 재시도 1회(§8.2)
    RECOVER_ARM = 'RECOVER_ARM'              # ★ C ~/recover_run(initiator AGENT, §8.1)
    CANCEL_TASK = 'CANCEL_TASK'
    DEACTIVATE = 'DEACTIVATE'                # 표에서 내림(ACTIVE → FULL_WAITING)
    ACTIVATE = 'ACTIVATE'                    # 셀의 대기 파레트를 표에 올림(STAGED → ACTIVE)
    SET_SORT_PLAN = 'SET_SORT_PLAN'          # ★ C ~/set_sort_plan
    EMPTY_PALLET = 'EMPTY_PALLET'            # 시뮬 비우기(AT_DRAIN → EMPTIED → EMPTY_READY, 든 채면 개수만 0)
    SET_LOCK_PRIORITY = 'SET_LOCK_PRIORITY'
    REQUEST_HANDOVER = 'REQUEST_HANDOVER'
    CLEAR_HANDOVER = 'CLEAR_HANDOVER'
    GRANT_LOCK = 'GRANT_LOCK'
    RELEASE_LOCK = 'RELEASE_LOCK'
    SET_LOW_BATTERY = 'SET_LOW_BATTERY'
    STOP_CHARGING = 'STOP_CHARGING'          # ★ VDA instantAction stopCharging
    REPLAN_BATTERY = 'REPLAN_BATTERY'        # 배터리 부족 거절 운반을 다시 대기로(E-29 8번, 운영자 대기 아님)
    PREEMPT_PARK = 'PREEMPT_PARK'            # ★ 대기 자리로 가는 로봇에 cancelOrder(E-26 1번, 상위 작업에 양보)
    LLM_FALLBACK = 'LLM_FALLBACK'            # LLM 답을 못 써 규칙 순위로 감(기록만, 세계 상태는 안 바뀜)
    NOTIFY = 'NOTIFY'                        # ★ 화면 알림
    SET_MODE = 'SET_MODE'



# ---- 로봇 이용 가능 상태 (§4.3) ----

class Avail:
    OFFLINE = 'OFFLINE'
    FAULT = 'FAULT'
    CHARGING = 'CHARGING'
    BUSY = 'BUSY'
    LOW_BATTERY = 'LOW_BATTERY'
    IDLE = 'IDLE'


def battery_low(world: World, serial: str, prm: Params) -> bool:
    """히스테리시스: 낮음이면 회복 기준까지, 아니면 낮음 기준 밑으로 갈 때 낮음."""
    soc = world.amrs[serial].soc
    if world.amr_low.get(serial, False):
        return soc < prm.battery_recover
    return soc < prm.battery_low


def availability(world: World, serial: str, now_ns: int, prm: Params) -> str:
    v = world.amrs[serial]
    if v.is_stale(now_ns, prm.stale_ns) or v.connection != 'ONLINE':
        return Avail.OFFLINE
    if v.estop or not v.localized or any(lvl == 'FATAL' for _, lvl in v.errors):
        return Avail.FAULT
    if v.charging:
        return Avail.CHARGING
    if any(t.robot == serial and t.state in T.ON_ROBOT for t in world.tasks.values()):
        return Avail.BUSY
    if battery_low(world, serial, prm):
        return Avail.LOW_BATTERY
    return Avail.IDLE


def estimate_use(world: World, serial: str, task: Task, prm: Params) -> float:
    """예상 소모 %(§6.3): 직선 거리 × 주행 소모 + 시간 × 정지 소모. 임시 어림."""
    v = world.amrs[serial]
    pts = [(v.x, v.y)] + [(world.slots[s].x, world.slots[s].y)
                          for s in (task.from_slot, task.to_slot) if s]
    dist = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
    seconds = dist / prm.speed_mps + prm.handling_s
    return dist * prm.drive_pct_per_m + seconds * prm.idle_pct_per_s


# ---- decide ----

# 로봇 작업 없이 표·파레트 상태만 바꾸는 결정(일시정지 중에도 함)
TABLE_DECISIONS = (D.DEACTIVATE, D.ACTIVATE, D.SET_SORT_PLAN, D.NOTIFY)
BATTERY_REFUSED = 'INSUFFICIENT_BATTERY'   # 이동 로봇 연결부의 배터리 부족 거절 errorType(E-29)

def decide(world: World, now_ns: int, prm: Params, advisor=None) -> list[Decision]:
    out: list[Decision] = []
    mode = world.agent.mode

    # 충전 멈춤은 운전 상태와 상관없이(충전소를 오래 막지 않게)
    for serial, v in world.amrs.items():
        if v.charging and v.soc >= prm.battery_recover and not v.is_stale(now_ns, prm.stale_ns):
            out.append(Decision(D.STOP_CHARGING, serial=serial))

    if mode == AgentMode.STOPPING:
        for t in world.open_tasks():
            if t.state in (T.PENDING, T.BLOCKED, T.FAILED) and not tasks.holding(t):
                out.append(Decision(D.CANCEL_TASK, task_id=t.task_id, value='STOPPING'))
            elif t.state == T.FAILED:      # 파레트를 든 채 실패: 취소할 수 없음 → 사용자 복구
                out.append(Decision(D.BLOCK_TASK, task_id=t.task_id, value=t.fail_reason))
        out += _lock_decisions(world, now_ns, prm, active=False)
        if not any(t.state in T.ON_ROBOT for t in world.tasks.values()):
            out.append(Decision(D.SET_MODE, value=AgentMode.OFF))
        return out

    # 실패한 작업: 자동 재시도 1회 또는 사용자 결정 대기(§8.2, recovery). 새 작업을 내는 것이
    # 아니므로 PAUSED·분류 팔 사본 오래됨에도 한다(화면 blocked_task_ids). PAUSED면 사용자.
    # 상한은 apply에서야 올라가므로, 이번 tick에 낸 자동 복구만큼 남은 상한을 줄여 넘긴다(#282).
    limit = prm.auto_recovery_limit
    if mode in (AgentMode.RUNNING, AgentMode.PAUSED):
        for t in world.open_tasks():
            if t.state != T.FAILED:
                continue

            # E-26 1번: 상위 작업에 양보하려고 멈춘 대기 자리 GO_TO → 운영자 대기·자동 재시도 없이 닫는다
            if t.kind == TaskKind.GO_TO and t.fail_reason == PREEMPTED:
                out.append(Decision(D.CANCEL_TASK, task_id=t.task_id, value=PREEMPTED,
                                    note=PREEMPTED))
                continue

            # 내린 뒤 실패(셀을 나오다 실패): 파레트는 이미 도착 자리 → 다시 하지 않고 닫는다(이유는 그대로)
            if t.dropped:
                out.append(Decision(D.CANCEL_TASK, task_id=t.task_id, value=t.fail_reason,
                                    note='DROPPED'))
                continue

            # E-29 8번: 로봇이 배터리 부족으로 거절한 운반(들기 전)은 그 로봇을 충전으로 보내고 작업은 다시 대기로.
            # 같은 작업을 두 번째로 거절하면(충전 뒤에도 모자람) 예전처럼 아래 규칙(운영자 결정 대기)으로
            if _battery_refusal(world, t, mode):
                out.append(Decision(D.REPLAN_BATTERY, task_id=t.task_id, serial=t.robot,
                                    value=t.fail_reason))
                out += _charge_now(world, t.robot, prm)
                continue

            why = recovery.task_auto_retry(world, t, now_ns, prm.stale_ns, limit)
            if why:
                out.append(Decision(D.BLOCK_TASK, task_id=t.task_id, value=t.fail_reason,
                                    note=why))
            else:
                out.append(Decision(D.AUTO_RETRY, task_id=t.task_id, value=t.fail_reason))
                limit -= 1

    # §6.1 ① 운전 중이 아님 ② 분류 팔 사본 오래됨 → 새 작업·잠금 허가 없음
    if mode == AgentMode.PAUSED:
        # 새로 허가·넘김 요청은 안 하지만, 로봇이 구역 일을 마쳤으면 잠금을 풀고 넘김 요청을
        # 내려 분류 팔이 일시정지 동안에도 구역을 쓰게 한다.
        # 놓을 상자 표 쪽 결정(꽉 찬 상자 내리기·대기 파레트 올리기·HOLD·너트 알림)은 로봇을 움직이지
        # 않으므로 일시정지 중에도 한다. 안 하면 분류 팔이 찬 상자에 계속 놓는다. 운반 작업은 만들지 않음.
        out += [d for d in _swap_decisions(world, now_ns, prm) if d.kind in TABLE_DECISIONS]
        return out + _lock_decisions(world, now_ns, prm, active=False)
    if mode != AgentMode.RUNNING or world.arm.is_stale(now_ns, prm.stale_ns):
        return out

    avail = {s: availability(world, s, now_ns, prm) for s in world.amrs}

    # 분류 팔 잠금 자동 복구(§8.1): 스위치·C 판정·잠금당 1회·상한·교대 구역에 로봇 없음
    if recovery.arm_should_recover(world, limit):
        out.append(Decision(D.RECOVER_ARM, value=recovery.arm_lock_key(world),
                            generation=world.arm.lock_id))

    for t in world.open_tasks():
        if t.state in (T.ASSIGNED, T.WAIT_LOCK) and avail.get(t.robot) in (
                Avail.OFFLINE, Avail.FAULT):
            out.append(Decision(D.UNASSIGN, task_id=t.task_id, value=avail[t.robot]))

    # 배터리 낮음 히스테리시스 갱신
    for serial in world.amrs:
        low = battery_low(world, serial, prm)
        if low != world.amr_low.get(serial, False):
            out.append(Decision(D.SET_LOW_BATTERY, serial=serial, value='1' if low else ''))

    out += _swap_decisions(world, now_ns, prm)
    out += _battery_tasks(world, avail, prm)
    out += _park_tasks(world, avail)
    out += _preempt_park(world, avail, prm)
    out += _lock_decisions(world, now_ns, prm)
    # 같은 tick에 취소한 작업은 배정·보내기 후보에서 뺀다(apply가 취소를 먼저 반영하므로, #261)
    canceled = {d.task_id for d in out if d.kind == D.CANCEL_TASK}
    out += _assign(world, avail, now_ns, prm, canceled, advisor)
    out += _dispatch(world, {d.task_id for d in out if d.kind == D.GRANT_LOCK}, canceled)
    return out


def _open_for_pallet(world: World, pallet_id: str) -> bool:
    return any(t.pallet_id == pallet_id for t in world.open_tasks())


def _open_to_slot(world: World, slot_id: str) -> bool:
    return any(t.to_slot == slot_id for t in world.open_tasks())


def _slot_free(world: World, slot_id: str) -> bool:
    s = world.slots[slot_id]
    return s.occupied_by is None and s.reserved_by is None and not _open_to_slot(world, slot_id)


def _slot_of(world: World, kind: str, part_class: str | None = None) -> str | None:
    for s in world.slots.values():
        if s.kind == kind and s.part_class == part_class and s.transport:
            return s.slot_id
    return None


def _zone_for(world: World, *slot_ids: str) -> str:
    """작업이 지나는 교대 구역: 출발·도착 자리 가운데 구역 안 자리의 구역(D layout 자리별 구역)."""
    return next((world.slots[s].zone_id for s in slot_ids if s and world.slots[s].zone_id), '')


def _create(out: list[Decision], world: World, kind: str, priority: int, **f) -> None:
    out.append(Decision(D.CREATE_TASK, value=kind, task=Task(
        task_id='', kind=kind, priority=priority, created_ns=0,
        zone_id=_zone_for(world, f.get('from_slot', ''), f.get('to_slot', '')), **f)))


def plan_of(p: Pallet) -> str:
    """교체 한 번 = 빠지는 파레트 하나. 그 파레트가 ACTIVE가 된 세대로 묶는다(빼기·비우기·되돌리기가
    같은 plan_id). 표 세대는 내릴 때·올릴 때 +1이라 지금 값을 쓰면 갈라진다(#246)."""
    gen = min((b.place_table_generation for b in p.bins.values()), default=0)
    return f'SWAP/{p.pallet_id}/{gen}'


NUT_FULL_NOTE = '너트 상자가 꽉 참: 사람이 비운 뒤 화면에서 「개수 0」(EMPTY_BIN)을 보내 주세요'


def _swap_decisions(world: World, now_ns: int, prm: Params) -> list[Decision]:
    """§5.3 파레트 교체(12/2 팀 회의 §12.3: 셀 앞자리 둘, 파레트마다 볼트 A·B 상자 둘).

    파레트 상태에서 매 tick 다시 계산한다(재시작에도 안전).
    1. 쓰는 파레트(ACTIVE)의 상자 하나라도 꽉 참 → 표에서 내리고(FULL_WAITING), 셀에 대기
       파레트(STAGED)가 있으면 같은 tick에 그 파레트를 올림(두 종류 세대 +1, HOLD 없음).
       쓰는 파레트가 없는데 대기 파레트가 있으면(빈 파레트가 막 도착) 올림.
    2. 꽉 찬 파레트를 출하장(DRAIN)으로. 안쪽 자리(passes_through)부터 채움.
       BA-24 안 2: 출하장에 내려놓지 않고 든 채 가서 선다(keep_load). 로봇이 서 있는 출하장과, 그 로봇을
       가두거나(바깥 자리) 그 로봇 때문에 지나갈 수 없는(안쪽 자리) 출하장에는 보내지 않는다.
    3. 빈 셀에 빈 파레트를 대기로: 든 채 비운 파레트 먼저(그 로봇이 drop만), 다음 출하장에서 비운 것,
       없으면 보관 자리(STORE). 아직 비우기를 기다리는 파레트가 돌아올 셀은 다른 파레트로 채우지 않는다.
       처음 셀이 있는 파레트는 그 셀로만(EA-14).
       쓰는 파레트가 없으면 P1, 있으면 P3(미리 가져다 두기).
    4. 출하장의 파레트: 비우고(시뮬) 남는 빈 파레트는 보관 자리로(P5). 든 채 비운 파레트도 갈 셀이 없으면
       보관 자리로(그 로봇이 drop만). 둘 다 없으면 든 채 기다린다.
    5. 옮기지 않는 자리(너트 셀, N3)의 상자가 꽉 참 → 표에서 내리고 화면 알림. 사람이 비운 뒤
       EMPTY_BIN 명령으로 다시 0부터.
    표에 그 종류의 쓰는 상자가 없으면 HOLD, 다시 오르면 PLACE(C ~/set_sort_plan).
    """
    out: list[Decision] = []
    planned_to: set[str] = set()      # 이번 tick에 만든 작업의 도착 자리(중복 방지)
    planned: set[str] = set()         # 이번 tick에 작업을 만든 파레트

    slots = world.slots
    drains = sorted((s.slot_id for s in slots.values() if s.kind == SlotKind.DRAIN),
                    key=lambda x: -len(slots[x].passes_through))

    # BA-24 안 2: 파레트를 든 채 출하장 node에 서 있는 로봇(비우기를 기다리거나 셀로 가져갈 차례)
    drain_at = {slots[d].vda_node_id: d for d in drains}
    held: dict[str, tuple[str, str]] = {}            # 파레트 → (로봇, 출하장)
    for p in world.pallets.values():
        view = world.amrs.get(p.on_robot or '')
        d = drain_at.get(view.last_node_id) if view is not None else None
        if d is not None:
            held[p.pallet_id] = (view.serial, d)
    # 로봇이 서 있거나 든 채 서러 가는 출하장
    busy_drains = {d for _, d in held.values()} | {
        t.to_slot for t in world.open_tasks() if t.keep_load}

    def passable(slot_id: str) -> bool:
        return all(world.slots[x].occupied_by is None and world.slots[x].reserved_by is None
                   and x not in planned_to and x not in busy_drains
                   for x in world.slots[slot_id].passes_through)

    def traps(slot_id: str) -> bool:
        """이 출하장에 서면 안쪽 출하장에 선 로봇이 못 나오거나, 이미 로봇이 서 있다."""
        return slot_id in busy_drains or any(slot_id in slots[h].passes_through for h in busy_drains)

    def free(slot_id: str) -> bool:
        return slot_id not in planned_to and _slot_free(world, slot_id) and passable(slot_id)

    def idle(p: Pallet) -> bool:
        return p.pallet_id not in planned and not _open_for_pallet(world, p.pallet_id)

    def move(prio: int, p: Pallet, to: str, target: str, plan: str, **extra) -> None:
        planned_to.add(to)
        planned.add(p.pallet_id)
        _create(out, world, TaskKind.MOVE_PALLET, prio, pallet_id=p.pallet_id,
                from_slot=p.slot_id, to_slot=to, target_state=target, plan_id=plan, **extra)

    def carry(prio: int, p: Pallet, to: str, target: str, plan: str) -> None:
        """든 채 비운 파레트를 그 로봇이 그대로 가져간다(도착 자리 drop만, vda.build_order attached)."""
        serial, d = held[p.pallet_id]
        planned_to.add(to)
        planned.add(p.pallet_id)
        _create(out, world, TaskKind.MOVE_PALLET, prio, pallet_id=p.pallet_id, from_slot=d,
                to_slot=to, target_state=target, plan_id=plan, robot=serial, attached=True)

    on_transport = [p for p in sorted(world.pallets.values(), key=lambda p: p.pallet_id)
                    if not (p.slot_id and not slots[p.slot_id].transport)]
    cells = [s.slot_id for s in slots.values() if s.kind == SlotKind.CELL and s.transport]
    # 출하장은 안쪽 자리(지나는 자리가 있는 곳)부터 채우고, 꺼낼 때는 바깥부터(drains 순서, 위)
    stores = [s.slot_id for s in slots.values() if s.kind == SlotKind.STORE]

    # 1. 쓰는 파레트 교체
    active = next((p for p in on_transport if p.state == P.ACTIVE), None)
    standby = [p for p in on_transport if p.state == P.STAGED and p.slot_id in cells and idle(p)]
    leaving = active if active is not None and registry.pallet_fill(
        world, active.pallet_id) == Fill.FULL else None
    coming = standby[0] if standby and (active is None or leaving is not None) else None
    if coming is not None and _amr_in_zone(world, slots[coming.slot_id].zone_id):
        coming = None       # E-27: 이동 로봇이 구역을 놓은 뒤 올림(그동안 그 종류는 HOLD)
    if leaving is not None:
        out.append(Decision(D.DEACTIVATE, pallet_id=leaving.pallet_id))
    if coming is not None:
        out.append(Decision(D.ACTIVATE, pallet_id=coming.pallet_id))

    # 5. 옮기지 않는 자리의 상자(너트)
    fixed_leaving = []
    for p in world.pallets.values():
        if p.slot_id and not slots[p.slot_id].transport and p.state == P.ACTIVE \
                and registry.pallet_fill(world, p.pallet_id) == Fill.FULL:
            fixed_leaving.append(p)
            out.append(Decision(D.DEACTIVATE, pallet_id=p.pallet_id))
            out.append(Decision(D.NOTIFY, pallet_id=p.pallet_id,
                                part_class='·'.join(p.part_classes), value=NUT_FULL_NOTE))

    # 표에 없는 종류는 HOLD, 다시 오르면 PLACE. 이번 tick의 내림·올림 뒤 세대를 보낸다.
    for pc in PART_CLASSES:
        entry = world.place_table[pc]
        down = any(pc in p.bins for p in [leaving, *fixed_leaving] if p is not None)
        up = coming is not None and pc in coming.bins
        gen = entry.generation + int(down) + int(up)
        want = SortPlan.PLACE if up or (entry.active and not down) else SortPlan.HOLD
        if world.sort_plan[pc] != want:
            out.append(Decision(D.SET_SORT_PLAN, part_class=pc, value=want, generation=gen))

    # 2. 꽉 찬 파레트를 출하장으로
    for p in on_transport:
        if (p.state == P.FULL_WAITING or p is leaving) and p.slot_id in cells and idle(p):
            to = next((d for d in drains if free(d) and not traps(d)), None)
            if to is not None:
                move(Priority.SWAP, p, to, P.AT_DRAIN, plan_of(p), keep_load=True)

    # 든 채 기다리는 파레트: 비우기 시간이 지나면 비운다(시뮬). 시계가 뒤로 갔으면(시뮬 재시작) 지난 것으로 본다
    ready: list[Pallet] = []                  # 비웠고 그 로봇이 가져갈 차례
    # 아직 비우는 중이거나 든 채 출하장으로 가는 중(셀이 들 때 이미 비므로, 그 셀을 남이 채우면 돌아올 데가 없음)
    waiting: list[Pallet] = [world.pallets[t.pallet_id] for t in world.open_tasks() if t.keep_load]
    for pid in sorted(held):
        p = world.pallets[pid]
        if not idle(p):
            continue
        since = world.drain_wait_since.get(pid)
        if not p.empty and since is not None and since <= now_ns < since + prm.drain_wait_ns:
            waiting.append(p)
            continue
        if not p.empty:
            out.append(Decision(D.EMPTY_PALLET, pallet_id=pid))
        ready.append(p)

    # 출하장 자리에 내려진 파레트(BA-24 안 2 전 방식, 예: 예전 상태 파일 복원)는 이번 판단에 비우고 바로 셀 채우기
    # 후보로 넣는다(E-25 2번). EMPTY_PALLET이 CREATE_TASK보다 먼저 반영된다
    fresh = set()
    for d in drains:
        p = world.pallets.get(slots[d].occupied_by or '')
        if p is not None and p.state == P.AT_DRAIN:
            out.append(Decision(D.EMPTY_PALLET, pallet_id=p.pallet_id))
            fresh.add(p.pallet_id)

    # 3. 빈 셀에 빈 파레트를 대기로
    has_active = (active is not None and leaving is None) or coming is not None
    spare = [p for d in reversed(drains) for p in on_transport
             if p.slot_id == d and (p.state == P.EMPTY_READY or p.pallet_id in fresh) and passable(d)]
    spare += [p for p in on_transport if p.slot_id in stores and p.state == P.EMPTY_READY]
    for cell in cells:
        if not free(cell):
            continue
        # EA-14: 두 셀은 거울 배치인데 이동 로봇은 파레트를 돌리지 않아, 다른 셀로 옮기면 180° 뒤집혀 놓인다
        back = next((p for p in ready if idle(p) and p.home_cell in ('', cell)), None)
        if back is not None:
            carry(Priority.STAGE_EMPTY if has_active else Priority.SWAP, back, cell, P.STAGED,
                  f'FILL/{cell}')
            has_active = True
            continue
        claim = next((p for p in waiting if p.home_cell in ('', cell)), None)
        if claim is not None:                 # 비우는 중인 파레트가 돌아올 셀: 비워 둔다
            waiting.remove(claim)
            continue
        src = next((p for p in spare if idle(p) and p.home_cell in ('', cell)), None)
        if src is None:
            continue
        move(Priority.STAGE_EMPTY if has_active else Priority.SWAP, src, cell, P.STAGED,
             f'FILL/{cell}')
        has_active = True                     # 두 번째 빈 셀은 미리 가져다 두기

    # 4. 출하장: 비우고(시뮬) 빈 파레트는 보관 자리로
    for d in drains:
        p = world.pallets.get(slots[d].occupied_by or '')
        if p is None or p.pallet_id in fresh:     # 이번 판단에 비운 것은 다음 판단에(셀로 못 갔을 때)
            continue
        if p.state == P.EMPTY_READY and idle(p) and passable(d):
            to = next((x for x in stores if free(x)), None)
            if to is not None:
                move(Priority.RETURN_EMPTY, p, to, P.EMPTY_READY, plan_of(p))
    for p in ready:                           # 갈 셀이 없는 든 채 비운 파레트: 보관 자리로(없으면 든 채 기다림)
        if idle(p):
            to = next((x for x in stores if free(x)), None)
            if to is not None:
                carry(Priority.RETURN_EMPTY, p, to, P.EMPTY_READY, plan_of(p))
    return out


def _amr_in_zone(world: World, zone_id: str) -> bool:
    """이동 로봇이 그 구역을 쥐었거나 그 구역 작업이 로봇에 나가 있다(분류 팔이 구역을 못 받음)."""
    lock = world.zone_locks.get(zone_id)
    return bool(zone_id) and ((lock is not None and lock.holder == Holder.AMR) or any(
        t.zone_id == zone_id and t.state in T.ON_ROBOT for t in world.open_tasks()))


def _battery_tasks(world: World, avail: dict[str, str], prm: Params) -> list[Decision]:
    out: list[Decision] = []
    charger = _slot_of(world, SlotKind.CHARGER)
    if not charger:
        return out
    for serial, a in avail.items():
        if a != Avail.LOW_BATTERY or any(t.kind == TaskKind.CHARGE and t.robot == serial
                                         for t in world.open_tasks()):
            continue
        if any(p.on_robot == serial for p in world.pallets.values()):
            continue   # 운반 중 낮음: 그 운반을 끝낸 뒤 충전(§6.3)
        urgent = world.amrs[serial].soc < prm.battery_critical
        _create(out, world, TaskKind.CHARGE,
                Priority.URGENT_CHARGE if urgent else Priority.CHARGE,
                to_slot=charger, robot=serial)
    return out


def _battery_refusal(world: World, t: Task, mode: str) -> bool:
    """다시 계획할 배터리 부족 거절인지: 운전 중, 들기 전 운반, 이 작업의 첫 거절, 충전소 있음."""
    return (mode == AgentMode.RUNNING and t.fail_reason == BATTERY_REFUSED
            and t.kind == TaskKind.MOVE_PALLET and not t.attached and not t.dropped
            and not t.battery_refused and bool(t.robot)
            and _slot_of(world, SlotKind.CHARGER) is not None)


def _charge_now(world: World, serial: str, prm: Params) -> list[Decision]:
    """거절한 로봇을 충전소로(이미 충전 작업이 있으면 그대로). 배터리 낮음 기준과 상관없이 만든다."""
    out: list[Decision] = []
    if any(t.kind == TaskKind.CHARGE and t.robot == serial for t in world.open_tasks()):
        return out

    urgent = world.amrs[serial].soc < prm.battery_critical
    _create(out, world, TaskKind.CHARGE, Priority.URGENT_CHARGE if urgent else Priority.CHARGE,
            to_slot=_slot_of(world, SlotKind.CHARGER), robot=serial)
    return out


def _park_tasks(world: World, avail: dict[str, str]) -> list[Decision]:
    """P6: 할 일 없는 로봇은 어디 있든(출하장 포함) 대기 자리로(E-18, 2026-12-17).

    이미 대기 자리·충전소에 서 있으면 보내지 않는다. 파레트를 든 로봇(BA-24 안 2로 출하장에서
    비우기를 기다리는 로봇)은 그 파레트를 옮길 작업을 기다리므로 보내지 않는다.
    """
    out: list[Decision] = []
    park = _slot_of(world, SlotKind.PARK)
    if not park:
        return out

    rest_nodes = {s.vda_node_id for s in world.slots.values()
                  if s.kind in (SlotKind.PARK, SlotKind.CHARGER)}
    carrying = {p.on_robot for p in world.pallets.values() if p.on_robot is not None}
    for serial, a in avail.items():
        if a != Avail.IDLE or world.amrs[serial].last_node_id in rest_nodes or serial in carrying:
            continue
        if any(t.robot == serial or t.state == T.PENDING for t in world.open_tasks()):
            continue
        _create(out, world, TaskKind.GO_TO, Priority.PARK, to_slot=park, robot=serial)
    return out


PREEMPTED = 'PREEMPTED'      # 상위 작업에 양보하려고 멈춘 대기 자리 GO_TO의 실패 이유(E-26 1번)


def _preempt_park(world: World, avail: dict[str, str], prm: Params) -> list[Decision]:
    """E-26 1번: 대기 자리로 가는 중(RUNNING)인 로봇이 맡을 수 있는 상위 대기 작업이 있으면 멈춘다.

    - 대기 자리 GO_TO(순위 P6)만 멈춘다. 로봇마다 한 번, 이미 멈추라고 한 작업에는 다시 내지 않는다.
    - 로봇이 끊겼거나 고장(BUSY가 아님)이면 멈추지 않는다(평소 판정에 맡김).
    - 그 로봇이 맡을 수 없는 작업(배터리 부족·다른 로봇 몫·도착 자리 예약 등, `_can_take`)이면 멈추지 않는다.
    - 지금 놀고 있는 다른 로봇이 그 작업을 맡을 수 있으면 멈추지 않는다(그 로봇이 이번 tick에 맡음).
    실제 취소(cancelOrder)는 core가 보내고, 끝나면 이 GO_TO는 PREEMPTED로 실패해 위 실패 처리에서 닫힌다.
    """
    out: list[Decision] = []
    parking = sorted((t for t in world.open_tasks()
                      if t.kind == TaskKind.GO_TO and t.priority == Priority.PARK
                      and t.state == T.RUNNING and avail.get(t.robot) == Avail.BUSY
                      and t.task_id not in world.park_preempted),
                     key=lambda t: int(t.task_id[1:]))
    if not parking:
        return out

    pending = [t for t in world.open_tasks()
               if t.state == T.PENDING and t.priority < Priority.PARK]
    idle = [s for s, a in avail.items() if a == Avail.IDLE]
    done: set[str] = set()
    for go in parking:
        if go.robot in done:
            continue
        for t in pending:
            if not _can_take(world, go.robot, t, prm):
                continue
            if any(_can_take(world, s, t, prm) for s in idle if s != go.robot):
                continue
            out.append(Decision(D.PREEMPT_PARK, task_id=go.task_id, serial=go.robot,
                                note=f'{t.task_id} P{t.priority}'))
            done.add(go.robot)
            break
    return out


def _lock_decisions(world: World, now_ns: int, prm: Params,
                    active: bool = True) -> list[Decision]:
    """§7: 우선 쪽, 넘김 요청, 이동 로봇에 미리 주기, 반납 확인.

    이동 로봇 우선은 그 구역 자리의 파레트가 FULL이 되거나 그 구역을 지나는 작업이 실제로 생길
    때부터(§7 규칙 1, D 회신 8). 구역은 셀 자리마다 하나라(12/2 회의 §12.3 ⓐ) 다른 셀의 꽉 참은
    세지 않는다 — 파레트가 넘어간 셀에서 분류 팔이 계속 놓아야 한다.
    사용자 결정 대기(BLOCKED·FAILED) 작업은 언제 움직일지 모르므로 세지 않는다.

    active=False(PAUSED·STOPPING): 새 작업을 보내지 않으므로 허가·넘김 요청은 하지 않고,
    로봇에 보낸(DISPATCHED·RUNNING) 구역 작업만 구역 일로 본다. 반납·넘김 요청 내리기는 한다.
    """
    if not active:
        return _lock_housekeeping(world, now_ns, prm)
    out: list[Decision] = []
    user_wait = {t.pallet_id for t in world.open_tasks() if t.state in (T.BLOCKED, T.FAILED)}
    full_zones = {world.slots[p.slot_id].zone_id for p in world.pallets.values() if p.slot_id and (
        (p.state == P.ACTIVE and registry.pallet_fill(world, p.pallet_id) == Fill.FULL)
        or (p.state == P.FULL_WAITING and p.pallet_id not in user_wait))}
    waiting = [t for t in world.open_tasks() if t.needs_zone_lock and t.state in
               (T.ASSIGNED, T.WAIT_LOCK)]
    for zid, lock in world.zone_locks.items():
        zone_nodes = _zone_nodes(world, zid)
        zone_work = any(t.zone_id == zid and t.state in (T.PENDING,) + T.ON_ROBOT
                        for t in world.open_tasks())
        want = Holder.AMR if zid in full_zones or zone_work else Holder.ARM
        if lock.priority != want:
            out.append(Decision(D.SET_LOCK_PRIORITY, zone_id=zid, value=want))
        w = next((t for t in sorted(waiting, key=lambda t: (t.priority, t.created_ns))
                  if t.zone_id == zid and t.state == T.WAIT_LOCK), None)
        if w is not None:
            if lock.holder == Holder.NONE:
                out.append(Decision(D.GRANT_LOCK, zone_id=zid, serial=w.robot, task_id=w.task_id))
            elif lock.holder == Holder.ARM and not lock.handover_requested:
                out.append(Decision(D.REQUEST_HANDOVER, zone_id=zid, value=Holder.AMR))
        # 이동 로봇이 쥔 잠금: 그 로봇의 구역 작업이 없고 구역 node 밖이면 푼다
        if lock.holder == Holder.AMR:
            r = lock.holder_serial
            busy = any(t.robot == r and t.zone_id == zid and t.state in T.ON_ROBOT
                       for t in world.tasks.values())
            if not busy and amr_outside(world, r, zone_nodes):
                out.append(Decision(D.RELEASE_LOCK, zone_id=zid, value='AMR_DONE'))
        # 분류 팔의 임대가 끝났고 구역 밖·빈손이면 푼다(쥔 쪽에게서 빼앗지 않음, §7 규칙 2·4)
        if lock.holder == Holder.ARM and arm_lease_done(world, lock, now_ns, prm):
            out.append(Decision(D.RELEASE_LOCK, zone_id=zid, value='LEASE_EXPIRED'))
        # 넘김이 끝났으면(이동 로봇 일 없음) 넘김 요청을 내림 → 분류 팔이 다시 받음
        if lock.handover_requested and not waiting and lock.holder != Holder.AMR and not any(
                t.zone_id == zid and t.state in T.ON_ROBOT for t in world.tasks.values()):
            out.append(Decision(D.CLEAR_HANDOVER, zone_id=zid))
    return out


def _zone_nodes(world: World, zone_id: str) -> set[str]:
    return {s.vda_node_id for s in world.slots.values() if s.zone_id == zone_id}


def amr_outside(world: World, serial: str, zone_nodes: set[str]) -> bool:
    """로봇이 교대 구역 node 밖에 있다고 안다. 위치를 모르면(다시 켠 뒤 state를 아직 못 받음,
    last_node_id 빈 값) 밖으로 보지 않는다 — 구역 안에 서 있을 수 있다(#283)."""
    v = world.amrs.get(serial)
    return v is not None and v.last_node_id != '' and v.last_node_id not in zone_nodes


def arm_lease_done(world: World, lock, now_ns: int, prm: Params) -> bool:
    """분류 팔 임대가 끝났고 팔이 구역 밖·빈손이다. 팔 사본이 오래됐으면(다시 켠 뒤 get_run 응답
    전 포함) 위치·손을 모르므로 풀지 않는다(#286)."""
    arm = world.arm
    return (zonelock.lease_expired(lock, now_ns) and not arm.is_stale(now_ns, prm.stale_ns)
            and not arm.in_handover_zone and not arm.holding_part)


def _lock_housekeeping(world: World, now_ns: int, prm: Params) -> list[Decision]:
    """운전 중이 아닐 때의 잠금 정리: 분류 팔 우선, 일 마친 로봇의 잠금 반납, 넘김 요청 내림."""
    out: list[Decision] = []
    sent = (T.DISPATCHED, T.RUNNING)
    for zid, lock in world.zone_locks.items():
        zone_nodes = _zone_nodes(world, zid)
        moving = any(t.zone_id == zid and t.state in sent for t in world.tasks.values())
        want = Holder.AMR if moving else Holder.ARM
        if lock.priority != want:
            out.append(Decision(D.SET_LOCK_PRIORITY, zone_id=zid, value=want))
        if lock.holder == Holder.AMR:
            r = lock.holder_serial
            busy = any(t.robot == r and t.zone_id == zid and t.state in sent
                       for t in world.tasks.values())
            if not busy and amr_outside(world, r, zone_nodes):
                out.append(Decision(D.RELEASE_LOCK, zone_id=zid, value='AMR_DONE'))
        if lock.holder == Holder.ARM and arm_lease_done(world, lock, now_ns, prm):
            out.append(Decision(D.RELEASE_LOCK, zone_id=zid, value='LEASE_EXPIRED'))
        if lock.handover_requested and lock.holder != Holder.AMR and not moving:
            out.append(Decision(D.CLEAR_HANDOVER, zone_id=zid))
    return out


def _swap_fits_low(world: World, serial: str, t: Task, prm: Params) -> bool:
    """충전 중 끼워 넣기(§6.3, D 회신 5): 「꽉 참」 운반(P1)만, 잔량이 낮음 기준보다 높을 때.
    운반 뒤 예상 잔량(위험 기준 위)은 _assign의 공통 검사가 본다."""
    return (t.kind == TaskKind.MOVE_PALLET and t.priority == Priority.SWAP
            and world.amrs[serial].soc > prm.battery_low)


def _assign(world: World, avail: dict[str, str], now_ns: int, prm: Params,
            skip: set[str] = frozenset(), advisor=None) -> list[Decision]:
    """로봇마다 한 tick에 새 작업 최대 1건. 순위 → (볼트 보류 중이면 셀 채우기 먼저) → 생긴 순서. §6.1 ③④, §6.3.

    1) 충전 중이 아닌 로봇부터 배정한다. 이번 tick에 맡긴 작업은 다른 로봇에 또 주지 않는다
       (로봇 2대가 같은 작업을 받아 TaskError로 노드가 죽던 것).
    2) 그 뒤에도 아무도 맡지 않은 「꽉 참」 운반이 남을 때만 충전 중 로봇의 충전을 멈춘다
       (놀던 다른 로봇이 맡는데도 충전을 멈추던 것, #266). 남은 운반 하나에 한 대만 멈춘다.
    """
    out: list[Decision] = []

    # E-25: 볼트 보류 중(옮기는 셀에 쓰는 파레트가 없음)이면 같은 순위에서 셀 채우기를 꽉 찬 파레트 빼기보다 먼저.
    # 분류를 빨리 다시 시작하고, 셀 채우기가 먼저 출하장을 비워 안쪽 파레트가 갇히지 않게
    hold = not any(p.state == P.ACTIVE and p.slot_id and world.slots[p.slot_id].transport
                   for p in world.pallets.values())

    def order(t: Task) -> tuple:
        fill_first = hold and t.plan_id.startswith('FILL/')
        return (t.priority, not fill_first, t.created_ns, int(t.task_id[1:]))

    pending = sorted((t for t in world.open_tasks()
                      if t.state == T.PENDING and t.task_id not in skip), key=order)
    blocked_robots = {t.robot for t in world.open_tasks() if t.state == T.BLOCKED and t.robot}
    taken: set[str] = set()
    charging = []
    # 든 채 실패한 뒤 다시 하는 운반: 파레트를 든 그 로봇만 맡는다(다른 로봇·다른 작업에 안 줌)
    holding = set()
    for t in pending:
        if t.attached and t.robot and t.robot not in blocked_robots:
            holding.add(t.robot)
            if avail.get(t.robot) in (Avail.IDLE, Avail.LOW_BATTERY):
                out.append(Decision(D.ASSIGN, task_id=t.task_id, serial=t.robot))
                taken.add(t.task_id)
    for serial in sorted(world.amrs):
        a = avail[serial]
        if serial in blocked_robots or serial in holding:
            continue
        if a == Avail.CHARGING:
            charging.append(serial)
            continue
        if a not in (Avail.IDLE, Avail.LOW_BATTERY):
            continue
        if any(p.on_robot == serial for p in world.pallets.values()):
            continue
        cands = []
        for t in pending:
            if t.task_id in taken or t.attached:
                continue
            if a == Avail.LOW_BATTERY and t.kind != TaskKind.CHARGE \
                    and not _swap_fits_low(world, serial, t, prm):
                continue
            if _can_take(world, serial, t, prm):
                cands.append(t)
        if cands:
            warn: list[str] = []
            t, note = _choose(world, serial, cands, prm, advisor, hold=hold, warn=warn)
            if t is None:                      # LLM 답을 기다리는 중(제한 시간 안): 이번 tick은 배정 안 함
                continue

            # 후보 밖 답·형식 오류·조언자 오류: 규칙 순위로 가고, 그 사실을 화면 이벤트·사건 기록에 남김
            for w in warn:
                out.append(Decision(D.LLM_FALLBACK, task_id=t.task_id, serial=serial, note=w))
            out.append(Decision(D.ASSIGN, task_id=t.task_id, serial=serial, note=note))
            taken.add(t.task_id)
    # 「꽉 참」 운반이 남아 기다리면 충전을 멈춘다. 멈춘 뒤에는 LOW_BATTERY(회복 전)로 다음
    # tick에 그 운반을 맡는다. 회복 기준을 넘었으면 decide 처음에 이미 멈춤.
    for serial in charging:
        if world.amrs[serial].soc >= prm.battery_recover:
            continue
        t = next((t for t in pending if t.task_id not in taken and not t.attached
                  and _can_take(world, serial, t, prm) and _swap_fits_low(world, serial, t, prm)),
                 None)
        if t is not None:
            out.append(Decision(D.STOP_CHARGING, serial=serial, value='SWAP_WAITING'))
            taken.add(t.task_id)                 # 다른 충전 중 로봇은 이 운반 때문에 멈추지 않음
    return out


def _choose(world: World, serial: str, cands: list[Task], prm: Params,
            advisor, hold: bool = False, warn: list[str] | None = None) -> tuple[Task | None, str]:
    """맡을 수 있는 후보(순위 순) 가운데 하나. 기본은 첫 번째(규칙 순위).

    LLM 조언자(E-19)는 다음 두 경우에만 부른다(`_advice_options`).
    1) 후보가 둘 이상이고 첫 후보가 안전 작업(P0 복구·P1 교체·P2 긴급 충전)이 아님: 후보 전부를 묻는다.
    2) 볼트 보류 중(옮기는 셀에 쓰는 파레트가 없음) 같은 교체 순위(P1)의 셀 채우기와 꽉 찬 파레트 빼기가
       함께 후보: 그 둘 무리만 묻는다. 기본은 W6(E-25) 규칙대로 셀 채우기 먼저.
    답이 없으면 규칙 순위를 쓴다. 후보 밖 답·형식 오류·조언자 오류도 규칙 순위로 가고, 그 사실을
    `warn`에 적는다(호출한 쪽이 기록). 조언자가 WAIT을 주면 이 로봇의 배정을 미룬다(조언자가 제한
    시간 안에서만 WAIT을 준다). 판단 주기 자체는 막히지 않는다.
    """
    first = cands[0]
    asked = _advice_options(cands, hold)
    if advisor is None or not asked:
        return first, ''

    options = [_describe(world, serial, t, prm) for t in asked]
    context = _advice_context(world, serial, prm)
    try:
        advice = advisor.advise(serial, options, context)
    except Exception as e:                  # noqa: BLE001 조언자 오류가 판단을 막지 않게
        _warn(warn, f'LLM 조언자 오류 {type(e).__name__}: 규칙 순위 {first.task_id}')
        return first, ''

    if advice is WAIT:                      # 답을 기다림: 안 미루면 첫 후보가 바로 나가 답이 쓸모없어짐
        return None, 'WAIT'
    if advice is None:
        return first, ''
    if not isinstance(advice, Advice) or not isinstance(advice.task_id, str):
        _warn(warn, f'LLM 답 형식 오류: 규칙 순위 {first.task_id}')
        return first, ''

    chosen = next((t for t in asked if t.task_id == advice.task_id), None)
    if chosen is None:
        _warn(warn, f'LLM 답 {advice.task_id[:20]} 후보 밖: 규칙 순위 {first.task_id}')
        return first, ''
    return chosen, f'LLM: {advice.reason}' if advice.reason else 'LLM'


def _advice_options(cands: list[Task], hold: bool) -> list[Task]:
    """조언자에게 물을 후보. 묻지 않으면 빈 목록."""
    if len(cands) < 2:
        return []

    first = cands[0]
    if first.priority > Priority.URGENT_CHARGE:
        return cands

    # 볼트 보류 중 같은 교체 순위의 셀 채우기·꽉 찬 파레트 빼기 갈림(W4 흐름에서 자유로운 로봇이 고를 수 있는 것)
    if not hold or first.priority != Priority.SWAP:
        return []
    group = [t for t in cands if t.priority == first.priority and t.kind == TaskKind.MOVE_PALLET
             and (t.plan_id.startswith('FILL/') or t.target_state == P.AT_DRAIN)]
    fills = any(t.plan_id.startswith('FILL/') for t in group)
    outs = any(t.target_state == P.AT_DRAIN for t in group)
    return group if fills and outs else []


def _warn(warn: list[str] | None, text: str) -> None:
    if warn is not None:
        warn.append(text)


def _describe(world: World, serial: str, t: Task, prm: Params) -> dict:
    d = {'task_id': t.task_id, 'kind': t.kind, 'priority': t.priority}
    if t.pallet_id:
        d['pallet_id'] = t.pallet_id
    if t.from_slot:
        d['from'] = t.from_slot
    if t.to_slot:
        d['to'] = t.to_slot
    if t.kind == TaskKind.MOVE_PALLET:
        d['est_battery_use_pct'] = round(estimate_use(world, serial, t, prm), 1)
    return d


def _advice_context(world: World, serial: str, prm: Params) -> dict:
    v = world.amrs[serial]
    return {
        'battery_pct': round(v.soc, 1),
        'battery_band': 'LOW' if v.soc < prm.battery_low else 'OK',
        'robot_node': v.last_node_id,
        'pallets': {p.pallet_id: {'state': p.state, 'slot': p.slot_id,
                                  'fill': registry.pallet_fill(world, p.pallet_id)}
                    for p in world.pallets.values()},
    }


def _can_take(world: World, serial: str, t: Task, prm: Params) -> bool:
    if t.robot and t.robot != serial:
        return False
    if t.battery_refused == serial and world.amrs[serial].soc < prm.battery_recover:
        return False                # 배터리 부족으로 거절한 로봇: 충전해 회복할 때까지 다시 주지 않음(E-29 8번)
    if t.kind == TaskKind.MOVE_PALLET:
        left = world.amrs[serial].soc - estimate_use(world, serial, t, prm)
        if left < prm.battery_critical:
            return False            # 배터리 부족: 이 작업은 맡기지 않음
        if world.slots[t.to_slot].reserved_by not in (None, t.task_id):
            return False
    return True


def _dispatch(world: World, granted_now: set[str],
              skip: set[str] = frozenset()) -> list[Decision]:
    """잠금이 필요 없거나, 그 로봇이 잠금을 쥐었거나 이번 tick에 받으면 보낸다."""
    out: list[Decision] = []
    for t in world.open_tasks():
        if t.task_id in skip:
            continue
        if t.state == T.ASSIGNED and not t.needs_zone_lock:
            out.append(Decision(D.DISPATCH, task_id=t.task_id, serial=t.robot))
        elif t.state == T.WAIT_LOCK:
            lock = world.zone_locks[t.zone_id]
            if t.task_id in granted_now or (lock.holder == Holder.AMR
                                            and lock.holder_serial == t.robot):
                out.append(Decision(D.DISPATCH, task_id=t.task_id, serial=t.robot))
    return out


# ---- apply ----

def apply(world: World, decisions: list[Decision], now_ns: int, prm: Params) -> list[Task]:
    """결정을 세계 상태에 반영한다. 새로 만든 작업 목록을 돌려준다."""
    created: list[Task] = []
    for d in decisions:
        k = d.kind
        if k == D.CREATE_TASK:
            f = {n: getattr(d.task, n) for n in ('pallet_id', 'from_slot', 'to_slot', 'target_state',
                                                 'zone_id', 'plan_id', 'robot', 'attached',
                                                 'keep_load')}
            t = tasks.new_task(world, d.task.kind, d.task.priority, now_ns, **f)
            created.append(t)
        elif k == D.ASSIGN:
            tasks.assign(world, world.tasks[d.task_id], d.serial, now_ns)
        elif k == D.UNASSIGN:
            tasks.unassign(world, world.tasks[d.task_id], now_ns, d.value)
        elif k == D.DISPATCH:
            tasks.dispatch(world.tasks[d.task_id], now_ns)
        elif k == D.BLOCK_TASK:
            tasks.block(world.tasks[d.task_id], now_ns, d.value)
        elif k == D.AUTO_RETRY:
            # 결과를 기다리는 동안 상한 1을 잡아 둔다(E-28 6번). 성공하면 tasks.succeed가 되돌린다.
            task = world.tasks[d.task_id]
            tasks.retry(world, task, now_ns)
            task.auto_retry_held = True
            world.agent.auto_recovery_used += 1
        elif k == D.RECOVER_ARM:
            # 결과를 기다리는 동안 상한 1을 잡아 둔다(E-28 6번). 풀렸으면 core.on_get_run이 되돌린다.
            world.arm_recovery_tried.add(d.value)
            world.arm_recovery_pending = d.value
            world.arm_recovery_held = True
            world.agent.auto_recovery_used += 1
        elif k == D.CANCEL_TASK:
            tasks.cancel(world, world.tasks[d.task_id], now_ns, d.value)
            world.park_preempted.discard(d.task_id)
        elif k == D.PREEMPT_PARK:
            world.park_preempted.add(d.task_id)          # cancelOrder는 core가 보냄
        elif k == D.DEACTIVATE:
            registry.set_state(world, d.pallet_id, P.FULL_WAITING)
        elif k == D.ACTIVATE:
            registry.set_state(world, d.pallet_id, P.ACTIVE)
        elif k == D.SET_SORT_PLAN:
            world.sort_plan[d.part_class] = d.value
        elif k == D.EMPTY_PALLET:
            if world.pallets[d.pallet_id].on_robot is not None:      # BA-24 안 2: 든 채 비움
                registry.empty_on_robot(world, d.pallet_id)
                world.drain_wait_since.pop(d.pallet_id, None)
            else:
                registry.set_state(world, d.pallet_id, P.EMPTIED)
                registry.set_state(world, d.pallet_id, P.EMPTY_READY)
        elif k == D.REPLAN_BATTERY:
            tasks.requeue_battery(world, world.tasks[d.task_id], now_ns)
        elif k == D.SET_LOCK_PRIORITY:
            world.zone_locks[d.zone_id].priority = d.value
        elif k == D.REQUEST_HANDOVER:
            lock = world.zone_locks[d.zone_id]
            lock.handover_requested, lock.handover_to = True, d.value
        elif k == D.CLEAR_HANDOVER:
            lock = world.zone_locks[d.zone_id]
            lock.handover_requested, lock.handover_to = False, ''
        elif k == D.GRANT_LOCK:
            zonelock.grant_to_amr(world, d.zone_id, d.serial, now_ns, prm.lease_ns)
        elif k == D.RELEASE_LOCK:
            zonelock.force_release(world.zone_locks[d.zone_id])
        elif k == D.SET_LOW_BATTERY:
            world.amr_low[d.serial] = bool(d.value)
        elif k == D.SET_MODE:
            world.agent.mode = d.value
            if d.value == AgentMode.OFF:              # 물류 연동 꺼짐: 구역은 분류 팔 단독(§2.8)
                for lock in world.zone_locks.values():
                    zonelock.force_release(lock)
                    lock.handover_requested, lock.handover_to = False, ''
                    lock.priority, lock.waiting = Holder.ARM, []
        # STOP_CHARGING, NOTIFY: 밖으로만 보냄
    return created
