"""교대 구역 잠금 (E 상세설계 §4.6·§7, 협업 요청 EX-01 회신). ROS 의존 없음.

- 분류 팔은 임대를 갱신하며 쥔다(같은 lease_id로 ACQUIRE). 넘김 요청 중에도 갱신은 받는다.
- E가 넘기려면 handover_requested를 낸다. 분류 팔은 한 건을 마치고 HOME에서 반납한다.
- 쥔 쪽에게서 빼앗지 않는다. 임대가 끝나도 구역 밖임이 확인될 때만 풀어 준다(planner).
- 이동 로봇 연결부는 node 단위로 요청·반납한다. E는 order를 보내기 전에 그 로봇에 미리 준다.
"""

from __future__ import annotations

from dataclasses import dataclass

from central_agent.model import AgentMode, Holder, World, ZoneLock


@dataclass(frozen=True)
class LockReply:
    granted: bool
    lease_id: str = ''
    lease_until_ns: int = 0
    holder: str = Holder.NONE
    reason: str = ''        # QUEUED | HELD_BY_OTHER | UNKNOWN_ZONE | LEASE_MISMATCH | AGENT_OFF
    #                         | BAD_REQUESTER(#351) | BAD_ACTION(#352, core)


def _who(requester: str, serial: str) -> tuple[str, str]:
    return requester, (serial if requester == Holder.AMR else '')


def _grant(world: World, lock: ZoneLock, requester: str, serial: str, now_ns: int,
           lease_ns: int) -> LockReply:
    world.lease_seq += 1
    lock.holder, lock.holder_serial = _who(requester, serial)
    lock.lease_id = f'L{world.lease_seq}'
    lock.granted_ns = now_ns
    lock.lease_until_ns = now_ns + lease_ns
    if requester in lock.waiting:
        lock.waiting.remove(requester)
    return LockReply(True, lock.lease_id, lock.lease_until_ns, lock.holder)


def acquire(world: World, zone_id: str, requester: str, serial: str, lease_id: str,
            now_ns: int, lease_ns: int) -> LockReply:
    """ZoneLock.srv ACQUIRE. 같은 lease_id면 임대 갱신."""
    lock = world.zone_locks.get(zone_id)
    if lock is None:
        return LockReply(False, reason='UNKNOWN_ZONE')
    if world.agent.mode == AgentMode.OFF:
        return LockReply(False, holder=lock.holder, reason='AGENT_OFF')
    # 분류 팔·아는 로봇만(#351). 모르는 쪽의 잠금은 임대 만료로 풀 규칙이 없어 구역을 끝없이 막는다.
    if requester not in (Holder.ARM, Holder.AMR) or (
            requester == Holder.AMR and serial not in world.amrs):
        return LockReply(False, holder=lock.holder, reason='BAD_REQUESTER')
    me = _who(requester, serial)
    if lock.holder != Holder.NONE:
        if (lock.holder, lock.holder_serial) == me:
            if lease_id and lease_id != lock.lease_id:
                return LockReply(False, holder=lock.holder, reason='LEASE_MISMATCH')
            lock.lease_until_ns = now_ns + lease_ns          # 갱신(넘김 요청 중에도)
            return LockReply(True, lock.lease_id, lock.lease_until_ns, lock.holder)
        _enqueue(lock, requester)
        return LockReply(False, holder=lock.holder, reason='HELD_BY_OTHER')
    # E-24: E가 푼 임대 번호로 온 갱신은 새 임대로 바꿔 주지 않음(번호 없이 다시 잡게).
    # 모르는 번호(E를 새로 켬)는 쥔 쪽이 구역 안일 수 있어 예전처럼 새로 준다.
    if lease_id and lease_id == lock.released_lease_id:
        return LockReply(False, holder=lock.holder, reason='LEASE_MISMATCH')
    # 비어 있음: 넘김 요청 중이거나 이동 로봇 우선이면 분류 팔에 새 임대를 주지 않음(§7 규칙 3)
    if requester == Holder.ARM and (lock.handover_requested or lock.priority == Holder.AMR):
        _enqueue(lock, requester)
        return LockReply(False, holder=lock.holder, reason='QUEUED')
    return _grant(world, lock, requester, serial, now_ns, lease_ns)


def release(world: World, zone_id: str, lease_id: str) -> LockReply:
    """ZoneLock.srv RELEASE."""
    lock = world.zone_locks.get(zone_id)
    if lock is None:
        return LockReply(False, reason='UNKNOWN_ZONE')
    if lock.holder == Holder.NONE or lease_id != lock.lease_id:
        return LockReply(False, holder=lock.holder, reason='LEASE_MISMATCH')
    _clear(lock)
    return LockReply(True, holder=Holder.NONE)


def grant_to_amr(world: World, zone_id: str, serial: str, now_ns: int,
                 lease_ns: int) -> LockReply:
    """E가 order를 보내기 전에 그 로봇에 미리 준다(비어 있을 때만)."""
    lock = world.zone_locks[zone_id]
    if lock.holder != Holder.NONE:
        return LockReply(False, holder=lock.holder, reason='HELD_BY_OTHER')
    return _grant(world, lock, Holder.AMR, serial, now_ns, lease_ns)


def force_release(lock: ZoneLock) -> None:
    """planner가 구역 밖임을 확인한 뒤(임대 끝남·작업 끝남) 푼다."""
    lock.released_lease_id = lock.lease_id
    _clear(lock)


def lease_expired(lock: ZoneLock, now_ns: int) -> bool:
    return lock.holder != Holder.NONE and now_ns > lock.lease_until_ns


def _enqueue(lock: ZoneLock, requester: str) -> None:
    if requester not in lock.waiting:
        lock.waiting.append(requester)


def _clear(lock: ZoneLock) -> None:
    lock.holder, lock.holder_serial, lock.lease_id = Holder.NONE, '', ''
    lock.granted_ns = lock.lease_until_ns = 0
