"""상태 파일 저장·복원 (E 상세설계 §9 「E가 꺼졌다 켜지면」). ROS 의존 없음.

저장: E가 주인인 것만 — 파레트 등록부, 자리 점유·예약, 놓을 상자 표(종류별 세대), 작업 목록,
교대 구역 잠금, 운전 상태, 상자 기준(대시보드 최대 개수), 개수 seq·run_epoch, 분류 팔 자동 복구
기억, 출하장에서 든 채 비우기를 기다리기 시작한 시각, 화면 status_seq 등 core 카운터. 남의 것을 비춘 사본(ArmView·AmrView)은 저장하지 않는다.
바뀔 때만, 같은 폴더의 임시 파일에 쓰고 fsync 뒤 이름을 바꾼다(원자적, 쓰다 끊겨도 이전 파일이 남음).

복원(restore): 설정으로 만든 세계 위에 덮어쓴다. 설정에 없는 파레트·자리·구역이 있으면 복원하지
않는다(설정이 바뀜 → 새로 시작). 켜진 뒤 규칙(E 결정 2026-12-02):
- 운전 상태: RUNNING이었으면 PAUSED로(사용자가 화면을 보고 RESUME). STOPPING은 그대로.
- 보내기 전 작업(ASSIGNED·WAIT_LOCK) → PENDING(보낸 order가 없으므로 안전).
- 보낸 작업(DISPATCHED·RUNNING)은 그대로 두고, 로봇 state를 처음 받은 뒤 reconcile()로 맞춘다.
- 분류 팔 자동 복구 응답 대기 중이었으면 응답은 잃은 것 → 「해 본 잠금」으로 두어 사용자에게.
- 자동 복구 수(`auto_recovery_used`)는 결과를 기다리며 잡아 둔 것까지 저장한 값 그대로(E-28).
  분류 팔 시도는 결과를 모르므로 쓴 것으로 남긴다. 이동 로봇 재시도는 작업의 `auto_retry_held`가
  함께 저장되므로, 다시 켠 뒤 그 작업이 성공하면 그때 되돌린다.
"""

from __future__ import annotations

import dataclasses
import datetime as dt
import json
import os
from pathlib import Path

from central_agent import tasks as tasks_mod
from central_agent.model import (
    AgentMode, Bin, Pallet, Task, TaskState as T, World,
)

VERSION = 2          # 2: 파레트 하나에 상자 여럿(12/2 팀 회의 §12.3). 1은 읽지 않고 새로 시작
MISMATCH = 'RESTART_MISMATCH'


class RestoreError(ValueError):
    """상태 파일을 이 설정으로 복원할 수 없음."""


# ---- 세계 상태 ↔ 사전 ----

def dump(world: World, extra: dict | None = None) -> dict:
    a = world.agent
    return {
        'version': VERSION,
        'agent': {'mode': a.mode, 'auto_recovery': a.auto_recovery,
                  'auto_recovery_used': a.auto_recovery_used, 'run_id': a.run_id},
        'pallets': {pid: {'state': p.state, 'slot_id': p.slot_id, 'on_robot': p.on_robot,
                          'bins': {pc: dataclasses.asdict(b) for pc, b in p.bins.items()}}
                    for pid, p in sorted(world.pallets.items())},
        'slots': {sid: {'occupied_by': s.occupied_by, 'reserved_by': s.reserved_by}
                  for sid, s in sorted(world.slots.items())},
        'place_table': {pc: dataclasses.asdict(e) for pc, e in sorted(world.place_table.items())},
        'thresholds': {pc: {'max_count': t.max_count, 'near_full_count': t.near_full_count}
                       for pc, t in sorted(world.thresholds.items())},
        'zone_locks': {z: dataclasses.asdict(lk) for z, lk in sorted(world.zone_locks.items())},
        'tasks': [dataclasses.asdict(t) for t in sorted(world.tasks.values(),
                                                        key=lambda t: int(t.task_id[1:]))
                  if t.state in T.OPEN],                 # 끝난 작업은 기록(jsonl)에 있음
        'task_seq': world.task_seq,
        'sort_plan': dict(world.sort_plan),
        'amr_low': dict(world.amr_low),
        'lease_seq': world.lease_seq,
        'count_run_epoch': world.count_run_epoch,
        'last_count_seq': world.last_count_seq,
        'arm_recovery_tried': sorted(world.arm_recovery_tried),
        'arm_recovery_pending': world.arm_recovery_pending,
        'drain_wait_since': dict(sorted(world.drain_wait_since.items())),
        'extra': extra or {},
    }


def _known_robots(world: World, data: dict) -> None:
    """작업·잠금이 가리키는 로봇이 지금 설정(amr.serials)에 있어야 한다(#281). 보내기 전 작업은
    PENDING으로 되돌리므로 상관없다."""
    used = {d['robot'] for d in data['tasks']
            if d.get('robot') and d.get('state') not in (T.ASSIGNED, T.WAIT_LOCK)}
    used |= {d['holder_serial'] for d in data['zone_locks'].values() if d.get('holder_serial')}
    unknown = sorted(used - set(world.amrs))
    if unknown:
        raise RestoreError(f'설정에 없는 로봇 {unknown}')


def restore(world: World, data: dict) -> dict:
    """설정으로 만든 world에 저장 내용을 덮어쓴다. extra(core 카운터)를 돌려준다."""
    if not isinstance(data, dict):                         # [], 5, "x" 같은 JSON(#352)
        raise RestoreError(f'JSON 객체가 아님({type(data).__name__})')
    if data.get('version') != VERSION:
        raise RestoreError(f'판이 다름 {data.get("version")!r}')
    _same_ids('파레트', world.pallets, data['pallets'])
    _same_ids('자리', world.slots, data['slots'])
    _same_ids('구역', world.zone_locks, data['zone_locks'])
    _known_robots(world, data)

    a = data['agent']
    mode = a['mode']
    world.agent.mode = AgentMode.PAUSED if mode == AgentMode.RUNNING else mode
    world.agent.auto_recovery = bool(a['auto_recovery'])
    world.agent.auto_recovery_used = int(a['auto_recovery_used'])
    world.agent.run_id = a['run_id']
    for pid, d in data['pallets'].items():
        p: Pallet = world.pallets[pid]
        p.state, p.slot_id, p.on_robot = d['state'], d['slot_id'], d['on_robot']
        if set(d['bins']) != set(p.bins):
            raise RestoreError(f'{pid}: 상자 종류가 설정과 다름 {sorted(d["bins"])}')
        p.bins = {pc: Bin(**d['bins'][pc]) for pc in p.bins}     # 설정 순서
    for sid, d in data['slots'].items():
        world.slots[sid].occupied_by, world.slots[sid].reserved_by = (d['occupied_by'],
                                                                      d['reserved_by'])
    for pc, d in data['place_table'].items():
        e = world.place_table[pc]
        for k, v in d.items():
            setattr(e, k, v)
    for pc, d in data['thresholds'].items():
        if pc in world.thresholds:
            world.thresholds[pc].max_count = int(d['max_count'])
            world.thresholds[pc].near_full_count = int(d['near_full_count'])
    for z, d in data['zone_locks'].items():
        lk = world.zone_locks[z]
        for k, v in d.items():
            setattr(lk, k, list(v) if k == 'waiting' else v)
    world.tasks = {}
    for d in data['tasks']:
        t = Task(**d)
        if t.state in (T.ASSIGNED, T.WAIT_LOCK):          # 보내기 전: 되돌려도 안전
            tasks_mod.unassign(world, t, 0, 'RESTART')
        world.tasks[t.task_id] = t
    world.task_seq = int(data['task_seq'])
    world.sort_plan = dict(data['sort_plan'])
    world.amr_low = {k: bool(v) for k, v in data['amr_low'].items()}
    world.lease_seq = int(data['lease_seq'])
    world.count_run_epoch = int(data['count_run_epoch'])
    world.last_count_seq = int(data['last_count_seq'])
    world.arm_recovery_tried = set(data['arm_recovery_tried'])
    if data['arm_recovery_pending']:                       # 응답을 잃음 → 해 본 것으로
        world.arm_recovery_tried.add(data['arm_recovery_pending'])
    world.arm_recovery_pending, world.arm_recovery_accepted = '', False
    world.arm_recovery_held = False        # 결과를 모르는 시도는 쓴 것으로 남긴다(E-28, 되돌리지 않음)
    # BA-24 안 2(든 채 비우기 기다림). 이 칸이 없던 저장 파일도 읽는다(기다리는 파레트 없음)
    world.drain_wait_since = {pid: int(ns) for pid, ns in data.get('drain_wait_since', {}).items()
                              if pid in world.pallets}
    return dict(data.get('extra', {}))


def _same_ids(what: str, have: dict, saved: dict) -> None:
    if set(have) != set(saved):
        raise RestoreError(f'{what} 목록이 설정과 다름: 저장 {sorted(saved)} / 설정 {sorted(have)}')


def reconcile(world: World, serial: str, now_ns: int) -> list[tuple[str, str]]:
    """재시작 뒤 그 로봇의 state를 처음 받았을 때: 보낸 작업과 로봇의 order를 맞춘다.

    로봇이 그 order를 들고 있으면 그대로(vda.update_tasks가 이어서 판정, 이미 끝났으면 성공).
    아니면 FAILED(RESTART_MISMATCH) → 복구 판단이 사용자에게 넘긴다(자동 재시도 대상 아님).
    (task_id, 결과) 목록을 돌려준다.
    """
    view = world.amrs[serial]
    out = []
    for t in world.tasks.values():
        if t.robot != serial or t.state not in (T.DISPATCHED, T.RUNNING):
            continue
        if view.order_id == t.order_id:
            out.append((t.task_id, 'KEPT'))
        else:
            tasks_mod.fail(world, t, now_ns, MISMATCH)
            out.append((t.task_id, MISMATCH))
    return out


# ---- 파일 ----

class Store:
    """state.json 저장소. write()는 내용이 바뀌었을 때만 쓴다."""

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        self._last = ''
        self.error = ''          # 마지막 쓰기 실패(디스크 가득·쓰기 금지 등). 성공하면 ''(#285)

    def load(self) -> dict | None:
        """없으면 None. 깨졌으면 .bad-<시각>으로 옮기고 RestoreError."""
        if not self.path.exists():
            return None
        try:
            return json.loads(self.path.read_text(encoding='utf-8'))
        except ValueError as e:
            bad = self.quarantine()
            raise RestoreError(f'상태 파일이 깨짐({e}) → {bad.name}로 옮김') from e

    def quarantine(self) -> Path:
        stamp = dt.datetime.now().strftime('%Y%m%d-%H%M%S')
        bad = self.path.with_name(f'{self.path.name}.bad-{stamp}')
        os.replace(self.path, bad)
        return bad

    def write(self, data: dict) -> bool:
        """바뀌었으면 쓰고 True. 쓰기 실패(OSError)는 노드를 멈추지 않도록 error에 남기고 False —
        조정이 디스크 쓰기보다 중요하다. 다음 호출에서 다시 써 본다(#285)."""
        text = json.dumps(data, ensure_ascii=False, indent=1, sort_keys=True)
        if text == self._last:
            return False
        tmp = self.path.with_name(f'.{self.path.name}.tmp')
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with tmp.open('w', encoding='utf-8') as f:
                f.write(text)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, self.path)
        except OSError as e:
            self.error = f'{type(e).__name__}: {e}'
            try:
                tmp.unlink(missing_ok=True)
            except OSError:
                pass
            return False
        self._last = text
        self.error = ''
        return True
