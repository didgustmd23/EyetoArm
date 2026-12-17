"""E 단독 동작 시나리오의 판정 (작업계획 12/6 「단독 동작 확인」 표, 12/9 복구 시나리오).

S1~S5는 작업계획 표 그대로. S2A는 S2의 「자동 복구 켬」 쪽, S8·S9는 분류 팔 잠금 복구(§8.1).
S6은 E 재시작(상태 파일 복원, §9), S7은 사용자 PAUSE·RESUME·STOP,
S7A는 일시정지 중 상자가 꽉 찬 경우(표는 내리고 로봇 일은 없음).

판정은 `eyetoarm/agent/status` 스냅샷(사전)만 보고 한다. 그래서 실제 실행기(run_scenarios)와
메모리 시험(test_harness)이 같은 판정 코드를 쓴다.

시나리오는 step(snap, ctx)을 스냅샷마다 부르고, 끝나면 Verdict를 돌려준다(아직이면 None).
ctx는 시나리오가 하는 조작: send(command, **kw) -> 응답 사전, kill_amr(), restart_agent(),
note(문장).
가짜 상대 설정(amr·sorter)은 시나리오마다 정한다.
"""

from __future__ import annotations

import dataclasses
from dataclasses import dataclass, field
from typing import Callable

from central_agent import registry
from central_agent.model import PalletState, Priority


@dataclass(frozen=True)
class Verdict:
    ok: bool
    reason: str


PASS = Verdict(True, '')


def _fail(reason: str) -> Verdict:
    return Verdict(False, reason)


# ---- 스냅샷 읽기 ----

def tasks(snap: dict) -> list[dict]:
    return snap.get('tasks', [])


def pallet(snap: dict, pallet_id: str) -> dict:
    return next((p for p in snap.get('pallets', []) if p['pallet_id'] == pallet_id), {})


def table(snap: dict, part_class: str) -> dict:
    return next((e for e in snap.get('place_table', []) if e['part_class'] == part_class), {})


def blocked(snap: dict) -> list[dict]:
    ids = set(snap.get('blocked_task_ids', []))
    return [t for t in tasks(snap) if t['task_id'] in ids]


class Ctx:
    """시나리오가 하는 조작(실행기·시험이 구현)."""

    def send(self, command: str, **kw) -> dict:
        raise NotImplementedError

    def kill_amr(self) -> None:
        raise NotImplementedError

    def restart_agent(self) -> None:
        raise NotImplementedError

    def note(self, text: str) -> None:
        raise NotImplementedError


# ---- 시나리오 ----

@dataclass
class Scenario:
    name: str = ''
    title: str = ''
    expect: str = ''
    amr: dict = field(default_factory=dict)          # fake_amr 설정(Settings 필드 이름)
    sorter: dict = field(default_factory=dict)       # fake_bin_counts 잠금 흉내(FakeSorter 필드)
    auto_recovery: bool = False                      # START 전에 자동 복구 스위치를 켤지
    classes: tuple[str, ...] = ('BOLT_A',)          # fake_bin_counts가 세는 종류
    interval_s: float = 0.5                          # 개수 하나 올리는 간격
    timeout_s: float = 120.0
    part_class: str = 'BOLT_A'
    start_pallet: str = ''
    switched: bool = False                           # 새 파레트로 넘어간 것을 한 번 봤는지
    empty_cells: tuple[str, ...] = ()                # 시작 배치: 비워 둘 셀(그 셀의 처음 파레트를 뺌)
    full_pallets: tuple[str, ...] = ()               # 시작 배치: 꽉 찬 채 시작할 쓰는 파레트

    def step(self, snap: dict, ctx: Ctx) -> Verdict | None:
        if not self.start_pallet:
            self.start_pallet = table(snap, self.part_class).get('pallet_id', '')
        return self.check(snap, ctx)

    def check(self, snap: dict, ctx: Ctx) -> Verdict | None:
        raise NotImplementedError

    def swap_done(self, snap: dict) -> bool:
        """그 종류의 상자가 새 파레트로 한 번 넘어갔고, 빠진 파레트가 출하장에서 비워져 보관 자리나
        빈 셀로 돌아감(12/2 팀 회의 §12.3: 셀 앞자리 둘).

        BA-24 안 2부터는 로봇이 든 채 비운 파레트를 셀로 바로 가져오므로, 돌아온 옛 파레트가 다시
        활성이 될 수 있다. 그래서 「새 파레트로 넘어감」은 한 번 본 것을 기억하고, 옛 파레트는
        비었고 로봇 위·출하장이 아닌지만 본다.
        """
        e, old = table(snap, self.part_class), pallet(snap, self.start_pallet)
        if e.get('active') and e.get('pallet_id') not in ('', self.start_pallet):
            self.switched = True

        emptied = bool(old.get('bins')) and all(b['count'] == 0 for b in old['bins'])
        return bool(self.switched and emptied
                    and old.get('state') in ('EMPTY_READY', 'STAGED', 'ACTIVE')
                    and not old.get('on_robot_serial')
                    and not old.get('slot_id', '').startswith('SHIP'))


class S1(Scenario):
    def __init__(self) -> None:
        super().__init__('S1', '볼트 A 개수가 꽉 참까지 오름',
                         '꽉 참에서 셀의 대기 파레트로 넘김 → 찬 파레트 출하장으로 → 비워 빈 셀이나 보관 자리로')

    def check(self, snap, ctx):
        if blocked(snap):
            b = blocked(snap)[0]
            return _fail(f'{b["task_id"]} 사용자 결정 대기({b["fail_reason"]})')
        if self.swap_done(snap):
            ctx.note(f'새 상자 {table(snap, self.part_class)["pallet_id"]}, '
                     f'세대 {table(snap, self.part_class)["generation"]}')
            return PASS
        return None


class S2(Scenario):
    def __init__(self) -> None:
        super().__init__('S2', '가짜 로봇이 붙이기 전 실패(pick)',
                         '작업 BLOCKED(ACTION_FAILED), 파레트는 그 자리 → 사용자 RETRY → 교체 끝까지',
                         amr={'fail': 'pick', 'fail_count': 1})
        self.retried, self.retried_attempts = '', 0

    def check(self, snap, ctx):
        for b in blocked(snap):
            if self.retried:
                if b['task_id'] == self.retried and b['attempts'] <= self.retried_attempts:
                    continue        # RETRY 전에 만든 스냅샷이 늦게 옴
                return _fail(f'재시도 뒤 다시 막힘 {b["task_id"]}({b["fail_reason"]})')
            if b['fail_reason'] != 'ACTION_FAILED':
                return _fail(f'실패 이유가 {b["fail_reason"]}')
            if pallet(snap, b['pallet_id']).get('state') == 'IN_TRANSIT':
                return _fail(f'{b["pallet_id"]}가 로봇 위로 기록됨(붙이기 전 실패인데)')
            reply = ctx.send('RETRY', task_id=b['task_id'])
            if not reply.get('accepted'):
                return _fail(f'RETRY 거절 {reply.get("reason")}')
            self.retried, self.retried_attempts = b['task_id'], b['attempts']
            ctx.note(f'{b["task_id"]} BLOCKED(ACTION_FAILED) → RETRY 받아들임')
        if self.retried and self.swap_done(snap):
            return PASS
        return None


class S3(Scenario):
    def __init__(self) -> None:
        super().__init__('S3', '가짜 로봇이 붙인 뒤 실패(주행)',
                         '파레트를 로봇 위로 기록, BLOCKED(NODE_UNREACHABLE) → 사용자 RETRY → 같은 로봇이 drop만 해서 교체 끝까지',
                         amr={'fail': 'drive', 'fail_count': 1})
        self.retried, self.retried_attempts = '', 0

    def check(self, snap, ctx):
        for b in blocked(snap):
            if self.retried:
                if b['task_id'] == self.retried and b['attempts'] <= self.retried_attempts:
                    continue        # RETRY 전에 만든 스냅샷이 늦게 옴
                return _fail(f'재시도 뒤 다시 막힘 {b["task_id"]}({b["fail_reason"]})')
            if b['fail_reason'] != 'NODE_UNREACHABLE':
                return _fail(f'실패 이유가 {b["fail_reason"]}')
            p = pallet(snap, b['pallet_id'])
            if (p.get('state'), p.get('on_robot_serial')) != ('IN_TRANSIT', 'amr_1'):
                return _fail(f'{b["pallet_id"]} 상태 {p.get("state")}/{p.get("on_robot_serial")}')
            reply = ctx.send('RETRY', task_id=b['task_id'])
            if not reply.get('accepted'):
                return _fail(f'든 채 실패한 작업의 RETRY 거절 {reply.get("reason")}')
            self.retried, self.retried_attempts = b['task_id'], b['attempts']
            ctx.note(f'{b["task_id"]}: {b["pallet_id"]} 로봇 위, RETRY 받아들임(drop만 다시)')
        if self.retried and self.swap_done(snap):
            return PASS
        return None


class S4(Scenario):
    def __init__(self) -> None:
        super().__init__('S4', '가짜 로봇 끊김(프로세스 강제 종료)',
                         '진행 중 작업은 허용 시간 뒤 FAILED → BLOCKED(CONNECTION_LOST), 새 작업 안 냄')
        self.victim, self.killed_ns = '', 0

    def check(self, snap, ctx):
        if not self.victim:
            run = next((t for t in tasks(snap) if t['state'] == 'RUNNING'
                        and t['kind'] == 'MOVE_PALLET'), None)
            if run is not None:
                self.victim, self.killed_ns = run['task_id'], snap['stamp_ns']
                ctx.kill_amr()
                ctx.note(f'{run["task_id"]} 진행 중에 로봇 강제 종료')
            return None
        late = [t['task_id'] for t in tasks(snap) if t['dispatched_stamp_ns'] > self.killed_ns]
        if late:
            return _fail(f'끊긴 뒤 새로 보낸 작업 {late}')
        for b in blocked(snap):
            if b['task_id'] != self.victim:
                return _fail(f'다른 작업이 막힘 {b["task_id"]}({b["fail_reason"]})')
            if b['fail_reason'] != 'CONNECTION_LOST':
                return _fail(f'실패 이유가 {b["fail_reason"]}')
            ctx.note(f'끊긴 뒤 {(snap["stamp_ns"] - self.killed_ns) / 1e9:.1f} s에 BLOCKED')
            return PASS
        return None


class S5(Scenario):
    def __init__(self) -> None:
        super().__init__('S5', '배터리 낮음(25 %에서 시작)',
                         '먼저 충전하러 가고, 낮음 동안 운반을 맡지 않음 → 충전 뒤(끼워 넣기 포함) 교체 끝까지',
                         amr={'soc': 25.0, 'charge_pct_per_s': 3.0})
        self.first: dict[str, int] = {}      # kind -> 처음 보낸 시각

    def check(self, snap, ctx):
        for t in tasks(snap):
            if t['dispatched_stamp_ns'] and t['kind'] not in self.first:
                self.first[t['kind']] = t['dispatched_stamp_ns']
        if 'MOVE_PALLET' in self.first and self.first['MOVE_PALLET'] < self.first.get(
                'CHARGE', 1 << 62):
            return _fail('충전 전에 운반을 맡김')
        if blocked(snap):
            b = blocked(snap)[0]
            return _fail(f'{b["task_id"]} 사용자 결정 대기({b["fail_reason"]})')
        if self.swap_done(snap):
            ctx.note('충전 작업을 먼저 보낸 뒤 교체 끝남')
            return PASS
        return None


class S2A(Scenario):
    def __init__(self) -> None:
        super().__init__('S2A', '붙이기 전 실패(pick), 자동 복구 켬',
                         '사용자 대기 없이 자동 재시도 1회 → 교체 끝까지(성공한 재시도는 상한에서 '
                         '되돌림, auto_recovery_used 0)',
                         amr={'fail': 'pick', 'fail_count': 1}, auto_recovery=True)

    def check(self, snap, ctx):
        if blocked(snap):
            b = blocked(snap)[0]
            return _fail(f'{b["task_id"]} 사용자 대기({b["fail_reason"]}) — 자동 재시도 기대')
        if self.swap_done(snap):
            # 성공한 자동 재시도는 실행 전체 상한에서 되돌린다(E-28)
            if snap['auto_recovery_used'] != 0:
                return _fail(f'자동 복구 {snap["auto_recovery_used"]}회(성공했으니 0회 기대)')
            ctx.note('자동 재시도 1회 뒤 교체 끝남')
            return PASS
        return None


class S8(Scenario):
    def __init__(self) -> None:
        super().__init__('S8', '분류 팔 잠김(자료 비우기 실패), 자동 복구 켬',
                         'E가 ~/recover_run 1회 → 풀림(상한에서 되돌림) → 분류 계속 → 교체 끝까지',
                         sorter={'lock_at_count': 3, 'lock_cause': 'PURGE_FAILED',
                                 'auto_allowed': True, 'recover_ok': True},
                         auto_recovery=True)
        self.saw_lock = False

    def check(self, snap, ctx):
        if snap['arm_lock_cause'] and not self.saw_lock:
            self.saw_lock = True
            ctx.note(f'분류 팔 잠김 {snap["arm_lock_cause"]}')
        if snap['arm_lock_waiting_user']:
            return _fail('사용자 대기로 넘어감 — 자동 복구 기대')
        if self.swap_done(snap):
            # 풀렸으면 성공: 실행 전체 상한에서 되돌린다(E-28)
            if not self.saw_lock or snap['auto_recovery_used'] != 0:
                return _fail(f'잠김 봄 {self.saw_lock}, 자동 복구 {snap["auto_recovery_used"]}회')
            ctx.note('자동 복구 1회로 풀린 뒤 교체 끝남')
            return PASS
        return None


class S9(Scenario):
    def __init__(self) -> None:
        super().__init__('S9', '분류 팔 잠김, 자동 복구가 실패',
                         '~/recover_run 1회 → 그대로 잠김 → 다시 안 함, 화면 「사용자 승인 대기」',
                         sorter={'lock_at_count': 3, 'lock_cause': 'PURGE_FAILED',
                                 'auto_allowed': True, 'recover_ok': False},
                         auto_recovery=True, timeout_s=60.0)

    def check(self, snap, ctx):
        if snap['arm_lock_waiting_user']:
            if snap['auto_recovery_used'] != 1 or snap['arm_lock_cause'] != 'PURGE_FAILED':
                return _fail(f'자동 복구 {snap["auto_recovery_used"]}회, '
                             f'원인 {snap["arm_lock_cause"]!r}')
            ctx.note('자동 복구 1회 실패 → 사용자 승인 대기(PURGE_FAILED)')
            return PASS
        return None


class S6(Scenario):
    def __init__(self) -> None:
        super().__init__('S6', 'E 재시작(빼기 운반 중 E를 껐다 켬)',
                         '상태 파일에서 PAUSED로 복원, 세대·등록부 그대로, 진행 중 작업은 로봇과 맞춰 '
                         '이어 감 → RESUME → 교체 끝까지')
        self.before: dict = {}
        self.resumed = False

    def check(self, snap, ctx):
        if not self.before:
            run = next((t for t in tasks(snap) if t['state'] == 'RUNNING'
                        and t['to_slot'].startswith('SHIP')), None)   # 꽉 찬 파레트 빼는 중
            if run is not None:
                self.before = {'seq': snap['status_seq'], 'task': run['task_id'],
                               'gen': {e['part_class']: e['generation']
                                       for e in snap['place_table']}}
                ctx.restart_agent()
                ctx.note(f'{run["task_id"]} 진행 중에 E 재시작')
            return None
        if snap['status_seq'] <= self.before['seq']:
            return None                                   # 재시작 전 스냅샷
        if not self.resumed:
            if snap['mode'] != 'PAUSED':
                return _fail(f'복원 뒤 운전 상태 {snap["mode"]}(PAUSED 기대)')
            gen = {e['part_class']: e['generation'] for e in snap['place_table']}
            if any(gen[pc] < g for pc, g in self.before['gen'].items()):
                return _fail(f'세대가 줄어듦 {self.before["gen"]} → {gen}')
            if not any(t['task_id'] == self.before['task'] for t in tasks(snap)):
                return _fail(f'진행 중이던 {self.before["task"]}가 복원되지 않음')
            reply = ctx.send('RESUME')
            if not reply.get('accepted'):
                return _fail(f'RESUME 거절 {reply}')
            self.resumed = True
            ctx.note(f'PAUSED로 복원(세대 {gen}), RESUME')
            return None
        if blocked(snap):
            b = blocked(snap)[0]
            return _fail(f'{b["task_id"]} 사용자 대기({b["fail_reason"]})')
        if self.swap_done(snap):
            ctx.note('재시작 전 작업을 이어서 끝내고 교체 완료')
            return PASS
        return None


class S7(Scenario):
    PAUSE_HOLD_S = 5.0          # 진행 작업이 끝난 뒤에도 이만큼 새 작업이 없는지 봄

    def __init__(self) -> None:
        super().__init__('S7', '사용자 PAUSE → RESUME → STOP',
                         'PAUSE: 진행 작업은 끝까지, 새 작업 없음 → RESUME: 다시 보냄 → '
                         'STOP: 대기 작업 취소, 진행 작업은 cancelOrder로 멈춘 뒤 정리(든 파레트가 있으면 '
                         '사용자 결정 대기) → OFF, 그 뒤 새 작업 없음')
        self.phase, self.mark_ns, self.task, self.done_ns = 'run', 0, '', 0
        self.seen: dict[str, str] = {}
        self.pending_at_stop: list[str] = []

    def _send(self, ctx, command: str) -> Verdict | None:
        reply = ctx.send(command)
        if not reply.get('accepted'):
            return _fail(f'{command} 거절 {reply}')
        return None

    def check(self, snap, ctx):
        for t in tasks(snap):
            self.seen[t['task_id']] = t['state']
        now = snap['stamp_ns']
        late = [t['task_id'] for t in tasks(snap)
                if self.phase in ('paused', 'stopping')
                and t['dispatched_stamp_ns'] > self.mark_ns]
        if late:
            return _fail(f'{self.phase} 중에 새로 보낸 작업 {late}')
        if self.phase == 'run':
            run = next((t for t in tasks(snap) if t['state'] == 'RUNNING'), None)
            if run is not None:
                self.phase, self.mark_ns, self.task = 'paused', now, run['task_id']
                ctx.note(f'{run["task_id"]} 진행 중에 PAUSE')
                return self._send(ctx, 'PAUSE')
        elif self.phase == 'paused':
            if snap['mode'] != 'PAUSED':
                return None                               # PAUSE 응답 전 스냅샷
            if self.seen.get(self.task) == 'SUCCEEDED' and not self.done_ns:
                self.done_ns = now
                ctx.note(f'일시정지 중 {self.task}는 끝까지 감')
            if self.done_ns and now - self.done_ns >= self.PAUSE_HOLD_S * 1e9:
                self.phase, self.mark_ns = 'resumed', now
                ctx.note(f'{self.PAUSE_HOLD_S:.0f} s 동안 새 작업 없음 → RESUME')
                return self._send(ctx, 'RESUME')
        elif self.phase == 'resumed':
            run = next((t for t in tasks(snap) if t['state'] == 'RUNNING'
                        and t['dispatched_stamp_ns'] > self.mark_ns), None)
            pending = [t['task_id'] for t in tasks(snap) if t['state'] == 'PENDING']
            if run is not None and pending:               # 취소될 대기 작업이 있는 순간
                self.phase, self.mark_ns, self.task = 'stopping', now, run['task_id']
                self.pending_at_stop = pending
                ctx.note(f'재개 뒤 {run["task_id"]} 진행 중, 대기 {pending}일 때 STOP')
                return self._send(ctx, 'STOP')
        elif self.phase == 'stopping' and snap['mode'] == 'OFF':
            # 진행 중이던 작업은 STOP의 cancelOrder로 멈춘다(EA-08): 파레트를 들었으면 BLOCKED(사용자 결정 대기)
            still = [t['task_id'] for t in tasks(snap) if t['state'] not in
                     ('SUCCEEDED', 'CANCELED') and not (t['task_id'] == self.task
                                                       and t['state'] == 'BLOCKED')]
            if still:
                return _fail(f'OFF인데 끝나지 않은 작업 {still}')
            if self.seen.get(self.task) not in ('SUCCEEDED', 'CANCELED', 'BLOCKED'):
                return _fail(f'진행 중이던 {self.task}가 {self.seen.get(self.task)}로 끝남')
            kept = [t for t in self.pending_at_stop if self.seen.get(t) != 'CANCELED']
            if kept:
                return _fail(f'STOP 때 대기하던 작업이 취소되지 않음 {kept}')
            ctx.note(f'{self.task}는 {self.seen.get(self.task)}로 정리된 뒤 OFF, '
                     f'대기 작업 {self.pending_at_stop} 취소됨')
            return PASS
        return None


class S7A(Scenario):
    """일시정지 중에도 찬 상자는 표에서 내리고, 로봇 일은 만들지 않는다. 재개하면 교체가 이어진다."""
    HOLD_S = 3.0                # 표를 내린 뒤에도 이만큼 새 작업이 없는지 봄

    def __init__(self) -> None:
        super().__init__('S7A', '일시정지 중 상자가 꽉 참',
                         'PAUSE 중 꽉 참 → 표에서 내리고 대기 파레트로 넘김, 새 작업·order 없음 → '
                         'RESUME: 찬 파레트 빼기가 이어져 교체 끝까지')
        self.phase, self.mark_ns, self.down_ns = 'run', 0, 0

    def check(self, snap, ctx):
        now = snap['stamp_ns']
        if self.phase == 'run':
            if table(snap, self.part_class).get('pallet_id') != self.start_pallet:
                return _fail('PAUSE 전에 이미 교체됨')
            self.phase, self.mark_ns = 'paused', now
            ctx.note('시작 직후 PAUSE')
            reply = ctx.send('PAUSE')
            return None if reply.get('accepted') else _fail(f'PAUSE 거절 {reply}')
        if self.phase == 'paused':
            if snap['mode'] != 'PAUSED':
                return None                               # PAUSE 응답 전 스냅샷
            if tasks(snap):
                return _fail(f'일시정지 중 작업이 생김 {[t["task_id"] for t in tasks(snap)]}')
            e = table(snap, self.part_class)
            if e.get('pallet_id') in ('', self.start_pallet):
                return None                               # 아직 안 찼음
            old = pallet(snap, self.start_pallet).get('state')
            if old != 'FULL_WAITING':
                return _fail(f'꽉 찬 {self.start_pallet}가 {old}(FULL_WAITING 기대)')
            if not self.down_ns:
                self.down_ns = now
                ctx.note(f'일시정지 중 {self.start_pallet}를 표에서 내림 → {e["pallet_id"]} '
                         f'(세대 {e["generation"]})')
            if now - self.down_ns >= self.HOLD_S * 1e9:
                self.phase = 'resumed'
                ctx.note(f'{self.HOLD_S:.0f} s 동안 새 작업 없음 → RESUME')
                reply = ctx.send('RESUME')
                return None if reply.get('accepted') else _fail(f'RESUME 거절 {reply}')
            return None
        if blocked(snap):
            b = blocked(snap)[0]
            return _fail(f'{b["task_id"]} 사용자 결정 대기({b["fail_reason"]})')
        if self.swap_done(snap):
            ctx.note('재개 뒤 찬 파레트를 빼고 교체 끝남')
            return PASS
        return None


# ---- 시작 배치 (S10, 2026-12-17 A 결정) ----

def start_config(cfg, empty_cells: tuple[str, ...] = ()):
    """비워 둘 셀의 처음 파레트를 뺀 설정(파레트 목록이 상태 파일과 같아야 복원되므로 설정에서 뺀다)."""
    for c in empty_cells:
        if c not in cfg.slots or cfg.slots[c].kind != 'CELL':
            raise ValueError(f'시작 배치: 셀이 아님 {c!r}')
    return dataclasses.replace(cfg, initial_pallets=tuple(
        p for p in cfg.initial_pallets if p.slot_id not in empty_cells))


def start_world(cfg, full_pallets: tuple[str, ...] = ()):
    """설정으로 세계를 만들고, 꽉 찬 채 시작할 파레트는 상자를 최대 개수로 채워 표에서 내린다(FULL_WAITING)."""
    world = registry.build_world(cfg)
    for pid in full_pallets:
        p = world.pallets.get(pid)
        if p is None or p.state != PalletState.ACTIVE:
            raise ValueError(f'시작 배치: 쓰는 파레트가 아님 {pid!r}')
        for b in p.bins.values():
            b.count = world.thresholds[b.part_class].max_count
        registry.set_state(world, pid, PalletState.FULL_WAITING)
    return world


# ---- LLM 조언을 보이기 위한 시험용 장면 (A 요청 E-19, 2026-12-17 A 결정으로 다시 정함) ----
#
# BA-24 안 2(든 채 비우기) 뒤로는 출하장에 간 파레트가 자기 셀을 맡아 두고 든 로봇이 바로 가져와서,
# LLM이 고를 「같은 순위의 셀 채우기·꽉 찬 파레트 빼기」 갈림은 시작 배치에서만 생긴다(가짜 실행기로 300 s
# 측정: 지금 배치 0번, 로봇 두 대 0번, CELL_2 비움 + P1 꽉 참 1번). 그래서 이 장면은 시작 배치로 그 순간을
# 한 번 만들고, 누가 먼저 맡았는지 적는다. 실제 운영에서 자주 생긴다는 근거는 아님.
#
# 장면은 LLM_SCENES에 이름으로 모은다. 다른 판단 지점을 더할 때는 LlmScene 하나를 더 만들어 넣는다:
#   - classes·interval_s·amr·sorter·empty_cells·full_pallets로 가짜 상대와 시작 배치를 정하고,
#   - split(snap)에 「후보가 갈린 순간」의 조건을 쓴다(스냅샷의 PENDING 작업만 봄).
# 스냅샷만 보므로 실제 실행기와 메모리 시험이 같은 판정을 쓴다. LLM이 실제로 골랐는지는 상태에 없고
# 사건 기록(llm_assign)에 남는다(실행기는 --llm을 주면 notes에 적는다).

def pending(snap: dict) -> list[dict]:
    """아직 대기(PENDING)인 작업들."""
    return [t for t in tasks(snap) if t['state'] == 'PENDING']


def is_fill(t: dict) -> bool:
    """빈 셀을 새 파레트로 채우는 운반(계획 번호 FILL/…)."""
    return t['kind'] == 'MOVE_PALLET' and t['plan_id'].startswith('FILL/')


def is_out(t: dict) -> bool:
    """꽉 찬 파레트를 출하장으로 빼는 운반(셀에서 출하장 SHIP_*로)."""
    return t['kind'] == 'MOVE_PALLET' and t['from_slot'].startswith('CELL') \
        and t['to_slot'].startswith('SHIP')


def split_hold_swap(snap: dict) -> frozenset | None:
    """볼트 보류 중 셀 채우기와 꽉 찬 파레트 빼기가 같은 교체 순위로 함께 기다리는 순간.

    볼트를 놓을 쓰는 파레트가 없고, 두 작업 모두 로봇에 묶이지 않았을 때다
    (planner._advice_options의 2번 경우와 같은 조건).
    """
    bolt_active = any(p['state'] == 'ACTIVE' and any(b['part_class'].startswith('BOLT')
                                                     for b in p['bins'])
                      for p in snap.get('pallets', []))
    if bolt_active:
        return None
    free = [t for t in pending(snap) if not t['robot_serial'] and t['priority'] == Priority.SWAP]
    fills, outs = [t for t in free if is_fill(t)], [t for t in free if is_out(t)]
    return frozenset(t['task_id'] for t in fills + outs) if fills and outs else None


@dataclass(frozen=True)
class LlmScene:
    title: str
    expect: str
    split: Callable[[dict], frozenset | None]       # 후보가 갈린 순간이면 그 작업 번호 모음, 아니면 None
    classes: tuple[str, ...] = ('BOLT_A', 'BOLT_B')
    interval_s: float = 0.5
    timeout_s: float = 300.0
    amr: dict = field(default_factory=dict)
    sorter: dict = field(default_factory=dict)
    min_moments: int = 3
    empty_cells: tuple[str, ...] = ()               # 시작 배치(Scenario와 같은 뜻)
    full_pallets: tuple[str, ...] = ()


LLM_SCENES = {
    'hold_split': LlmScene(
        'CELL_2를 비우고 P1이 꽉 찬 채 시작해 셀 채우기와 빼기가 갈리게 함(LLM 조언 시험용)',
        '볼트 보류 중 셀 채우기·꽉 찬 파레트 빼기가 같은 순위로 함께 기다리는 순간 1번 → 둘 중 하나를 '
        '맡음(LLM 없으면 셀 채우기 먼저), 막힘 없음',
        split_hold_swap, min_moments=1, empty_cells=('CELL_2',), full_pallets=('P1',)),
}


class S10(Scenario):
    """LLM 조언 시험용 장면.

    상태만 보고 「후보가 갈리는 순간」과 그중 먼저 맡은 작업을 적는다(LLM을 켰는지와 상관없이 통과).
    순간을 본 뒤 그 작업 하나가 대기를 벗어나면 그 순간을 센다.
    """

    def __init__(self, scene: str = 'hold_split') -> None:
        sc = LLM_SCENES[scene]
        super().__init__('S10' if scene == 'hold_split' else f'S10-{scene}', sc.title, sc.expect,
                         amr=dict(sc.amr), sorter=dict(sc.sorter), classes=sc.classes,
                         interval_s=sc.interval_s, timeout_s=sc.timeout_s,
                         empty_cells=sc.empty_cells, full_pallets=sc.full_pallets)
        self.scene = sc
        self.moments: set[frozenset] = set()
        self.open: list[frozenset] = []              # 보았고 아직 아무도 맡지 않은 순간
        self.taken: list[str] = []                   # 순간마다 먼저 맡은 작업 번호

    def check(self, snap, ctx):
        if blocked(snap):
            b = blocked(snap)[0]
            return _fail(f'{b["task_id"]} 사용자 결정 대기({b["fail_reason"]})')

        m = self.scene.split(snap)
        if m and m not in self.moments:
            self.moments.add(m)
            self.open.append(m)
            kinds = sorted({t['kind'] for t in pending(snap) if t['task_id'] in m})
            ctx.note(f'후보가 갈린 순간 {len(self.moments)}번째: {sorted(m)} {kinds}')

        # 순간의 작업 하나가 대기를 벗어나면(맡음) 무엇을 먼저 맡았는지 적는다
        waiting = {t['task_id'] for t in pending(snap)}
        shown = {t['task_id']: t for t in tasks(snap)}
        for mo in list(self.open):
            gone = sorted(mo - waiting, key=lambda x: int(x[1:]))
            if not gone:
                continue
            self.open.remove(mo)
            self.taken.append(gone[0])
            t = shown.get(gone[0])
            what = '' if t is None else '셀 채우기' if is_fill(t) else \
                '꽉 찬 파레트 빼기' if is_out(t) else t['kind']
            ctx.note(f'먼저 맡은 작업: {gone[0]} {what}'.rstrip())

        if len(self.taken) >= self.scene.min_moments:
            return PASS
        return None


ALL = {'S1': S1, 'S2': S2, 'S2A': S2A, 'S3': S3, 'S4': S4, 'S5': S5, 'S6': S6, 'S7': S7,
       'S7A': S7A, 'S8': S8, 'S9': S9, 'S10': S10}
