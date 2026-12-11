"""파레트 붙이기·들기 순서(A 로봇 실행 상세설계 §4.3, #506 Gazebo 확인 반영). ROS에 의존하지 않는다(단위시험 대상).

- pick(파레트): 도킹 확인 → 붙이기 → `pallet/<p>/state`로 붙음 확인 → 들기 판 올림 → 위치 확인
- drop(파레트): 들기 판 내림 → 위치 확인 → `pallet/<p>/detach` → 떨어짐 확인
- `lift/load_state`의 `lifted`(BA-02, #522): 붙음 확인 뒤 false → 올림 확인 뒤 true → 내리기 명령 때 false.
  외곽을 바꾸는 쪽(담당자 B)이 「들기 완료」를 이 값으로 안다. `attached`·`pallet_id` 뜻은 그대로다.

#506(Gazebo Harmonic 8.15) 확인 결과:
- DetachableJoint를 로봇 SDF에 넣으면 불러오는 순간 붙는다. 그래서 파레트마다 **처음 붙일 때는** 실행 중
  `entity/system/add`로 플러그인을 더하고(더하는 순간 붙음), 그 뒤에는 `pallet/<p>/attach` 토픽으로 다시 붙인다.
- `attach`는 거리와 상관없이 그 자리에서 붙인다 → 도킹 확인 뒤에만 붙인다(dock_check).
- 짐을 실으면 들기 판이 0.03 m 명령에 0.016 m까지만 올랐다 → 들기 관절 이득을 올려(#509, A 결정) 운반 중 0.0270~0.0286 m.
  올림 확인은 0.03 m ±5 mm(A 결정 2026-12-01, #512).
- 들기 높이 0.03 → 0.05 m(A 결정 2026-12-02 「가」, #542 r1): 운반 중 들린 파레트 다리 밑(0.03 m)이 라이다 평면 0.04 m를
  가로질러 충돌 감시가 멈춤(B #270 검토 4번) → 0.05 m면 다리 밑 0.05 > 라이다 0.04. 허용 ±5 mm는 그대로.
- state 문자열은 `attached`·`detached`(#506에서 둘 다 받음).
- 붙음 확인 시간 초과(A 결정 2026-12-02 「가」, #551 r2·r4): 붙음이 늦게 올 수 있으므로 그 자리에서 떼기를 보내고,
  **떼기를 보낸 뒤 새로 받은 `detached` 메시지**로만 떨어짐을 확인한다(이전 값 False는 확인 아님). Gazebo DetachableJoint는
  상태가 바뀔 때만 state를 내고, 붙이기 직후의 떼기는 무시될 수 있다(2026-12-02 확인). 확인하면 「붙지 않음」,
  못 하면 그 파레트를 「붙음 여부 모름」으로 두고 실패한다(연결부는 움직이지 않고 사람 확인).
  모름은 `lift/load_state`에 `attached: null`(키·형식은 그대로, 값만 null)과 그 파레트 이름으로 싣고 `lifted`는 false.
  그 파레트의 state(`attached`·`detached`)를 다시 받으면 모름은 풀린다.
- 시간 한도(attach·detach·lift_timeout_s)는 `WaitClock`으로 센다(#710, #708 EA-13). 시뮬(use_sim_time)이면 노드 시계라
  느린 시뮬에서 들기 판이 다 오르기 전에 포기하지 않는다. 시계가 멈추면 실패 글 끝에 「시계 멈춤」을 붙인다.
"""
from __future__ import annotations

import json
import threading
import time
from dataclasses import dataclass, field
from typing import Callable

from eyetoarm_amr.sim_wait import STALLED, WaitClock, stall_text


@dataclass(frozen=True)
class LiftConfig:
    """들기 값. 시간 한도와 높이 기준은 「미정(가안)」."""

    pallets: tuple[str, ...] = ('pallet_bolt_a', 'pallet_bolt_b', 'pallet_nut')   # 가안: #506 모델 이름
    lift_up_m: float = 0.05                 # lift_joint 상한(model.sdf), §4.3. 0.03 → 0.05(A 결정 2026-12-02, #542 r1: 다리 밑 > 라이다 0.04)
    lift_down_m: float = 0.0
    lift_tolerance_m: float = 0.005         # A 결정 2026-12-01(#512): 0.03 m ±5 mm(짐 실은 운반 중 0.0270~0.0286 m 측정)
    attach_timeout_s: float = 3.0           # 미정(가안)
    detach_timeout_s: float = 3.0           # 미정(가안)
    lift_timeout_s: float = 5.0             # 미정(가안): #474·#506에서 3 s 명령 뒤 확인
    attached_text: str = 'attached'
    detached_text: str = 'detached'

    def __post_init__(self):
        """파레트 이름은 토픽 한 단계로 쓰므로 비어 있거나 '/'·빈칸이 있으면 안 된다."""
        if not self.pallets or any(not valid_pallet_name(p) for p in self.pallets):
            raise ValueError(f'파레트 이름이 잘못됨: {self.pallets!r}')
        if not 0.0 < self.lift_tolerance_m < (self.lift_up_m - self.lift_down_m) / 2:
            raise ValueError('lift_tolerance_m은 0보다 크고 올림·내림 간격의 절반보다 작아야 함')


def valid_pallet_name(name) -> bool:
    """토픽 한 단계로 쓸 수 있는 이름인지(영문·숫자·_ 만)."""
    return isinstance(name, str) and bool(name) and all(c.isascii() and (c.isalnum() or c == '_') for c in name)


@dataclass(frozen=True)
class LiftResult:
    """pick·drop 결과."""

    ok: bool
    detail: str


@dataclass
class LiftIO:
    """밖과 닿는 함수(ROS·Gazebo, 시험에서 가짜)."""

    first_attach: Callable[[str], tuple[bool, str]]   # 처음 붙이기(entity/system/add), (요청 성공, 이유)
    publish_attach: Callable[[str], None]              # pallet/<p>/attach
    publish_detach: Callable[[str], None]              # pallet/<p>/detach
    publish_lift: Callable[[float], None]              # lift/cmd_pos
    dock_check: Callable[[str], tuple[bool, str]] = field(default=lambda p: (False, '도킹 확인 함수 없음'))


class LiftSequencer:
    """파레트 여러 개의 붙음 상태와 들기 판 하나를 다룬다(한 번에 파레트 하나만 붙임)."""

    def __init__(self, cfg: LiftConfig, io: LiftIO,
                 on_load_change: Callable[[str | None], None] = lambda p: None,
                 monotonic: Callable[[], float] = time.monotonic, clock: WaitClock | None = None):
        """on_load_change(붙은 파레트 또는 None)는 붙은 파레트나 들림(lifted)이 바뀔 때마다.
        clock: 시간 한도 시계(#710, 시뮬이면 노드 시계 + 멈춤 검사). 없으면 monotonic(벽시계)으로 전과 같게."""
        self._cfg = cfg
        self._io = io
        self._on_load_change = on_load_change
        self._clock = clock if clock is not None else WaitClock(monotonic)
        self._last_stalled = False               # 마지막 기다림이 시계 멈춤으로 끝났는지(실패 글용, busy 잠금 안에서만 씀)
        self._cond = threading.Condition()
        self._busy = threading.Lock()
        self._attached: dict[str, bool | None] = {p: None for p in cfg.pallets}   # None = 상태 못 받음
        self._plugin_added: set[str] = set()
        self._lift_pos: float | None = None
        self._lifted = False                     # 붙은 파레트를 올림 확인까지 마쳤는지(BA-02)
        self._unknown: str | None = None         # 떼기를 확인하지 못해 붙음 여부를 모르는 파레트(#551 r2)
        self._detached_seen: dict[str, int] = {p: 0 for p in cfg.pallets}   # 파레트별 받은 detached 메시지 수(#551 r4)

    # ── 입력 ─────────────────────────────────────────────────────────
    def on_pallet_state(self, pallet: str, text: str) -> None:
        """`pallet/<p>/state` 문자열 하나. 모르는 파레트·문자열은 무시."""
        value = text.strip()
        if pallet not in self._attached or value not in (self._cfg.attached_text, self._cfg.detached_text):
            return

        with self._cond:
            before = self._holding_locked()
            known_again = self._unknown == pallet
            if known_again:
                self._unknown = None                    # 그 파레트 상태를 다시 받음: 모름 풂(아래에서 알림)
            self._attached[pallet] = value == self._cfg.attached_text
            if not self._attached[pallet]:
                self._detached_seen[pallet] += 1        # 떼기 확인은 이 수가 늘었는지로 본다(#551 r4)
            if self._attached[pallet]:
                self._plugin_added.add(pallet)          # 붙음을 받았으면 플러그인은 이미 있음
            after = self._holding_locked()
            if after != before:
                self._lifted = False                    # 붙은 파레트가 바뀌거나 떨어지면 들림도 풂
            self._cond.notify_all()
        if after != before or known_again:
            self._on_load_change(after)

    def on_lift_position(self, pos_m: float) -> None:
        """들기 판 관절 위치(joint_states의 lift_joint)."""
        with self._cond:
            self._lift_pos = pos_m
            self._cond.notify_all()

    def _holding_locked(self) -> str | None:
        """붙은 파레트(없으면 None). 잠금 쥔 채."""
        held = [p for p, a in self._attached.items() if a]
        return held[0] if held else None

    @property
    def holding(self) -> str | None:
        """지금 붙은 파레트."""
        with self._cond:
            return self._holding_locked()

    @property
    def lifted(self) -> bool:
        """붙은 파레트를 올림 확인까지 마쳤는지."""
        with self._cond:
            return self._lifted

    def load_state_json(self) -> str:
        """`lift/load_state`로 낼 JSON(attached, pallet_id, lifted). 붙음 여부를 모르면 attached null(#551 r2)."""
        with self._cond:
            held = self._holding_locked()
            lifted = self._lifted and held is not None
            unknown = self._unknown
        if held is None and unknown is not None:
            return json.dumps({'attached': None, 'pallet_id': unknown, 'lifted': False})
        return json.dumps({'attached': held is not None, 'pallet_id': held, 'lifted': lifted})

    @property
    def attach_unknown(self) -> str | None:
        """떼기를 확인하지 못해 붙음 여부를 모르는 파레트(없으면 None)."""
        with self._cond:
            return self._unknown

    def _set_lifted(self, value: bool) -> None:
        """들림 값을 바꾸고, 바뀌었으면 알린다(알림은 잠금 밖에서)."""
        with self._cond:
            changed = self._lifted != value
            self._lifted = value
            held = self._holding_locked()
        if changed:
            self._on_load_change(held)

    # ── 기다리기 ──────────────────────────────────────────────────────
    def _lift_near(self, target: float) -> Callable[[], bool]:
        """들기 판이 target ± 허용 안인지 보는 함수."""
        tol = self._cfg.lift_tolerance_m
        return lambda: self._lift_pos is not None and abs(self._lift_pos - target) <= tol

    def _wait(self, predicate: Callable[[], bool], timeout_s: float) -> bool:
        """predicate가 참이 될 때까지 기다린다. 한도 안에 되면 True. 시계 멈춤으로 끝나면 _last_stalled를 세운다."""
        deadline = self._clock.deadline(timeout_s)
        self._last_stalled = False
        with self._cond:
            while not predicate():
                why = deadline.status()
                if why:
                    self._last_stalled = why == STALLED
                    return False
                self._cond.wait(timeout=min(deadline.slice(), 0.1))
            return True

    def _failed(self, text: str, stalled: bool | None = None) -> LiftResult:
        """시간 초과 실패 결과. 기다림이 시계 멈춤으로 끝났으면 글 끝에 그 사실을 붙인다(#710, 앞 글은 그대로)."""
        if self._last_stalled if stalled is None else stalled:
            text += f', {stall_text(self._clock)}'
        return LiftResult(False, text)

    # ── 동작 ─────────────────────────────────────────────────────────
    def pick(self, pallet: str) -> LiftResult:
        """도킹 확인 → 붙이기(처음은 system/add, 다음은 attach 토픽) → 붙음 확인 → 올림 → 위치 확인."""
        if pallet not in self._attached:
            return LiftResult(False, f'모르는 파레트 {pallet!r}(설정 pallets)')
        if not self._busy.acquire(blocking=False):
            return LiftResult(False, '다른 들기 동작 중')
        try:
            cfg = self._cfg

            # 1) 이미 다른 파레트가 붙어 있으면 안 됨
            held = self.holding
            if held is not None and held != pallet:
                return LiftResult(False, f'다른 파레트 {held}가 붙어 있음, 들지 않음')

            # 2) 도킹 확인(attach는 거리와 상관없이 붙이므로)
            docked, why = self._io.dock_check(pallet)
            if not docked:
                return LiftResult(False, f'도킹 확인 안 됨: {why}, 들지 않음')

            # 3) 붙이기
            if held != pallet:
                if pallet in self._plugin_added:
                    self._io.publish_attach(pallet)
                else:
                    ok, reason = self._io.first_attach(pallet)
                    if not ok:
                        return LiftResult(False, f'붙이기 플러그인 더하기 실패: {reason}, 들지 않음')
                    with self._cond:
                        self._plugin_added.add(pallet)
                if not self._wait(lambda: self._attached[pallet] is True, cfg.attach_timeout_s):
                    return self._give_up_attach(pallet, self._last_stalled)

            # 4) 들기 판 올림(lift_up_m 0.05 m ±5 mm)
            self._io.publish_lift(cfg.lift_up_m)
            if not self._wait(self._lift_near(cfg.lift_up_m), cfg.lift_timeout_s):
                return self._failed(f'들기 판 올림 시간 초과({cfg.lift_timeout_s} s, {self._lift_pos} m), 붙은 채')

            # 5) 올림 확인 = 들기 완료 알림(lifted true)
            self._set_lifted(True)
            return LiftResult(True, f'{pallet} 붙임·올림({why})')
        finally:
            self._busy.release()

    def _give_up_attach(self, pallet: str, stalled: bool = False) -> LiftResult:
        """붙음 확인 시간 초과: 늦게 붙을 수 있으므로 떼기를 보내고 그 뒤 새로 받은 detached를 기다린다
        (#551 r2·r4, A 결정 「가」). 받음 → 붙지 않음으로 실패, 못 받음 → 붙음 여부 모름으로 두고 실패.
        busy 잠금을 쥔 채 부른다. stalled: 붙음 기다림이 시계 멈춤으로 끝났는지(실패 글에 붙임)."""
        cfg = self._cfg

        # 1) 보내기 전 받은 수를 적고 떼기 보냄 → 그 뒤 새 detached만 확인(이미 False였던 값은 치지 않음)
        with self._cond:
            seen = self._detached_seen[pallet]
        self._io.publish_detach(pallet)
        if self._wait(lambda: self._detached_seen[pallet] > seen and self._attached[pallet] is False,
                      cfg.detach_timeout_s):
            return self._failed(f'붙음 확인 시간 초과({cfg.attach_timeout_s} s), 떼기 확인함, 들지 않음', stalled)

        # 2) 떨어짐을 확인하지 못함: 모름으로 알리고 실패(연결부는 움직이지 않음)
        with self._cond:
            self._unknown = pallet
            self._lifted = False
            held = self._holding_locked()
        self._on_load_change(held)
        return self._failed(f'붙음 확인 시간 초과({cfg.attach_timeout_s} s), 떼기 확인 안 됨'
                            f'({cfg.detach_timeout_s} s), 붙음 여부 모름, 들지 않음', stalled or self._last_stalled)

    def drop(self, pallet: str) -> LiftResult:
        """들기 판 내림 → 위치 확인 → 떼기 → 떨어짐 확인."""
        if pallet not in self._attached:
            return LiftResult(False, f'모르는 파레트 {pallet!r}(설정 pallets)')
        if not self._busy.acquire(blocking=False):
            return LiftResult(False, '다른 들기 동작 중')
        try:
            cfg = self._cfg

            # 1) 그 파레트가 붙어 있어야 함
            if self.holding != pallet:
                return LiftResult(False, f'{pallet}가 붙어 있지 않음(붙은 것: {self.holding})')

            # 2) 들기 판 내림(명령과 함께 lifted false 알림)
            self._set_lifted(False)
            self._io.publish_lift(cfg.lift_down_m)
            if not self._wait(self._lift_near(cfg.lift_down_m), cfg.lift_timeout_s):
                return self._failed(f'들기 판 내림 시간 초과({cfg.lift_timeout_s} s), 붙은 채')

            # 3) 떼기
            self._io.publish_detach(pallet)
            if not self._wait(lambda: self._attached[pallet] is False, cfg.detach_timeout_s):
                return self._failed(f'떨어짐 확인 시간 초과({cfg.detach_timeout_s} s)')
            return LiftResult(True, f'{pallet} 내림·뗌')
        finally:
            self._busy.release()
