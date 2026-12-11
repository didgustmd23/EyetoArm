"""줄 위 직진·후진 직전에 주변 장애물 지도(local costmap)를 지우고 새 지도를 기다린다(#727, #725 추천안 1·2). ROS 없음.

#725 분석(추정 포함): Nav2 drive_on_heading·backup은 local costmap(`costmap_raw`)으로 지금 자세부터 앞(후진이면 뒤)을
미리 보고, 외곽 테두리가 치명 칸을 밟으면 COLLISION_AHEAD로 바로 멈춘다.
- 723: 실제 물체가 없는 셀 줄 위 칸(바닥 맞은 점으로 추정)이 남아 직진이 1.89 m에서 멈춤.
- 724: 들기로 외곽이 0.40×0.30 → 0.48×0.48로 커진 0.108 s 뒤 후진했는데, 들기 전 장애물로 찍힌 파레트 다리 자국이
  새 외곽 테두리에 놓여 첫 검사에서 멈춤(외곽 지우기가 돌기 전의 옛 지도를 읽음).

그래서 줄 위 직선 동작 바로 앞에서:
1안. `clear_entirely_local_costmap`을 부르고, 지운 뒤(응답 받은 시각보다 늦은 stamp)의 `costmap_raw`를 한 번 받을 때까지 기다린다.
2안. 든 채 후진이면 그 앞에 `published_footprint`가 든 외곽 크기로 바뀐 것을 확인한다. 순서는
     외곽 전환 확인 → 지우기 → 지운 뒤 stamp의 costmap 두 번. 두 번인 까닭: 외곽 지우기(footprint clearing)는 costmap 갱신
     (5 Hz) 때 돌고 발행(2 Hz)은 그와 따로라, 지운 직후 첫 발행이 새 외곽으로 갱신되기 전 것일 수 있다.

실패 처리(지시 #727):
- 지우기 서비스 없음·응답 없음·새 지도 한도 초과는 경고 로그와 사건 줄(`줄 지도 사건 ...`)을 남기고 한 번 다시 한다.
  그래도 안 되면 경고를 남기고 동작은 그대로 보낸다. 지우기는 보조 장치라 주행을 막지 않는다(지우기가 없던 예전에도
  대부분 끝까지 갔고, 막으면 Nav2·costmap 쪽 일시 문제 하나로 셀 작업 전체가 멈춘다).
- 든 채 후진인데 외곽이 한도 안에 든 외곽으로 안 바뀌면 실패로 돌려준다. 몸체 외곽 그대로 후진하면 Nav2가 파레트
  모서리를 검사하지 않아(파레트가 몸체보다 앞뒤 0.04, 좌우 0.09 m 넓음) 무검증 후진이 되기 때문이다.
- 붙음 상태를 모르면(들기 노드 상태 못 받음) 외곽 확인 없이 지우기만 하고 경고를 남긴다(들기 노드 없는 실행을 막지 않음).

스레드: on_costmap·on_footprint는 ROS 실행기 콜백(기다리지 않음), before_straight는 order 실행 스레드에서 부른다
(실행기 밖, 한 스레드 실행기 전제 vda_connector_node.main 참고). 둘이 나눠 쓰는 값은 self._cond 잠금 안에서만 쓴다.
"""
from __future__ import annotations

import math
import threading
from dataclasses import dataclass
from typing import Callable, Sequence

from eyetoarm_amr.order_runner import Outcome
from eyetoarm_amr.sim_wait import STALLED, WaitClock, stall_text

# 새 지도 기다림 한도 기본값(시뮬이면 시뮬 초). 근거: local costmap 발행 2 Hz(config/nav2/amr_nav2_params.yaml
# local_costmap publish_frequency 2.0)라 한 번은 0.5 s 안에 와야 하고, 든 채 후진은 두 번이라 1.0 s. 3 s는 그 3~6배로
# 갱신 한 번이 늦는 경우(723·724 실행 RTF 0.97, 10초 최저 0.86)까지 받는다. 더 늘리면 셀 앞에서 서 있는 시간만 는다.
COSTMAP_TIMEOUT_S = 3.0

# 외곽 전환 기다림 한도 기본값. 근거: published_footprint는 costmap 갱신(5 Hz)마다 나오고, B 외곽 전환기는 붙음 상태를
# 받자마자 낸다(724 기록: 붙음 → 외곽 0.48 전환이 후진 0.108 s 전). 3 s면 갱신 15번이다.
FOOTPRINT_TIMEOUT_S = 3.0

# 든 외곽 크기 기본값: B scripts/b_footprint_switcher.py PALLET = (0.48, 0.48)(파레트 윗판, A 상세설계 §4.2, BA-03)
LOADED_FOOTPRINT_M = (0.48, 0.48)

# Nav2 costmap footprint_padding(한 변마다 더하는 여유, m). published_footprint는 받은 외곽에 이 여유를 더한 것이다
# (costmap_2d_ros.hpp: 「padded by footprint_padding」). config/nav2/amr_nav2_params.yaml이 정하지 않아 Nav2 기본 0.01.
# 그래서 든 외곽 0.48×0.48은 0.50×0.50으로 발행된다(가제보 확인에서 실제 값을 기록해 맞춘다).
FOOTPRINT_PADDING_M = 0.01

# 외곽 크기 비교 허용(m). published_footprint는 float32 점이라 1e-7 m 수준 오차뿐이고, 몸체(여유 포함 0.42×0.32)와는
# 0.08 m 넘게 다르다. 1 cm면 오차는 받고 다른 외곽은 확실히 거른다.
FOOTPRINT_TOLERANCE_M = 0.01

# 지우기 시도 횟수(첫 시도 포함). 지시 #727: 실패하면 한 번 다시
CLEAR_ATTEMPTS = 2


@dataclass(frozen=True)
class LaneCostmapConfig:
    """줄 장애물 지도 지우기 설정. enabled false면 before_straight가 아무것도 하지 않는다(예전 동작)."""

    enabled: bool = True
    costmap_timeout_s: float = COSTMAP_TIMEOUT_S
    footprint_timeout_s: float = FOOTPRINT_TIMEOUT_S
    loaded_footprint_m: tuple[float, float] = LOADED_FOOTPRINT_M
    footprint_padding_m: float = FOOTPRINT_PADDING_M
    footprint_tolerance_m: float = FOOTPRINT_TOLERANCE_M

    def __post_init__(self):
        """한도·크기는 0보다 큰 유한한 수, 여유는 0 이상 유한한 수, 켬은 bool."""
        if not isinstance(self.enabled, bool):
            raise ValueError(f'enabled는 bool: {self.enabled!r}')
        pad = self.footprint_padding_m
        if not (isinstance(pad, (int, float)) and not isinstance(pad, bool) and 0.0 <= pad < math.inf):
            raise ValueError(f'footprint_padding_m는 0 이상 유한한 수: {pad!r}')

        values = {'costmap_timeout_s': self.costmap_timeout_s, 'footprint_timeout_s': self.footprint_timeout_s,
                  'footprint_tolerance_m': self.footprint_tolerance_m}
        if len(self.loaded_footprint_m) != 2:
            raise ValueError(f'loaded_footprint_m는 (앞뒤, 좌우) 두 값: {self.loaded_footprint_m!r}')
        values['loaded_footprint_m[0]'], values['loaded_footprint_m[1]'] = self.loaded_footprint_m
        for name, value in values.items():
            if not (isinstance(value, (int, float)) and not isinstance(value, bool) and 0.0 < value < math.inf):
                raise ValueError(f'{name}는 0보다 큰 유한한 수: {value!r}')


def footprint_size(points: Sequence[tuple[float, float]]) -> tuple[float, float] | None:
    """네 점 직사각형 외곽의 (긴 변, 짧은 변) 길이(m). 네 점이 아니면 None.

    published_footprint는 costmap 전역 프레임(odom)으로 돌려진 점이라 x·y 범위가 아니라 변 길이로 잰다(회전과 무관).
    마주 보는 변 평균을 쓴다(직사각형이 아니어도 크기 비교에는 충분).
    """
    if len(points) != 4:
        return None

    edges = [math.hypot(points[(i + 1) % 4][0] - points[i][0], points[(i + 1) % 4][1] - points[i][1])
             for i in range(4)]
    a = (edges[0] + edges[2]) / 2.0
    b = (edges[1] + edges[3]) / 2.0
    return max(a, b), min(a, b)


class LaneCostmapGuard:
    """줄 위 직선 동작 앞 지우기·새 지도 기다림·든 외곽 확인(GraphDriver MotionPorts.before_straight 자리)."""

    def __init__(self, clear: Callable[[], str], now: Callable[[], float], clock: WaitClock,
                 loaded: Callable[[], bool | None], config: LaneCostmapConfig | None = None,
                 log: Callable[[str], None] = lambda _t: None, warn: Callable[[str], None] | None = None):
        """clear: 지우기 서비스를 불러 응답까지 기다림(성공 '', 실패 설명). now: costmap stamp와 같은 시계의 지금(초).

        clock: 기다림 한도 시계(시뮬이면 노드 시계 + 멈춤 검사). loaded: 파레트가 붙어 있는지(True·False, 모르면 None).
        """
        self._clear = clear
        self._now = now
        self._clock = clock
        self._loaded = loaded
        self._config = config or LaneCostmapConfig()
        self._log = log
        self._warn = warn if warn is not None else log
        self._cond = threading.Condition()
        self._costmap_stamps: list[float] = []       # 기다림 시작 뒤 받은 costmap stamp(기다리는 동안만 쌓음)
        self._collecting = False
        self._footprint: tuple[float, float] | None = None   # 마지막 published_footprint 크기
        self._footprint_stamp: float | None = None

    @property
    def config(self) -> LaneCostmapConfig:
        """설정(읽기 전용)."""
        return self._config

    # ── ROS 콜백(실행기 스레드, 기다리지 않음) ─────────────────────────
    def on_costmap(self, stamp: float) -> None:
        """costmap_raw 한 장의 header.stamp(초). 기다리는 중일 때만 적는다(쌓이지 않게)."""
        with self._cond:
            if self._collecting:
                self._costmap_stamps.append(stamp)
                self._cond.notify_all()

    def on_footprint(self, stamp: float, points: Sequence[tuple[float, float]]) -> None:
        """published_footprint 한 장(stamp 초, 점들 (x, y))."""
        size = footprint_size(points)
        with self._cond:
            self._footprint = size
            self._footprint_stamp = stamp
            self._cond.notify_all()

    # ── 직선 동작 앞(order 실행 스레드) ────────────────────────────────
    def before_straight(self, kind: str) -> Outcome:
        """kind 'drive'·'backup' 직전 준비. 실패는 든 외곽 확인 실패뿐(그 밖은 경고 뒤 성공)."""
        cfg = self._config
        if not cfg.enabled:
            return Outcome(True, '줄 지도 지우기 꺼짐')

        # 1) 든 채 후진이면 외곽 전환 확인(지우기보다 먼저: 지운 뒤 지도가 새 외곽으로 지워져야 함)
        costmaps = 1
        since = None
        if kind == 'backup':
            loaded = self._loaded()
            if loaded is None:
                self._event('loaded_unknown', f'{kind}: 붙음 상태 모름, 든 외곽 확인 없이 지우기만 함')
            elif loaded:
                since, why = self._wait_loaded_footprint()
                if since is None:
                    self._event('footprint_fail', f'{kind}: {why}')
                    return Outcome(False, f'든 채 후진 앞 외곽 확인 실패, 후진하지 않음: {why}')
                costmaps = 2

        # 2) 지우기 → 지운 뒤 지도(실패하면 한 번 더, 그래도 안 되면 경고만)
        for attempt in range(1, CLEAR_ATTEMPTS + 1):
            why = self._clear_and_wait(kind, costmaps, since)
            if not why:
                return Outcome(True, '줄 지도 지움')
            self._event('clear_fail', f'{kind} {attempt}/{CLEAR_ATTEMPTS}회: {why}')

        self._warn(f'줄 지도 지우기 {CLEAR_ATTEMPTS}회 모두 실패, 지우지 않은 지도로 {kind} 진행(보조 장치라 막지 않음)')
        return Outcome(True, '줄 지도 지우기 실패(경고 뒤 진행)')

    def _clear_and_wait(self, kind: str, count: int, since: float | None) -> str:
        """지우기 한 번 → 응답 뒤 stamp의 costmap count장. 성공 '', 실패 설명."""
        cfg = self._config
        with self._cond:
            self._costmap_stamps = []
            self._collecting = True
        try:
            # 지우기(서비스 응답까지). 기준 시각은 응답을 받은 뒤: 그보다 늦은 stamp는 지운 뒤 발행된 지도
            called = self._now()
            why = self._clear()
            if why:
                return f'지우기 서비스 실패: {why}'
            answered = self._now()
            after = answered if since is None else max(answered, since)
            self._log(f'줄 지도 지움({kind}): 호출 {called:.3f}, 응답 {answered:.3f}, 이후 costmap {count}장 기다림')

            # 지운 뒤 지도
            deadline = self._clock.deadline(cfg.costmap_timeout_s)
            with self._cond:
                while True:
                    fresh = [s for s in self._costmap_stamps if s > after]
                    if len(fresh) >= count:
                        self._log(f'줄 지도 새로 받음({kind}): stamp {", ".join(f"{s:.3f}" for s in fresh[:count])}')
                        return ''
                    status = deadline.status()
                    if status == STALLED:
                        return f'지운 뒤 costmap 기다리는 중 {stall_text(self._clock)}'
                    if status:
                        return (f'지운 뒤 costmap {count}장을 {cfg.costmap_timeout_s:g} s 안에 못 받음'
                                f'(받은 {len(fresh)}장)')
                    self._cond.wait(deadline.slice())
        finally:
            with self._cond:
                self._collecting = False
                self._costmap_stamps = []

    def _wait_loaded_footprint(self) -> tuple[float | None, str]:
        """published_footprint가 든 외곽 크기가 될 때까지. (그 stamp, '') 또는 (None, 실패 설명)."""
        cfg = self._config
        pad = 2.0 * cfg.footprint_padding_m          # 양쪽 변에 하나씩
        want = (max(cfg.loaded_footprint_m) + pad, min(cfg.loaded_footprint_m) + pad)
        deadline = self._clock.deadline(cfg.footprint_timeout_s)
        with self._cond:
            while True:
                size = self._footprint
                if size is not None and all(abs(a - b) <= cfg.footprint_tolerance_m for a, b in zip(size, want)):
                    self._log(f'든 외곽 확인: {size[0]:.3f} x {size[1]:.3f} m(stamp {self._footprint_stamp:.3f})')
                    return self._footprint_stamp, ''
                status = deadline.status()
                if status == STALLED:
                    return None, f'외곽 기다리는 중 {stall_text(self._clock)}'
                if status:
                    seen = '받은 외곽 없음' if size is None else f'마지막 외곽 {size[0]:.3f} x {size[1]:.3f} m'
                    return None, (f'{cfg.footprint_timeout_s:g} s 안에 외곽이 든 외곽 {want[0]:.2f} x {want[1]:.2f} m로 '
                                  f'안 바뀜({seen})')
                self._cond.wait(deadline.slice())

    def _event(self, name: str, text: str) -> None:
        """경고 로그 + 사건 줄(기록 도구가 `줄 지도 사건`으로 찾음)."""
        self._warn(f'줄 지도 사건 {name}: {text}')
