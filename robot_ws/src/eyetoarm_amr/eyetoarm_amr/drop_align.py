"""내려놓기 직전 방향 바로잡기(#850). ROS 없음, 연결부가 잴 함수와 spin을 넣는다.

왜: 셀 내려놓기 도킹(place_dock)은 거리(docking_threshold 0.02 m)만 보고 끝나고 방향 기준이 없다(opennav_docking
SimpleNonChargingDock). 그래서 마지막 방향은 제어기(k_phi)가 얼마나 수렴했는지에 따라 남는다(시뮬 3.8°·1.3°).
파레트는 들기 판에 고정 이음으로 붙어 있어(gz_attach, 실제 로봇은 들기 판 마찰) 내려놓을 때 파레트 방향 =
로봇 방향 + 집을 때 생긴 어긋남이 된다. 출하장(SHIP)은 칸 접근점에서 곧게 들어가므로(drive_on_heading) 앞선
줄 spin 한도(heading_tolerance_rad 2°)만큼 어긋날 수 있다.

하는 일: 내려놓기 바로 전(도킹·칸 들어가기 뒤, drop 전) 로봇이 멈춘 뒤 방향 차를 재고, 한도를 넘으면 그 차만큼
제자리 spin으로 되돌린다. 돈 뒤 다시 재서 설명에 남긴다. 기본은 한 번만 돈다(#854): 다시 돌면 잰 값 흔들림과
spin 넘침 안의 차를 쫓아 반대로 돌아 오락가락했다(Gazebo 12-15).

- 방향 차 = 로봇 방향 − 자리 방향(라디안, ±π로 감음). spin 각 = −방향 차.
- 잴 곳: 셀이면 레일 인식기(b_rail_dock_detector.py)가 낸 자리 자세의 방향(로봇 기준이라 AMCL 방향 오차가 없음)을
  먼저 쓰고, 없으면 멈춘 뒤 AMCL 방향과 자리 θ의 차. 출하장은 레일이 없어 AMCL만.
- 바로잡기는 내려놓기를 막지 않는다(전에는 바로잡지 않고 내렸으므로). 잴 수 없음·상한 넘음·spin 실패는 설명에 남기고
  그대로 내린다. 상한(max_correction_rad)을 넘는 차는 잰 값이 의심스러워 돌지 않는다.
- 들린 파레트 귀퉁이가 레일 쪽으로 더 나가지 않는다: 어긋난 각이 줄수록 귀퉁이 x가 줄어든다. spin이 넘쳐 반대쪽으로
  넘어가도 넘친 각(Gazebo 0.4~1.1°)이 처음 각보다 작으면 귀퉁이 x는 처음보다 작다.
"""
from __future__ import annotations

import math
import threading
from dataclasses import dataclass
from typing import Callable

from eyetoarm_amr.order_runner import Outcome
from eyetoarm_amr.route_graph import wrap_angle
from eyetoarm_amr.sim_wait import STALLED, WaitClock, stall_text

SOURCE_RAIL = '레일'
SOURCE_AMCL = 'AMCL'


@dataclass(frozen=True)
class AlignConfig:
    """방향 바로잡기 기준(#854에서 Gazebo 12-15 결과로 한도·횟수 조정)."""

    # 이 안이면 돌지 않음. 잰 값 흔들림(레일은 멈춰도 약 0.8° 간격으로 뜀, AMCL은 참과 최대 0.5° 차)보다 커야
    # 한다. 0.5°였을 때는 흔들림 안의 차를 쫓아 반대로 다시 돌았다(Gazebo 12-15, #854)
    tolerance_rad: float = math.radians(1.0)
    # 이보다 크면 잰 값이 의심스러워 돌지 않음(도킹 결과 실측 최대 4.4°, amr_nav2_params.yaml k_phi 주석)
    max_correction_rad: float = math.radians(5.0)
    # 최대 spin 횟수. 1이면 한 번 돌고 다시 재서 설명만 남김(#854: 작은 각 spin이 0.4~1.1° 더 돌아 두 번째 spin은
    # 부호를 바꿔 돌았음). 0이면 재기만 함
    tries: int = 1
    spin_time_allowance_s: float = 10.0

    def __post_init__(self):
        """0 이하·유한하지 않은 값, 한도 ≥ 상한, 음수 횟수 거부."""
        for name in ('tolerance_rad', 'max_correction_rad', 'spin_time_allowance_s'):
            value = getattr(self, name)
            if not (isinstance(value, (int, float)) and not isinstance(value, bool) and 0.0 < value < math.inf):
                raise ValueError(f'{name}는 0보다 큰 유한한 수: {value!r}')
        if self.tolerance_rad >= self.max_correction_rad:
            raise ValueError(f'tolerance_rad({self.tolerance_rad!r})는 max_correction_rad'
                             f'({self.max_correction_rad!r})보다 작아야 함')
        if not (isinstance(self.tries, int) and not isinstance(self.tries, bool) and self.tries >= 0):
            raise ValueError(f'tries는 0 이상 정수: {self.tries!r}')


@dataclass(frozen=True)
class Measurement:
    """한 번 잰 방향 차. error_rad가 None이면 못 잼(why에 이유)."""

    error_rad: float | None
    source: str = ''
    why: str = ''


Measure = Callable[[], Measurement]
Spin = Callable[[float, float], Outcome]


def _deg(angle: float) -> str:
    """라디안 → 부호 붙은 도 문자열."""
    return f'{math.degrees(angle):+.1f}°'


def align_heading(measure: Measure, spin: Spin, config: AlignConfig) -> str:
    """재고 → 한도 밖이면 spin → 다시 잰다. 끝난 설명을 돌려준다(늘 내려놓기를 이어 가는 쪽, 실패도 설명으로)."""
    spins = 0
    first: float | None = None
    while True:
        # 1) 잼(예외도 못 잼)
        try:
            got = measure()
        except Exception as exc:
            got = Measurement(None, why=f'예외 {type(exc).__name__}: {exc}')
        done = f', spin {spins}회' if spins else ''
        if got.error_rad is None or not math.isfinite(got.error_rad):
            return f'방향 바로잡기: 방향 차를 못 잼{done}, 그대로 내림({got.why or got.error_rad!r})'
        error = wrap_angle(got.error_rad)
        if first is None:
            first = error

        # 2) 한도 안이면 끝
        if abs(error) <= config.tolerance_rad:
            if spins == 0:
                return f'방향 바로잡기: 방향 차 {_deg(error)}({got.source}) 한도 안, 돌지 않음'
            return f'방향 바로잡기: {_deg(first)} → {_deg(error)}({got.source}){done}'

        # 3) 횟수를 다 썼거나 상한을 넘으면 돌지 않고 내림
        if spins >= config.tries:
            return (f'방향 바로잡기: spin {spins}회 뒤에도 방향 차 {_deg(error)}({got.source})가 한도 '
                    f'{math.degrees(config.tolerance_rad):.1f}° 밖, 그대로 내림')
        if abs(error) > config.max_correction_rad:
            return (f'방향 바로잡기: 방향 차 {_deg(error)}({got.source})가 상한 '
                    f'{math.degrees(config.max_correction_rad):.1f}°를 넘어 잰 값을 믿지 않음{done}, 돌지 않고 내림')

        # 4) 그 차만큼 되돌림(실패·예외면 더 돌지 않고 내림)
        try:
            outcome = spin(-error, config.spin_time_allowance_s)
        except Exception as exc:
            outcome = Outcome(False, f'예외 {type(exc).__name__}: {exc}')
        spins += 1
        if not outcome.ok:
            return (f'방향 바로잡기: 방향 차 {_deg(error)}({got.source})에서 spin {spins}회째 실패, '
                    f'그대로 내림: {outcome.detail}')


def make_measure(target_theta: float,
                 settled_pose: Callable[[], tuple[tuple[float, float, float] | None, str]],
                 rail_yaw: Callable[[], tuple[float | None, str]] | None = None) -> Measure:
    """잴 함수를 만든다: 멈춤·새 AMCL 위치를 기다린 뒤 레일 방향(있으면) → 없으면 AMCL 방향 − 자리 θ.

    rail_yaw: 멈춘 뒤 새로 온 레일 인식 자리 방향(로봇 기준, 라디안). 자리 방향 − 로봇 방향이므로 방향 차 = −그 값.
    """
    def measure() -> Measurement:
        """한 번 잰다."""
        # 1) 멈춤 + 멈춘 뒤 AMCL 위치(레일을 쓰더라도 로봇이 멈춘 뒤에 재야 함)
        pose, why = settled_pose()
        if pose is None:
            return Measurement(None, why=f'멈춘 뒤 위치를 못 얻음: {why}')

        # 2) 레일 인식(셀만): 멈춘 뒤 새로 온 값
        rail_why = ''
        if rail_yaw is not None:
            yaw, rail_why = rail_yaw()
            if yaw is not None and math.isfinite(yaw):
                return Measurement(wrap_angle(-yaw), SOURCE_RAIL)

        # 3) AMCL 방향
        note = f'AMCL, 레일 없음: {rail_why}' if rail_why else SOURCE_AMCL
        return Measurement(wrap_angle(pose[2] - target_theta), note)

    return measure


class RailHeading:
    """레일 인식기가 낸 자리 자세(detected_dock_pose)의 방향을 받아 두고, 정한 시각 뒤에 온 값을 기다려 준다.

    시각은 메시지 stamp(ROS 시각, 시뮬이면 시뮬 초). 기다림 상한은 WaitClock(시뮬이면 시계 멈춤 검사, #710).
    """

    def __init__(self, ros_now: Callable[[], float], clock: WaitClock, wait_s: float):
        """ros_now: 지금 ROS 시각(초, stamp와 같은 시계). wait_s: 새 값을 기다리는 상한(clock 초)."""
        if not (isinstance(wait_s, (int, float)) and not isinstance(wait_s, bool) and 0.0 < wait_s < math.inf):
            raise ValueError(f'wait_s는 0보다 큰 유한한 수: {wait_s!r}')
        self._ros_now = ros_now
        self._clock = clock
        self._wait_s = float(wait_s)
        self._cond = threading.Condition()
        self._stamp: float | None = None
        self._yaw: float | None = None

    def on_detection(self, stamp_s: float, yaw: float, frame_id: str) -> None:
        """detected_dock_pose 콜백에서 부른다. 로봇 기준 frame(lidar_link·base_link, 방향이 같음)만 받는다."""
        if frame_id not in ('lidar_link', 'base_link') or not math.isfinite(yaw):
            return
        with self._cond:
            self._stamp, self._yaw = stamp_s, yaw
            self._cond.notify_all()

    def latest_after_now(self) -> tuple[float | None, str]:
        """지금(ROS 시각) 뒤의 stamp로 온 방향을 상한까지 기다린다. 못 받으면 (None, 이유)."""
        since = self._ros_now()
        deadline = self._clock.deadline(self._wait_s)
        with self._cond:
            while self._stamp is None or self._stamp < since:
                why = deadline.status()
                if why == STALLED:
                    return None, f'레일 인식 기다리는 중 {stall_text(self._clock)}'
                if why:
                    return None, f'{self._wait_s:.1f} s 안에 새 레일 인식 없음'
                self._cond.wait(deadline.slice())
            return self._yaw, ''


def make_align(config: AlignConfig, cell_heading: dict[str, float],
               slot_heading: Callable[[str], float | None],
               settled_pose: Callable[[], tuple[tuple[float, float, float] | None, str]], spin: Spin,
               rail_yaw: Callable[[], tuple[float | None, str]] | None = None,
               log: Callable[[str], None] = lambda _text: None) -> Callable[[str], str]:
    """DockPorts.align을 만든다: nodeId → 설명.

    cell_heading: 셀 내려놓기 도킹 자리 nodeId → 자리 θ(레일 인식을 먼저 씀).
    slot_heading: 칸까지 들어가는 자리 nodeId → 들어가는 방향(아니면 None, AMCL만 씀).
    둘 다 아닌 자리는 바로잡지 않는다('').
    """
    def align(node_id: str) -> str:
        """그 자리의 방향을 바로잡고 설명을 돌려준다."""
        if node_id in cell_heading:
            target, rail = cell_heading[node_id], rail_yaw
        else:
            target, rail = slot_heading(node_id), None
            if target is None:
                return ''
        note = align_heading(make_measure(target, settled_pose, rail), spin, config)
        log(f'{node_id} {note}')
        return note

    return align
