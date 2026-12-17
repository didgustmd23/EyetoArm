"""이동 로봇 배터리 잔량 계산. ROS에 의존하지 않는다(단위시험 대상).

출처: tandem_stow_ws `src/ts_power/ts_power/battery_model.py`·`battery_sim.py`의 방식(읽기만 함).
원 출처는 AMR 강의 참조 코드 `amr_mission`(Apache-2.0). 히스테리시스 저전력 판정, 충전소 반경 안에 멈췄을 때만
충전(A 로봇 실행 상세설계 §7).

소모는 3항 모델(A 결정 2026-12-16, A 상세설계 §7):
    에너지(J) = idle_power_w × 전체 초 + move_power_w × 주행 중 초
              + drive_energy_j_per_m × (적재면 loaded_factor) × (주행 m + 회전 바퀴 m)
    회전 바퀴 m = |회전각 rad| × wheel_separation_m / 2
    감소(%)    = 100 × 에너지 ÷ (3600 × capacity_wh) × time_scale
    충전(%/s)  = 100 × charge_c_rate ÷ 3600 × time_scale
식의 꼴은 Pioneer 3-DX 실측식(Mei 외, IEEE T-RO 2006 §IV-C)과 같다. time_scale(k)은 시뮬레이션 시간 압축 배율로
소모와 충전에 함께 곱한다(실물은 1). 배정 전 예측(battery_check)도 같은 EnergyModel을 쓴다.

충전소 거리는 지도 위치(amcl, map)로 잰다(A 결정 2026-12-03 「가」, #562). odom은 로봇 시작 자세가 원점이라
map 좌표의 충전소와 맞지 않는다. 주행 거리·회전각·속도(소모 계산, 움직임 판정)는 odom 그대로.
"""
from __future__ import annotations

import json
import math
import threading
from dataclasses import dataclass

CHARGER_POSE_SOURCES = ('amcl', 'odom')   # 충전소 거리에 쓰는 위치: amcl(map, 기본) | odom(예전 동작, 시뮬 단독 시험용)
TELEPORT_STEP_M = 1.0     # 한 번에 이보다 크게 움직이면 순간 이동으로 보고 거리에서 뺀다(ts_power와 같음)
TELEPORT_YAW_RAD = 1.0    # 오도메트리 한 개 사이 방향이 이보다 크게 바뀌면 순간 이동으로 보고 회전각에서 뺀다
                          # (가안: 50 Hz에서 50 rad/s, 10 Hz에서도 10 rad/s라 실제 회전으로는 나올 수 없음)
SECONDS_PER_HOUR = 3600.0


def clamp(value: float, low: float = 0.0, high: float = 100.0) -> float:
    """value를 [low, high]로 자른다."""
    return max(low, min(high, value))


def wrap_angle(angle: float) -> float:
    """각도를 [-π, π)로 감는다."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class EnergyModel:
    """3항 소모·충전 식의 매개변수(실제 단위). 모의 배터리와 배정 전 예측이 함께 쓴다."""

    capacity_wh: float = 100.0             # 용량 Wh
    idle_power_w: float = 10.0             # 늘 켜진 장치 W(주행 중에도 붙음)
    move_power_w: float = 0.3              # 주행 중에만 더하는 W
    drive_energy_j_per_m: float = 7.4      # 빈 로봇 1 m 주행 J
    loaded_factor: float = 1.2             # 파레트를 들었을 때 거리 항 배수
    wheel_separation_m: float = 0.24       # 바퀴 간격 m(제자리 회전 바퀴 거리 = |각| × 간격 / 2)
    charge_c_rate: float = 0.5             # 충전 C율(시간당 용량 몫)
    time_scale: float = 10.0               # 시뮬레이션 시간 압축 배율 k(소모·충전 모두). 실물은 1

    def __post_init__(self):
        """모두 유한, 용량·배율은 0보다 큼, 나머지는 0 이상."""
        for name in ENERGY_FIELDS:
            value = getattr(self, name)
            if not math.isfinite(value):
                raise ValueError(f'{name}은 유한한 수: {value}')
            if name in ('capacity_wh', 'time_scale'):
                if value <= 0.0:
                    raise ValueError(f'{name}은 0보다 커야 함: {value}')
            elif value < 0.0:
                raise ValueError(f'{name}은 0 이상: {value}')

    def turn_m(self, turn_rad: float) -> float:
        """제자리 회전 turn_rad(부호 무관)의 바퀴 거리 m."""
        return abs(turn_rad) * self.wheel_separation_m / 2.0

    def energy_j(self, seconds: float, moving_s: float, distance_m: float, turn_rad: float, loaded: bool) -> float:
        """seconds 동안(그 가운데 moving_s 주행) distance_m 주행·turn_rad 회전에 드는 에너지(J)."""
        if min(seconds, moving_s, distance_m) < 0.0:
            raise ValueError('seconds·moving_s·distance_m은 0 이상')
        factor = self.loaded_factor if loaded else 1.0
        return (self.idle_power_w * seconds
                + self.move_power_w * moving_s
                + self.drive_energy_j_per_m * factor * (distance_m + self.turn_m(turn_rad)))

    def percent_of(self, energy_j: float) -> float:
        """에너지(J) → 잔량 감소(%), 압축 배율 k 포함."""
        return 100.0 * energy_j / (SECONDS_PER_HOUR * self.capacity_wh) * self.time_scale

    def drain_percent(self, seconds: float, moving_s: float, distance_m: float, turn_rad: float,
                      loaded: bool) -> float:
        """3항 식의 잔량 감소(%)."""
        return self.percent_of(self.energy_j(seconds, moving_s, distance_m, turn_rad, loaded))

    @property
    def charge_percent_per_s(self) -> float:
        """충전 속도 %/s, 압축 배율 k 포함."""
        return 100.0 * self.charge_c_rate / SECONDS_PER_HOUR * self.time_scale


ENERGY_FIELDS = tuple(EnergyModel.__dataclass_fields__)


def drain(percent: float, model: EnergyModel, dt_s: float, moving_s: float, distance_m: float,
          turn_rad: float, loaded: bool) -> float:
    """dt_s 동안(그 가운데 moving_s 주행) distance_m 주행·turn_rad 회전으로 줄어든 잔량(%)."""
    if dt_s < 0 or moving_s < 0 or distance_m < 0:
        raise ValueError('dt_s·moving_s·distance_m은 0 이상')
    return clamp(percent - model.drain_percent(dt_s, moving_s, distance_m, turn_rad, loaded))


def charge(percent: float, model: EnergyModel, dt_s: float) -> float:
    """충전 중 dt_s 동안 늘어난 잔량(%)."""
    if dt_s < 0:
        raise ValueError('dt_s는 0 이상')
    return clamp(percent + model.charge_percent_per_s * dt_s)


def yaw_of(x: float, y: float, z: float, w: float) -> float:
    """사원수 → 지도 평면 방향(rad)."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def loaded_from_load_state(text: str) -> bool | None:
    """`lift/load_state` JSON(lift_sequence.load_state_json) → 들고 있는지. attached가 참·거짓이 아니거나 해석 실패면 None."""
    try:
        attached = json.loads(text).get('attached')
    except (ValueError, AttributeError):
        return None
    return attached if isinstance(attached, bool) else None


def next_low_state(percent: float, was_low: bool, low_threshold: float, recover_threshold: float) -> bool:
    """히스테리시스 저전력 판정: low 미만이면 낮음, recover 이상이어야 풀림, 사이에서는 이전 값."""
    if recover_threshold < low_threshold:
        raise ValueError('recover_threshold는 low_threshold 이상')
    if was_low:
        return percent < recover_threshold
    return percent < low_threshold


@dataclass(frozen=True)
class BatteryConfig:
    """배터리 값. 소모·충전 매개변수는 EnergyModel과 같은 이름·기본값(A 결정 2026-12-16), 나머지는 ts_power 참고값(§7 표)."""

    initial_percent: float = 100.0
    capacity_wh: float = EnergyModel.capacity_wh
    idle_power_w: float = EnergyModel.idle_power_w
    move_power_w: float = EnergyModel.move_power_w
    drive_energy_j_per_m: float = EnergyModel.drive_energy_j_per_m
    loaded_factor: float = EnergyModel.loaded_factor
    wheel_separation_m: float = EnergyModel.wheel_separation_m
    charge_c_rate: float = EnergyModel.charge_c_rate
    time_scale: float = EnergyModel.time_scale
    low_threshold: float = 30.0            # 미정(참고값) %
    recover_threshold: float = 60.0        # 미정(참고값) %
    charger_x: float = 0.0                 # 자리표시(좌표계는 charger_pose_source). 실행 설정 amr_nodes.yaml은 map 기준
    charger_y: float = 0.0                 # D layout.yaml v0 CHARGER_1 (−7.425, 5.50)
    charger_radius: float = 0.8            # 미정(참고값) m, 0이면 자리 확인 안 함
    stopped_speed_mps: float = 0.03        # 미정(참고값) m/s
    charger_pose_source: str = 'amcl'      # 충전소 거리 위치: amcl(map) | odom(#562)

    def __post_init__(self):
        """비유한·음수 값과 뒤바뀐 기준을 막는다(소모·충전 매개변수 검사는 EnergyModel)."""
        _ = self.energy                               # 만들면서 소모·충전 매개변수를 검사
        for name in ('charger_radius', 'stopped_speed_mps'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value >= 0):
                raise ValueError(f'{name}은 0 이상 유한한 수: {value}')
        if self.recover_threshold < self.low_threshold:
            raise ValueError('recover_threshold는 low_threshold 이상')
        if not 0.0 <= self.initial_percent <= 100.0:
            raise ValueError('initial_percent는 0~100')
        if self.charger_pose_source not in CHARGER_POSE_SOURCES:
            raise ValueError(f'charger_pose_source는 {CHARGER_POSE_SOURCES} 가운데 하나: {self.charger_pose_source!r}')

    @property
    def energy(self) -> EnergyModel:
        """소모·충전 식(같은 이름의 값으로 만든다)."""
        return EnergyModel(**{name: getattr(self, name) for name in ENERGY_FIELDS})


@dataclass(frozen=True)
class BatterySnapshot:
    """발행할 값."""

    percent: float
    charging: bool
    low: bool


class BatteryTracker:
    """잔량·충전·저전력 상태. 오도메트리와 시간 간격을 받아 갱신한다(스레드 안전)."""

    def __init__(self, cfg: BatteryConfig):
        """cfg 값으로 시작한다."""
        self._cfg = cfg
        self._model = cfg.energy
        self._percent = cfg.initial_percent
        self._charging = False
        self._low = next_low_state(self._percent, False, cfg.low_threshold, cfg.recover_threshold)
        self._pending_m = 0.0
        self._pending_rad = 0.0                              # 지난 step 뒤 쌓인 회전각(절댓값 합)
        self._last_xy: tuple[float, float] | None = None
        self._last_yaw: float | None = None
        self._loaded = False                                 # 파레트를 들고 있는지(set_loaded)
        self._odom_xy: tuple[float, float] | None = None
        self._map_xy: tuple[float, float] | None = None      # amcl 지도 위치(받기 전 None)
        self._speed = 0.0
        self._lock = threading.Lock()

    def on_odom(self, x: float, y: float, speed_mps: float, yaw: float | None = None) -> None:
        """오도메트리 한 개: 주행 거리·회전각을 쌓고 위치·속도를 기억한다.

        yaw(rad)가 None이면 회전각을 쌓지 않는다. 순간 이동(거리 TELEPORT_STEP_M 이상 또는 방향 TELEPORT_YAW_RAD 초과)은
        그 한 개를 거리·회전각 모두에서 뺀다.
        """
        with self._lock:
            # 1) 이번 한 개의 이동 거리와 방향 변화(감김 처리)
            step = 0.0 if self._last_xy is None else math.hypot(x - self._last_xy[0], y - self._last_xy[1])
            turn = 0.0
            if yaw is not None and self._last_yaw is not None:
                turn = abs(wrap_angle(yaw - self._last_yaw))

            # 2) 순간 이동이 아니면 쌓는다
            if step < TELEPORT_STEP_M and turn <= TELEPORT_YAW_RAD:
                self._pending_m += step
                self._pending_rad += turn

            self._last_xy = (x, y)
            if yaw is not None:
                self._last_yaw = yaw
            self._odom_xy = (x, y)
            self._speed = abs(speed_mps)

    def set_loaded(self, loaded: bool) -> None:
        """파레트를 들고 있는지(들기 노드 붙음 상태). 들고 있으면 거리·회전 항에 loaded_factor를 곱한다."""
        with self._lock:
            self._loaded = bool(loaded)

    def on_map_pose(self, x: float, y: float) -> None:
        """지도 위치(amcl_pose, map) 한 개: 충전소 거리에 쓴다(charger_pose_source amcl)."""
        with self._lock:
            self._map_xy = (x, y)

    def _cannot_charge(self) -> str:
        """지금 충전할 수 없는 이유(할 수 있으면 ''). 잠금 쥔 채 부른다."""
        if self._speed > self._cfg.stopped_speed_mps:
            return f'로봇이 움직이고 있음({self._speed:.3f} m/s)'
        if self._cfg.charger_radius <= 0.0:
            return ''
        if self._cfg.charger_pose_source == 'amcl':
            xy = self._map_xy
            if xy is None:
                return '지도 위치 모름(amcl_pose 못 받음), 충전소 안인지 알 수 없음'
        else:
            xy = self._odom_xy
            if xy is None:
                return '위치를 몰라 충전소 안인지 알 수 없음'
        away = math.hypot(xy[0] - self._cfg.charger_x, xy[1] - self._cfg.charger_y)
        if away > self._cfg.charger_radius:
            return f'충전소에서 {away:.2f} m(허용 {self._cfg.charger_radius:.2f} m)'
        return ''

    def start_charging(self) -> tuple[bool, str]:
        """충전 시작 요청. (받음, 이유)."""
        with self._lock:
            if self._charging:
                return True, '이미 충전 중'
            why = self._cannot_charge()
            if why:
                return False, why
            self._charging = True
            return True, '충전 시작'

    def stop_charging(self) -> tuple[bool, str]:
        """충전 멈춤 요청(충전 중이 아니어도 성공, VDA stopCharging은 멱등)."""
        with self._lock:
            was = self._charging
            self._charging = False
        return True, '충전 멈춤' if was else '충전 중 아님'

    def step(self, dt_s: float) -> BatterySnapshot:
        """dt_s만큼 시간을 흘려 잔량을 갱신한다. dt_s ≤ 0이면 값만 돌려준다(시뮬 시계 멈춤)."""
        cfg = self._cfg
        with self._lock:
            if dt_s > 0.0:
                # 1) 충전 중인데 자리를 떴으면 충전을 끊는다
                if self._charging and self._cannot_charge():
                    self._charging = False

                # 2) 충전 또는 소모. 주행 중 초는 지금 속도로 판단(stopped_speed_mps 초과면 dt_s 전부 주행)
                if self._charging:
                    self._percent = charge(self._percent, self._model, dt_s)
                    if self._percent >= 100.0:       # 가득 차면 충전을 멈춤(과충전 보호는 로봇 책임, VDA)
                        self._charging = False
                else:
                    moving_s = dt_s if self._speed > cfg.stopped_speed_mps else 0.0
                    self._percent = drain(self._percent, self._model, dt_s, moving_s, self._pending_m,
                                          self._pending_rad, self._loaded)
                self._pending_m = 0.0
                self._pending_rad = 0.0

                # 3) 저전력 판정
                self._low = next_low_state(self._percent, self._low, cfg.low_threshold, cfg.recover_threshold)
            return BatterySnapshot(self._percent, self._charging, self._low)
