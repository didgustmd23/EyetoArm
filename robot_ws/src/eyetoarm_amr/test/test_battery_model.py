"""배터리 소모·충전·저전력 판정 시험(시간은 step(dt)로 가짜). 소모는 3항 모델(A 결정 2026-12-16)."""
import math

import pytest

from eyetoarm_amr.battery_model import (BatteryConfig, BatteryTracker, EnergyModel, charge, drain,
                                        loaded_from_load_state, next_low_state, wrap_angle)

K1 = EnergyModel(time_scale=1.0)       # 실제 시간(압축 없음) 기본값
IDLE_K1 = 0.002778                     # %/s = 100 × 10 W ÷ (3600 × 100 Wh)
DIST_K1 = 0.002056                     # %/m = 100 × 7.4 J/m ÷ (3600 × 100 Wh)
CHARGE_K1 = 0.01389                    # %/s = 100 × 0.5 C ÷ 3600
MOVE_K1 = 100 * 0.3 / 360000           # %/s 주행 중 추가


def quiet(**kwargs) -> BatteryConfig:
    """k = 1, 충전소 자리 확인 없음, 대기 0 W(다른 항만 보려고)에 kwargs를 덮은 설정."""
    values = dict(initial_percent=50.0, time_scale=1.0, charger_radius=0.0, idle_power_w=0.0)
    values.update(kwargs)
    return BatteryConfig(**values)


def test_example_rates_at_k1():
    """k = 1 예시 숫자: 대기 0.002778 %/s, 거리 0.002056 %/m, 충전 0.01389 %/s(설계 후보 4절)."""
    assert K1.drain_percent(1.0, 0.0, 0.0, 0.0, False) == pytest.approx(IDLE_K1, abs=5e-7)
    assert K1.drain_percent(0.0, 0.0, 1.0, 0.0, False) == pytest.approx(DIST_K1, abs=5e-7)
    assert K1.charge_percent_per_s == pytest.approx(CHARGE_K1, abs=5e-6)


def test_idle_only():
    """멈춰 있으면 대기 항만 준다(주행 중 항·거리 항 없음)."""
    b = BatteryTracker(BatteryConfig(initial_percent=50.0, time_scale=1.0, charger_radius=0.0))
    assert b.step(100.0).percent == pytest.approx(50.0 - 100 * IDLE_K1, abs=1e-4)


def test_move_time_term_only_while_moving():
    """속도가 stopped_speed_mps를 넘으면 그 시간에 move_power_w가 붙고, 아래면 붙지 않는다."""
    b = BatteryTracker(quiet())
    b.on_odom(0.0, 0.0, 0.3)                   # 자리는 그대로, 속도만 주행 중
    assert b.step(100.0).percent == pytest.approx(50.0 - 100 * MOVE_K1)

    b.on_odom(0.0, 0.0, 0.02)                  # 0.03 m/s 이하: 멈춤
    assert b.step(100.0).percent == pytest.approx(50.0 - 100 * MOVE_K1)


def test_distance_term():
    """주행 거리에 비례해 준다(빈 로봇 0.002056 %/m)."""
    assert drain(50.0, K1, 0.0, 0.0, 10.0, 0.0, False) == pytest.approx(50.0 - 10 * DIST_K1, abs=1e-5)


def test_loaded_factor_on_distance():
    """파레트를 들면 거리 항이 loaded_factor(1.2)배."""
    b = BatteryTracker(quiet())
    b.set_loaded(True)
    b.on_odom(0.0, 0.0, 0.0)
    b.on_odom(0.5, 0.0, 0.0)
    assert b.step(1.0).percent == pytest.approx(50.0 - 0.5 * 1.2 * 7.4 / 3600)

    b.set_loaded(False)
    b.on_odom(1.0, 0.0, 0.0)
    assert b.step(1.0).percent == pytest.approx(50.0 - 0.5 * 1.2 * 7.4 / 3600 - 0.5 * 7.4 / 3600)


def test_rotation_90_degrees():
    """제자리 90° 회전 = 바퀴 거리 π/2 × 0.24 / 2 ≈ 0.188 m 주행과 같은 소모."""
    b = BatteryTracker(quiet())
    for yaw in (0.0, 0.5, 1.0, math.pi / 2):   # 한 번에 1 rad 이하로 나눠 돈다
        b.on_odom(0.0, 0.0, 0.0, yaw)
    wheel_m = math.pi / 2 * 0.24 / 2
    assert wheel_m == pytest.approx(0.1885, abs=1e-4)
    assert b.step(1.0).percent == pytest.approx(50.0 - wheel_m * 7.4 / 3600)


def test_rotation_wraps_at_pi():
    """방향이 +π 근처에서 −π 근처로 넘어가면 짧은 쪽(0.08 rad)만 센다."""
    b = BatteryTracker(quiet())
    b.on_odom(0.0, 0.0, 0.0, 3.10)
    b.on_odom(0.0, 0.0, 0.0, -3.10)
    turn = 2 * math.pi - 6.20
    assert b.step(1.0).percent == pytest.approx(50.0 - turn * 0.12 * 7.4 / 3600)
    assert wrap_angle(3 * math.pi / 2) == pytest.approx(-math.pi / 2)


def test_rotation_teleport_ignored():
    """한 번에 1 rad 넘게 바뀐 방향은 순간 이동으로 보고 세지 않는다(거리 순간 이동도 마찬가지)."""
    b = BatteryTracker(quiet())
    b.on_odom(0.0, 0.0, 0.0, 0.0)
    b.on_odom(0.0, 0.0, 0.0, 2.0)
    b.on_odom(5.0, 0.0, 0.0, 2.0)
    assert b.step(1.0).percent == 50.0


def test_odom_without_yaw_counts_no_rotation():
    """yaw를 주지 않은 오도메트리는 회전각을 쌓지 않는다."""
    b = BatteryTracker(quiet())
    b.on_odom(0.0, 0.0, 0.0)
    b.on_odom(0.0, 0.0, 0.0)
    assert b.step(1.0).percent == 50.0


def test_time_scale_multiplies_drain():
    """k = 10이면 모든 소모 항이 k = 1의 10배."""
    k10 = EnergyModel(time_scale=10.0)
    args = (60.0, 20.0, 5.0, 1.0, True)
    assert k10.drain_percent(*args) == pytest.approx(10 * K1.drain_percent(*args))


def test_time_scale_multiplies_charge():
    """k = 10이면 충전 속도도 10배(0.1389 %/s)."""
    assert EnergyModel(time_scale=10.0).charge_percent_per_s == pytest.approx(10 * CHARGE_K1, abs=5e-5)
    assert charge(50.0, EnergyModel(time_scale=10.0), 100.0) == pytest.approx(50.0 + 100 * 10 * CHARGE_K1, abs=5e-3)


def test_drain_and_charge_clamped():
    """0~100 밖으로 나가지 않는다."""
    assert drain(0.0001, K1, 100.0, 0.0, 0.0, 0.0, False) == 0.0
    assert charge(99.99, K1, 10.0) == 100.0


def test_negative_inputs_rejected():
    """음수 시간·주행 초·거리는 오류."""
    with pytest.raises(ValueError):
        drain(50.0, K1, -1.0, 0.0, 0.0, 0.0, False)
    with pytest.raises(ValueError):
        drain(50.0, K1, 1.0, 0.0, -1.0, 0.0, False)
    with pytest.raises(ValueError):
        charge(50.0, K1, -1.0)


def test_low_hysteresis():
    """30 % 미만이면 낮음, 60 % 이상이어야 풀리고 그 사이는 이전 값."""
    assert next_low_state(29.9, False, 30, 60) is True
    assert next_low_state(45.0, True, 30, 60) is True
    assert next_low_state(45.0, False, 30, 60) is False
    assert next_low_state(60.0, True, 30, 60) is False


def test_config_rejects_bad_values():
    """음수·비유한 소모 값, 0 용량·0 배율, 뒤바뀐 기준, 범위 밖 초기값을 막는다."""
    for bad in (dict(move_power_w=-1.0), dict(idle_power_w=float('nan')), dict(drive_energy_j_per_m=float('inf')),
                dict(capacity_wh=0.0), dict(time_scale=0.0), dict(loaded_factor=-0.1), dict(stopped_speed_mps=-1.0)):
        with pytest.raises(ValueError):
            BatteryConfig(**bad)
    with pytest.raises(ValueError):
        BatteryConfig(low_threshold=70, recover_threshold=60)
    with pytest.raises(ValueError):
        BatteryConfig(initial_percent=120)


def test_config_energy_matches_fields():
    """BatteryConfig.energy는 같은 이름 값으로 만든 EnergyModel이고, 기본값은 결정값(100 Wh, 10 W, k 10)이다."""
    cfg = BatteryConfig(capacity_wh=50.0, time_scale=2.0)
    assert cfg.energy == EnergyModel(capacity_wh=50.0, time_scale=2.0)
    assert BatteryConfig().energy == EnergyModel()
    assert (EnergyModel().capacity_wh, EnergyModel().idle_power_w, EnergyModel().time_scale) == (100.0, 10.0, 10.0)


def test_load_state_parsing():
    """lift/load_state JSON의 attached 참·거짓만 적재 여부로, null·깨진 값은 None(모름)."""
    assert loaded_from_load_state('{"attached": true, "pallet_id": "P1", "lifted": true}') is True
    assert loaded_from_load_state('{"attached": false, "pallet_id": null, "lifted": false}') is False
    assert loaded_from_load_state('{"attached": null, "pallet_id": "P1", "lifted": false}') is None
    assert loaded_from_load_state('not json') is None
    assert loaded_from_load_state('[1, 2]') is None


def test_tracker_drains_with_odom_distance():
    """오도메트리 거리만큼 소모하고, 1 m 넘는 순간 이동은 세지 않는다."""
    b = BatteryTracker(quiet())
    b.on_odom(0.0, 0.0, 0.0)
    b.on_odom(0.5, 0.0, 0.0)
    b.on_odom(5.5, 0.0, 0.0)       # 순간 이동
    assert b.step(1.0).percent == pytest.approx(50.0 - 0.5 * 7.4 / 3600)


def test_zero_dt_does_not_change():
    """시뮬 시계가 멈춰 dt ≤ 0이면 잔량이 그대로다."""
    b = BatteryTracker(BatteryConfig(initial_percent=50.0))
    assert b.step(0.0).percent == 50.0


def test_charge_only_inside_charger_radius_and_stopped():
    """odom 방식(예전 동작): 충전소 반경 밖·움직이는 중·위치 모름이면 충전을 거절한다."""
    b = BatteryTracker(BatteryConfig(charger_x=1.0, charger_y=0.0, charger_radius=0.8, charger_pose_source='odom'))
    assert b.start_charging()[0] is False                  # 위치 모름

    b.on_odom(3.0, 0.0, 0.0)
    ok, why = b.start_charging()
    assert ok is False and '충전소' in why                  # 반경 밖

    b.on_odom(1.2, 0.0, 0.5)
    assert b.start_charging()[0] is False                  # 움직임

    b.on_odom(1.2, 0.0, 0.0)
    assert b.start_charging() == (True, '충전 시작')


def test_charging_raises_and_stops_when_full():
    """충전 중 2 %/s(충전 C율 72, k 1)로 오르고 100 %에서 충전이 멈춘다."""
    b = BatteryTracker(BatteryConfig(initial_percent=95.0, charger_radius=0.0, charge_c_rate=72.0, time_scale=1.0))
    b.start_charging()
    assert b.step(1.0).percent == pytest.approx(97.0)
    snap = b.step(5.0)
    assert snap.percent == 100.0 and snap.charging is False


def test_charging_interrupted_when_robot_moves():
    """충전 중 로봇이 움직이면 충전이 끊기고 소모로 돌아간다."""
    b = BatteryTracker(BatteryConfig(initial_percent=50.0, charger_radius=0.0))
    b.start_charging()
    b.on_odom(0.0, 0.0, 0.3)
    snap = b.step(1.0)
    assert snap.charging is False and snap.percent < 50.0


def test_stop_charging_idempotent():
    """stopCharging은 충전 중이 아니어도 성공한다."""
    b = BatteryTracker(BatteryConfig())
    assert b.stop_charging() == (True, '충전 중 아님')


def test_tracker_low_state_over_time():
    """잔량이 기준 아래로 내려가면 low, 충전으로 회복 기준을 넘으면 풀린다."""
    # 용량 1 Wh·k 1에서 대기 36 W = 1 %/s, 충전 72 C = 2 %/s
    b = BatteryTracker(BatteryConfig(initial_percent=31.0, capacity_wh=1.0, idle_power_w=36.0, charge_c_rate=72.0,
                                     time_scale=1.0, charger_radius=0.0))
    assert b.step(2.0).low is True                          # 29 %
    b.start_charging()
    assert b.step(10.0).low is True                         # 49 %: 사이 → 그대로
    assert b.step(6.0).low is False                         # 61 %


def charger_at_map(**kwargs):
    """map 기준 충전소 (−7.425, 5.50)·반경 0.8 m, amcl 방식(기본)."""
    return BatteryTracker(BatteryConfig(charger_x=-7.425, charger_y=5.50, charger_radius=0.8, **kwargs))


def test_amcl_default_source():
    """충전소 거리 기준의 기본값은 amcl(지도 위치, #562)."""
    assert BatteryConfig().charger_pose_source == 'amcl'


def test_amcl_inside_radius_allows_charge():
    """amcl 위치가 충전소 0.8 m 안이고 멈춰 있으면 충전 허용(odom 위치는 보지 않음)."""
    b = charger_at_map()
    b.on_odom(-4.45, 3.85, 0.0)            # odom 원점 = 시작 자세라 충전소와 다른 값
    b.on_map_pose(-7.40, 5.20)
    assert b.start_charging() == (True, '충전 시작')


def test_amcl_outside_radius_refuses_even_if_odom_inside():
    """amcl 위치가 반경 밖이면 거부(odom 값이 충전소 좌표와 같아도)."""
    b = charger_at_map()
    b.on_odom(-7.425, 5.50, 0.0)
    b.on_map_pose(-7.425, 4.50)
    ok, why = b.start_charging()
    assert ok is False and '충전소에서 1.00 m' in why


def test_amcl_unknown_refuses():
    """amcl 위치를 아직 못 받았으면 odom이 있어도 거부(「지도 위치 모름」)."""
    b = charger_at_map()
    b.on_odom(-7.425, 5.50, 0.0)
    ok, why = b.start_charging()
    assert ok is False and '지도 위치 모름' in why


def test_amcl_moving_still_refuses():
    """amcl 방식에서도 움직임 판정은 odom 속도로 한다."""
    b = charger_at_map()
    b.on_map_pose(-7.425, 5.50)
    b.on_odom(0.0, 0.0, 0.5)
    assert b.start_charging()[0] is False


def test_amcl_charging_stops_when_leaving():
    """충전 중 amcl 위치가 반경 밖으로 나가면 다음 갱신에서 충전이 끊긴다."""
    b = charger_at_map(initial_percent=50.0)
    b.on_map_pose(-7.425, 5.50)
    assert b.start_charging()[0] is True
    b.on_map_pose(-7.425, 3.00)
    assert b.step(1.0).charging is False


def test_warehouse_radius_needs_docking_not_approach_point():
    """#807 창고 판 반경 0.3 m: 도킹 끝 자세(오차 0.03 m)에서는 충전되고, 접근점(0.65 m)과 주행 허용 0.25 m만큼 다가온 곳(0.40 m)에서는 거부."""
    cfg = BatteryConfig(charger_x=-6.225, charger_y=3.60, charger_radius=0.3)

    docked = BatteryTracker(cfg)
    docked.on_map_pose(-6.225 + 0.03, 3.60 - 0.03)
    assert docked.start_charging() == (True, '충전 시작')

    for y, shown in ((2.95, '0.65'), (3.20, '0.40')):
        b = BatteryTracker(cfg)
        b.on_map_pose(-6.225, y)
        ok, why = b.start_charging()
        assert ok is False and f'충전소에서 {shown} m' in why


def test_bad_pose_source_rejected():
    """모르는 위치 기준은 설정 오류."""
    with pytest.raises(ValueError):
        BatteryConfig(charger_pose_source='gps')
