"""배터리 소모·충전·저전력 판정 시험(시간은 step(dt)로 가짜)."""
import pytest

from eyetoarm_amr.battery_model import BatteryConfig, BatteryTracker, charge, drain, next_low_state


def test_drain_by_time_and_distance():
    """정지 0.01 %/s·주행 0.15 %/m 비례로 준다."""
    assert drain(50.0, 10.0, 2.0, 0.01, 0.15) == pytest.approx(50.0 - 0.1 - 0.3)


def test_drain_and_charge_clamped():
    """0~100 밖으로 나가지 않는다."""
    assert drain(0.05, 100.0, 0.0, 0.01, 0.15) == 0.0
    assert charge(99.0, 10.0, 2.0) == 100.0


def test_negative_inputs_rejected():
    """음수 시간·거리는 오류."""
    with pytest.raises(ValueError):
        drain(50.0, -1.0, 0.0, 0.01, 0.15)
    with pytest.raises(ValueError):
        charge(50.0, -1.0, 2.0)


def test_low_hysteresis():
    """30 % 미만이면 낮음, 60 % 이상이어야 풀리고 그 사이는 이전 값."""
    assert next_low_state(29.9, False, 30, 60) is True
    assert next_low_state(45.0, True, 30, 60) is True
    assert next_low_state(45.0, False, 30, 60) is False
    assert next_low_state(60.0, True, 30, 60) is False


def test_config_rejects_bad_values():
    """음수 소모·뒤바뀐 기준·범위 밖 초기값을 막는다."""
    with pytest.raises(ValueError):
        BatteryConfig(drain_per_meter=-1)
    with pytest.raises(ValueError):
        BatteryConfig(low_threshold=70, recover_threshold=60)
    with pytest.raises(ValueError):
        BatteryConfig(initial_percent=120)


def test_tracker_drains_with_odom_distance():
    """오도메트리 거리만큼 소모하고, 1 m 넘는 순간 이동은 세지 않는다."""
    b = BatteryTracker(BatteryConfig(initial_percent=50.0, idle_drain_per_sec=0.0))
    b.on_odom(0.0, 0.0, 0.0)
    b.on_odom(0.5, 0.0, 0.2)
    b.on_odom(5.5, 0.0, 0.2)       # 순간 이동
    snap = b.step(1.0)
    assert snap.percent == pytest.approx(50.0 - 0.15 * 0.5)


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
    """충전 중 2 %/s로 오르고 100 %에서 충전이 멈춘다."""
    b = BatteryTracker(BatteryConfig(initial_percent=95.0, charger_radius=0.0))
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
    b = BatteryTracker(BatteryConfig(initial_percent=31.0, idle_drain_per_sec=1.0, charger_radius=0.0))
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
