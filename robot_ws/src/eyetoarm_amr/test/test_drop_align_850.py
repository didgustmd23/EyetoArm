"""내려놓기 전 방향 바로잡기 시험(#850).

셀 내려놓기 도킹은 거리만 보고 끝나 방향이 남고(시뮬 3.8°·1.3°), 파레트는 로봇 방향을 따라 놓인다. 도킹·칸 들어가기 뒤,
drop 전에 방향 차를 재(셀은 레일 인식 → AMCL, 출하 칸은 AMCL) 한도(1.0°, #854) 밖이면 그만큼 제자리 spin으로 한 번
되돌린다.
바로잡기는 내려놓기를 막지 않는다(못 재거나 못 돌아도 설명만 남기고 전처럼 내림).
"""
import math
import threading
import time
import pytest

from eyetoarm_amr.docking import DockConfig, DockedSlot, DockPorts, UnderPallet, with_docking
from eyetoarm_amr.drop_align import (SOURCE_AMCL, SOURCE_RAIL, AlignConfig, Measurement, RailHeading, align_heading,
                                     make_align, make_measure)
from eyetoarm_amr.graph_drive import GraphDriveConfig, GraphDriver
from eyetoarm_amr.order_runner import OrderRunner, Outcome, Ports
from eyetoarm_amr.settings import DEFAULT_ACTION_MAP
from eyetoarm_amr.sim_wait import WaitClock
from test_docking import CELL_POSE, P, PlaceRobot, drop_part, run_cell
from test_graph_drive import NODES, FakeMotion, graph
from test_ship_slot_drop import drop_order

DEG = math.radians
CFG = AlignConfig()


class Turntable:
    """방향만 있는 가짜 로봇: measure는 (방향 − 목표), spin은 방향을 돌린다(넘침 비율 overshoot)."""

    def __init__(self, heading_deg, target_deg=0.0, overshoot=0.0, spin_ok=True, extra_deg=0.0):
        """처음 방향·목표 방향(도), spin 넘침 비율(0.1 = 10% 더 돎), spin 결과, 각에 상관없이 더 도는 각(도)."""
        self.heading = DEG(heading_deg)
        self.target = DEG(target_deg)
        self.overshoot = overshoot
        self.extra = DEG(extra_deg)
        self.spin_ok = spin_ok
        self.spins = []
        self.measures = 0

    def measure(self):
        """방향 차를 잰다."""
        self.measures += 1
        return Measurement(self.heading - self.target, SOURCE_AMCL)

    def spin(self, angle, allowance):
        """상대 각만큼 돈다(넘침 포함)."""
        self.spins.append((round(math.degrees(angle), 3), allowance))
        if not self.spin_ok:
            return Outcome(False, 'spin 실패: error_code=711')
        self.heading += angle * (1.0 + self.overshoot) + math.copysign(self.extra, angle)
        return Outcome(True, 'spin 성공')


# ---------------------------------------------------------------- 설정

def test_default_config_values():
    """기본 한도 1.0°, 상한 5°, spin 1회까지, spin 시간 여유 10 s(#854)."""
    assert math.isclose(CFG.tolerance_rad, DEG(1.0))
    assert math.isclose(CFG.max_correction_rad, DEG(5.0))
    assert CFG.tries == 1 and CFG.spin_time_allowance_s == 10.0


@pytest.mark.parametrize('kwargs', [
    {'tolerance_rad': 0.0}, {'tolerance_rad': -0.1}, {'tolerance_rad': math.inf}, {'tolerance_rad': math.nan},
    {'max_correction_rad': 0.0}, {'spin_time_allowance_s': 0.0}, {'tolerance_rad': True},
    {'tolerance_rad': DEG(5.0), 'max_correction_rad': DEG(5.0)}, {'tries': -1}, {'tries': 1.0}, {'tries': True}])
def test_bad_config_rejected(kwargs):
    """0 이하·유한하지 않은 값, 한도 ≥ 상한, 음수·정수 아닌 횟수는 거부."""
    with pytest.raises(ValueError):
        AlignConfig(**kwargs)


# ---------------------------------------------------------------- align_heading

@pytest.mark.parametrize('heading', [0.4, 0.6, -0.7, 0.95, -1.0])
def test_within_tolerance_does_not_spin(heading):
    """방향 차가 한도(1.0°, 경계 포함) 안이면 돌지 않고 한 번만 잰다(Gazebo SHIP_1 AMCL −0.6°, CELL_2 레일 −0.1° 등)."""
    robot = Turntable(heading)
    note = align_heading(robot.measure, robot.spin, CFG)
    assert robot.spins == [] and robot.measures == 1
    assert '한도 안' in note and f'{heading:+.1f}°' in note


@pytest.mark.parametrize('heading', [3.8, 1.3, -2.6, -1.2])
def test_observed_errors_are_corrected_with_one_spin(heading):
    """시뮬에서 본 3.8°·1.3° 등은 그 차만큼 반대로 한 번 돌아 0으로 맞추고, 다시 재서 끝낸다."""
    robot = Turntable(heading)
    note = align_heading(robot.measure, robot.spin, CFG)
    assert robot.spins == [(-heading, 10.0)]
    assert robot.measures == 2
    assert abs(robot.heading) < 1e-9
    assert 'spin 1회' in note and f'{heading:+.1f}°' in note


def test_overshoot_within_tolerance_stops_after_one_spin():
    """spin이 10% 넘쳐도(3.8° → −0.38°) 한도 안이면 다시 돌지 않는다(오락가락 없음)."""
    robot = Turntable(3.8, overshoot=0.10)
    align_heading(robot.measure, robot.spin, CFG)
    assert len(robot.spins) == 1
    assert abs(math.degrees(robot.heading)) < 0.5


def test_large_overshoot_retries_with_smaller_spins_and_converges():
    """횟수를 2로 올린 설정이면: spin이 크게 넘쳐도(30%) 두 번째 spin은 더 작고 한도(0.5°) 안으로 들어온다."""
    robot = Turntable(4.0, overshoot=0.30)
    note = align_heading(robot.measure, robot.spin, AlignConfig(tolerance_rad=DEG(0.5), tries=2))
    assert len(robot.spins) == 2
    assert abs(robot.spins[1][0]) < abs(robot.spins[0][0])
    assert abs(math.degrees(robot.heading)) <= 0.5
    assert 'spin 2회' in note


def test_stops_after_tries_even_if_still_outside():
    """spin이 두 배로 넘쳐 반대쪽 한도 밖으로 벗어나도 정한 횟수(기본 1회)만 돌고 그대로 내린다(오락가락하지 않음)."""
    robot = Turntable(2.0, overshoot=1.0)
    note = align_heading(robot.measure, robot.spin, CFG)
    assert len(robot.spins) == 1 and robot.measures == 2
    assert 'spin 1회 뒤에도' in note and '밖' in note and '그대로 내림' in note


@pytest.mark.parametrize('heading, extra, after', [
    (-1.72, 0.65, 0.65),     # Gazebo SHIP_2: −1.72°에서 +1.15° 요청이 +1.80° 돎
    (1.87, 0.33, -0.33),     # Gazebo CELL_1: +1.87°에서 레일 +1.97°, 돈 뒤 −0.33°
    (-1.04, 1.1, 1.1),       # Gazebo SHIP_1: +0.6° 요청이 +1.65° 돎(1.1° 더)
])
def test_small_angle_overshoot_spins_once_and_stops(heading, extra, after):
    """작은 각 spin이 0.3~1.1° 더 돌아 반대 부호로 넘어가도 한 번만 돌고 멈춘다(Gazebo 12-15에서 두 번째 spin이 부호를 바꿔 돌던 것)."""
    robot = Turntable(heading, extra_deg=extra)
    note = align_heading(robot.measure, robot.spin, CFG)
    assert robot.spins == [(-heading, 10.0)] and robot.measures == 2
    assert math.isclose(math.degrees(robot.heading), after, abs_tol=1e-9)
    if abs(after) <= 1.0:
        assert note.endswith('spin 1회') and f'{after:+.1f}°' in note
    else:
        assert 'spin 1회 뒤에도' in note and '그대로 내림' in note


def test_overshoot_never_spins_back_with_defaults():
    """기본값이면 넘침이 커도(1.5°) 반대 방향 spin은 없다: 요청한 spin의 부호가 모두 같다."""
    for heading in (1.2, -1.2, 2.5, -4.0):
        robot = Turntable(heading, extra_deg=1.5)
        align_heading(robot.measure, robot.spin, CFG)
        assert len(robot.spins) == 1 and robot.spins[0][0] == -heading


def test_above_max_correction_does_not_spin():
    """방향 차가 상한(5°)을 넘으면 잰 값을 믿지 않고 돌지 않는다."""
    robot = Turntable(7.0)
    note = align_heading(robot.measure, robot.spin, CFG)
    assert robot.spins == []
    assert '상한' in note and '돌지 않고 내림' in note


def test_tries_zero_only_measures():
    """spin 횟수 0이면 재고 설명만 남긴다."""
    robot = Turntable(3.0)
    note = align_heading(robot.measure, robot.spin, AlignConfig(tries=0))
    assert robot.spins == [] and '밖' in note


def test_measure_failure_does_not_spin():
    """못 재면(None·유한하지 않은 값·예외) 돌지 않고 이유를 남긴다."""
    def boom():
        """예외를 낸다."""
        raise RuntimeError('끊김')

    for measure, word in ((lambda: Measurement(None, why='멈추지 않음'), '멈추지 않음'),
                          (lambda: Measurement(math.nan, SOURCE_AMCL), 'nan'),
                          (boom, 'RuntimeError')):
        spins = []
        note = align_heading(measure, lambda a, s: spins.append(a) or Outcome(True, ''), CFG)
        assert spins == [] and '못 잼' in note and word in note


def test_spin_failure_or_exception_stops_and_reports():
    """spin이 실패하거나 예외면 더 돌지 않고 설명에 남긴다."""
    robot = Turntable(3.0, spin_ok=False)
    note = align_heading(robot.measure, robot.spin, CFG)
    assert len(robot.spins) == 1 and '실패' in note and '711' in note

    def boom(_a, _s):
        """예외를 낸다."""
        raise RuntimeError('액션 서버 없음')
    note = align_heading(Turntable(3.0).measure, boom, CFG)
    assert 'RuntimeError' in note and '그대로 내림' in note


def test_error_is_wrapped_before_comparing():
    """방향 차가 ±π 근처로 들어와도(358°) 감아서 −2°로 본다."""
    spins = []
    align_heading(lambda: Measurement(DEG(358.0), SOURCE_AMCL),
                  lambda a, s: spins.append(round(math.degrees(a), 3)) or Outcome(False, '끝'), CFG)
    assert spins == [2.0]


# ---------------------------------------------------------------- make_measure

def settled(pose=(0.16, -0.50, DEG(3.8)), why=''):
    """멈춘 뒤 위치 함수(부른 횟수를 셈)."""
    calls = []

    def get():
        """위치를 돌려준다."""
        calls.append(1)
        return pose, why
    get.calls = calls
    return get


def test_measure_prefers_rail_heading():
    """레일 인식이 있으면 그 방향(자리 방향 − 로봇 방향)의 반대를 방향 차로 쓰고, 멈춤을 먼저 기다린다."""
    pose = settled(pose=(0.16, -0.50, DEG(1.0)))      # AMCL은 1°로 봄
    got = make_measure(0.0, pose, lambda: (DEG(-3.8), ''))()
    assert pose.calls == [1]
    assert got.source == SOURCE_RAIL and math.isclose(got.error_rad, DEG(3.8))


def test_measure_falls_back_to_amcl_when_no_rail():
    """레일 인식이 없으면 멈춘 뒤 AMCL 방향 − 자리 θ, 설명에 레일이 없던 이유를 남긴다."""
    got = make_measure(0.0, settled(), lambda: (None, '1.0 s 안에 새 레일 인식 없음'))()
    assert math.isclose(got.error_rad, DEG(3.8))
    assert got.source.startswith(SOURCE_AMCL) and '레일 인식 없음' in got.source


def test_measure_amcl_wraps_around_pi():
    """출하 칸 방향 −90°에서 로봇이 −92°면 −2°, 180°/−179°처럼 ±π를 건너도 감아서 1°."""
    assert math.isclose(make_measure(DEG(-90), settled(pose=(0, 0, DEG(-92))))().error_rad, DEG(-2))
    assert math.isclose(make_measure(DEG(180), settled(pose=(0, 0, DEG(-179))))().error_rad, DEG(1))


def test_measure_without_settled_pose_is_none_even_with_rail():
    """멈춘 뒤 위치를 못 얻으면(아직 움직임) 레일이 있어도 재지 않는다."""
    rail_calls = []
    got = make_measure(0.0, settled(pose=None, why='멈추지 않음'),
                       lambda: rail_calls.append(1) or (0.0, ''))()
    assert got.error_rad is None and '멈추지 않음' in got.why and rail_calls == []


# ---------------------------------------------------------------- RailHeading

def rail_heading(now, wait_s=0.2):
    """벽시계 상한을 쓰는 RailHeading(now = ROS 시각 함수)."""
    return RailHeading(now, WaitClock(time.monotonic, slice_s=0.01), wait_s)


def test_rail_old_detection_is_not_used():
    """부른 시각보다 앞선 stamp의 값은 쓰지 않고 상한까지 기다린 뒤 이유를 돌려준다."""
    rail = rail_heading(lambda: 100.0, wait_s=0.05)
    rail.on_detection(99.9, DEG(-3.0), 'lidar_link')
    yaw, why = rail.latest_after_now()
    assert yaw is None and '새 레일 인식 없음' in why


def test_rail_waits_for_detection_after_now():
    """부른 뒤 새로 온 값(stamp가 그 뒤)을 기다려 돌려준다."""
    rail = rail_heading(lambda: 100.0, wait_s=2.0)
    timer = threading.Timer(0.05, lambda: rail.on_detection(100.1, DEG(-2.0), 'lidar_link'))
    timer.start()
    yaw, why = rail.latest_after_now()
    timer.join()
    assert why == '' and math.isclose(yaw, DEG(-2.0))


def test_rail_ignores_map_frame_and_non_finite():
    """로봇 기준이 아닌 frame(map)과 유한하지 않은 방향은 받지 않는다."""
    rail = rail_heading(lambda: 100.0, wait_s=0.05)
    rail.on_detection(100.1, DEG(-2.0), 'map')
    rail.on_detection(100.1, math.nan, 'lidar_link')
    assert rail.latest_after_now()[0] is None


def test_rail_bad_wait_rejected():
    """기다림 상한은 0보다 큰 유한한 수."""
    with pytest.raises(ValueError):
        RailHeading(lambda: 0.0, WaitClock(time.monotonic), 0.0)


# ---------------------------------------------------------------- make_align

def test_make_align_cell_uses_rail_ship_uses_amcl_other_skips():
    """셀은 레일 인식, 칸까지 들어가는 자리는 AMCL(들어가는 방향 기준), 그 밖의 자리는 재지도 돌지도 않는다."""
    rail_calls, spins, logs = [], [], []

    def rail():
        """레일 인식(셀 0° 기준 로봇 +2°)."""
        rail_calls.append(1)
        return DEG(-2.0), ''

    align = make_align(CFG, {'CELL_1': 0.0}, lambda n: DEG(-90) if n == 'SHIP_2' else None,
                       settled(pose=(0, 0, DEG(-91.5))),
                       lambda a, s: spins.append(round(math.degrees(a), 3)) or Outcome(False, '그만'),
                       rail, log=logs.append)

    assert '레일' in align('CELL_1') and spins == [-2.0] and rail_calls == [1]
    assert 'AMCL' in align('SHIP_2') and spins == [-2.0, 1.5] and rail_calls == [1]
    assert align('CHARGER_1') == '' and len(spins) == 2
    assert logs[0].startswith('CELL_1 ') and logs[1].startswith('SHIP_2 ')


# ---------------------------------------------------------------- 셀 drop 순서(docking)

class AlignedPlaceRobot(PlaceRobot):
    """내려놓기 도킹 가짜 + 방향 바로잡기 기록."""

    def __init__(self, align=None, **kw):
        """align: nodeId → 설명(없으면 기록만 하고 설명 '방향 맞춤')."""
        super().__init__(**kw)
        self.align_fn = align or (lambda _n: '방향 맞춤')

    def align(self, node_id):
        """바로잡기 기록."""
        self.log.append(('align', node_id))
        return self.align_fn(node_id)

    def ports(self):
        """DockPorts(바로잡기 포함)."""
        p = super().ports()
        p.align = self.align
        return p


def test_cell_drop_aligns_after_dock_before_drop():
    """셀 drop: dock_at → 방향 바로잡기 → 들기 drop → 신호 풂 → undock(place_dock). 설명이 결과에 남는다."""
    robot = AlignedPlaceRobot()
    result, snap = run_cell(robot)
    assert result == 'SUCCEEDED'
    assert drop_part(robot) == [('dock_at', CELL_POSE, 'place_dock'), ('align', 'CELL_1'), ('srv', f'lift/{P}/drop'),
                                ('dock_state', ''), ('undock_as', 'place_dock')]
    assert '방향 맞춤' in snap['actionStates'][1]['actionResult']


def test_cell_drop_align_exception_still_drops():
    """바로잡기가 예외를 내도 내려놓기는 이어 가고 설명에 남긴다(전에도 바로잡지 않고 내렸음)."""
    def boom(_n):
        """예외를 낸다."""
        raise RuntimeError('spin 서버 없음')
    robot = AlignedPlaceRobot(align=boom)
    result, snap = run_cell(robot)
    assert result == 'SUCCEEDED'
    assert ('srv', f'lift/{P}/drop') in robot.log
    assert 'RuntimeError' in snap['actionStates'][1]['actionResult']


def test_cell_dock_failure_does_not_align():
    """내려놓기 도킹이 두 번 실패하면 바로잡지 않고(돌지 않고) 파레트를 든 채 멈춘다."""
    robot = AlignedPlaceRobot(place_ok=(False,))
    result, _ = run_cell(robot)
    assert result == 'FAILED'
    assert not any(e[0] == 'align' for e in robot.log)


def test_without_align_port_cell_drop_is_unchanged():
    """바로잡기를 넣지 않으면(직접 주행·설정 끔) 셀 drop 순서는 전과 같다."""
    robot = PlaceRobot()
    assert run_cell(robot)[0] == 'SUCCEEDED'
    assert drop_part(robot) == [('dock_at', CELL_POSE, 'place_dock'), ('srv', f'lift/{P}/drop'),
                                ('dock_state', ''), ('undock_as', 'place_dock')]


# ---------------------------------------------------------------- 출하 칸 drop(그래프 주행 + 가짜 Nav2 동작)

HALF_PI = math.pi / 2


class ShipAlignRobot:
    """PRE_SHIP_2에서 방향이 어긋난 채 출하 칸 drop. 바로잡기는 make_align(가짜 동작의 spin·멈춘 뒤 위치)."""

    def __init__(self, yaw_error_deg):
        """접근점 PRE_SHIP_2에서 줄 방향(−90°)보다 yaw_error_deg만큼 어긋난 채 시작."""
        self.log = []
        self.under_pallet = UnderPallet()
        self.slot = DockedSlot()
        self.motion = FakeMotion(pose=(-7.425, 0.30, -HALF_PI + DEG(yaw_error_deg)))   # 강의실 판 PRE_SHIP_2
        self.driver = GraphDriver(graph(), self.motion.ports(), GraphDriveConfig())
        self.driver._set_at('PRE_SHIP_2')
        self.seen_yaw = []
        self.runner = None

    def run_action(self, service, action_type, params):
        """들기 서비스 기록(drop 때 로봇 방향을 남김)."""
        self.log.append(('srv', service))
        self.seen_yaw.append(self.motion.pose_value[2])
        return Outcome(True, '서비스 성공')

    def make_runner(self, align_on=True):
        """그래프 칸 들어가기·나오기와 바로잡기를 끼운 OrderRunner."""
        ports_motion = self.motion.ports()
        dock = DockPorts(dock=lambda d: Outcome(True, 'dock'), undock=lambda: Outcome(True, 'undock'),
                         announce=lambda p: self.log.append(('dock_state', p)),
                         node_id=lambda: self.runner.action_node_id, under_pallet=self.under_pallet,
                         attached=lambda: True, slot=self.slot)
        dock.enter_slot, dock.leave_slot = self.driver.enter_slot, self.driver.leave_slot
        dock.drop_pose = lambda: (self.motion.pose_value, '')
        if align_on:
            g = self.driver.graph
            dock.align = make_align(CFG, {}, lambda n: g.heading(g.drive_in_slots[n], n) if n in g.drive_in_slots
                                    else None, lambda: ports_motion.settled_pose(10.0), ports_motion.spin)
        ports = Ports(navigate=lambda n, t: Outcome(True, f'{n} 도착'),
                      run_action=with_docking(self.run_action, DockConfig('nav2'), dock),
                      order_block=self.under_pallet.order_block)
        self.runner = OrderRunner(ports, DEFAULT_ACTION_MAP, NODES)
        return self.runner


def run_ship(robot, align_on=True):
    """SHIP_2 drop order를 끝까지 돌린다."""
    runner = robot.make_runner(align_on)
    assert runner.receive(drop_order(node='SHIP_2'))
    return runner.run(), runner.snapshot()


def test_ship_drop_heading_is_corrected_inside_slot_before_drop():
    """출하 칸: 접근점에서 1.8° 어긋난 채 들어가면, 칸 안에서 −1.8° spin 한 번 뒤 drop(그때 방향 = 칸 방향)."""
    robot = ShipAlignRobot(1.8)
    result, snap = run_ship(robot)
    assert result == 'SUCCEEDED', snap['errors']
    kinds = [c[0] for c in robot.motion.calls]
    assert kinds == ['drive', 'spin', 'backup']
    assert robot.motion.calls[1][1] == round(DEG(-1.8), 4)
    assert abs(robot.seen_yaw[0] - (-HALF_PI)) < 1e-9


def test_ship_drop_small_error_does_not_spin():
    """출하 칸: 어긋남이 한도 안(0.3°)이면 돌지 않는다(전과 같은 동작)."""
    robot = ShipAlignRobot(0.3)
    assert run_ship(robot)[0] == 'SUCCEEDED'
    assert [c[0] for c in robot.motion.calls] == ['drive', 'backup']


def test_ship_drop_without_align_keeps_error():
    """바로잡기를 끄면 칸 안 방향은 접근점 방향 그대로(1.8° 어긋난 채 내림) — #850 이전 동작."""
    robot = ShipAlignRobot(1.8)
    assert run_ship(robot, align_on=False)[0] == 'SUCCEEDED'
    assert [c[0] for c in robot.motion.calls] == ['drive', 'backup']
    assert math.isclose(robot.seen_yaw[0], -HALF_PI + DEG(1.8))


def test_ship_drop_backs_out_on_lane_heading_after_align():
    """바로잡은 뒤 나오기 후진은 칸 방향 그대로(접근점으로 곧게) 이어진다."""
    robot = ShipAlignRobot(1.8)
    assert run_ship(robot)[0] == 'SUCCEEDED'
    assert robot.driver.at == 'PRE_SHIP_2'
    assert abs(robot.motion.pose_value[2] - (-HALF_PI)) < 1e-9
