"""줄 위 직선 동작 앞 장애물 지도 지우기 순수 시험(#727, #725 추천안 1·2).

- 그래프 주행: backup·drive_on_heading마다 바로 앞에 준비(before_straight)를 부르고, 준비가 실패하면 동작을 보내지 않는다.
- LaneCostmapGuard: 지우기 → 응답 뒤 stamp의 costmap 기다림, 서비스 실패·한도 초과는 경고·한 번 더·그래도 안 되면 진행,
  든 채 후진은 외곽 확인 → 지우기 → costmap 두 장, 외곽이 안 바뀌면 실패, 꺼지면 예전 동작.
Nav2·ROS 없이 가짜 시계·가짜 지우기로 돈다.
"""
import math
import threading
import time

import pytest
from test_graph_drive import HALF_PI, NODES, FakeMotion, graph

from eyetoarm_amr.graph_drive import GraphDriveConfig, GraphDriver
from eyetoarm_amr.lane_costmap import LaneCostmapConfig, LaneCostmapGuard, footprint_size
from eyetoarm_amr.order_runner import Outcome
from eyetoarm_amr.sim_wait import WaitClock

PRE_SHIP_2 = (-7.425, 0.30, -HALF_PI)
BODY = 0.40 + 0.02, 0.30 + 0.02                # 발행 외곽(Nav2 여유 0.01씩 포함)
LIFTED = 0.48 + 0.02, 0.48 + 0.02


# ---------------------------------------------------------------- 그래프 주행 쪽

class PreparedMotion(FakeMotion):
    """FakeMotion + 준비 기록: before_straight 부름을 같은 calls 목록에 ('prep', 종류)로 넣는다."""

    def __init__(self, *args, prep_fail=(), **kwargs):
        """prep_fail: 실패로 돌려줄 준비 차례(0부터)."""
        super().__init__(*args, **kwargs)
        self.prep_fail = set(prep_fail)
        self.preps = 0

    def ports(self):
        """MotionPorts에 before_straight를 더한다."""
        ports = super().ports()
        ports.before_straight = self._prep
        return ports

    def _prep(self, kind):
        """준비 기록, prep_fail 차례면 실패."""
        index = self.preps
        self.preps += 1
        self.calls.append(('prep', kind))
        if index in self.prep_fail:
            return Outcome(False, '든 채 후진 앞 외곽 확인 실패, 후진하지 않음: 외곽 안 바뀜')
        return Outcome(True, '줄 지도 지움')


def straight_pairs(calls):
    """직선 동작마다 (바로 앞 부름, 동작 종류) 짝 목록."""
    return [(calls[i - 1], c[0]) for i, c in enumerate(calls) if c[0] in ('backup', 'drive')]


def test_prepare_comes_right_before_every_cell_and_ship_lane_motion():
    """CELL_1 pick 뒤 SHIP_1: 셀 줄 후진과 출하 줄 전진 둘 다 바로 앞에 같은 종류의 준비가 한 번씩 온다."""
    motion = PreparedMotion(docked='CELL_1', pose=(0.16, -0.50, HALF_PI))
    out = GraphDriver(graph(), motion.ports(), GraphDriveConfig()).navigate('SHIP_1', NODES['SHIP_1'])

    assert out.ok, out.detail
    assert straight_pairs(motion.calls) == [(('prep', 'backup'), 'backup'), (('prep', 'drive'), 'drive')]
    assert [c[0] for c in motion.calls].count('prep') == 2       # 통로 navigate·spin 앞에는 없음


def test_prepare_before_cell_lane_drive_after_spin():
    """SHIP_1 pick 뒤 CELL_2: 출하 줄 후진, spin 뒤 셀 줄 4.15 m 전진 바로 앞에도 준비(spin과 전진 사이)."""
    motion = PreparedMotion(docked='SHIP_1', pose=(-7.425, 0.80, -HALF_PI + 0.1), nav_yaw_error=0.1)
    out = GraphDriver(graph(), motion.ports(), GraphDriveConfig()).navigate('CELL_2', NODES['CELL_2'])

    assert out.ok, out.detail
    kinds = [c[0] for c in motion.calls]
    assert kinds == ['prep', 'backup', 'nav', 'nav', 'nav', 'spin', 'prep', 'drive']


def test_prepare_before_slot_enter_and_leave():
    """출하 칸 들어가기(전진)·나오기(후진) 앞에도 준비가 온다."""
    motion = PreparedMotion(pose=PRE_SHIP_2)
    d = GraphDriver(graph(), motion.ports(), GraphDriveConfig())
    d._set_at('PRE_SHIP_2')

    assert d.enter_slot('SHIP_2').ok
    assert d.leave_slot('SHIP_2').ok
    assert motion.calls == [('prep', 'drive'), ('drive', 0.65, 0.10, 13.0),
                            ('prep', 'backup'), ('backup', 0.65, 0.10, 13.0)]


def test_prepare_before_lane_back_out():
    """위치 모를 때 줄에서 곧게 빠져나오는 후진(#715) 앞에도 준비가 온다."""
    motion = PreparedMotion(pose=(0.16, -3.0, HALF_PI))
    out = GraphDriver(graph(), motion.ports(), GraphDriveConfig()).navigate('SHIP_1', NODES['SHIP_1'])

    assert out.ok, out.detail
    assert motion.calls[:2] == [('prep', 'backup'), ('backup', 2.3, 0.10, 46.0)]


def test_failed_prepare_does_not_send_backup_and_fails_edge():
    """준비 실패(든 외곽 확인 실패)면 후진을 보내지 않고 그 edge가 실패하며 위치를 모름으로 둔다."""
    motion = PreparedMotion(docked='CELL_1', pose=(0.16, -0.50, HALF_PI), prep_fail={0})
    d = GraphDriver(graph(), motion.ports(), GraphDriveConfig())
    out = d.navigate('SHIP_1', NODES['SHIP_1'])

    assert not out.ok
    assert '외곽 확인 실패' in out.detail
    assert motion.calls == [('prep', 'backup')]
    assert d.at is None


def test_failed_prepare_on_lane_back_out_does_not_move():
    """줄에서 빠져나오기 앞 준비가 실패하면 후진하지 않는다."""
    motion = PreparedMotion(pose=(0.16, -3.0, HALF_PI), prep_fail={0})
    out = GraphDriver(graph(), motion.ports(), GraphDriveConfig()).navigate('SHIP_1', NODES['SHIP_1'])

    assert not out.ok and '외곽 확인 실패' in out.detail
    assert [c[0] for c in motion.calls] == ['prep']


def test_default_ports_have_no_prepare_and_motions_are_unchanged():
    """before_straight를 넣지 않으면(꺼짐·direct·예전 연결부) 동작 차례가 예전과 같다."""
    motion = FakeMotion(docked='CELL_1', pose=(0.16, -0.50, HALF_PI))
    assert GraphDriver(graph(), motion.ports(), GraphDriveConfig()).navigate('SHIP_1', NODES['SHIP_1']).ok
    assert [c[0] for c in motion.calls] == ['backup', 'nav', 'nav', 'nav', 'drive']


# ---------------------------------------------------------------- LaneCostmapGuard

class FakeSim:
    """가짜 시뮬 시계와 local costmap: 지우기 서비스·costmap 발행·외곽 발행을 흉내 낸다.

    now: 시뮬 초(지우기 응답마다 0.01 s 흐름). 지우기가 성공하면 publish_after_clear 장의 새 costmap을 다른 스레드에서
    0.02 s 간격으로 낸다(실행기 콜백 흉내). 그 전에 옛 stamp 한 장을 먼저 낸다(걸러져야 함).
    """

    def __init__(self, clear_results=('',), publish_after_clear=2, footprint=None):
        """clear_results: 지우기 부름마다 돌려줄 값(차례대로, 다 쓰면 마지막 값). footprint: 처음 외곽 크기(긴 변, 짧은 변)."""
        self.t = 100.0
        self.clear_results = list(clear_results)
        self.publish_after_clear = publish_after_clear
        self.events = []                       # (사건, 시뮬 시각)
        self.warnings = []
        self.logs = []
        self.loaded = False
        self.footprint = footprint
        self.guard = None
        self.threads = []

    def now(self):
        """시뮬 지금."""
        return self.t

    def clear(self):
        """지우기 서비스: 결과를 돌려주고, 성공이면 새 costmap 발행을 예약한다."""
        result = self.clear_results.pop(0) if len(self.clear_results) > 1 else self.clear_results[0]
        self.events.append(('clear', self.t))
        self.guard.on_costmap(self.t - 0.5)            # 지우기 전 지도(옛 stamp): 걸러져야 함
        self.t += 0.01
        if not result:
            self._publish(self.publish_after_clear)
        return result

    def _publish(self, count):
        """다른 스레드에서 count장의 새 costmap(stamp 지금 + 0.1 s씩)."""
        base = self.t

        def run():
            """0.02 s 간격으로 낸다."""
            for i in range(count):
                time.sleep(0.02)
                self.events.append(('costmap', base + 0.1 * (i + 1)))
                self.guard.on_costmap(base + 0.1 * (i + 1))
        thread = threading.Thread(target=run, daemon=True)
        thread.start()
        self.threads.append(thread)

    def publish_footprint(self, size, stamp=None):
        """외곽 하나(원점 둘레 직사각형을 30° 돌려서, published_footprint가 odom 프레임인 것을 흉내)."""
        a, b = size[0] / 2, size[1] / 2
        c, s = math.cos(math.radians(30)), math.sin(math.radians(30))
        points = [(x * c - y * s + 1.0, x * s + y * c - 2.0) for x, y in ((a, b), (a, -b), (-a, -b), (-a, b))]
        self.events.append(('footprint', self.t if stamp is None else stamp))
        self.guard.on_footprint(self.t if stamp is None else stamp, points)

    def join(self):
        """발행 스레드가 끝날 때까지."""
        for thread in self.threads:
            thread.join(2.0)


def make_guard(sim, **config):
    """FakeSim에 붙은 가드. 한도는 벽시계(시험을 짧게): 새 지도 0.3 s, 외곽 0.3 s."""
    cfg = LaneCostmapConfig(**{'costmap_timeout_s': 0.3, 'footprint_timeout_s': 0.3, **config})
    guard = LaneCostmapGuard(sim.clear, sim.now, WaitClock(time.monotonic), lambda: sim.loaded, cfg,
                             log=sim.logs.append, warn=sim.warnings.append)
    sim.guard = guard
    if sim.footprint is not None:
        sim.publish_footprint(sim.footprint)
    return guard


def test_clear_then_waits_for_costmap_newer_than_clear():
    """지우기를 부르고, 지우기 응답보다 늦은 stamp의 costmap 한 장을 받은 뒤에 성공한다(옛 stamp 한 장은 셈하지 않음)."""
    sim = FakeSim(publish_after_clear=1)
    out = make_guard(sim).before_straight('drive')
    sim.join()

    assert out.ok and out.detail == '줄 지도 지움'
    assert [e[0] for e in sim.events] == ['clear', 'costmap']
    assert sim.events[1][1] > sim.events[0][1]
    assert not sim.warnings


def test_old_costmap_alone_does_not_count():
    """지우기 뒤 새 costmap이 안 오고 옛 stamp만 있으면 한도까지 기다려 실패로 보고 한 번 더 지운 뒤 경고하고 진행한다."""
    sim = FakeSim(publish_after_clear=0)
    started = time.monotonic()
    out = make_guard(sim).before_straight('drive')

    assert out.ok and '실패' in out.detail                          # 막지 않음
    assert [e[0] for e in sim.events] == ['clear', 'clear']         # 한 번 더
    assert time.monotonic() - started >= 0.6                        # 두 번 다 한도(0.3 s)까지 기다림
    assert sum('줄 지도 사건 clear_fail' in w for w in sim.warnings) == 2
    assert any('모두 실패' in w and 'drive 진행' in w for w in sim.warnings)


def test_service_missing_retries_once_then_succeeds():
    """첫 지우기가 서비스 없음이면 경고(사건)를 남기고 한 번 더, 두 번째가 되면 경고 없이 성공한다."""
    sim = FakeSim(clear_results=('서비스 local_costmap/clear_entirely_local_costmap 없음', ''), publish_after_clear=1)
    out = make_guard(sim).before_straight('backup')
    sim.join()

    assert out.ok and out.detail == '줄 지도 지움'
    assert [e[0] for e in sim.events] == ['clear', 'clear', 'costmap']
    assert len(sim.warnings) == 1 and '서비스' in sim.warnings[0] and '1/2' in sim.warnings[0]


def test_service_fails_twice_warns_and_proceeds():
    """지우기가 두 번 모두 실패(응답 없음)하면 경고를 남기고 동작은 진행(Outcome 성공)한다."""
    sim = FakeSim(clear_results=('응답 없음(3 s)',))
    out = make_guard(sim).before_straight('drive')

    assert out.ok and '경고 뒤 진행' in out.detail
    assert [e[0] for e in sim.events] == ['clear', 'clear']
    assert len(sim.warnings) == 3                                   # 사건 두 줄 + 진행 경고 한 줄


def test_disabled_does_nothing():
    """lane_costmap_clear false면 지우기도 외곽 확인도 하지 않는다(예전 동작)."""
    sim = FakeSim()
    sim.loaded = True
    out = make_guard(sim, enabled=False).before_straight('backup')

    assert out.ok and sim.events == [] and not sim.warnings


def test_loaded_backup_confirms_footprint_then_clears_then_two_costmaps():
    """든 채 후진: 외곽이 든 외곽(0.50, 여유 포함)인 것을 확인 → 지우기 → 지운 뒤 costmap 두 장 → 성공."""
    sim = FakeSim(footprint=LIFTED, publish_after_clear=2)
    sim.loaded = True
    out = make_guard(sim).before_straight('backup')
    sim.join()

    assert out.ok, out.detail
    assert [e[0] for e in sim.events] == ['footprint', 'clear', 'costmap', 'costmap']
    assert any('든 외곽 확인' in line for line in sim.logs)


def test_loaded_backup_one_costmap_is_not_enough():
    """든 채 후진은 지운 뒤 costmap 한 장만으로는 끝나지 않는다(한도 초과 → 한 번 더 → 경고 뒤 진행)."""
    sim = FakeSim(footprint=LIFTED, publish_after_clear=1)
    sim.loaded = True
    out = make_guard(sim).before_straight('backup')
    sim.join()

    assert out.ok and '경고 뒤 진행' in out.detail
    assert any('2장' in w and '받은 1장' in w for w in sim.warnings)


def test_loaded_backup_waits_for_footprint_switch():
    """외곽이 아직 몸체면 기다리고, 한도 안에 든 외곽으로 바뀌면 그 뒤에 지운다."""
    sim = FakeSim(footprint=BODY, publish_after_clear=2)
    sim.loaded = True
    guard = make_guard(sim, footprint_timeout_s=2.0)
    switch = threading.Timer(0.1, lambda: sim.publish_footprint(LIFTED))
    switch.start()
    out = guard.before_straight('backup')
    sim.join()

    assert out.ok, out.detail
    assert [e[0] for e in sim.events] == ['footprint', 'footprint', 'clear', 'costmap', 'costmap']


def test_loaded_backup_costmap_must_be_newer_than_footprint():
    """costmap은 외곽 전환 stamp보다도 늦어야 한다(외곽 stamp가 지우기 응답보다 늦은 경우)."""
    sim = FakeSim(publish_after_clear=2)
    sim.loaded = True
    guard = make_guard(sim)
    sim.publish_footprint(LIFTED, stamp=sim.t + 0.15)    # 첫 새 costmap(+0.1)보다 늦고 둘째(+0.2)보다 이름
    out = guard.before_straight('backup')
    sim.join()

    assert out.ok and '경고 뒤 진행' in out.detail       # 외곽 뒤 stamp는 한 장뿐이라 두 장을 못 채움
    assert any('받은 1장' in w for w in sim.warnings)


def test_loaded_backup_fails_when_footprint_does_not_switch():
    """한도 안에 외곽이 든 외곽으로 안 바뀌면 실패: 지우지도 않고 후진을 막는다(설명에 마지막 외곽 크기)."""
    sim = FakeSim(footprint=BODY)
    sim.loaded = True
    out = make_guard(sim).before_straight('backup')

    assert not out.ok
    assert '외곽 확인 실패' in out.detail and '0.420 x 0.320' in out.detail
    assert [e[0] for e in sim.events] == ['footprint']          # 지우기 없음
    assert any('줄 지도 사건 footprint_fail' in w for w in sim.warnings)


def test_loaded_backup_fails_without_any_footprint():
    """외곽을 한 번도 못 받았으면 실패(받은 외곽 없음)."""
    sim = FakeSim()
    sim.loaded = True
    out = make_guard(sim).before_straight('backup')

    assert not out.ok and '받은 외곽 없음' in out.detail


def test_loaded_drive_does_not_check_footprint():
    """든 채 전진(출하 칸 들어가기)은 외곽 확인 없이 지우기와 costmap 한 장만."""
    sim = FakeSim(footprint=BODY, publish_after_clear=1)
    sim.loaded = True
    out = make_guard(sim).before_straight('drive')
    sim.join()

    assert out.ok and out.detail == '줄 지도 지움'
    assert [e[0] for e in sim.events] == ['footprint', 'clear', 'costmap']


def test_unloaded_backup_does_not_check_footprint():
    """빈 채 후진(내려놓은 뒤)은 외곽이 몸체여도 확인 없이 지우기와 costmap 한 장."""
    sim = FakeSim(footprint=BODY, publish_after_clear=1)
    out = make_guard(sim).before_straight('backup')
    sim.join()

    assert out.ok and out.detail == '줄 지도 지움'


def test_unknown_load_state_clears_without_footprint_check_and_warns():
    """붙음 상태를 모르면(None) 외곽 확인 없이 지우기만 하고 경고(사건)를 남긴다."""
    sim = FakeSim(publish_after_clear=1)
    sim.loaded = None
    out = make_guard(sim).before_straight('backup')
    sim.join()

    assert out.ok
    assert any('줄 지도 사건 loaded_unknown' in w for w in sim.warnings)


def test_stalled_clock_is_reported():
    """시뮬 시계가 멈추면 새 지도 기다림이 「시계 멈춤」으로 끝나고(두 번) 경고 뒤 진행한다."""
    sim = FakeSim(publish_after_clear=0)
    frozen = WaitClock(lambda: 5.0, stall_s=0.1, slice_s=0.02)
    guard = LaneCostmapGuard(sim.clear, sim.now, frozen, lambda: False, LaneCostmapConfig(costmap_timeout_s=10.0),
                             warn=sim.warnings.append)
    sim.guard = guard

    out = guard.before_straight('drive')
    assert out.ok and sum('시계 멈춤' in w for w in sim.warnings) == 2


def test_footprint_size_is_rotation_free_and_needs_four_points():
    """외곽 크기는 회전과 무관한 (긴 변, 짧은 변)이고, 네 점이 아니면 None."""
    sim = FakeSim()
    seen = []
    sim.guard = type('G', (), {'on_footprint': lambda _s, _t, pts: seen.append(footprint_size(pts))})()
    sim.publish_footprint((0.32, 0.42))
    assert seen[0] == pytest.approx((0.42, 0.32))
    assert footprint_size([(0, 0), (1, 0), (1, 1)]) is None


@pytest.mark.parametrize('kwargs', [
    {'enabled': 1}, {'costmap_timeout_s': 0.0}, {'costmap_timeout_s': math.inf}, {'footprint_timeout_s': -1.0},
    {'loaded_footprint_m': (0.48,)}, {'loaded_footprint_m': (0.48, 0.0)}, {'footprint_padding_m': -0.01},
    {'footprint_padding_m': math.nan}, {'footprint_tolerance_m': True},
])
def test_config_rejects_bad_values(kwargs):
    """설정: 한도·크기는 0보다 큰 유한한 수, 여유는 0 이상, 켬은 bool."""
    with pytest.raises(ValueError):
        LaneCostmapConfig(**kwargs)


def test_config_defaults():
    """기본: 켜짐, 한도 3 s·3 s, 든 외곽 0.48 x 0.48, 여유 0.01."""
    cfg = LaneCostmapConfig()
    assert (cfg.enabled, cfg.costmap_timeout_s, cfg.footprint_timeout_s) == (True, 3.0, 3.0)
    assert cfg.loaded_footprint_m == (0.48, 0.48) and cfg.footprint_padding_m == 0.01
