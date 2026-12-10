"""#690(A 결정 2026-12-10 ②): 공급 간격을 시뮬 시간으로 잰다.

- 시뮬 시각은 투입구 감시기가 받는 자세 메시지(pose/info) 헤더 시각이다.
- 시뮬이 멈추면(시각이 그대로면) 실제 시간이 아무리 흘러도 다음 부품을 만들지 않는다.
- 시뮬 시각이 아직 없으면 공급을 미루고 경고를 한 번만 남긴다.
- 시뮬 시각이 뒤로 가면(월드 리셋·재시작) 경고를 남기고 다음 부품을 지금부터 간격 하나 뒤로 다시 잡는다.
Gazebo 전송 모듈(gz.transport13)이 없으면 건너뛴다.
"""
from __future__ import annotations

import inspect
import logging
from types import SimpleNamespace

import pytest

pytest.importorskip("gz.transport13")

from gz.msgs10.pose_v_pb2 import Pose_V  # noqa: E402

from robot_server_package import gazebo_part_feeder as F  # noqa: E402

SEC = 1_000_000_000


def sim_feeder(monkeypatch, interval=8.0):
    """Gazebo 없는 공급기: 투입구는 늘 비어 있고, 시뮬 시각은 clock[0](ns)을 돌려주며, 생성은 늘 성공한다."""
    clock = [None]
    feeder = object.__new__(F.GazeboPartFeeder)
    feeder.models = F.Path("/nonexistent/models")
    feeder.inlet = SimpleNamespace(snapshot_stamped=lambda: ({}, None), clear=lambda previous: True,
                                   sim_now_ns=lambda: clock[0], snapshot=dict, forget_parts=lambda: None)
    feeder.run, feeder.index, feeder.previous, feeder.next_spawn = "r", 0, None, 0.0
    feeder.interval, feeder.bin_entered, feeder.spawn_failures = interval, {}, 0
    feeder.spawned, feeder.nut_counted, feeder.nut_arrivals = {}, set(), []
    feeder.last_sim_s, feeder.waiting_for_clock = None, False

    created = []
    monkeypatch.setattr(F, "gz", lambda *args: created.append(args) or "data: true")
    return feeder, clock, created


@pytest.fixture
def warnings_seen():
    """공급기 로거에 직접 붙인 기록기가 받은 경고 문장 목록.

    ROS 쪽 pytest 플러그인이 이 패키지 로거의 상위 전달(propagate)을 꺼 두어 caplog로는 못 받는다.
    """
    seen = []
    handler = logging.Handler(logging.WARNING)
    handler.emit = lambda record: seen.append(record.getMessage())
    F.LOG.addHandler(handler)
    yield seen
    F.LOG.removeHandler(handler)


def wall_at(monkeypatch, t):
    """공급기 모듈이 읽는 단조(실제) 시계를 t 초로 고정."""
    monkeypatch.setattr(F.time, "monotonic", lambda: t)


def test_interval_is_measured_in_sim_seconds(monkeypatch):
    """첫 부품은 바로, 다음 부품은 시뮬 시각이 간격(8 s)만큼 지나야 나간다."""
    feeder, clock, created = sim_feeder(monkeypatch)
    wall_at(monkeypatch, 1000.0)

    clock[0] = 3 * SEC
    feeder.tick()
    assert feeder.index == 1 and feeder.next_spawn == pytest.approx(11.0)

    clock[0] = int(10.9 * SEC)
    feeder.tick()
    assert feeder.index == 1

    clock[0] = 11 * SEC
    feeder.tick()
    assert feeder.index == 2 and len(created) == 2


def test_wall_time_alone_does_not_spawn_when_sim_is_paused(monkeypatch):
    """시뮬이 멈춰 시각이 그대로면 실제 시간이 1000 s 흘러도 다음 부품을 만들지 않는다."""
    feeder, clock, created = sim_feeder(monkeypatch)
    clock[0] = 5 * SEC
    wall_at(monkeypatch, 0.0)
    feeder.tick()

    wall_at(monkeypatch, 1000.0)
    for _ in range(5):
        feeder.tick()

    assert feeder.index == 1 and len(created) == 1


def test_slow_sim_keeps_sim_interval(monkeypatch):
    """RTF 0.25처럼 시뮬이 느려도 간격은 시뮬 8 s: 실제 32 s 동안 시뮬 8 s가 흐른 뒤에야 다음 부품."""
    feeder, clock, _ = sim_feeder(monkeypatch)
    clock[0] = 0
    wall_at(monkeypatch, 0.0)
    feeder.tick()

    for wall_s in range(1, 33):
        wall_at(monkeypatch, float(wall_s))
        clock[0] = wall_s * SEC // 4
        feeder.tick()
        assert feeder.index == (2 if wall_s >= 32 else 1)


def test_sim_time_zero_is_a_valid_clock(monkeypatch):
    """시뮬 시각 0(멈춘 채 시작한 월드)은 그대로 쓴다: 첫 부품은 나가고 다음은 시뮬 8 s 뒤."""
    feeder, clock, _ = sim_feeder(monkeypatch)
    clock[0] = 0
    feeder.tick()

    assert feeder.index == 1 and feeder.next_spawn == pytest.approx(8.0)


def test_no_sim_time_holds_supply_and_warns_once(monkeypatch, warnings_seen):
    """자세 메시지를 아직 못 받아 시뮬 시각이 없으면 만들지 않고, 경고는 한 번만 남긴다."""
    feeder, clock, created = sim_feeder(monkeypatch)

    for _ in range(3):
        feeder.tick()
    assert created == [] and feeder.index == 0
    assert sum("no Gazebo sim time" in m for m in warnings_seen) == 1

    clock[0] = 2 * SEC
    feeder.tick()
    assert feeder.index == 1


def test_sim_time_going_back_reschedules_and_warns(monkeypatch, warnings_seen):
    """시뮬 시각이 뒤로 가면(리셋) 경고를 남기고 다음 부품을 되감긴 시각 + 간격으로 다시 잡는다."""
    feeder, clock, _ = sim_feeder(monkeypatch)
    clock[0] = 500 * SEC
    feeder.tick()
    assert feeder.next_spawn == pytest.approx(508.0)

    clock[0] = 1 * SEC
    feeder.tick()
    assert feeder.index == 1 and feeder.next_spawn == pytest.approx(9.0)
    assert any("went back" in m for m in warnings_seen)

    clock[0] = 9 * SEC
    feeder.tick()
    assert feeder.index == 2


def test_rewind_while_spawn_disabled_is_caught_on_next_enabled_tick(monkeypatch, warnings_seen):
    """공급을 멈춘 사이(일시정지) 리셋돼도 다시 켠 첫 판단에서 되감김을 알아채고 다시 잡는다."""
    feeder, clock, _ = sim_feeder(monkeypatch)
    clock[0] = 300 * SEC
    feeder.tick()

    clock[0] = 2 * SEC
    feeder.tick(spawn_enabled=False)
    feeder.tick()
    assert feeder.index == 1 and feeder.next_spawn == pytest.approx(10.0)
    assert any("went back" in m for m in warnings_seen)


def test_failed_create_retry_waits_sim_seconds(monkeypatch):
    """생성 실패 뒤 다시 해 보기도 시뮬 시간(SPAWN_RETRY_S) 뒤: 시뮬이 멈춰 있으면 다시 하지 않는다."""
    feeder, clock, _ = sim_feeder(monkeypatch)

    def refuse(*args):
        raise F.subprocess.CalledProcessError(1, ["gz", *args])
    monkeypatch.setattr(F, "gz", refuse)

    clock[0] = 4 * SEC
    assert feeder.tick()["attempt"] == 1
    assert feeder.next_spawn == pytest.approx(4.0 + F.SPAWN_RETRY_S)
    assert feeder.tick() is None

    clock[0] = int((4.0 + F.SPAWN_RETRY_S) * SEC)
    assert feeder.tick()["attempt"] == 2


def test_slow_failed_create_retries_from_sim_time_after_the_call(monkeypatch):
    """생성 호출이 막힌 사이 시뮬이 3 s 흘렀으면 다시 해 보기는 호출 뒤 시각 + 1 s다(연달아 나가지 않음)."""
    feeder, clock, _ = sim_feeder(monkeypatch)

    def slow_refuse(*args):
        clock[0] += 3 * SEC
        raise F.subprocess.TimeoutExpired(["gz", *args], 10)
    monkeypatch.setattr(F, "gz", slow_refuse)

    clock[0] = 4 * SEC
    assert feeder.tick()["attempt"] == 1
    assert feeder.next_spawn == pytest.approx(7.0 + F.SPAWN_RETRY_S)
    assert feeder.tick() is None


def test_rewind_forgets_vanished_parts_so_inlet_unblocks(monkeypatch, warnings_seen):
    """리셋으로 투입구의 직전 부품이 사라지면, 되감김 뒤 옛 위치를 버려 투입구가 다시 비고 공급이 이어진다."""
    feeder, _, created = sim_feeder(monkeypatch)
    inlet = object.__new__(F.InletMonitor)
    inlet.parts, inlet.lock = {}, F.Lock()
    inlet.received, inlet.stamp_ns, inlet.sim_ns = None, None, None
    feeder.inlet = inlet
    wall_at(monkeypatch, 100.0)

    def poses(sec, parts=()):
        """시뮬 sec 초의 자세 메시지: 벨트와 부품 (이름, x, y, z)."""
        msg = Pose_V()
        msg.header.stamp.sec = sec
        msg.pose.add().name = "conveyor"
        for name, x, y, z in parts:
            p = msg.pose.add()
            p.name = name
            p.position.x, p.position.y, p.position.z = x, y, z
        return msg

    inlet.on_poses(poses(500))
    feeder.tick()
    assert feeder.previous == "part_supply_r_0"
    inlet.on_poses(poses(520, [("part_supply_r_0", F.X, F.Y, 0.108)]))
    assert inlet.clear(feeder.previous) is False

    inlet.on_poses(poses(1))
    feeder.tick()
    assert any("went back" in m for m in warnings_seen)
    assert feeder.previous is None and inlet.clear(feeder.previous) is True

    inlet.on_poses(poses(9))
    feeder.tick()
    assert feeder.index == 2 and len(created) == 2


def test_inlet_keeps_sim_time_from_partless_messages():
    """투입구 감시기는 부품 없는 자세 메시지에서도 시뮬 시각을 갱신한다(부품 시각 stamp_ns는 그대로)."""
    inlet = object.__new__(F.InletMonitor)
    inlet.parts, inlet.lock = {}, F.Lock()
    inlet.received, inlet.stamp_ns, inlet.sim_ns = None, None, None
    assert inlet.sim_now_ns() is None

    msg = Pose_V()
    msg.header.stamp.sec, msg.header.stamp.nsec = 7, 250
    msg.pose.add().name = "conveyor"
    inlet.on_poses(msg)

    assert inlet.sim_now_ns() == 7 * SEC + 250 and inlet.stamp_ns is None


def test_default_supply_interval_is_6_5_sim_seconds():
    """기본 공급 간격은 6.5 시뮬 s다(A 결정 2026-12-10, #695·#700)."""
    parameter = inspect.signature(F.GazeboPartFeeder).parameters["interval"]
    assert F.SUPPLY_INTERVAL_S == 6.5 and parameter.default == F.SUPPLY_INTERVAL_S
