"""#794: 쥔 채 교대 구역을 바꿀 때 이동 로봇이 새 구역을 쥐고 있으면 HOME에서 기다렸다가 받아서 놓기.

#791 실행(11:31 BOLT_A, 11:46 BOLT_B)에서 놓을 자리가 CELL_1 → CELL_2로 바뀌었는데 HZ_CELL_2를 이동 로봇이 쥐고 있어
2 s(ArmZoneLock 기다림 상한) 만에 ZONE_LOCK_NOT_GRANTED로 실패해 든 채 잠겼다. 이동 로봇이 반납한 것은 요청 뒤
SIM 약 27 s·22 s였다. 이제 거절이 기다리면 풀릴 것(QUEUED·HELD_BY_OTHER로 끝난 기다림 상한)이면 #787과 같은
방식으로 HOME에서 place_retarget_wait_s까지 다시 청한다. 다시 물을 수 없는 거절(AGENT_OFF·서비스 없음 등)은 지금처럼
바로 실패한다.

#794 전 코드(1bc2195)는 구역 거절에 기다림이 없어 이 시험들이 실패한다. 실행기 가짜 세계는 test_track_stream_tracker,
#739·#787 도구는 test_place_table_535·test_place_wait_787, 가짜 E는 test_arm_zone_lock_578에서 가져온다. Gazebo 없음.
"""
from __future__ import annotations

import time

import pytest

import test_arm_zone_lock_578 as t578
import test_place_table_535 as t535
import test_place_wait_787 as t787
import test_track_stream_tracker as base
from robot_server_package.arm_zone_lock import REFUSE_NOT_GRANTED, ArmZoneLockTiming
from robot_server_package.place_retarget import ZONE_REFUSED_WHY, ZONE_WAIT_WHYS

NEW = base.NEW
SEC = t787.SEC
rows_of = t787.rows_of


# ---------------------------------------------------------------- 구역 모듈(ROS 없음)

def test_ensure_reports_code_and_last_wait_reason():
    """기다림 상한 거절은 code WAIT_TIMEOUT과 마지막 기다림 사유를, 다른 거절은 그 사유 코드를 돌려준다."""
    lock, e, _, _ = t578.make()
    e.zones["HZ_CELL_1"].holder = "AMR"

    result = lock.ensure("CELL_1")

    assert (result.ok, result.reason, result.code, result.last_wait) == \
        (False, REFUSE_NOT_GRANTED, "WAIT_TIMEOUT", "HELD_BY_OTHER")

    e.zones["HZ_CELL_1"].holder = "NONE"
    e.off = True
    result = lock.ensure("CELL_1")

    assert (result.ok, result.code, result.last_wait) == (False, "AGENT_OFF", "")


def test_ensure_quiet_asks_once_and_leaves_no_record():
    """max_wait_s = 0·quiet이면 한 번만 묻고, 기다림 거절을 로그·사건 기록에 남기지 않는다. 다른 거절은 남긴다."""
    lock, e, records, _ = t578.make()
    e.zones["HZ_CELL_1"].holder = "AMR"

    result = lock.ensure("CELL_1", max_wait_s=0., quiet=True)

    assert (result.ok, result.code, result.last_wait) == (False, "WAIT_TIMEOUT", "HELD_BY_OTHER")
    assert len(e.calls) == 1 and records == []

    e.zones["HZ_CELL_1"].holder = "NONE"
    e.off = True
    assert lock.ensure("CELL_1", max_wait_s=0., quiet=True).code == "AGENT_OFF"
    assert t578.events(records) == ["zone_lock_not_granted"]


def test_zone_wait_reasons():
    """기다리는 구역 이유는 이동 로봇이 쥠·차례 기다림 둘뿐, 그 밖은 zone_lock_refused."""
    assert ZONE_WAIT_WHYS == {"zone_lock_held_by_other", "zone_lock_queued"}
    assert ZONE_REFUSED_WHY not in ZONE_WAIT_WHYS


# ---------------------------------------------------------------- 실행기(rclpy 없음)

class ZoneFake:
    """구역 바꾸기 가짜. 기다리기 시작부터 `free_after_s`(SIM 초)가 지나면 받고, 그 전에는 HELD_BY_OTHER로 거절한다.
    `fatal_after_s`가 지나면 다시 물을 수 없는 거절(AGENT_OFF 같은 것)로 바뀐다. 처음부터 그렇게 하려면 0."""

    def __init__(self, world, spy, free_after_s=None, fatal_after_s=None, wait_s=30.):
        self.world, self.spy = world, spy
        self.free_after_s, self.fatal_after_s, self.wait_s = free_after_s, fatal_after_s, wait_s
        self.why = None
        self.asked = []           # (SIM 시각, 쥐고 있음, HOME에서 관절 최대 차이)

    def elapsed(self, seconds):
        """기다리기 시작부터 그 SIM 초가 지났으면 참(기다리기 전이면 0초로 본다)."""
        if seconds is None:
            return False
        start = self.spy.start_ns if self.spy.start_ns is not None else self.world.ns
        return self.world.ns - start >= seconds * SEC

    def switch(self, ex):
        """구역 바꾸기 한 번(실행기가 HOME에서 부름)."""
        self.asked.append((self.world.ns, ex.holding_object, float(abs(ex.arm.joints() - ex.home).max())))
        if self.elapsed(self.fatal_after_s):
            self.why = ZONE_REFUSED_WHY
            raise NEW.SortFailure("ZONE_LOCK_NOT_GRANTED")
        if self.spy.start_ns is not None and self.elapsed(self.free_after_s):
            self.why = None
            return
        self.why = "zone_lock_held_by_other"
        raise NEW.SortFailure("ZONE_LOCK_NOT_GRANTED")

    def place_wait(self):
        """방금 거절이 기다릴 이유면 PlaceWait(기록 붙임), 아니면 None."""
        return self.spy.make(why=self.why, wait_s=self.wait_s) if self.why in ZONE_WAIT_WHYS else None


def zone_executor(monkeypatch, **zone):
    """놓기 직전 세대가 다르고 새 놓을 곳(P2-B)이 구역을 바꿔야 하는 실행기. (실행기, 세계, 손 열기, 기록, 기다림 기록,
    구역 가짜)."""
    ex, world, calls, log = t535.retarget_executor(monkeypatch, None)
    spy = t787.WaitSpy(world)
    fake = ZoneFake(world, spy, **zone)
    ex.place_retarget = lambda: t535.retarget_to(t535.NEW_B, lambda: fake.switch(ex))
    ex.place_wait = fake.place_wait
    return ex, world, calls, log, spy, fake


def test_executor_waits_for_the_zone_then_places(monkeypatch):
    """새 구역을 이동 로봇이 쥐고 있으면 쥔 채 HOME에서 기다리며 다시 청하고, 받으면 새 상자에 놓고 성공한다."""
    ex, world, calls, log, spy, fake = zone_executor(monkeypatch, free_after_s=2.)

    out, _ = base.run_pick(ex, world, base.goal(world))

    assert out[0] == "ok" and calls == ["release"] and ex.placed_bin_id == "P2-B" and not ex.holding_object
    assert spy.calls == ["begin", ("end", "retargeted")]
    assert len(fake.asked) >= 3 and all(holding and off < .01 for _, holding, off in fake.asked)
    start, end = rows_of(log, "place_wait_start"), rows_of(log, "place_wait_end")
    assert len(start) == 1 and start[0]["why"] == "zone_lock_held_by_other"
    assert len(end) == 1 and end[0]["result"] == "retargeted" and 1.9 <= end[0]["waited_s"] <= 2.5
    retarget = rows_of(log, "place_retarget")
    assert len(retarget) == 1 and retarget[0]["zone_switched"] is True and retarget[0]["to_bin_id"] == "P2-B"


def test_executor_zone_wait_timeout_fails_like_before(monkeypatch):
    """상한 안에 구역을 못 받으면 손을 열지 않고 ZONE_LOCK_NOT_GRANTED(지금과 같은 사유). 끝은 timeout."""
    ex, world, calls, log, spy, _ = zone_executor(monkeypatch, wait_s=1.)

    out, _ = base.run_pick(ex, world, base.goal(world))

    assert out == ("SortFailure", "ZONE_LOCK_NOT_GRANTED") and calls == [] and ex.holding_object
    assert spy.calls == ["begin", ("end", "timeout")]
    end = rows_of(log, "place_wait_end")
    assert len(end) == 1 and 1. <= end[0]["waited_s"] <= 1.3
    assert rows_of(log, "place_retarget") == []


def test_executor_does_not_wait_for_refusals_that_cannot_clear(monkeypatch):
    """다시 물을 수 없는 거절(AGENT_OFF·서비스 없음 등)이면 기다리지 않고 바로 ZONE_LOCK_NOT_GRANTED."""
    ex, world, calls, log, spy, fake = zone_executor(monkeypatch, fatal_after_s=0.)

    out, _ = base.run_pick(ex, world, base.goal(world))

    assert out == ("SortFailure", "ZONE_LOCK_NOT_GRANTED") and calls == [] and ex.holding_object
    assert spy.calls == [] and len(fake.asked) == 1 and rows_of(log, "place_wait_start") == []


def test_executor_refusal_that_cannot_clear_during_the_wait_fails_at_once(monkeypatch):
    """기다리는 중 거절이 다시 물을 수 없는 것으로 바뀌면 상한을 기다리지 않고 바로 실패한다(끝은 refused)."""
    ex, world, calls, log, spy, _ = zone_executor(monkeypatch, fatal_after_s=.5)

    out, _ = base.run_pick(ex, world, base.goal(world))

    assert out == ("SortFailure", "ZONE_LOCK_NOT_GRANTED") and calls == [] and ex.holding_object
    assert spy.calls == ["begin", ("end", "refused")]
    assert rows_of(log, "place_wait_end")[0]["waited_s"] < 1.


def test_executor_estop_during_the_zone_wait_ends_it(monkeypatch):
    """구역을 기다리는 중 비상 정지·종료(interrupted)가 오면 바로 그만두고 ZONE_LOCK_NOT_GRANTED로 실패한다."""
    ex, world, calls, log, spy, _ = zone_executor(monkeypatch)
    real = ex.arm.wait

    def arm_wait(seconds):
        real(seconds)
        spy.stop = spy.start_ns is not None and world.ns - spy.start_ns >= SEC // 2
    ex.arm.wait = arm_wait

    out, _ = base.run_pick(ex, world, base.goal(world))

    assert out == ("SortFailure", "ZONE_LOCK_NOT_GRANTED") and calls == [] and ex.holding_object
    assert spy.calls == ["begin", ("end", "stopped")]
    assert .4 <= rows_of(log, "place_wait_end")[0]["waited_s"] <= .8


def test_executor_rejudges_when_the_table_changes_during_the_zone_wait(monkeypatch):
    """구역을 기다리는 중 표가 다시 바뀌어 구역을 바꿀 필요가 없는 상자(P1-B)가 되면 그 상자에 놓는다."""
    ex, world, calls, log, spy, fake = zone_executor(monkeypatch)
    switching = ex.place_retarget

    def place_retarget():
        if spy.start_ns is not None and world.ns - spy.start_ns >= SEC:
            return t535.retarget_to(t535.OLD_B)
        return switching()
    ex.place_retarget = place_retarget

    out, _ = base.run_pick(ex, world, base.goal(world))

    assert out[0] == "ok" and calls == ["release"] and ex.placed_bin_id == "P1-B"
    assert spy.calls == ["begin", ("end", "retargeted")]
    retarget = rows_of(log, "place_retarget")
    assert len(retarget) == 1 and retarget[0]["zone_switched"] is False


# ---------------------------------------------------------------- 수신기(rclpy)

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("action_msgs.msg")
import test_place_table_538 as t538  # noqa: E402  (표 수신기 가짜)
import test_stop_recovery as rec  # noqa: E402  (목표 가짜, rclpy 맥락)

from robot_server_package import sort_manager as SM  # noqa: E402

ros = rec.ros          # rclpy 맥락 fixture
TIMING = ArmZoneLockTiming(retry_interval_s=0.2, max_wait_s=0.3)
CELL_2_BINS = {"CELL_2": {"BOLT_A": (.085, .35)}}


def zone_wait_node(tmp_path, e, feeder=None):
    """교대 구역 잠금·물류 연동을 켠 관리 수신기(실행 시작함). 돌려주는 것: (노드, 실행기 가짜, 실행 기록)."""
    from std_srvs.srv import Trigger
    backend, events = t538.TableBackend(), rec.Records()
    node = SM.SortGoalReceiver(f"/sort_part_test_794_{rec.uuid.uuid4().hex[:8]}", backend,
                               tmp_path / "run.sqlite", feeder, events, logistics=True,
                               zone_lock_enabled=True, zone_of_slot=t578.ZONES, zone_lock_call=e,
                               zone_lock_timing=TIMING, slot_bins=CELL_2_BINS)
    node._start_timer.cancel()
    node._home_checked = True
    node._discard_vision_detections = lambda reason: (True, "ok")
    assert node._start_run(None, Trigger.Response()).message == "RUN_STARTED"
    return node, backend, events


def moved_to_cell_2(node, e):
    """집은 뒤 BOLT_A 자리가 CELL_1 → CELL_2(세대 2)로 바뀌고 HZ_CELL_2를 이동 로봇이 쥔다(#791 11:31 장면)."""
    t578.slot_table(node, a="CELL_2", stamp=2, generation=2)
    e.zones["HZ_CELL_2"].holder = "AMR"


def test_node_waits_for_the_zone_then_places(ros, tmp_path):
    """수신기: 이동 로봇이 HZ_CELL_2를 쥐어 거절 → 기다림(zone_lock_held_by_other, 벨트 멈춤) → 다시 묻는 간격 안에는
    E를 부르지 않음 → 반납 뒤 받아서 성공, 잠금 없음. 거절 기록은 한 번, 벨트는 다시 돈다."""
    e, belt = t578.FakeE(), t787.Belt()
    node, backend, events = zone_wait_node(tmp_path, e, feeder=belt)
    seen = {}

    def execute(request, publish, cancel_requested, *args, **kwargs):
        backend.holding_object = True
        moved_to_cell_2(node, e)
        assert kwargs["place_table_current"]() is False
        with pytest.raises(SM.SortFailure):
            kwargs["place_retarget"]().switch_zone()
        wait = seen["wait"] = kwargs["place_wait"]()
        wait.begin()

        # 다시 묻는 간격 안: E를 부르지 않고 같은 거절, 기다림 이유는 그대로
        calls = len(e.calls)
        with pytest.raises(SM.SortFailure):
            kwargs["place_retarget"]().switch_zone()
        seen["skipped"] = len(e.calls) == calls and kwargs["place_wait"]() is not None

        # 간격이 지나면 한 번 더 묻고(아직 쥠), 반납 뒤에는 받음
        time.sleep(TIMING.retry_interval_s * 2)
        with pytest.raises(SM.SortFailure):
            kwargs["place_retarget"]().switch_zone()
        seen["asked_again"] = len(e.calls) == calls + 1
        e.zones["HZ_CELL_2"].holder = "NONE"
        time.sleep(TIMING.retry_interval_s * 2)
        kwargs["place_retarget"]().switch_zone()
        wait.end("retargeted")

        backend.holding_object = False
        backend.placed_bin_id = "P1-A"
        return 5
    backend.execute = execute
    try:
        t578.slot_table(node)

        result = t538.run_goal(node, "BOLT_A", 1)

        assert result.status == "SUCCEEDED" and not node._estop_latched
        assert (seen["wait"].why, seen["wait"].wait_s) == ("zone_lock_held_by_other", SM.PLACE_RETARGET_WAIT_S)
        assert seen["skipped"] and seen["asked_again"]
        assert node._zone_lock.held()[0] == "HZ_CELL_2" and ("HZ_CELL_1", "RELEASE", "L1") in e.actions()
        refused = t538.events_of(events, "zone_lock_goal_refused")
        assert [r["why"] for r in refused] == ["zone_lock_held_by_other"]
        assert len(t538.events_of(events, "place_retarget")) == 1
        assert len(t538.events_of(events, "zone_lock_not_granted")) == 1     # 첫 거절만
        assert False in belt.running and belt.running[-1] is True and not node._place_waiting
    finally:
        node.destroy_node()


@pytest.mark.parametrize("break_e", ["agent_off", "service_unavailable"])
def test_node_does_not_wait_for_zone_refusals_that_cannot_clear(ros, tmp_path, break_e):
    """수신기: AGENT_OFF·서비스 없음으로 못 받으면 기다림을 주지 않고 ZONE_LOCK_NOT_GRANTED, 든 채 잠금(지금 동작)."""
    e = t578.FakeE()
    node, backend, events = zone_wait_node(tmp_path, e)
    seen = {}

    def execute(request, publish, cancel_requested, *args, **kwargs):
        backend.holding_object = True
        moved_to_cell_2(node, e)
        if break_e == "agent_off":
            e.off = True
        else:
            e.fail = "SERVICE_UNAVAILABLE"
        try:
            kwargs["place_retarget"]().switch_zone()
        finally:
            seen["wait"] = kwargs["place_wait"]()
    backend.execute = execute
    try:
        t578.slot_table(node)

        result = t538.run_goal(node, "BOLT_A", 1)

        assert (result.status, result.reason) == ("FAILED", "ZONE_LOCK_NOT_GRANTED") and seen["wait"] is None
        assert node._estop_latched and node._lock_cause == SM.LOCK_HOLDING_AT_HOME
        assert [r["why"] for r in t538.events_of(events, "zone_lock_goal_refused")] == [ZONE_REFUSED_WHY]
    finally:
        node.destroy_node()


def test_node_zone_wait_zero_keeps_the_old_behaviour(ros, tmp_path):
    """place_retarget_wait_s = 0이면 이동 로봇이 쥐고 있어도 기다림 없이 바로 실패(지금 동작)."""
    e = t578.FakeE()
    node, backend, _ = zone_wait_node(tmp_path, e)
    node._place_retarget_wait_s = 0.
    seen = {}

    def execute(request, publish, cancel_requested, *args, **kwargs):
        backend.holding_object = True
        moved_to_cell_2(node, e)
        try:
            kwargs["place_retarget"]().switch_zone()
        finally:
            seen["wait"] = kwargs["place_wait"]()
    backend.execute = execute
    try:
        t578.slot_table(node)

        result = t538.run_goal(node, "BOLT_A", 1)

        assert result.reason == "ZONE_LOCK_NOT_GRANTED" and seen["wait"] is None and node._estop_latched
    finally:
        node.destroy_node()
