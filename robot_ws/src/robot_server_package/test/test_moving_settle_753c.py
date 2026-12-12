"""#753c: 움직이는 부품을 따라 잡는 단계에서만 관절 정착 대기에 SIM 시간 상한을 둔다(Gazebo 없이 가짜 팔·세계)."""
import math

import numpy as np
import pytest

import test_track_stream_tracker as base

NEW = base.NEW
SEC = base.SEC


class Events:
    """실행기 사건 기록 대체: (사건, 필드) 목록."""

    def __init__(self):
        self.items = []

    def record(self, event, **fields):
        self.items.append((event, fields))


def lagging(ex, error_rad):
    """관절이 목표에서 error_rad만큼 늘 떨어져 있는 팔(정착하지 않음)로 바꾸고 실제 _arm_follow를 쓰게 한다."""
    ex.arm.joints = lambda: ex.arm.q + error_rad
    ex.arm.follow = ex._arm_follow
    ex.event_log = Events()


def settle_warnings(ex):
    """노드 로그 중 따라 잡기 정착 상한 경고 줄."""
    return [line for line in ex.node.logs if "MOVING_SETTLE_LIMIT" in str(line)]


def test_default_moving_settle_limit_is_0_3_s():
    """기본 상한은 새 값 0.3 s(SIM)이고, 정지 동작의 벽시계 상한 30 s는 그대로다."""
    assert NEW.MOVING_SETTLE_MAX_S == pytest.approx(.3)
    assert NEW.ARM_SETTLE_MAX_S == pytest.approx(30.)


@pytest.mark.parametrize("value", [-.1, math.inf, math.nan])
def test_bad_moving_settle_limit_is_refused(value):
    """음수·무한·NaN 상한은 실행기를 만들 때 ValueError."""
    dummy = base.World.__new__(base.World)
    dummy.ns = 0
    with pytest.raises(ValueError, match="moving_settle_max_s"):
        NEW.GazeboSortExecutor(base.FakeNode(dummy), base.ROOT, moving=True, moving_settle_max_s=value)


def test_settle_limit_reached_goes_on_with_a_warning(monkeypatch):
    """따라 잡기 단계에서 관절이 정착하지 않으면 SIM 0.3 s 뒤 경고 한 줄·사건을 남기고 남은 오차를 돌려주며 진행한다."""
    ex, world = base.make(NEW, moving=True, world_kw={"belt_y_mps": .01}, monkeypatch=monkeypatch)
    lagging(ex, .005)
    g = base.goal(world)
    target = ex.arm.q.copy()

    ex._settle_limit = (g, ex.moving_settle_max_ns)
    start = world.ns
    error = ex._arm_follow([target], .16)
    waited = (world.ns - start) / SEC

    assert error == pytest.approx(.005)
    assert .3 <= waited < .5
    assert len(settle_warnings(ex)) == 1 and "goal=g-1" in settle_warnings(ex)[0]
    assert [e for e, _ in ex.event_log.items] == ["moving_settle_limit"]
    assert ex.event_log.items[0][1]["limit_ns"] == 300_000_000


def test_settle_limit_then_large_error_still_fails_tracking(monkeypatch):
    """상한에 닿은 뒤 오차가 0.015 rad를 넘으면 _follow가 예전처럼 ARM_TRACKING_ERROR로 실패한다."""
    ex, world = base.make(NEW, moving=True, world_kw={"belt_y_mps": .01}, monkeypatch=monkeypatch)
    lagging(ex, .02)
    g = base.goal(world)

    ex._settle_limit = (g, ex.moving_settle_max_ns)
    with pytest.raises(NEW.SortFailure, match="ARM_TRACKING_ERROR"):
        ex._follow([ex.arm.q.copy()], .32)
    assert len(settle_warnings(ex)) == 1


def test_stationary_follow_keeps_the_wall_limit(monkeypatch):
    """상한을 정하지 않은 동작(HOME·놓기 등)은 SIM 상한 없이 벽시계 상한까지 기다리고 경고도 없다."""
    ex, world = base.make(NEW, moving=True, world_kw={"belt_y_mps": .01}, monkeypatch=monkeypatch)
    lagging(ex, .005)
    monkeypatch.setattr(NEW, "ARM_SETTLE_MAX_S", .8)   # 30 s를 기다리지 않도록 벽시계 상한만 줄임

    assert ex._settle_limit is None
    start = world.ns
    ex._arm_follow([ex.arm.q.copy()], .16)
    waited = (world.ns - start) / SEC

    assert waited >= .7
    assert settle_warnings(ex) == [] and ex.event_log.items == []


def test_unknown_sim_time_uses_the_wall_limit_only(monkeypatch):
    """SIM 시각을 모르면(0) 따라 잡기 단계라도 벽시계 상한만 쓴다(조용히 끊지 않음)."""
    ex, world = base.make(NEW, moving=True, world_kw={"belt_y_mps": .01}, monkeypatch=monkeypatch)
    lagging(ex, .005)
    monkeypatch.setattr(NEW, "ARM_SETTLE_MAX_S", .8)
    ex._now_ns = lambda: 0

    ex._settle_limit = (base.goal(world), ex.moving_settle_max_ns)
    start = world.ns
    ex._arm_follow([ex.arm.q.copy()], .16)

    assert (world.ns - start) / SEC >= .7
    assert settle_warnings(ex) == []


def test_limit_is_set_only_for_the_moving_grasp_steps(monkeypatch):
    """움직이는 부품 집기에서 상한은 손 높이 줄이기 궤적(.32 s)에만 걸리고 접근·들기·놓기·HOME에는 걸리지 않는다."""
    ex, world = base.make(NEW, moving=True, world_kw={"belt_y_mps": .01}, monkeypatch=monkeypatch)
    fake_follow = ex.arm.follow
    seen = []

    def follow(path, seconds):
        seen.append((round(seconds, 4), ex._settle_limit is not None))
        return fake_follow(path, seconds)

    ex.arm.follow = follow
    result, _ = base.run_pick(ex, world, base.goal(world))

    assert result[0] == "ok"
    step = round(.32 / NEW.ARM_SPEED_MULTIPLIER, 4)
    limited = [s for s, on in seen if on]
    assert len(limited) == 10 and set(limited) == {step}
    assert all(not on for s, on in seen if s != step)
    assert ex._settle_limit is None


def test_limit_is_cleared_when_a_moving_step_fails(monkeypatch):
    """손 높이 줄이기 궤적이 실패해도 상한 표시는 지워져 뒤의 HOME 복귀에는 걸리지 않는다."""
    ex, world = base.make(NEW, moving=True, world_kw={"belt_y_mps": .01}, monkeypatch=monkeypatch)
    fake_follow = ex.arm.follow
    step = .32 / NEW.ARM_SPEED_MULTIPLIER
    after_failure = []

    def follow(path, seconds):
        if after_failure or (math.isclose(seconds, step) and ex._settle_limit is not None
                             and sum(1 for e in ex.arm.log if e[0] == "follow") >= 3):
            after_failure.append(ex._settle_limit)
            if len(after_failure) == 1:
                raise NEW.SortFailure("ARM_TRACKING_ERROR")
        return fake_follow(path, seconds)

    ex.arm.follow = follow
    result, _ = base.run_pick(ex, world, base.goal(world))

    assert result == ("SortFailure", "ARM_TRACKING_ERROR")
    assert ex._settle_limit is None
    assert all(limit is None for limit in after_failure[1:])


def test_deferred_home_end_is_send_time_plus_trajectory(monkeypatch):
    """#753c 구역 넘김 시간 추정용: 성공 뒤 보낸 HOME 궤적의 끝 SIM 시각 = 보낸 시각 + (들기 + HOME) 시간, 다른 명령이
    대신하면 0."""
    ex, world = base.make(NEW, moving=True, world_kw={"belt_y_mps": .01}, monkeypatch=monkeypatch)
    assert ex.deferred_home_end_ns() == 0

    ex.arm.trajectory.hold = True
    sent_ns = world.node_ns
    ex._home_after_success(base.goal(world))
    seconds = (NEW.HOME_LIFT_S + 3.) / NEW.ARM_SPEED_MULTIPLIER
    assert ex.deferred_home_end_ns() == pytest.approx(sent_ns + seconds * SEC, abs=SEC // 10)

    ex._send_async(ex.arm.trajectory, ex._trajectory_goal([ex.home], [1.]))
    assert ex.deferred_home_end_ns() == 0
