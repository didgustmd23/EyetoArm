"""#700(A 결정 2026-12-10): 닫기 취소 뒤 빈손을 「쥐고 있음」으로 보지 않는다(#699).

실제로 난 일(#697 회차): 접근 때 0.62 rad로 좁힌 그리퍼가 볼트에 닿기 전에 `TRACK_LOST`로 닫기가 취소되자, 관절값만
보던 판정이 빈손을 쥠으로 보아 E-STOP이 걸렸다. 접촉 하한(`k_min_for`: M3 0.700, M6 0.593) 아래이고 접촉이 없었으면
쥠이 아니다. 하한 이상, 접촉이 있었던 경우, 부품 종류를 모르는 경로는 예전대로 쥠이다. Gazebo·제어기는 쓰지 않는다.
"""
from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("action_msgs.msg")
import test_track_stream_tracker as base  # noqa: E402  (가짜 월드·팔·목표)
from action_msgs.msg import GoalStatus  # noqa: E402

from robot_server_package import sort_manager as SM  # noqa: E402

NEW = base.NEW


class RunningGrip:
    """아직 끝나지 않은 그리퍼 목표. 취소하면 CANCELED 결과가 온다."""

    def __init__(self, stalled=False):
        self.canceled, self.stalled = False, stalled

    def get_result_async(self):
        return self

    def done(self):
        return self.canceled

    def cancel_goal_async(self):
        self.canceled = True

    def result(self):
        return SimpleNamespace(status=GoalStatus.STATUS_CANCELED, result=SimpleNamespace(stalled=self.stalled))


def canceling(monkeypatch, part, joint, *, contact=False, stalled=False, command=None):
    """부품 종류 part의 목표 중, 관절 joint에서 진행 중인 닫기 명령이 있는 실행기."""
    ex, world = base.make(NEW, moving=True, monkeypatch=monkeypatch)
    ex._goal_part, ex._contact_seen = part, contact
    ex.arm.state[ex.demo.GRIPPER_JOINT] = joint
    ex.active_grip = RunningGrip(stalled)
    ex._active_grip_target = ex.demo.GRIP_CLOSED if command is None else command
    ex._active_grip_revision = ex._grip_command_revision
    return ex, world


def latched(ex):
    """수신기의 실패 뒤 잠금 판정이 E-STOP을 거는지."""
    receiver = object.__new__(SM.SortGoalReceiver)
    receiver._backend, receiver._feeder, receiver._event_log = ex, None, None
    receiver._note_lock = lambda cause: None
    receiver.get_logger = lambda: SimpleNamespace(warning=lambda text: None, error=lambda text: None)
    return receiver._latch_after_failure("TRACK_LOST")


@pytest.mark.parametrize("part, joint", [("BOLT_A", .62), ("BOLT_A", .699), ("BOLT_B", .55), ("BOLT_B", .592)])
def test_cancel_before_contact_below_k_min_is_not_holding(monkeypatch, part, joint):
    """좁힌 폭·접촉 하한 아래에서 접촉 없이 취소하면 빈손이고 E-STOP이 걸리지 않는다."""
    ex, _ = canceling(monkeypatch, part, joint)

    ex._finish_grip()

    assert ex.holding_object is False and latched(ex) is False
    assert any("not holding" in str(line) for line in ex.node.logs)


@pytest.mark.parametrize("part, joint, kwargs", [
    ("BOLT_A", .62, {"contact": True}),        # 접촉 감시가 접촉을 본 뒤 취소
    ("BOLT_A", .62, {"stalled": True}),        # 제어기가 stalled를 알림
    ("BOLT_A", .701, {}),                      # 접촉 하한 이상
    ("BOLT_B", .60, {}),                       # M6 하한 이상
])
def test_cancel_after_contact_or_above_k_min_keeps_holding(monkeypatch, part, joint, kwargs):
    """접촉이 있었거나 관절이 접촉 하한 이상이면 예전처럼 쥠으로 보고 잠근다."""
    ex, _ = canceling(monkeypatch, part, joint, **kwargs)

    ex._finish_grip()

    assert ex.holding_object is True and latched(ex) is True


def test_unknown_part_keeps_old_behaviour(monkeypatch):
    """목표 밖(재시작·복구)처럼 부품 종류를 모르면 관절값만으로 쥠이다."""
    ex, _ = canceling(monkeypatch, None, .62)

    ex._finish_grip()

    assert ex.holding_object is True


def test_open_gripper_cancel_is_not_holding(monkeypatch):
    """열린 그리퍼(0.05 rad 이하)에서의 취소는 부품 종류와 상관없이 빈손이다."""
    ex, _ = canceling(monkeypatch, None, .03)

    ex._finish_grip()

    assert ex.holding_object is False


def test_track_lost_with_bolt_at_fingertips_does_not_latch(monkeypatch):
    """#697 상황: 손끝 바로 아래에 볼트가 있어 HOME 복귀 때 벌리지 않아도, 닫기 전 취소면 빈손이고 잠그지 않는다."""
    ex, world = canceling(monkeypatch, "BOLT_A", .62)
    tip = ex.demo.forward(ex.chain, ex.arm.q)[:3, 3] - np.array([0., 0., ex.demo.FINGER_REACH])
    world.base = tip + [0., 0., .005]
    ex._goal_tracker = base.SimTracker(world)

    ex._return_home(base.goal(world, part_class="BOLT_A", place_bin="BOLT_A"), "failure:TRACK_LOST", retreat=True)

    assert ("start_grip",) not in ex.arm.log                      # 부품이 가까워 벌리지 않음(#380 규칙 그대로)
    assert ex.holding_object is False and latched(ex) is False


@pytest.mark.parametrize("outcome", ["ok", "error"])
def test_execute_knows_the_part_only_while_the_goal_runs(monkeypatch, outcome):
    """execute는 목표 동안만 부품 종류를 알고, 성공이든 실패든 끝나면 지운다."""
    ex, world = base.make(NEW, moving=True, track=True, monkeypatch=monkeypatch)
    seen = []

    def run(*args, **kwargs):
        seen.append(ex._goal_part)
        if outcome == "error":
            raise NEW.SortFailure("TRACK_LOST")
        return 1
    monkeypatch.setattr(ex, "_pick_and_place", run)
    goal = base.goal(world, part_class="BOLT_A", place_bin="BOLT_A", place_position_mm=[720., -50., 150.])

    if outcome == "error":
        with pytest.raises(NEW.SortFailure):
            ex.execute(goal, lambda stage: None, lambda: False)
    else:
        assert ex.execute(goal, lambda stage: None, lambda: False) == 1

    assert seen == ["BOLT_A"] and ex._goal_part is None
