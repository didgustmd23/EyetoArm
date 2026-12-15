"""#851: 빈 그리퍼를 HOME 확인에서 쥠으로 보고 분류 팔에 E-STOP을 걸던 결함.

실제로 난 일(2026-12-15 통합 실행): 목표가 TRACK_LOST로 실패한 뒤 HOME 복귀에서 빈 그리퍼 열기가 0.086 rad에서
취소되어 「접촉 전 취소, 쥔 것 없음」으로 판단했다. 6초 뒤 자리 바꿈으로 교대 구역을 반납하면서 HOME 확인이
refresh_hold_from_joint로 관절값(열림 + 0.05 rad 초과)만 보고 쥠으로 덮어써 HOLDING_AT_HOME E-STOP이 걸렸다.
고친 뒤: 이 실행에서 그리퍼 명령을 낸 적이 있으면 명령 결과로 정한 판단을 관절값으로 덮지 않는다. 재시작 직후(명령
이력 없음)는 예전처럼 관절값으로 판단한다. Gazebo·제어기는 쓰지 않는다.
"""
from __future__ import annotations

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("action_msgs.msg")
import test_track_stream_tracker as base  # noqa: E402  (가짜 세계·팔·목표)
import test_stop_recovery as recv  # noqa: E402  (수신기 구성)
from test_executor_grip_cancel_700 import RunningGrip  # noqa: E402  (취소하면 CANCELED가 오는 그리퍼 목표)
from test_stop_recovery import ros  # noqa: E402,F401  (rclpy 문맥 fixture)

from robot_server_package import sort_manager as SM  # noqa: E402

NEW = base.NEW

PARTIAL_OPEN_RAD = .086     # 실제 로그: 열기가 취소된 관절값(열림 0.0 + 0.05 초과, M3 접촉 하한 0.700 미만)
PICK_NARROWED_RAD = .62     # 접근 때 BOLT_A로 좁힌 폭(PICK_WIDTH_RAD)


def at_home(ex):
    """팔 관절을 고정 HOME에 둔다(HOME 확인이 move_home 없이 AT_HOME으로 지나가게)."""
    ex.arm.q = ex.home.copy()


def failed_goal_opened_partly(monkeypatch):
    """#851 상황의 실행기: BOLT_A 목표가 실패해 HOME 복귀가 빈 그리퍼를 열다가 0.086 rad에서 취소한 뒤.

    가짜 _start_grip을 실제처럼(명령 번호를 올리고 끝나지 않은 그리퍼 목표를 둠) 바꿔, 실제 _return_home ->
    _finish_grip -> _holding_after_unfinished_grip 경로를 그대로 지나게 한다."""
    ex, world = base.make(NEW, moving=True, monkeypatch=monkeypatch)
    ex._goal_part = "BOLT_A"
    ex.arm.state[ex.demo.GRIPPER_JOINT] = PICK_NARROWED_RAD
    monkeypatch.setattr(ex, "_empty_and_closed", lambda: True)    # 로그의 「opening empty gripper」 판단

    def start_grip(position=None):
        # 실제 _start_grip처럼 명령 번호를 올리고, 열기는 다 열리기 전(0.086 rad)에 멈춘 채 끝나지 않는다
        ex._grip_command_revision += 1
        ex._active_grip_revision = ex._grip_command_revision
        ex._active_grip_target = ex.demo.GRIP_CLOSED if position is None else float(position)
        ex.active_grip = RunningGrip()
        ex.arm.state[ex.demo.GRIPPER_JOINT] = PARTIAL_OPEN_RAD
    ex._start_grip = start_grip

    ex._return_home(base.goal(world, part_class="BOLT_A", place_bin="BOLT_A"), "failure:TRACK_LOST", retreat=True)
    ex._goal_part = None                                          # execute가 목표 끝에 지움
    return ex


def test_refresh_after_command_keeps_not_holding(monkeypatch):
    """그리퍼 명령을 낸 뒤 빈손으로 판단했으면 관절이 덜 열려 있어도 refresh_hold_from_joint가 쥠으로 바꾸지 않는다."""
    ex = failed_goal_opened_partly(monkeypatch)
    assert ex.holding_object is False
    assert any("grip canceled before contact part=BOLT_A joint=0.086" in str(line) for line in ex.node.logs)

    assert ex.refresh_hold_from_joint() is False

    assert ex.holding_object is False
    assert any("hold check keeps not holding joint=0.086" in str(line) for line in ex.node.logs)


def test_zone_release_after_cancel_before_contact_does_not_latch(ros, monkeypatch):
    """(가) 접촉 전 취소 뒤 그리퍼가 0.086 rad로 덜 열린 채 교대 구역 반납 HOME 확인을 해도 E-STOP을 걸지 않는다."""
    ex = failed_goal_opened_partly(monkeypatch)
    at_home(ex)
    node = recv.receiver(ex)
    try:
        assert node._zone_go_home() is True
        assert not node._estop_latched and not node._recovery_required and node._lock_cause == ""
        assert ex.holding_object is False
    finally:
        node.destroy_node()


@pytest.mark.parametrize("kwargs", [{"contact": True}, {"stalled": True}])
def test_zone_release_after_grip_with_contact_latches(ros, monkeypatch, kwargs):
    """(나) 접촉(접촉 감시 또는 제어기 stalled)이 있던 쥠 뒤 HOME 확인은 예전처럼 E-STOP을 건다."""
    ex, _ = base.make(NEW, moving=True, monkeypatch=monkeypatch)
    ex._goal_part, ex._contact_seen = "BOLT_A", bool(kwargs.get("contact"))
    ex._grip_command_revision += 1
    ex._active_grip_revision = ex._grip_command_revision
    ex._active_grip_target = ex.demo.GRIP_CLOSED
    ex.active_grip = RunningGrip(stalled=bool(kwargs.get("stalled")))
    ex.arm.state[ex.demo.GRIPPER_JOINT] = PICK_NARROWED_RAD
    ex._finish_grip()
    ex._goal_part = None
    assert ex.holding_object is True

    at_home(ex)
    node = recv.receiver(ex)
    try:
        assert node._zone_go_home() is True
        assert node._estop_latched and node._lock_cause == SM.LOCK_HOLDING_AT_HOME
    finally:
        node.destroy_node()


def test_holding_after_command_stays_holding_even_if_joint_reads_open(monkeypatch):
    """명령 결과로 쥠이면 관절값이 열려 보여도 refresh_hold_from_joint가 쥠을 끄지 않는다(예전과 같음)."""
    ex, _ = base.make(NEW, moving=True, monkeypatch=monkeypatch)
    ex._grip_command_revision += 1
    ex.holding_object = True
    ex.arm.state[ex.demo.GRIPPER_JOINT] = ex.demo.GRIP_OPEN

    assert ex.refresh_hold_from_joint() is True


@pytest.mark.parametrize("joint, held", [(PICK_NARROWED_RAD, True), (PARTIAL_OPEN_RAD, True), (.03, False)])
def test_restart_without_commands_uses_the_joint(monkeypatch, joint, held):
    """재시작 직후(그리퍼 명령 없음)에는 관절값만으로 판단한다: 열림 + 0.05 rad를 넘으면 쥠."""
    ex, _ = base.make(NEW, moving=True, monkeypatch=monkeypatch)
    assert ex._grip_command_revision == 0
    ex.arm.state[ex.demo.GRIPPER_JOINT] = joint

    assert ex.refresh_hold_from_joint() is held


def test_node_start_with_closed_gripper_latches(ros, monkeypatch):
    """(다) 재시작 직후 그리퍼가 닫혀 있으면 시작 HOME 확인이 예전처럼 E-STOP을 건다."""
    ex, _ = base.make(NEW, moving=True, monkeypatch=monkeypatch)
    ex.arm.state[ex.demo.GRIPPER_JOINT] = PICK_NARROWED_RAD
    at_home(ex)
    node = recv.receiver(ex)
    try:
        assert node._home_check("node start") is True
        assert node._estop_latched and node._lock_cause == SM.LOCK_HOLDING_AT_HOME
        assert ex.holding_object is True
    finally:
        node.destroy_node()
