"""#858 고침 1: 쥠 판단이 거짓이어도 HOME에서 손끝에 시뮬 부품이 있으면 쥔 것으로 보고 잠근다.

쥠 판단(holding_object)은 그리퍼 명령 결과로만 정해져, 쥐었는데 거짓일 수 있다(닫기 감시가 상한 도달로 다시
닫고 그 명령이 목표에 닿아 끝남, 다시 닫기 취소 등). 그 상태에서 STOP이 오면 예전에는 쥔 채 HOME에 가서
잠그지 않고 성공했고, TCP 화면은 「정지 확인됨」·START 가능이었다(_workspace/858_k 재현 r5).
실행기 시험은 test_track_stream_tracker의 가짜 세계를, 수신기 시험은 test_stop_recovery의 가짜 실행기를 쓴다.
Gazebo·제어기 없음.
"""
from __future__ import annotations

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("action_msgs.msg")
import test_executor_bundle_503 as b503  # noqa: E402  (손끝에 붙은 부품 흉내)
import test_stop_recovery as rec  # noqa: E402  (수신기 가짜)
import test_track_stream_tracker as base  # noqa: E402  (가짜 세계·팔)

from robot_server_package import sort_manager as SM  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

NEW = base.NEW
ros = rec.ros          # 수신기 시험의 rclpy 고정물


def far_part(ex):
    """손끝에서 먼 벨트 위 부품 하나뿐인 시뮬 정답 위치."""
    return lambda: {"part_00": (np.array([.40, -.30, .10]), base.AXIS_X)}


def receiver(backend, tmp_path):
    """기록을 남기는 관리형 수신기(시작 타이머 멈춤, 실행 시작함). A/B 비우기는 늘 성공으로 둔다."""
    events = rec.Records()
    node = SM.SortGoalReceiver(f"/sort_part_test_858_{rec.uuid.uuid4().hex[:8]}", backend,
                               tmp_path / "run.sqlite", None, events)
    node._start_timer.cancel()
    node._home_checked = True
    node._discard_vision_detections = lambda reason: (True, "ok")
    assert node._start_run(None, Trigger.Response()).message == "RUN_STARTED"
    return node, events


class TruthBackend(rec.FakeBackend):
    """HOME 손끝 확인 결과를 정해 두고, 부른 횟수를 세는 수신기용 가짜 실행기."""

    def __init__(self, held=None, error=None):
        super().__init__()
        self.held, self.error, self.probes = held, error, 0

    def held_part_at_home(self):
        self.probes += 1
        if self.error is not None:
            raise self.error
        if self.held is not None:
            self.holding_object = True
        return self.held


# ---------------------------------------------------------------- 실행기: held_part_at_home

def test_held_part_at_home_sets_holding_for_recover(monkeypatch):
    """HOME 손끝에 부품이 있으면 (이름, 거리)를 돌려주고 쥠 판단을 참으로 둔다(~/recover가 놓도록)."""
    ex, _ = base.make(NEW, track=True, monkeypatch=monkeypatch)
    ex.holding_object = False
    ex.sim_poses = b503.part_at_fingertips(ex)

    held = ex.held_part_at_home()

    assert held[0] == "part_supply_x_3" and held[1] == pytest.approx(.005, abs=1e-6)
    assert ex.holding_object is True


def test_held_part_at_home_none_when_part_is_far(monkeypatch):
    """손끝 가까이 부품이 없으면 None이고 쥠 판단을 바꾸지 않는다."""
    ex, _ = base.make(NEW, track=True, monkeypatch=monkeypatch)
    ex.holding_object = False
    ex.sim_poses = far_part(ex)

    assert ex.held_part_at_home() is None
    assert ex.holding_object is False


def test_held_part_at_home_none_without_simulation_poses(monkeypatch):
    """시뮬 정답 위치가 없으면(실기) 목표 추적기가 남아 있어도 늘 None이다(추정 위치로 잠그지 않음)."""
    ex, _ = base.make(NEW, track=True, monkeypatch=monkeypatch)
    ex.holding_object = False
    ex.sim_poses = None
    tip = ex._fingertip()
    ex._goal_tracker = type("Tracker", (), {"pose": lambda self: (tip, None)})()

    assert ex.held_part_at_home() is None
    assert ex.holding_object is False


# ---------------------------------------------------------------- 수신기: STOP·HOME 확인

def test_stop_with_hold_false_but_part_at_fingers_latches(ros, tmp_path, monkeypatch):
    """재현 r5의 반대: 쥠 판단이 거짓인데 HOME 손끝에 부품이 있으면 STOP이 HOLDING_OBJECT_AT_HOME으로
    실패하고 비상 정지 잠금·HOLDING_AT_HOME이 켜지며 get_run의 holding_part가 참이다."""
    ex, _ = base.make(NEW, track=True, monkeypatch=monkeypatch)
    ex.holding_object = False
    ex.sim_poses = b503.part_at_fingertips(ex)
    node, events = receiver(ex, tmp_path)
    try:
        reply = node._stop_run(None, Trigger.Response())

        assert (reply.success, reply.message) == (False, "HOLDING_OBJECT_AT_HOME: E_STOP_LATCHED_USE_RECOVER")
        assert np.allclose(ex.arm.q, NEW.HOME_JOINTS)
        got = node._get_run(None, SM.GetSortRun.Response())
        assert (got.e_stop_latched, got.locked, got.lock_cause, got.holding_part) == (
            True, True, "HOLDING_AT_HOME", True)
        row = next(r for r in events.rows if r["event"] == "holding_latched")
        assert (row["reason"], row["source"], row["part"]) == ("stop_run", "sim_truth", "part_supply_x_3")
    finally:
        node.destroy_node()


def test_stop_without_part_at_fingers_still_stopped(ros, tmp_path, monkeypatch):
    """대조: 손끝 가까이 부품이 없으면 지금처럼 STOPPED_HOME_DATA_DISCARDED이고 잠금이 없다."""
    ex, _ = base.make(NEW, track=True, monkeypatch=monkeypatch)
    ex.holding_object = False
    ex.sim_poses = far_part(ex)
    node, _ = receiver(ex, tmp_path)
    try:
        reply = node._stop_run(None, Trigger.Response())

        assert (reply.success, reply.message) == (True, "STOPPED_HOME_DATA_DISCARDED")
        got = node._get_run(None, SM.GetSortRun.Response())
        assert (got.locked, got.holding_part) == (False, False)
    finally:
        node.destroy_node()


def test_home_check_latches_on_part_at_fingers(ros, tmp_path):
    """HOME 확인도 쥠 판단이 거짓일 때 HOME 손끝 확인으로 부품을 찾으면 잠근다."""
    backend = TruthBackend(held=("part_supply_3", .004))
    node, _ = receiver(backend, tmp_path)
    try:
        assert node._home_check("zone release") is True

        assert backend.probes == 1
        assert node._estop_latched and node._lock_cause == "HOLDING_AT_HOME"
    finally:
        node.destroy_node()


def test_cancel_and_failure_do_not_use_truth(ros, tmp_path):
    """목표 취소·실패의 잠금 판단은 HOME 손끝 확인을 부르지 않는다(벨트 위 볼트 위에서 거짓 잠금 방지)."""
    backend = TruthBackend(held=("part_00", .010))
    node, _ = receiver(backend, tmp_path)
    try:
        assert node._latch_if_holding("cancel") is False
        node._latch_after_failure("CONTROLLER_FAILED")

        assert backend.probes == 0
        assert not node._estop_latched and node._lock_cause == ""
    finally:
        node.destroy_node()


def test_backend_without_truth_keeps_old_behaviour(ros, tmp_path):
    """HOME 손끝 확인이 없는 실행기(실기 대역)는 예전처럼 STOP이 성공하고 잠그지 않는다."""
    backend = rec.FakeBackend()
    node, _ = receiver(backend, tmp_path)
    try:
        reply = node._stop_run(None, Trigger.Response())

        assert (reply.success, reply.message) == (True, "STOPPED_HOME_DATA_DISCARDED")
        assert not node._estop_latched
    finally:
        node.destroy_node()


def test_truth_error_is_logged_and_does_not_latch(ros, tmp_path):
    """HOME 손끝 확인이 예외를 내면 오류를 기록하고 잠그지 않는다(새 거짓 잠금을 만들지 않음)."""
    backend = TruthBackend(error=RuntimeError("poses unavailable"))
    node, _ = receiver(backend, tmp_path)
    errors = []
    node.get_logger = lambda: type("Log", (), {"error": lambda self, m: errors.append(m),
                                                 "warning": lambda self, m: None,
                                                 "info": lambda self, m: None})()
    try:
        reply = node._stop_run(None, Trigger.Response())

        assert (reply.success, reply.message) == (True, "STOPPED_HOME_DATA_DISCARDED")
        assert backend.probes == 1 and not node._estop_latched
        assert any("held part check at home failed" in m and "poses unavailable" in m for m in errors)
    finally:
        node.destroy_node()
