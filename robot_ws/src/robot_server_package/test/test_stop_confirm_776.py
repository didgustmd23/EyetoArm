"""#776: 쉬고 난 뒤 첫 정지 확인이 확인 시작 전 표본 하나로 몇 ms 만에 STOP_UNCONFIRMED를 내던 문제와,
미뤄 둔 HOME(#463 Q6)이 끝났는데도 멈춰 있던 관절값으로 HOME이 아니라고 보던 문제를 막는지 본다.

판정기 시험은 ROS 없이 돈다. 실행기 시험은 test_track_stream_tracker의 가짜 세계를 쓰고, 수신기 시험은
test_stop_recovery의 수신기 구성을 쓴다. Gazebo·제어기는 쓰지 않는다.
"""
from __future__ import annotations

import time
from types import SimpleNamespace as N

import numpy as np
import pytest

from robot_server_package.stop_detector import STOP_LIMIT_NS, STOP_REAL_FACTOR, STOP_WINDOW_NS, StopDetector

SEC = 1_000_000_000
MS = 1_000_000
JOINTS = ("a", "b")
HOME = (0.0, -1.57)          # HOME 자세(값은 예시, 같은 자세면 충분)
PLACE = (0.9, -1.20)         # 놓기 자세(HOME과 1e-3 rad 넘게 다르면 충분)


class StopUnconfirmed(Exception):
    """판정기 반복문 시험에서 쓰는 STOP_UNCONFIRMED 대신."""


def confirm(detector, samples):
    """gazebo_sort_executor._confirm_stopped 반복문을 그대로 돌린다. spin 한 번에 표본 하나를 넣는다.
    정지를 확인하면 spin 횟수, 못 하면 StopUnconfirmed."""
    queue = list(samples)
    detector.reset()
    wall_end = time.monotonic() + STOP_LIMIT_NS / 1e9 * STOP_REAL_FACTOR
    spins = 0
    while not detector.stopped() and time.monotonic() < wall_end and queue:
        if detector.span_ns() >= STOP_LIMIT_NS:
            break
        stamp, pose = queue.pop(0)
        detector.add(stamp, dict(zip(JOINTS, pose)))
        spins += 1
    if not detector.stopped():
        raise StopUnconfirmed(f"spin {spins}, span {detector.span_ns() / SEC:.3f} s")
    return spins


def fresh(t0_s, n=400, step_s=.002, pose=HOME):
    """t0_s부터 2 ms(SIM) 간격의 같은 자세 표본(/joint_states 500 Hz와 같은 간격)."""
    return [(int((t0_s + i * step_s) * SEC), pose) for i in range(n)]


# ---------------------------------------------------------------- 판정기(ROS 없음)

def test_old_sample_11s_before_is_dropped_and_stop_confirmed():
    """재현 사례 나: 11 s(SIM) 전 놓기 자세 표본 1개 + 새 HOME 표본이면 정지를 확인한다(예전엔 spin 2회 만에 실패)."""
    detector = StopDetector(JOINTS)
    spins = confirm(detector, [(int(643.06 * SEC), PLACE)] + fresh(654.06))
    assert spins > 2
    assert detector.span_ns() < STOP_LIMIT_NS


def test_old_rule_reproduces_the_failure():
    """끊김 규칙을 끄면(예전 판정기) 같은 입력이 spin 2회 만에 STOP_UNCONFIRMED가 된다(시험이 결함을 잡는지 확인)."""
    detector = StopDetector(JOINTS, gap_ns=10**18)
    with pytest.raises(StopUnconfirmed, match="spin 2,"):
        confirm(detector, [(int(643.06 * SEC), PLACE)] + fresh(654.06))


def test_old_sample_4s_before_still_confirmed():
    """재현 사례 라: 4 s(SIM) 전 놓기 자세 표본 1개 + 새 표본도 정지 확인(예전과 같음)."""
    confirm(StopDetector(JOINTS), [(int(650.06 * SEC), PLACE)] + fresh(654.06))


def test_fresh_samples_only_confirmed():
    """재현 사례 가: 새 표본만이면 정지 확인(예전과 같음)."""
    confirm(StopDetector(JOINTS), fresh(654.06))


def test_moving_arm_after_gap_is_not_stopped():
    """끊긴 뒤 새 표본에서 팔이 움직이면 정지가 아니다(끊김 규칙이 움직임을 숨기지 않음)."""
    detector = StopDetector(JOINTS)
    detector.add(1 * SEC, dict(zip(JOINTS, HOME)))
    for i in range(200):
        t = 10 * SEC + i * 2 * MS
        detector.add(t, {"a": i * 1e-3, "b": 0.})
    assert not detector.stopped()


def test_gap_restarts_span_and_window():
    """정지 창보다 긴 끊김 뒤에는 span과 창을 끊긴 뒤 표본부터 다시 센다. 창 안의 간격은 끊김이 아니다."""
    detector = StopDetector(JOINTS)
    detector.add(0, dict(zip(JOINTS, HOME)))
    detector.add(STOP_WINDOW_NS, dict(zip(JOINTS, HOME)))           # 창과 같은 간격: 끊김 아님
    assert detector.span_ns() == STOP_WINDOW_NS
    detector.add(2 * STOP_WINDOW_NS + 1, dict(zip(JOINTS, HOME)))   # 창보다 긺: 끊김
    assert len(detector._samples) == 1 and detector.span_ns() == 0


# ---------------------------------------------------------------- 실행기(가짜 세계)

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("action_msgs.msg")
import test_track_stream_tracker as base  # noqa: E402  (가짜 세계·팔·목표)
import test_stop_recovery as recv  # noqa: E402  (수신기 구성)
from test_stop_recovery import ros  # noqa: E402,F401  (rclpy 문맥 fixture)
from test_cycle_time_463 import moving_pick  # noqa: E402

NEW = base.NEW


def joint_message(ex, stamp_ns, pose):
    """팔 관절 전부를 pose 하나로 채운 /joint_states 대역."""
    values = list(pose) + [0.] * (len(ex.demo.JOINTS) - len(pose))
    return N(header=N(stamp=N(sec=stamp_ns // SEC, nanosec=stamp_ns % SEC)),
             name=list(ex.demo.JOINTS), position=values)


def feeding_spin(ex, monkeypatch, samples):
    """spin_once 한 번에 표본 하나를 _observe_velocity로 넣는 가짜 rclpy를 실행기 모듈에 붙인다."""
    queue = list(samples)

    def spin_once(node, timeout_sec=0):
        if queue:
            stamp, pose = queue.pop(0)
            ex._observe_velocity(joint_message(ex, stamp, pose))

    monkeypatch.setattr(NEW, "rclpy", N(spin_once=spin_once, spin_until_future_complete=lambda *a, **k: None))


def test_executor_confirm_stopped_ignores_sample_from_before_idle(monkeypatch):
    """실행기의 실제 _confirm_stopped: 11 s 전 놓기 자세 표본 1개 + 새 표본이면 STOP_UNCONFIRMED 없이 끝난다."""
    ex, world = base.make(NEW, monkeypatch=monkeypatch)
    del ex._confirm_stopped                       # make()가 막아 둔 실제 메서드를 씀
    place = (.9, -1.2, 1.3, -1.7, -1.57, .4)
    home = tuple(NEW.HOME_JOINTS)
    feeding_spin(ex, monkeypatch, [(int(643.06 * SEC), place)] + fresh(654.06, pose=home))
    ex._confirm_stopped()


def test_halt_deferred_confirm_ignores_sample_from_before_idle(monkeypatch):
    """halt_deferred도 같은 정지 확인을 쓴다: 쉬기 전 표본 1개가 있어도 STOP_UNCONFIRMED가 나지 않는다."""
    ex, world, result, log = moving_pick(monkeypatch)
    assert result[0] == "ok", result
    ex.arm.trajectory.hold = ex.arm.gripper.hold = True
    ex._home_after_success(base.goal(world))
    del ex._confirm_stopped
    place = (.9, -1.2, 1.3, -1.7, -1.57, .4)
    feeding_spin(ex, monkeypatch, [(int(643.06 * SEC), place)] + fresh(654.06, pose=tuple(NEW.HOME_JOINTS)))
    assert ex.halt_deferred() is False


def deferred_home_done(monkeypatch, finished=True):
    """성공 뒤 HOME 궤적을 기다리지 않고 보낸 실행기. 가짜 팔 관절값은 놓기 자세에 멈춰 있게 되돌리고,
    정지 확인(spin)을 하면 HOME 관절값을 새로 받게 한다. finished: 그 HOME 궤적이 끝났는지."""
    ex, world, result, log = moving_pick(monkeypatch)
    assert result[0] == "ok", result
    ex.arm.trajectory.hold = ex.arm.gripper.hold = not finished
    ex._home_after_success(base.goal(world))
    assert ex._deferred_arm is not None

    stale = ex.home + np.array([.3, -.2, .2, 0., 0., .1])
    ex.arm.q = stale.copy()                       # 목표 사이에 spin이 없어 관절값이 멈춰 있음
    stops = []

    def confirm_stopped():
        stops.append(1)
        ex.arm.q = ex.home.copy()                 # spin하면서 지금(HOME) 관절값을 받음

    ex._confirm_stopped = confirm_stopped
    ex.stops = stops
    return ex, world


def test_at_home_after_finished_deferred_home(monkeypatch):
    """미뤄 둔 HOME이 끝났으면 at_home은 관절값을 새로 받은 뒤 참이고, 그 궤적은 잊는다(예전엔 멈춘 관절값으로 거짓)."""
    ex, world = deferred_home_done(monkeypatch)
    assert ex.at_home()
    assert ex.stops == [1] and ex._deferred_arm is None and ex._deferred_grip is None
    assert ex.last_seen_at_home()


def test_at_home_waits_for_running_deferred_home_and_fails_loudly(monkeypatch):
    """미뤄 둔 HOME이 제한 시간 안에 끝나지 않으면 HOME이라고 보지 않고 STOP_UNCONFIRMED를 낸다(삼키지 않음)."""
    ex, world = deferred_home_done(monkeypatch, finished=False)
    waited = []
    monkeypatch.setattr(NEW, "rclpy", N(spin_once=lambda *a, **k: None,
                                        spin_until_future_complete=lambda node, f, timeout_sec=0: waited.append(timeout_sec)))
    with pytest.raises(NEW.SortFailure, match="STOP_UNCONFIRMED"):
        ex.at_home()
    assert waited == [STOP_LIMIT_NS / 1e9 * STOP_REAL_FACTOR]
    assert ex._deferred_arm is not None           # 끝나지 않은 궤적은 halt_deferred가 멈출 수 있게 남김


def test_at_home_after_unsuccessful_deferred_home_uses_fresh_joints(monkeypatch):
    """미뤄 둔 HOME이 성공 아닌 상태로 끝나면 기록을 남기고, 새로 받은 관절값으로만 판단한다."""
    ex, world = deferred_home_done(monkeypatch)
    ex._deferred_arm.get_result_async = lambda: base.FakeFuture(N(status=6, result=N(stalled=False)))   # ABORTED

    def confirm_stopped():
        ex.arm.q = ex.home + .05                  # 실제로는 HOME에 닿지 못함
    ex._confirm_stopped = confirm_stopped
    assert not ex.at_home()
    assert any("deferred arm ended status=6" in str(m) for m in ex.node.logs)


def test_zone_release_home_check_passes_after_finished_deferred_home(ros, monkeypatch):
    """#776 경로: 미뤄 둔 HOME이 끝난 뒤 자리가 바뀌어 구역을 반납할 때, HOME 확인(_zone_go_home)이 move_home 없이
    AT_HOME으로 통과하고 런을 잠그지 않는다."""
    ex, world = deferred_home_done(monkeypatch)
    moves = []

    def move_home():
        moves.append(1)
        raise NEW.SortFailure("STOP_UNCONFIRMED")   # 예전 길(멈춘 관절값 → move_home)로 가면 잠김
    ex.move_home = move_home

    node = recv.receiver(ex)
    try:
        assert node._zone_go_home() is True
        assert moves == [] and not node._recovery_required
    finally:
        node.destroy_node()


def test_zone_release_with_unfinished_deferred_home_defers_without_lock(ros, monkeypatch):
    """미뤄 둔 HOME을 제한 시간 안에 확인하지 못하면 구역 반납 HOME 확인은 거짓(반납 보류)이고 런을 잠그지 않는다."""
    ex, world = deferred_home_done(monkeypatch, finished=False)
    monkeypatch.setattr(NEW, "rclpy", N(spin_once=lambda *a, **k: None,
                                        spin_until_future_complete=lambda *a, **k: None))
    node = recv.receiver(ex)
    try:
        assert node._zone_go_home() is False
        assert not node._recovery_required
    finally:
        node.destroy_node()
