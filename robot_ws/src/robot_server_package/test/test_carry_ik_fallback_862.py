"""#862: 움직이는 부품을 잡아 든 뒤 운반 자세 역기구학이 실패해도 쥔 채 멈추지 않는다.

실제로 난 일(12-15 통합 실행, 목표 2c2ccfdc): 잡아 든 실제 관절에서 상자 위 자세를 다시 풀다 일반 RuntimeError가 나
홈 복귀·잠금 없이 볼트를 쥔 채 멈췄다. 이제 다시 풀기가 실패하면 계획 운반 자세를 시작점으로 한 번 더 풀고,
그것도 실패하면 SortFailure("IK_NO_SOLUTION")으로 기존 실패 경로(쥔 채 홈 복귀, 수신기 잠금)를 탄다.
Gazebo·제어기는 쓰지 않는다(가짜 팔·세계).
"""
from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
import test_track_stream_tracker as base  # noqa: E402  (가짜 월드·팔·목표)

from robot_server_package import sort_manager as SM  # noqa: E402

NEW = base.NEW


class Events:
    """실행기 사건 기록 대체: (사건, 필드) 목록."""

    def __init__(self):
        self.items = []

    def record(self, event, **fields):
        self.items.append((event, fields))


def failing_after_grasp(monkeypatch, failures):
    """움직이는 잡기가 끝난 뒤 역기구학 풀이 처음 `failures`번을 RuntimeError로 바꾼 실행기.

    돌려주는 seeds에는 잡기 뒤 풀이마다 (시작 관절, 그때 팔 관절)이 쌓인다."""
    ex, world = base.make(NEW, moving=True, world_kw={"belt_y_mps": .01}, monkeypatch=monkeypatch)
    ex.event_log = Events()
    state = {"armed": False, "left": failures}
    seeds = []

    real_grasp = ex._moving_grasp
    real_solve = ex._solve

    def grasp(*args, **kwargs):
        out = real_grasp(*args, **kwargs)
        state["armed"] = True
        return out

    def solve(position, rotation, seed):
        if state["armed"]:
            seeds.append((np.array(seed, float), ex.arm.joints().copy()))
            if state["left"] > 0:
                state["left"] -= 1
                raise RuntimeError("역기구학 해를 찾지 못했다(작업 범위 밖일 수 있음)")
        return real_solve(position, rotation, seed)

    ex._moving_grasp = grasp
    ex._solve = solve
    return ex, world, seeds


def events(ex, name):
    """실행기 사건 기록 중 이름이 name인 것의 필드 목록."""
    return [fields for event, fields in ex.event_log.items if event == name]


def latched(ex, reason):
    """수신기의 실패 뒤 잠금 판정이 이 실행기 상태에서 E-STOP을 거는지."""
    receiver = object.__new__(SM.SortGoalReceiver)
    receiver._backend, receiver._feeder, receiver._event_log = ex, None, None
    receiver._note_lock = lambda cause: None
    receiver.get_logger = lambda: SimpleNamespace(warning=lambda text: None, error=lambda text: None)
    return receiver._latch_after_failure(reason)


def test_normal_path_solves_from_the_lifted_joints_without_fallback(monkeypatch):
    """정상 경로는 바뀌지 않는다: 잡아 든 실제 관절에서 풀고, 폴백 사건·경고가 없다."""
    ex, world, seeds = failing_after_grasp(monkeypatch, failures=0)

    result, _ = base.run_pick(ex, world, base.goal(world))

    assert result[0] == "ok"
    assert seeds, "잡기 뒤 운반 자세를 풀지 않았다"
    first_seed, joints = seeds[0]
    np.testing.assert_allclose(first_seed, joints)
    assert events(ex, "carry_fallback") == []
    assert not [line for line in ex.node.logs if "CARRY_IK_FALLBACK" in str(line)]


def test_failed_resolve_falls_back_to_the_planned_carry_and_places(monkeypatch):
    """실제 관절에서 다시 풀기가 실패하면 계획 운반 자세를 시작점으로 다시 풀어 그대로 놓는다(경고 1줄, 사건 1건)."""
    ex, world, seeds = failing_after_grasp(monkeypatch, failures=1)

    result, _ = base.run_pick(ex, world, base.goal(world))

    assert result[0] == "ok"
    assert world.attached is None, "부품을 놓지 않았다"
    assert not np.allclose(seeds[1][0], seeds[1][1]), "두 번째 풀이가 계획 자세가 아니라 지금 관절에서 시작했다"
    fallback = events(ex, "carry_fallback")
    assert len(fallback) == 1
    assert fallback[0]["fallback"] == "planned_carry_seed"
    assert "RuntimeError" in fallback[0]["error"]
    assert len([line for line in ex.node.logs if "CARRY_IK_FALLBACK goal=" in str(line)]) == 1


def test_failed_fallback_is_ik_no_solution_and_goes_home_holding(monkeypatch):
    """폴백도 실패하면 IK_NO_SOLUTION 실패로 끝나고, 쥔 채 홈으로 돌아간다(그리퍼를 열지 않음)."""
    ex, world, _ = failing_after_grasp(monkeypatch, failures=2)

    result, log = base.run_pick(ex, world, base.goal(world))

    assert result == ("SortFailure", "IK_NO_SOLUTION")
    assert ex.holding_object
    assert world.attached is not None, "실패 뒤 부품을 놓쳤다"
    follows = [entry for entry in log if entry[0] == "follow"]
    np.testing.assert_allclose(follows[-1][3], np.round(ex.home, 5), atol=1e-9)
    assert any("HOME_RETURN done" in str(line) for line in ex.node.logs)


def test_failed_fallback_latches_while_holding(monkeypatch):
    """폴백도 실패해 IK_NO_SOLUTION으로 끝나면, 쥔 상태라 수신기가 실패 뒤 잠금(E-STOP)을 건다."""
    ex, world, _ = failing_after_grasp(monkeypatch, failures=2)

    result, _ = base.run_pick(ex, world, base.goal(world))

    assert result == ("SortFailure", "IK_NO_SOLUTION")
    assert ex.holding_object
    assert latched(ex, result[1])
