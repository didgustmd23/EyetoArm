"""#753c: 구역 넘김에 HOME 이동이 필요한데 목표의 남은 유효 시간이 모자라면, 넘김 전에 곧바로 GOAL_EXPIRED로 거절한다."""
from __future__ import annotations

import math

import pytest

from test_arm_zone_lock_578 import SEC, FakeE, make

# ---------------------------------------------------------------- 잠금 모듈 조회(ROS 없음)


def test_needs_leave_for_other_zone_or_pending_handover():
    """다른 구역을 쥐었거나 쥔 구역에 넘김 요청이 있으면 참, 같은 구역·너트·모르는 자리·아무것도 안 쥠은 거짓."""
    lock, e, _, homes = make()
    assert not lock.needs_leave("CELL_1")              # 아직 아무 구역도 쥐지 않음

    lock.ensure("CELL_1")
    assert not lock.needs_leave("CELL_1")
    assert lock.needs_leave("CELL_2")
    assert not lock.needs_leave("CELL_NUT")            # 너트 자리: 구역 없음, 반납하지 않음
    assert not lock.needs_leave("CELL_9")              # 모르는 자리: ensure가 곧바로 거부

    lock.on_state("HZ_CELL_1", "ARM", True)
    assert lock.needs_leave("CELL_1")


def test_needs_leave_changes_nothing():
    """조회는 E를 부르지도, HOME을 확인하지도, 쥔 구역을 바꾸지도 않는다."""
    lock, e, records, homes = make()
    lock.ensure("CELL_1")
    lock.on_state("HZ_CELL_1", "ARM", True)
    calls, recorded = list(e.calls), list(records)

    assert lock.needs_leave("CELL_2") and lock.needs_leave("CELL_1")

    assert e.calls == calls and records == recorded and homes == []
    assert lock.held()[0] == "HZ_CELL_1"


# ---------------------------------------------------------------- 수신기(ROS)

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("action_msgs.msg")
import test_place_table_538 as pt  # noqa: E402  (표 수신기 가짜)
import test_stop_recovery as rec  # noqa: E402  (목표 가짜, rclpy 맥락)
from test_arm_zone_lock_578 import slot_table, zone_node  # noqa: E402

from robot_server_package import sort_manager as SM  # noqa: E402

ros = rec.ros          # rclpy 맥락 fixture
FIRST = [("HZ_CELL_1", "ACQUIRE", "")]
SWITCH = FIRST + [("HZ_CELL_1", "RELEASE", "L1"), ("HZ_CELL_2", "ACQUIRE", "")]


def run_goal(node, backend, part_class, generation, left_s):
    """남은 유효 시간이 left_s(SIM 초, 수신기 시계 = 실행기 _now_ns 기준)인 관리 목표 하나를 돌린다."""
    request = rec.managed_request(node)
    request.part_class = request.place_bin = part_class
    request.place_table_generation = generation
    request.valid_until_ns = backend.now + int(left_s * SEC)
    return node._execute(rec.FakeHandle(request))


def switching_node(tmp_path, *, at_home):
    """CELL_1 구역을 쥔 뒤 표를 CELL_2로 바꾼 수신기. at_home: 팔이 HOME에 있는지(관절 기준, 읽기 전용 판정).
    돌려주는 것: (노드, 실행기, 기록, E)."""
    e = FakeE()
    node, backend, events_ = zone_node(tmp_path, e)
    slot_table(node)
    assert run_goal(node, backend, "BOLT_A", 1, 600).status == "SUCCEEDED"

    slot_table(node, a="CELL_2", b="CELL_2", stamp=2, generation=2)
    backend.seen_home = at_home
    backend.home = at_home
    backend.calls.clear()
    return node, backend, events_, e


def test_default_switch_time_is_1_8_s():
    """기본 넘김 시간 추정은 1.8 s(SIM): HOME 궤적 1.5 s + 정착·정지 확인 0.3 s."""
    assert SM.ZONE_SWITCH_HOME_S == pytest.approx(1.8)


@pytest.mark.parametrize("value", [-.1, math.inf, math.nan])
def test_bad_switch_time_is_refused(tmp_path, value):
    """음수·무한·NaN 넘김 시간은 수신기를 만들 때 ValueError."""
    with pytest.raises(ValueError, match="zone_switch_home_s"):
        SM.SortGoalReceiver("/sort_part_test_753c", pt.TableBackend(), tmp_path / "run.sqlite", None,
                            rec.Records(), zone_switch_home_s=value)


def test_switch_needed_and_time_short_refuses_at_once(ros, tmp_path):
    """넘김 필요 + 팔이 HOME 아님 + 남은 1.0 s < 1.8 s: HOME·반납·새 구역 잡기 없이 곧바로 EXPIRED/GOAL_EXPIRED."""
    node, backend, events_, e = switching_node(tmp_path, at_home=False)
    try:
        result = run_goal(node, backend, "BOLT_B", 2, 1.0)

        assert (result.status, result.reason) == ("EXPIRED", "GOAL_EXPIRED")
        assert e.actions() == FIRST                          # 반납도 새 구역 요청도 없음
        assert backend.calls == []                           # HOME 확인·이동·실행 없음
        assert node._zone_lock.held()[0] == "HZ_CELL_1"      # 옛 구역은 그대로 쥠
        refused = pt.events_of(events_, "zone_switch_time_refused")
        assert len(refused) == 1
        assert refused[0]["zone_id"] == "HZ_CELL_2" and refused[0]["held_zone_id"] == "HZ_CELL_1"
        assert refused[0]["left_ns"] == SEC and refused[0]["need_ns"] == int(1.8 * SEC)
    finally:
        node.destroy_node()


def test_switch_needed_with_enough_time_switches(ros, tmp_path):
    """넘김 필요 + 팔이 HOME 아님이어도 남은 시간이 넉넉하면(5 s) 예전처럼 HOME → 반납 → 새 구역 잡기 → 실행."""
    node, backend, events_, e = switching_node(tmp_path, at_home=False)
    try:
        assert run_goal(node, backend, "BOLT_B", 2, 5.0).status == "SUCCEEDED"
        assert e.actions() == SWITCH
        assert "move_home" in backend.calls and "execute" in backend.calls
        assert pt.events_of(events_, "zone_switch_time_refused") == []
    finally:
        node.destroy_node()


def test_switch_at_home_keeps_old_behaviour(ros, tmp_path):
    """팔이 이미 HOME이면 넘김에 이동이 없으므로 남은 시간이 짧아도(0.5 s) 예전처럼 넘기고 실행한다."""
    node, backend, events_, e = switching_node(tmp_path, at_home=True)
    try:
        assert run_goal(node, backend, "BOLT_B", 2, .5).status == "SUCCEEDED"
        assert e.actions() == SWITCH
        assert pt.events_of(events_, "zone_switch_time_refused") == []
    finally:
        node.destroy_node()


def test_no_switch_keeps_old_behaviour(ros, tmp_path):
    """넘김이 필요 없는 목표(같은 구역)는 팔이 HOME이 아니고 남은 시간이 짧아도 예전처럼 실행한다."""
    e = FakeE()
    node, backend, events_ = zone_node(tmp_path, e)
    try:
        slot_table(node)
        assert run_goal(node, backend, "BOLT_A", 1, 600).status == "SUCCEEDED"
        backend.seen_home = backend.home = False

        assert run_goal(node, backend, "BOLT_B", 1, .5).status == "SUCCEEDED"
        assert e.actions() == FIRST
        assert pt.events_of(events_, "zone_switch_time_refused") == []
    finally:
        node.destroy_node()


def test_running_deferred_home_is_added_to_the_estimate(ros, tmp_path):
    """0896df11 재현: 앞 목표 성공 뒤 보낸 HOME 궤적이 0.8 s 남았으면 추정은 0.8 + 1.8 = 2.6 s, 남은 1.93 s로는 거절."""
    node, backend, events_, e = switching_node(tmp_path, at_home=False)
    try:
        backend.deferred_home_end_ns = lambda: backend.now + int(.8 * SEC)

        result = run_goal(node, backend, "BOLT_B", 2, 1.93)

        assert (result.status, result.reason) == ("EXPIRED", "GOAL_EXPIRED")
        assert e.actions() == FIRST and backend.calls == []
        refused = pt.events_of(events_, "zone_switch_time_refused")
        assert refused[0]["need_ns"] == int(2.6 * SEC)
    finally:
        node.destroy_node()


def test_finished_deferred_home_needs_no_time(ros, tmp_path):
    """성공 뒤 보낸 HOME 궤적의 끝 시각이 지났으면 HOME 이동이 없다고 보고 남은 시간이 짧아도 예전처럼 넘긴다."""
    node, backend, events_, e = switching_node(tmp_path, at_home=False)
    try:
        backend.deferred_home_end_ns = lambda: backend.now - 1
        backend.home = True                                  # 관절 기준 HOME 확인은 통과

        assert run_goal(node, backend, "BOLT_B", 2, .5).status == "SUCCEEDED"
        assert e.actions() == SWITCH and "move_home" not in backend.calls
        assert pt.events_of(events_, "zone_switch_time_refused") == []
    finally:
        node.destroy_node()


def test_same_switch_is_refused_only_once(ros, tmp_path):
    """같은 새 구역으로의 넘김은 한 번만 거절한다: 팔이 HOME 밖에 멈춰 있으면 다음 목표는 예전처럼 넘긴다."""
    node, backend, events_, e = switching_node(tmp_path, at_home=False)
    try:
        assert run_goal(node, backend, "BOLT_B", 2, 1.0).reason == "GOAL_EXPIRED"
        assert run_goal(node, backend, "BOLT_B", 2, 1.0).status == "SUCCEEDED"
        assert e.actions() == SWITCH
        assert len(pt.events_of(events_, "zone_switch_time_refused")) == 1
        assert node._switch_time_refused_zone is None        # 넘김에 성공하면 다시 처음부터
    finally:
        node.destroy_node()


def test_unknown_sim_time_keeps_old_behaviour(ros, tmp_path):
    """수신기 SIM 시각을 모르면(0) 남은 시간을 잴 수 없으므로 거절하지 않는다(넘김은 ensure가 예전처럼 함)."""
    node, backend, events_, e = switching_node(tmp_path, at_home=False)
    try:
        request = rec.managed_request(node)
        request.part_class = request.place_bin = "BOLT_B"
        request.valid_until_ns = backend.now + SEC
        node._table_now_ns = lambda: 0     # 시각 모름이면 표도 오래됨으로 보므로 이 검사만 직접 부른다

        node._refuse_switch_without_time(request, "CELL_2")

        assert pt.events_of(events_, "zone_switch_time_refused") == []
        assert e.actions() == FIRST and backend.calls == []
    finally:
        node.destroy_node()
