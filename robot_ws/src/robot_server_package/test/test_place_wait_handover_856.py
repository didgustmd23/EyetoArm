"""#856: 쥔 채 HOME에서 새 놓을 곳을 기다리는 동안 쥔 교대 구역에 넘김 요청이 오면 먼저 반납하고 기다림을 잇는다.

12-15 통합 실행(20:24)에서 팔은 BOLT_A를 쥐고 새 상자를 기다리며(class_on_hold) HZ_CELL_1을 쥐었고, 이동 로봇은
HZ_CELL_1을 받아야 HZ_CELL_2를 떠나고, E는 HZ_CELL_2가 비어야 새 파레트를 올려 서로 막혔다(120 s 뒤 실패·든 채 잠금).
팔은 목표 사이에서만 넘김을 처리했기 때문이다. 이제 기다리는 동안에도 관절로 HOME을 확인한 뒤 반납한다. 반납 뒤 새
놓을 곳이 생기면 기존 구역 바꾸기 경로가 그 구역(같은 셀이어도)을 다시 받아 놓는다.

#856 전 코드는 기다리는 동안 반납하지 않아 반납 시험들이 실패한다. 가짜 E·표는 test_arm_zone_lock_578,
수신기 도구는 test_place_table_538·test_zone_switch_wait_794에서 가져온다. Gazebo 없음.
"""
from __future__ import annotations

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("action_msgs.msg")

import test_arm_zone_lock_578 as t578  # noqa: E402  (가짜 E, 구역 표, 잠금 상태 발행)
import test_place_table_538 as t538  # noqa: E402  (표 수신기 가짜, 목표 실행 도구)
import test_stop_recovery as rec  # noqa: E402  (목표 가짜, rclpy 맥락)
from robot_server_package import sort_manager as SM  # noqa: E402
from robot_server_package.arm_zone_lock import ArmZoneLockTiming  # noqa: E402

ros = rec.ros          # rclpy 맥락 fixture
TIMING = ArmZoneLockTiming(retry_interval_s=0.2, max_wait_s=0.3)
SLOT_BINS = {"CELL_1": {"BOLT_A": (.085, -.35)}, "CELL_2": {"BOLT_A": (.085, .35)}}


def handover_node(tmp_path, e):
    """교대 구역 잠금·물류 연동을 켠 관리 수신기(실행 시작함). 돌려주는 것: (노드, 실행기 가짜, 실행 기록)."""
    from std_srvs.srv import Trigger
    backend, events = t538.TableBackend(), rec.Records()
    node = SM.SortGoalReceiver(f"/sort_part_test_856_{rec.uuid.uuid4().hex[:8]}", backend,
                               tmp_path / "run.sqlite", None, events, logistics=True,
                               zone_lock_enabled=True, zone_of_slot=t578.ZONES, zone_lock_call=e,
                               zone_lock_timing=TIMING, slot_bins=SLOT_BINS, place_retarget_wait_s=30.)
    node._start_timer.cancel()
    node._home_checked = True
    node._discard_vision_detections = lambda reason: (True, "ok")
    assert node._start_run(None, Trigger.Response()).message == "RUN_STARTED"
    return node, backend, events


def bolt_a_on_hold(node):
    """집은 뒤 BOLT_A가 HOLD(active = false, 세대 2)로 바뀜: 새 놓을 곳이 없다(12-15 20:24 장면)."""
    from eyetoarm_interfaces.msg import PlaceTable, PlaceTableEntry
    entries = []
    for part, slot in (("BOLT_A", "CELL_1"), ("BOLT_B", "CELL_1"), ("NUT", "CELL_NUT")):
        raw = t538.row(part, 2, active=part != "BOLT_A")
        entries.append(PlaceTableEntry(**{**vars(raw), "slot_id": slot if raw.active else ""}))
    node._on_place_table(PlaceTable(publish_stamp_ns=2, entries=entries))


def handover_requested(node, e, zone="HZ_CELL_1"):
    """이동 로봇이 팔이 쥔 구역의 넘김을 청함(E 잠금 상태 발행)."""
    e.zones[zone].handover = True
    t578.state(node, zone, "ARM", True)


def handover_done(node, e, zone="HZ_CELL_1"):
    """이동 로봇이 일을 마치고 구역을 비움(넘김 요청 끝)."""
    e.zones[zone].handover = False
    e.zones[zone].holder = "NONE"
    t578.state(node, zone, "NONE", False)


def waiting_goal(node, backend, during):
    """실행기 가짜: 집은 뒤 BOLT_A가 HOLD → 놓을 곳 없음 → 기다림 시작 → `during(kwargs, seen)` → 기다림 끝.
    during이 돌려준 놓을 곳이 있으면 구역을 바꾸고 놓아 성공, 없으면 PLACE_TABLE_STALE. 돌려주는 것: 본 것 사전."""
    seen = {}

    def execute(request, publish, cancel_requested, *args, **kwargs):
        backend.holding_object = True
        bolt_a_on_hold(node)
        assert kwargs["place_table_current"]() is False
        assert kwargs["place_retarget"]() is None
        wait = seen["wait"] = kwargs["place_wait"]()
        wait.begin()

        target = during(kwargs, seen)
        wait.end("retargeted" if target is not None else "timeout")
        if target is None:
            raise SM.SortFailure("PLACE_TABLE_STALE")
        if target.switch_zone is not None:     # 같은 구역을 쥐고 있으면 바꿀 것 없음
            target.switch_zone()
        backend.holding_object = False
        backend.placed_bin_id = "P2-A"
        return 5
    backend.execute = execute
    return seen


def test_handover_while_waiting_releases_with_joint_home_check(ros, tmp_path):
    """기다리는 중 넘김 요청: 관절로만 HOME 확인(기본 확인의 refresh_hold 없음) → 반납, 기다림은 이어짐, 잠금 없음.
    반납 뒤에는 다시 묻지 않고, 기록은 반납·넘김 반납 한 번씩."""
    e = t578.FakeE()
    node, backend, events = handover_node(tmp_path, e)

    def during(kwargs, seen):
        handover_requested(node, e)
        backend.calls.clear()
        assert kwargs["place_retarget"]() is None
        seen["calls"] = list(backend.calls)
        seen["held"] = node._zone_lock.held()
        seen["waiting"] = kwargs["place_wait"]() is not None and node._place_waiting
        assert kwargs["place_retarget"]() is None        # 반납 뒤 다시 불러도 아무것도 안 함
        seen["calls_after"] = list(backend.calls)
        return None
    seen = waiting_goal(node, backend, during)
    try:
        t578.slot_table(node)

        result = t538.run_goal(node, "BOLT_A", 1)

        assert seen["wait"].why == "class_on_hold"
        assert seen["calls"] == ["at_home"] and seen["calls_after"] == ["at_home"]
        assert seen["held"] is None and seen["waiting"]
        assert ("HZ_CELL_1", "RELEASE", "L1") in e.actions()
        assert [r["why"] for r in t538.events_of(events, "zone_lock_released")] == ["handover"]
        handed = t538.events_of(events, "place_wait_zone_handover")
        assert len(handed) == 1 and (handed[0]["zone_id"], handed[0]["lease_id"], handed[0]["why"]) == \
            ("HZ_CELL_1", "L1", "class_on_hold")
        # 이 시험은 기다림 상한까지 새 놓을 곳이 없는 경우: 지금처럼 실패·든 채 잠금(반납과 무관)
        assert result.reason == "PLACE_TABLE_STALE"
    finally:
        node.destroy_node()


@pytest.mark.parametrize("new_slot, zone, lease", [("CELL_2", "HZ_CELL_2", "L2"), ("CELL_1", "HZ_CELL_1", "L2")])
def test_after_handover_new_bin_acquires_the_zone_and_places(ros, tmp_path, new_slot, zone, lease):
    """반납 뒤 새 놓을 곳이 다른 구역(CELL_2)이든 같은 구역(CELL_1)이든 그 구역을 새로 받아 놓고 성공, 잠금 없음."""
    e = t578.FakeE()
    node, backend, events = handover_node(tmp_path, e)

    def during(kwargs, seen):
        handover_requested(node, e)
        assert kwargs["place_retarget"]() is None and node._zone_lock.held() is None
        handover_done(node, e)
        t578.slot_table(node, a=new_slot, stamp=3, generation=3)
        return kwargs["place_retarget"]()
    seen = waiting_goal(node, backend, during)
    try:
        t578.slot_table(node)

        result = t538.run_goal(node, "BOLT_A", 1)

        assert result.status == "SUCCEEDED" and not node._estop_latched
        assert node._zone_lock.held()[:2] == (zone, lease)
        assert e.actions().count(("HZ_CELL_1", "RELEASE", "L1")) == 1
        assert len(t538.events_of(events, "place_wait_zone_handover")) == 1
        assert len(t538.events_of(events, "place_retarget")) == 1
    finally:
        node.destroy_node()


def test_handover_while_waiting_without_home_keeps_the_zone(ros, tmp_path):
    """기다리는 중 넘김 요청이 왔지만 관절이 HOME이 아님: 반납하지 않고 쥔 채 기다림(보류 기록 한 번), 잠금 없음.
    다시 물어도 보류 기록은 쌓이지 않고, 새 놓을 곳이 생기면 같은 구역에 놓아 성공."""
    e = t578.FakeE()
    node, backend, events = handover_node(tmp_path, e)

    def during(kwargs, seen):
        handover_requested(node, e)
        backend.home = False
        assert kwargs["place_retarget"]() is None
        assert kwargs["place_retarget"]() is None
        seen["held"] = node._zone_lock.held()
        seen["latched"] = node._estop_latched
        backend.home = True
        e.zones["HZ_CELL_1"].handover = False
        t578.state(node, "HZ_CELL_1", "ARM", False)      # 넘김 요청이 거둬짐
        t578.slot_table(node, stamp=3, generation=3)
        return kwargs["place_retarget"]()
    seen = waiting_goal(node, backend, during)
    try:
        t578.slot_table(node)

        result = t538.run_goal(node, "BOLT_A", 1)

        assert seen["held"][:2] == ("HZ_CELL_1", "L1") and not seen["latched"]
        assert ("HZ_CELL_1", "RELEASE", "L1") not in e.actions()
        deferred = t538.events_of(events, "zone_lock_release_deferred")
        assert len(deferred) == 1 and deferred[0]["why"] == "handover"
        assert t538.events_of(events, "place_wait_zone_handover") == []
        assert result.status == "SUCCEEDED" and not node._estop_latched
    finally:
        node.destroy_node()


def test_home_check_error_while_waiting_keeps_the_zone(ros, tmp_path):
    """기다리는 중 HOME 확인이 오류(정지 확인 못 함 등)면 HOME 아님으로 보고 쥔 채 기다림, 잠금 없음."""
    e = t578.FakeE()
    node, backend, events = handover_node(tmp_path, e)

    def during(kwargs, seen):
        handover_requested(node, e)
        backend.home = SM.SortFailure("STOP_UNCONFIRMED")
        assert kwargs["place_retarget"]() is None
        assert kwargs["place_retarget"]() is None
        seen["held"] = node._zone_lock.held()
        seen["latched"] = node._estop_latched
        return None
    seen = waiting_goal(node, backend, during)
    try:
        t578.slot_table(node)

        t538.run_goal(node, "BOLT_A", 1)

        assert seen["held"][:2] == ("HZ_CELL_1", "L1") and not seen["latched"]
        assert len(t538.events_of(events, "zone_lock_release_deferred")) == 1
        assert t538.events_of(events, "place_wait_zone_handover") == []
    finally:
        node.destroy_node()


def test_no_handover_request_keeps_the_old_wait(ros, tmp_path):
    """넘김 요청이 없으면 지금과 같음: 기다리는 동안 HOME을 묻지 않고 구역을 쥔 채, 새 놓을 곳이 오면 같은 구역에 놓음."""
    e = t578.FakeE()
    node, backend, events = handover_node(tmp_path, e)

    def during(kwargs, seen):
        backend.calls.clear()
        assert kwargs["place_retarget"]() is None
        seen["calls"] = list(backend.calls)
        seen["held"] = node._zone_lock.held()
        t578.slot_table(node, stamp=3, generation=3)
        return kwargs["place_retarget"]()
    seen = waiting_goal(node, backend, during)
    try:
        t578.slot_table(node)

        result = t538.run_goal(node, "BOLT_A", 1)

        assert seen["calls"] == [] and seen["held"][:2] == ("HZ_CELL_1", "L1")
        assert result.status == "SUCCEEDED" and not node._estop_latched
        assert not any(a == "RELEASE" for _z, a, _l in e.actions())
        assert t538.events_of(events, "place_wait_zone_handover") == []
    finally:
        node.destroy_node()


def test_handover_before_the_wait_begins_is_left_to_later(ros, tmp_path):
    """기다림을 시작하기 전(놓기 직전 처음 물을 때, 팔은 상자 위)에는 넘김 요청이 있어도 HOME을 묻지 않고 쥔 채 둔다."""
    e = t578.FakeE()
    node, backend, _ = handover_node(tmp_path, e)
    seen = {}

    def execute(request, publish, cancel_requested, *args, **kwargs):
        backend.holding_object = True
        bolt_a_on_hold(node)
        handover_requested(node, e)
        backend.calls.clear()
        seen["target"] = kwargs["place_retarget"]()
        seen["calls"] = list(backend.calls)
        seen["held"] = node._zone_lock.held()
        raise SM.SortFailure("PLACE_TABLE_STALE")
    backend.execute = execute
    try:
        t578.slot_table(node)

        t538.run_goal(node, "BOLT_A", 1)

        assert seen["target"] is None and seen["calls"] == [] and seen["held"][:2] == ("HZ_CELL_1", "L1")
    finally:
        node.destroy_node()
