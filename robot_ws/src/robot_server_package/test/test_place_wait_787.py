"""#787(로봇 실행 설계 §5.4 D7 미정 부분, A 결정): 쥔 부품의 놓을 곳이 사라지면 HOME에서 정한 시간 기다렸다가 새 상자에 놓기.

#781 확인 실행(10:16)에서 팔이 볼트 A를 든 사이에 E가 P1을 표에서 내렸고(active = false), 놓기 직전 C가 새 놓을
곳을 찾지 않고(class_on_hold) 바로 PLACE_TABLE_STALE로 실패해 든 채 잠겼다. 새 자리(P2, 세대 11)는 0.42 s 뒤에
올라왔다. 이제 기다리면 풀릴 이유(WAITABLE_WHYS)면 쥔 채 HOME에서 place_retarget_wait_s(SIM 초)까지 새 놓을 곳을
다시 묻고, 받으면 #739 경로로 새 상자에 놓는다. 시간 초과·STOP·취소·비상 정지·종료면 예전처럼 실패 → 든 채 잠금.

#787 전 코드(664b299)에는 PlaceWait·place_wait가 없어서 이 시험들이 실패한다. 실행기 가짜 세계는
test_track_stream_tracker, #739 실행기 도구는 test_place_table_535, 수신기 가짜는 test_place_table_538에서 가져온다.
Gazebo 없음.
"""
from __future__ import annotations

import pytest

import test_place_table_535 as t535
import test_track_stream_tracker as base
from robot_server_package.place_retarget import WAITABLE_WHYS, PlaceWait

NEW = base.NEW
SEC = 1_000_000_000


# ---------------------------------------------------------------- 실행기(rclpy 없음)

class WaitSpy:
    """PlaceWait의 begin·end 호출과 시작 SIM 시각을 남긴다."""

    def __init__(self, world):
        self.world = world
        self.calls = []
        self.start_ns = None
        self.stop = False          # 참이면 interrupted()가 참(비상 정지·종료)

    def make(self, why="class_on_hold", wait_s=30.):
        """기록을 붙인 PlaceWait."""
        def begin():
            self.calls.append("begin")
            self.start_ns = self.world.ns

        return PlaceWait(why, wait_s, begin=begin, end=lambda result: self.calls.append(("end", result)),
                         interrupted=lambda: self.stop)


def waiting_executor(monkeypatch, retarget_after_s=None, wait_s=30.):
    """놓기 직전 세대가 다르고 새 놓을 곳을 처음엔 못 정하는 실행기. `retarget_after_s`(SIM 초)가 지나면 새 상자 P2-B를
    준다(None이면 끝내 못 줌). 돌려주는 것: (실행기, 세계, 손 열기, 기록, WaitSpy, 새 놓을 곳 물은 횟수)."""
    ex, world, calls, log = t535.retarget_executor(monkeypatch, None)
    spy = WaitSpy(world)
    asked = []

    def place_retarget():
        asked.append(world.ns)
        if retarget_after_s is None or spy.start_ns is None:
            return None
        if world.ns - spy.start_ns < retarget_after_s * SEC:
            return None
        return t535.retarget_to(t535.NEW_B)

    ex.place_retarget = place_retarget
    ex.place_wait = lambda: spy.make(wait_s=wait_s)
    return ex, world, calls, log, spy, asked


def rows_of(log, name):
    """실행기 사건 기록 가운데 그 사건."""
    return [r for r in log.rows if r["event"] == name]


def test_executor_waits_at_home_and_places_in_the_new_bin(monkeypatch):
    """기다리는 중에 새 놓을 곳이 오면 쥔 채 HOME에서 기다린 뒤 새 상자에 놓고 성공한다(시작·끝 기록, 끝은 retargeted)."""
    ex, world, calls, log, spy, _ = waiting_executor(monkeypatch, retarget_after_s=2.)

    out, _ = base.run_pick(ex, world, base.goal(world))

    assert out[0] == "ok" and calls == ["release"] and ex.placed_bin_id == "P2-B" and not ex.holding_object
    assert spy.calls == ["begin", ("end", "retargeted")]
    start, end = rows_of(log, "place_wait_start"), rows_of(log, "place_wait_end")
    assert len(start) == 1 and (start[0]["why"], start[0]["wait_s"]) == ("class_on_hold", 30.)
    assert len(end) == 1 and end[0]["result"] == "retargeted" and 1.9 <= end[0]["waited_s"] <= 2.5
    assert rows_of(log, "place_retarget_refused") == [] and len(rows_of(log, "place_retarget")) == 1


def test_executor_waits_at_home_with_the_part(monkeypatch):
    """기다리는 동안 팔은 HOME에 있고 부품을 쥐고 있다(다시 묻는 순간마다 확인)."""
    ex, world, calls, log, spy, _ = waiting_executor(monkeypatch, retarget_after_s=1.)
    during = []
    inner = ex.place_retarget

    def place_retarget():
        if spy.start_ns is not None:
            during.append((ex.holding_object, float(abs(ex.arm.joints() - ex.home).max())))
        return inner()
    ex.place_retarget = place_retarget

    out, _ = base.run_pick(ex, world, base.goal(world))

    assert out[0] == "ok"
    assert during and all(holding and away < .01 for holding, away in during)


def test_executor_timeout_fails_like_before(monkeypatch):
    """시간 안에 새 놓을 곳이 오지 않으면 손을 열지 않고 PLACE_TABLE_STALE(예전과 같음). 끝은 timeout, 기다린 시간 ≈ wait_s."""
    ex, world, calls, log, spy, asked = waiting_executor(monkeypatch, retarget_after_s=None, wait_s=1.)

    out, _ = base.run_pick(ex, world, base.goal(world))

    assert out == ("SortFailure", "PLACE_TABLE_STALE") and calls == [] and ex.holding_object
    assert spy.calls == ["begin", ("end", "timeout")]
    end = rows_of(log, "place_wait_end")
    assert len(end) == 1 and end[0]["result"] == "timeout" and 1. <= end[0]["waited_s"] <= 1.3
    assert [r["why"] for r in rows_of(log, "place_retarget_refused")] == ["no_target"]
    assert 9 <= len(asked) <= 13          # 처음 한 번 + 0.1 s마다


@pytest.mark.parametrize("how", ["stop", "estop"])
def test_executor_stop_during_wait_ends_at_once(monkeypatch, how):
    """기다리는 중 STOP·취소(cancel_requested) 또는 비상 정지·종료(interrupted)가 오면 바로 그만두고 PLACE_TABLE_STALE."""
    ex, world, calls, log, spy, _ = waiting_executor(monkeypatch, retarget_after_s=None, wait_s=30.)
    original = ex._wait_for_place

    def wait_for_place(goal, wait, *args):
        # 시작 0.5 s 뒤 멈춤이 온다. cancel_requested는 기다리기 시작한 뒤에만 바꾼다(그 전 확인은 그대로 통과)
        def late():
            return spy.start_ns is not None and world.ns - spy.start_ns >= SEC // 2
        if how == "stop":
            ex.cancel_requested = late
        else:
            real = ex.arm.wait

            def arm_wait(seconds):
                real(seconds)
                spy.stop = late()
            ex.arm.wait = arm_wait
        return original(goal, wait, *args)
    ex._wait_for_place = wait_for_place

    out, _ = base.run_pick(ex, world, base.goal(world))

    assert out == ("SortFailure", "PLACE_TABLE_STALE") and calls == [] and ex.holding_object
    assert spy.calls == ["begin", ("end", "stopped")]
    end = rows_of(log, "place_wait_end")
    assert len(end) == 1 and end[0]["result"] == "stopped" and end[0]["waited_s"] < 1.


def test_executor_does_not_wait_without_a_place_wait(monkeypatch):
    """place_wait가 None(기다리지 않는 이유·기다림 0)이면 예전처럼 기다림 없이 바로 PLACE_TABLE_STALE."""
    ex, world, calls, log, spy, asked = waiting_executor(monkeypatch, retarget_after_s=0.)
    ex.place_wait = lambda: None

    out, _ = base.run_pick(ex, world, base.goal(world))

    assert out == ("SortFailure", "PLACE_TABLE_STALE") and calls == [] and ex.holding_object
    assert spy.calls == [] and len(asked) == 1
    assert rows_of(log, "place_wait_start") == [] and rows_of(log, "place_wait_end") == []


def test_executor_scene_1016_new_bin_after_0_4_s(monkeypatch):
    """#781 10:16 장면: class_on_hold로 못 정함 → 0.4 s 뒤 새 자리(P2) → 새 상자 P2-B에 놓음, 잠금 없음."""
    ex, world, calls, log, spy, _ = waiting_executor(monkeypatch, retarget_after_s=.4)

    out, _ = base.run_pick(ex, world, base.goal(world))

    assert out[0] == "ok" and ex.placed_bin_id == "P2-B" and not ex.holding_object
    end = rows_of(log, "place_wait_end")
    assert end[0]["result"] == "retargeted" and .35 <= end[0]["waited_s"] <= .6


def test_waitable_reasons():
    """기다릴 이유는 표·계획이 바뀌면 풀리는 셋뿐이다(새 자리 기준값 없음·구역 모름·목표 세대 모름은 아님)."""
    assert WAITABLE_WHYS == {"no_table", "table_stale", "class_on_hold"}


# ---------------------------------------------------------------- 수신기

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("action_msgs.msg")
import test_place_table_538 as t538  # noqa: E402  (표 가짜, 목표 실행 도구)
import test_stop_recovery as rec  # noqa: E402  (목표 가짜, rclpy 맥락)

from robot_server_package import sort_manager as SM  # noqa: E402

ros = rec.ros          # rclpy 맥락 fixture
SLOT_BINS = t538.SLOT_BINS


class Belt:
    """벨트 켜고 끈 기록과 공급 허용 여부를 남기는 공급기 가짜."""

    def __init__(self):
        self.running = []
        self.spawns = []

    def set_running(self, running):
        self.running.append(running)

    def tick(self, spawn_enabled=True):
        self.spawns.append(spawn_enabled)

    def take_nut_arrivals(self):
        return []


def waiting_node(tmp_path, wait_s=30., feeder=None):
    """물류 연동을 켠 관리 수신기(실행 시작함). 돌려주는 것: (노드, 실행기 가짜, 실행 기록)."""
    from std_srvs.srv import Trigger
    backend, events = t538.TableBackend(), rec.Records()
    node = SM.SortGoalReceiver(f"/sort_part_test_787_{rec.uuid.uuid4().hex[:8]}", backend,
                               tmp_path / "run.sqlite", feeder, events, logistics=True,
                               slot_bins=SLOT_BINS, place_retarget_wait_s=wait_s)
    node._start_timer.cancel()
    node._home_checked = True
    node._discard_vision_detections = lambda reason: (True, "ok")
    assert node._start_run(None, Trigger.Response()).message == "RUN_STARTED"
    return node, backend, events


def holding_wait(node, backend, then=None):
    """실행기 가짜: 집은 뒤 표에서 BOLT_A를 내리고(active = false) 놓기 직전 확인·새 놓을 곳·기다림을 차례로 부른다.
    기다림을 받으면 begin 뒤 `then()`(표를 다시 올리는 등)을 부르고 새 놓을 곳을 다시 묻는다.
    돌려주는 것: 실행기가 본 것 목록."""
    seen = {}

    def execute(request, publish, cancel_requested, *args, **kwargs):
        backend.holding_object = True
        t538.table(node, stamp=2, BOLT_A={"generation": 10, "active": False})
        assert kwargs["place_table_current"]() is False
        assert kwargs["place_retarget"]() is None
        wait = kwargs["place_wait"]()
        seen["wait"] = wait
        if wait is None:
            raise SM.SortFailure("PLACE_TABLE_STALE")

        wait.begin()
        seen["waiting"] = node._place_waiting
        if then is not None:
            then()
        target = kwargs["place_retarget"]()
        seen["target"] = target
        wait.end("retargeted" if target is not None else "timeout")
        if target is None:
            raise SM.SortFailure("PLACE_TABLE_STALE")
        backend.holding_object = False
        backend.placed_bin_id = "P2-A"
        return 5
    backend.execute = execute
    return seen


def test_node_scene_1016_retargets_after_the_table_comes_back(ros, tmp_path):
    """10:16 장면(수신기): BOLT_A active = false(세대 10)로 못 정함 → 기다림(class_on_hold) → P2 세대 11 active
    True → 새 자리로 놓고 성공, 잠금 없음. 개수는 새 bin_id·세대 11로 낸다."""
    node, backend, events = waiting_node(tmp_path)
    try:
        t538.table(node, BOLT_A={"generation": 9})
        seen = holding_wait(node, backend, then=lambda: t538.table(
            node, stamp=3, BOLT_A={"generation": 11, "pallet": "P2"}))

        result = t538.run_goal(node, "BOLT_A", 9)

        assert result.status == "SUCCEEDED" and not node._estop_latched
        assert (seen["wait"].why, seen["wait"].wait_s) == ("class_on_hold", 30.)
        assert (seen["target"].generation, seen["target"].bin_id) == (11, "P2/sort_bin_bolt_a")
        # 같은 이유는 한 번만 기록(기다리며 다시 물을 때 쌓이지 않음)
        assert [r["why"] for r in t538.events_of(events, "place_retarget_refused")] == ["class_on_hold"]
    finally:
        node.destroy_node()


def test_node_timeout_latches_holding_like_before(ros, tmp_path):
    """시간 초과(새 자리 안 옴) → PLACE_TABLE_STALE, 든 채 잠금(HOLDING_AT_HOME), 예전과 같다."""
    node, backend, _ = waiting_node(tmp_path)
    try:
        t538.table(node, BOLT_A={"generation": 9})
        holding_wait(node, backend)

        result = t538.run_goal(node, "BOLT_A", 9)

        assert (result.status, result.reason) == ("FAILED", "PLACE_TABLE_STALE")
        assert node._estop_latched and node._lock_cause == SM.LOCK_HOLDING_AT_HOME
    finally:
        node.destroy_node()


def test_node_wait_zero_keeps_the_old_behaviour(ros, tmp_path):
    """place_retarget_wait_s = 0이면 기다림을 주지 않고 바로 실패해 든 채 잠금(지금 동작)."""
    node, backend, _ = waiting_node(tmp_path, wait_s=0.)
    try:
        t538.table(node, BOLT_A={"generation": 9})
        seen = holding_wait(node, backend)

        result = t538.run_goal(node, "BOLT_A", 9)

        assert seen["wait"] is None and result.reason == "PLACE_TABLE_STALE" and node._estop_latched
    finally:
        node.destroy_node()


def test_node_does_not_wait_for_reasons_that_cannot_clear(ros, tmp_path):
    """새 자리 상자 기준값 없음(no_bin_for_slot)처럼 기다려도 안 풀리는 이유면 기다림 없이 바로 실패."""
    node, _, _ = waiting_node(tmp_path)
    node._slot_bins = {}
    try:
        t538.table(node, BOLT_A={"generation": 3})
        t538.table(node, stamp=2, BOLT_A={"generation": 4, "pallet": "P2"})
        request = rec.managed_request(node)
        request.part_class, request.place_table_generation = "BOLT_A", 3
        state = {"generation": 3}

        assert node._place_retarget(request, state) is None and state["refused_why"] == "no_bin_for_slot"
        assert node._place_wait(request, state) is None
    finally:
        node.destroy_node()


def test_node_belt_stops_while_waiting_and_runs_again_after(ros, tmp_path):
    """기다리는 동안 피더 벨트가 멈추고 부품 공급도 멈춘다. 새 자리를 받으면 벨트가 다시 돈다. 시간 초과면 멈춘 채."""
    belt = Belt()
    node, backend, _ = waiting_node(tmp_path, feeder=belt)
    try:
        t538.table(node, BOLT_A={"generation": 9})
        belt.running.clear()
        spawn_during = []

        def back():
            node._feed()
            spawn_during.append(belt.spawns[-1])
            t538.table(node, stamp=3, BOLT_A={"generation": 11, "pallet": "P2"})
        seen = holding_wait(node, backend, then=back)

        assert t538.run_goal(node, "BOLT_A", 9).status == "SUCCEEDED"
        assert seen["waiting"] is True and spawn_during == [False]
        assert belt.running == [False, True] and not node._place_waiting
        node._feed()
        assert belt.spawns[-1] is True

    finally:
        node.destroy_node()

    # 시간 초과: 기다림 끝에 벨트를 다시 돌리지 않는다(잠금 경로가 한 번 더 멈춤)
    belt = Belt()
    node, backend, _ = waiting_node(tmp_path, feeder=belt)
    try:
        t538.table(node, BOLT_A={"generation": 9})
        belt.running.clear()
        holding_wait(node, backend)

        assert t538.run_goal(node, "BOLT_A", 9).reason == "PLACE_TABLE_STALE"
        assert belt.running and True not in belt.running and not node._place_waiting
    finally:
        node.destroy_node()


def test_constructor_and_command_line_reject_bad_wait():
    """place_retarget_wait_s는 0 이상 유한 수만 받는다(생성자·명령줄), 기본은 120(#794)."""
    assert SM.PLACE_RETARGET_WAIT_S == 120.
    with pytest.raises(ValueError):
        SM.SortGoalReceiver.__init__(object.__new__(SM.SortGoalReceiver), place_retarget_wait_s=-1.)
    with pytest.raises(ValueError):
        SM.SortGoalReceiver.__init__(object.__new__(SM.SortGoalReceiver), place_retarget_wait_s=float("nan"))
