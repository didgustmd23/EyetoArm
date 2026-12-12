"""#535 B4(로봇 실행 설계 §5.4·§12.1 D7, A 결정 2026-12-01): SortPart 목표의 놓을 상자 표 세대 검사.

목표의 `place_table_generation`(그 목표 부품 종류의 세대, 표가 없으면 0)을 C가 아는 지금 표의 같은 종류
세대와 ① 목표를 받을 때 ② 놓기 동작을 시작하기 직전에 비교해, 다르면 놓지 않고 PLACE_TABLE_STALE(임시
이름)로 실패한다. C가 아는 지금 표의 종류별 세대는 ~/set_sort_plan으로 받은 그 종류의 세대다(§9.2. 계획이
없는 종류는 0). 목표 진행 중에 받은 계획(아직 적용 전)의 세대도 「지금 표」로 본다.
r1(A 결정 2026-12-02): 목표 세대 0은 「세대를 모름」으로 보고 통과시키되 경고·기록을 남긴다. 엄격 설정
(require_place_table_generation, 기본 끔)을 켜면 0도 실패한다.

#535 전 코드(61a26bc)에서는 목표에 세대 필드가 없고 C가 세대를 보지 않으므로 이 시험들이 실패한다.
수신기 가짜는 test_run_lock_514 / test_stop_recovery, 실행기 가짜 세계는 test_track_stream_tracker에서 가져온다.
Gazebo 없음.
"""
from __future__ import annotations

import pytest

import test_track_stream_tracker as base

NEW = base.NEW


# ---------------------------------------------------------------- 실행기: 놓기 직전 확인(rclpy 없음)

def released(ex):
    """실행기의 놓기(손 열기) 호출을 세는 목록을 붙여 돌려준다."""
    calls = []
    original = ex._release

    def spy():
        calls.append("release")
        return original()
    ex._release = spy
    return calls


def test_executor_fails_before_place_when_table_is_stale(monkeypatch):
    """놓기 직전에 표 세대가 맞지 않고 새 놓을 곳도 받지 못하면(#739 place_retarget이 None) 손을 열지 않고
    PLACE_TABLE_STALE로 실패한다(실패 뒤 동작은 지금 실패 경로 그대로: HOME으로 돌아감, 부품은 쥔 채)."""
    ex, world = base.make(NEW, monkeypatch=monkeypatch)
    ex.place_table_current = lambda: False
    asked = []
    ex.place_retarget = lambda: asked.append("retarget")
    calls = released(ex)
    out, _ = base.run_pick(ex, world, base.goal(world))
    assert out == ("SortFailure", "PLACE_TABLE_STALE")
    assert calls == [] and ex.holding_object and asked == ["retarget"]


# #739: 쥔 부품은 새 표의 같은 종류 상자로 옮겨 놓는다(BOLT_B 상자 둘: 옛 P1-B, 새 P2-B)
OLD_B = (.72, .17)
NEW_B = (.60, .40)


def two_bin_layout():
    """BOLT_B 상자 둘(옛 상자 = 고정 판 자리, 새 상자)과 BOLT_A 상자 하나인 자리 표."""
    from robot_server_package.bin_layout import BinLayout, BinSpot
    return BinLayout("t739", "never", (
        BinSpot("P1-A", "BOLT_A", (.72, -.05), 0., (.12, .16, .08)),
        BinSpot("P1-B", "BOLT_B", OLD_B, 0., (.12, .16, .08)),
        BinSpot("P2-B", "BOLT_B", NEW_B, 0., (.12, .16, .08)),
    ))


def retarget_to(center, switch_zone=None):
    """새 표 BOLT_B 세대 4, 자리 CELL_2의 놓을 곳."""
    from robot_server_package.place_retarget import PlaceRetarget
    return PlaceRetarget("BOLT_B", 4, "P2/sort_bin_bolt_b", "P2", "CELL_2", center, switch_zone)


class Events:
    """실행기 사건 기록 가짜."""

    def __init__(self):
        self.rows = []

    def record(self, event, **fields):
        self.rows.append({"event": event, **fields})


def retarget_executor(monkeypatch, target):
    """옛 상자 세대가 바뀐 실행기(놓기 직전 확인 거짓), 새 놓을 곳은 `target`. (실행기, 세계, 손 열기, 기록)."""
    ex, world = base.make(NEW, monkeypatch=monkeypatch)
    ex.bin_layout = two_bin_layout()
    ex.event_log = Events()
    ex.place_table_current = lambda: False
    ex.place_retarget = lambda: target
    return ex, world, released(ex), ex.event_log


def test_executor_places_in_the_new_bin_when_the_table_changed_while_holding(monkeypatch):
    """#739: 놓기 직전 세대가 다르고 새 놓을 곳을 받으면 옛 상자가 아니라 새 상자에 놓고 성공한다. 도착 상자
    이름(개수의 실행기 판정)은 새 상자, 사건 기록에 「표 바뀜 → 새 상자」가 남는다."""
    ex, world, calls, log = retarget_executor(monkeypatch, retarget_to(NEW_B))
    out, _ = base.run_pick(ex, world, base.goal(world))
    assert out[0] == "ok" and calls == ["release"]
    assert ex.placed_bin_id == "P2-B" and not ex.holding_object
    assert abs(world.part()[0] - NEW_B[0]) < .05 and abs(world.part()[1] - NEW_B[1]) < .07
    rows = [r for r in log.rows if r["event"] == "place_retarget"]
    assert len(rows) == 1 and rows[0]["reason"] == "표 바뀜 → 새 상자"
    assert (rows[0]["to_bin_id"], rows[0]["place_table_generation"]) == ("P2-B", 4)
    assert rows[0]["from_bin_id"] != "P2-B"
    assert [r["bin_id"] for r in log.rows if r["event"] == "bin_arrival"] == ["P2-B"]


def test_executor_fails_when_the_new_target_is_not_on_a_bin(monkeypatch):
    """#739: 새 놓을 곳의 xy가 이 종류의 어느 상자에도 맞지 않으면 옛 상자에 놓지 않고 PLACE_TABLE_STALE."""
    ex, world, calls, log = retarget_executor(monkeypatch, retarget_to((.45, .60)))
    out, _ = base.run_pick(ex, world, base.goal(world))
    assert out == ("SortFailure", "PLACE_TABLE_STALE") and calls == [] and ex.holding_object
    assert [r["why"] for r in log.rows if r["event"] == "place_retarget_refused"] == ["no_bin_at_target"]


def test_executor_switches_zone_at_home_before_the_new_bin(monkeypatch):
    """#739: 구역을 바꿔야 하는 새 놓을 곳이면 쥔 채 HOME으로 간 뒤 구역을 바꾸고, 그 뒤 새 상자에 놓는다."""
    seen = []
    ex, world, calls, _ = retarget_executor(monkeypatch, None)
    ex.place_retarget = lambda: retarget_to(
        NEW_B, lambda: seen.append((ex.holding_object, float(abs(ex.arm.joints() - ex.home).max()))))
    out, _ = base.run_pick(ex, world, base.goal(world))
    assert out[0] == "ok" and calls == ["release"] and ex.placed_bin_id == "P2-B"
    assert len(seen) == 1 and seen[0][0] is True and seen[0][1] < .01


def test_executor_zone_switch_refusal_keeps_the_part_and_fails(monkeypatch):
    """#739: 쥔 채 HOME에서 새 구역을 받지 못하면 그 사유로 실패하고 손을 열지 않는다(받는 쪽이 지금처럼 잠금)."""
    def refuse():
        raise NEW.SortFailure("ZONE_LOCK_NOT_GRANTED")
    ex, world, calls, _ = retarget_executor(monkeypatch, retarget_to(NEW_B, refuse))
    out, _ = base.run_pick(ex, world, base.goal(world))
    assert out == ("SortFailure", "ZONE_LOCK_NOT_GRANTED") and calls == [] and ex.holding_object


def test_executor_places_when_table_is_current(monkeypatch):
    """놓기 직전 세대가 맞으면 지금과 같이 놓고 성공한다. 확인은 집은 뒤 한 번 불린다."""
    ex, world = base.make(NEW, monkeypatch=monkeypatch)
    checks = []
    ex.place_table_current = lambda: checks.append("check") or True
    calls = released(ex)
    out, _ = base.run_pick(ex, world, base.goal(world))
    assert out[0] == "ok" and calls == ["release"] and checks == ["check"]


def test_executor_default_check_passes(monkeypatch):
    """확인 함수를 주지 않은 실행기(기존 호출)는 그대로 놓는다."""
    ex, world = base.make(NEW, monkeypatch=monkeypatch)
    assert ex.place_table_current() is True
    out, _ = base.run_pick(ex, world, base.goal(world))
    assert out[0] == "ok"


def test_execute_takes_the_check_per_goal(monkeypatch):
    """execute()는 받은 확인 함수를 그 목표 동안 쓰고, 목표가 끝나면 기본값(통과)으로 되돌린다."""
    ex, world = base.make(NEW, track=True, monkeypatch=monkeypatch)
    seen = []

    def fake_pick(*_args, **_kwargs):
        seen.append(ex.place_table_current())
        return 1
    monkeypatch.setattr(ex, "_pick_and_place", fake_pick)
    world.advance(.05)
    assert ex.execute(base.goal(world), lambda stage: None, lambda: False, place_table_current=lambda: False) == 1
    assert seen == [False] and ex.place_table_current() is True


# ---------------------------------------------------------------- 수신기: 받을 때·놓기 직전 확인

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("action_msgs.msg")
import test_recover_plan_514 as rp  # noqa: E402  (set_plan)
import test_run_lock_514 as lk  # noqa: E402  (잠금 실행기, 관리 수신기)
import test_stop_recovery as rec  # noqa: E402  (목표 가짜)

from robot_server_package import sort_manager as SM  # noqa: E402

ros = rec.ros          # rclpy 맥락 fixture


def strict_node(backend, tmp_path):
    """엄격 설정(require_place_table_generation)을 켠 관리 수신기, 실행 시작함."""
    from std_srvs.srv import Trigger
    events = rec.Records()
    node = SM.SortGoalReceiver(f"/sort_part_test_535_{rec.uuid.uuid4().hex[:8]}", backend,
                               tmp_path / "run.sqlite", None, events, require_place_table_generation=True)
    node._start_timer.cancel()
    node._home_checked = True
    node._discard_vision_detections = lambda reason: (True, "ok")
    assert node._start_run(None, Trigger.Response()).message == "RUN_STARTED"
    return node, events


def unknown_rows(events):
    """실행 기록의 「세대 모름」 행."""
    return [r for r in events.rows if r["event"] == "place_table_generation_unknown"]


def run_goal(node, part_class, generation=None):
    """`part_class` 관리 목표 하나를 돌린다. `generation`이 None이면 세대를 건드리지 않은 목표(기본값)."""
    request = rec.managed_request(node)
    request.part_class = request.place_bin = part_class
    if generation is not None:
        request.place_table_generation = generation
    return node._execute(rec.FakeHandle(request))


class CheckBackend(lk.LockBackend):
    """execute에 받은 place_table_current를 기록하고, 실행기처럼 놓기 직전에 불러 거짓이면 실패한다.
    `during`은 집은 뒤·놓기 전에 할 일(예: 계획 바꾸기)."""

    def __init__(self):
        super().__init__()
        self.during = None
        self.checks = []

    def execute(self, request, publish, cancel_requested, *args, **kwargs):
        self.calls.append("execute")
        check = kwargs["place_table_current"]
        self.checks.append(check())          # 받을 때와 같은 상태
        if self.during is not None:
            self.during()
        current = check()
        self.checks.append(current)
        if not current:
            raise SM.SortFailure("PLACE_TABLE_STALE")
        return 5


def test_goal_without_the_field_is_generation_zero():
    """세대를 채우지 않은 목표(기존 B·A 목표)는 0이다."""
    from eyetoarm_interfaces.action import SortPart
    assert SortPart.Goal().place_table_generation == 0


def test_zero_goal_with_no_table_runs(ros, tmp_path):
    """표가 없음(계획 없음, 세대 0)과 세대를 채우지 않은 목표(0): 지금처럼 실행된다."""
    backend = CheckBackend()
    node, events = lk.managed(backend, tmp_path)
    try:
        assert run_goal(node, "BOLT_A").status == "SUCCEEDED"
        assert run_goal(node, "BOLT_B", 0).status == "SUCCEEDED"
        assert backend.checks == [True, True, True, True]
        assert [r["part_class"] for r in unknown_rows(events)] == ["BOLT_A", "BOLT_B"]
    finally:
        node.destroy_node()


def test_stale_goal_fails_on_receipt_without_moving(ros, tmp_path):
    """BOLT_A 표 세대 3인데 목표 세대 2: 팔을 움직이지 않고 PLACE_TABLE_STALE로 실패하고 기록된다.
    세대 3인 목표는 실행된다."""
    backend = CheckBackend()
    node, events = lk.managed(backend, tmp_path)
    try:
        rp.set_plan(node, ("BOLT_A", "PLACE", 3))
        result = run_goal(node, "BOLT_A", 2)
        assert (result.status, result.reason) == ("FAILED", "PLACE_TABLE_STALE")
        assert "execute" not in backend.calls
        rows = [r for r in events.rows if r["event"] == "goal_result"]
        assert rows[-1]["reason"] == "PLACE_TABLE_STALE"
        assert run_goal(node, "BOLT_A", 3).status == "SUCCEEDED"
    finally:
        node.destroy_node()


def test_generation_is_per_part_class(ros, tmp_path):
    """세대는 종류별(D13): BOLT_A 세대만 바뀌어도 BOLT_B 목표는 BOLT_B 세대(계획 없음 = 0)와 비교한다."""
    backend = CheckBackend()
    node, _ = lk.managed(backend, tmp_path)
    try:
        rp.set_plan(node, ("BOLT_A", "PLACE", 3), ("BOLT_B", "PLACE", 1))
        assert run_goal(node, "BOLT_B", 1).status == "SUCCEEDED"
        assert run_goal(node, "BOLT_B", 3).reason == "PLACE_TABLE_STALE"
    finally:
        node.destroy_node()


def test_nonzero_goal_with_no_table_fails(ros, tmp_path):
    """C에 표가 없음(세대 0)인데 목표 세대가 0이 아님: 다르므로 실패(§5.4 「다르면 놓지 않고 실패」)."""
    node, _ = lk.managed(CheckBackend(), tmp_path)
    try:
        assert run_goal(node, "BOLT_A", 1).reason == "PLACE_TABLE_STALE"
    finally:
        node.destroy_node()


def test_table_changed_while_holding_fails_before_place(ros, tmp_path):
    """받을 때는 맞았는데 집은 뒤 그 종류의 세대가 바뀜(계획은 목표 뒤 적용 대기): 놓기 직전 확인이
    거짓이 되어 PLACE_TABLE_STALE로 실패한다. 다른 종류의 세대가 바뀐 것은 상관없다."""
    backend = CheckBackend()
    node, _ = lk.managed(backend, tmp_path)
    try:
        rp.set_plan(node, ("BOLT_A", "PLACE", 3), ("BOLT_B", "PLACE", 1))
        backend.during = lambda: rp.set_plan(node, ("BOLT_B", "PLACE", 2))
        assert run_goal(node, "BOLT_A", 3).status == "SUCCEEDED"
        backend.during = lambda: rp.set_plan(node, ("BOLT_A", "HOLD", 4))
        result = run_goal(node, "BOLT_A", 3)
        assert (result.status, result.reason) == ("FAILED", "PLACE_TABLE_STALE")
        assert backend.checks[-2:] == [True, False]
    finally:
        node.destroy_node()


def test_zero_goal_passes_with_a_warning_when_c_has_a_table(ros, tmp_path):
    """r1: C의 BOLT_A 세대가 3인데 목표 세대 0(모름): 통과하고 경고 기록을 남긴다. 놓기 직전 확인도 통과."""
    backend = CheckBackend()
    node, events = lk.managed(backend, tmp_path)
    try:
        rp.set_plan(node, ("BOLT_A", "PLACE", 3))
        backend.during = lambda: rp.set_plan(node, ("BOLT_A", "PLACE", 4))
        assert run_goal(node, "BOLT_A", 0).status == "SUCCEEDED"
        assert backend.checks == [True, True]
        assert [(r["part_class"], r["goal_id"] != "") for r in unknown_rows(events)] == [("BOLT_A", True)]
    finally:
        node.destroy_node()


def test_strict_setting_fails_zero_goals(ros, tmp_path):
    """r1: 엄격 설정을 켜면 세대 0 목표는 표가 있든 없든 받을 때 PLACE_TABLE_STALE로 실패하고 팔은 움직이지
    않는다. 맞는 세대를 실은 목표는 실행된다."""
    backend = CheckBackend()
    node, events = strict_node(backend, tmp_path)
    try:
        assert run_goal(node, "BOLT_A", 0).reason == "PLACE_TABLE_STALE"
        rp.set_plan(node, ("BOLT_A", "PLACE", 3))
        assert run_goal(node, "BOLT_A").reason == "PLACE_TABLE_STALE"
        assert "execute" not in backend.calls and not unknown_rows(events)
        assert run_goal(node, "BOLT_A", 3).status == "SUCCEEDED"
        assert run_goal(node, "BOLT_A", 2).reason == "PLACE_TABLE_STALE"
    finally:
        node.destroy_node()


def test_strict_setting_also_applies_before_place(ros, tmp_path):
    """r1: 엄격 설정의 놓기 직전 확인도 세대 0을 거짓으로 본다(받을 때와 같은 판정)."""
    node, _ = strict_node(CheckBackend(), tmp_path)
    try:
        request = rec.managed_request(node)
        request.part_class = request.place_bin = "BOLT_A"
        assert not node._place_table_current(request)
    finally:
        node.destroy_node()


def test_strict_setting_is_off_by_default_and_has_a_command_line_switch():
    """엄격 설정은 기본 끔이고, 실행 명령의 --require-place-table-generation으로 켠다."""
    import inspect
    default = inspect.signature(SM.SortGoalReceiver.__init__).parameters["require_place_table_generation"].default
    assert default is False
    assert "--require-place-table-generation" in inspect.getsource(SM.main)
