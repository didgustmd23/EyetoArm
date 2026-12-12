"""#538(로봇 실행 설계 §5.4·§5.6·§9.3·§9.6, A 결정 2026-12-02 「가」): C 실행 관리자가 E의 놓을 상자 표
(`/central_agent/place_table`)를 받아 개수의 bin_id·세대, 세대 검사 기준, 활성 상자 없는 종류 거부, 표 오래됨
거부에 쓴다. 물류 연동(`logistics`)을 끈 실행은 표를 쓰지 않는다(지금 동작 그대로).

#538 전 코드(537 사본)에는 표 구독이 없어서 개수의 bin_id가 실행기가 판정한 자리 이름(P1-A)이고, 세대는 계획의
세대뿐이며, 오래됨 거부도 없다. 그래서 이 시험들이 실패한다. 표는 콜백을 바로 불러 넣고(가짜 발행), 한 시험은
실제 ROS 토픽으로 E와 같은 QoS 발행을 받는다. Gazebo 없음.
"""
from __future__ import annotations

from types import SimpleNamespace as N

import pytest

from robot_server_package.place_table import STALE_AFTER_NS, PlaceTableError, PlaceTableView

SEC = 1_000_000_000


def row(part_class, generation=1, active=True, pallet="P1"):
    """표 한 줄. bin_id는 E 형식 <pallet_id>/<상자 모델>."""
    model = {"BOLT_A": "sort_bin_bolt_a", "BOLT_B": "sort_bin_bolt_b", "NUT": "sort_bin_nut"}[part_class]
    return N(part_class=part_class, active=active, generation=generation,
             bin_id=f"{pallet}/{model}" if active else "", pallet_id=pallet if active else "",
             slot_id=f"CELL_{part_class}" if active else "", color="blue" if active else "")


def rows(**over):
    """세 종류 표. over[종류] = row 인자 사전."""
    return [row(c, **over.get(c, {})) for c in ("BOLT_A", "BOLT_B", "NUT")]


# ---------------------------------------------------------------- 표 보관(ROS 없음)

def test_view_reports_first_change_and_recovery():
    """처음 받음은 세 종류 모두 바뀜, 같은 표는 바뀜 없음, 한 종류 세대만 바뀌면 그 종류만. 오래됨 뒤 다시 받으면
    recovered."""
    view = PlaceTableView()
    first = view.update(10, rows(), 1 * SEC)
    assert first.first and first.changed == ("BOLT_A", "BOLT_B", "NUT")
    assert view.update(11, rows(), 2 * SEC).changed == ()
    assert view.update(12, rows(BOLT_A={"generation": 2}), 3 * SEC).changed == ("BOLT_A",)
    assert view.became_stale(3 * SEC + STALE_AFTER_NS + 1) and not view.became_stale(10 * SEC)
    again = view.update(13, rows(BOLT_A={"generation": 2}), 10 * SEC)
    assert again.recovered and not again.first and again.changed == ()


def test_view_stale_rule():
    """못 받았으면 오래됨. 받은 뒤 3 s까지는 아님, 넘으면 오래됨. 시계 0 이하(SIM 시계 아직 없음)도 오래됨."""
    view = PlaceTableView()
    assert view.is_stale(5 * SEC)
    view.update(0, rows(), 5 * SEC)
    assert not view.is_stale(5 * SEC + STALE_AFTER_NS)
    assert view.is_stale(5 * SEC + STALE_AFTER_NS + 1)
    assert view.is_stale(0)


@pytest.mark.parametrize("entries, message", [
    (rows()[:2], "missing part_class: NUT"),
    (rows() + [row("BOLT_A")], "duplicate part_class: BOLT_A"),
    (rows() + [N(**{**vars(row("NUT")), "part_class": "BOLT_C"})], "unknown part_class"),
    (rows(BOLT_A={"generation": -1}), "bad generation"),
    ([N(**{**vars(row("BOLT_A")), "bin_id": ""})] + rows()[1:], "active entry without bin_id"),
])
def test_view_rejects_bad_tables_whole(entries, message):
    """틀린 표는 전체를 버리고 앞 표를 그대로 둔다."""
    view = PlaceTableView()
    view.update(1, rows(), SEC)
    with pytest.raises(PlaceTableError, match=message):
        view.update(2, entries, 2 * SEC)
    assert view.entry("BOLT_A").generation == 1 and view.publish_stamp_ns() == 1


# ---------------------------------------------------------------- 수신기

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("action_msgs.msg")
import test_bin_count_515 as bc  # noqa: E402  (BinCounter 파일, 가짜 BinCount 발행자)
import test_recover_plan_514 as rp  # noqa: E402  (set_plan)
import test_run_lock_514 as lk  # noqa: E402  (잠금 실행기)
import test_stop_recovery as rec  # noqa: E402  (목표 가짜, rclpy 맥락)

from robot_server_package import sort_manager as SM  # noqa: E402

ros = rec.ros          # rclpy 맥락 fixture


class TableBackend(lk.LockBackend):
    """실행기가 판정한 자리 이름(#534 P1-A 등)과 정해 둔 SIM 시계를 가진 실행기 가짜."""

    def __init__(self):
        super().__init__()
        self.now = 100 * SEC
        self.placed_bin_id = "P1-A"

    def _now_ns(self):
        return self.now


def node_with(tmp_path, logistics=True, counter=True):
    """관리 수신기(실행 시작함, 개수 세기·가짜 발행자). 돌려주는 것: (노드, 실행기, 실행 기록)."""
    from std_srvs.srv import Trigger
    backend, events = TableBackend(), rec.Records()
    node = SM.SortGoalReceiver(f"/sort_part_test_538_{rec.uuid.uuid4().hex[:8]}", backend,
                               tmp_path / "run.sqlite", None, events,
                               bin_counter=bc.counter_at(tmp_path) if counter else None, logistics=logistics)
    node._start_timer.cancel()
    node._home_checked = True
    node._discard_vision_detections = lambda reason: (True, "ok")
    if counter:
        node._bin_count_pub = bc.FakePublisher()
    assert node._start_run(None, Trigger.Response()).message == "RUN_STARTED"
    return node, backend, events


def table(node, stamp=1, **over):
    """가짜 발행: 표 메시지를 만들어 구독 콜백을 바로 부른다."""
    from eyetoarm_interfaces.msg import PlaceTable, PlaceTableEntry
    msg = PlaceTable(publish_stamp_ns=stamp, entries=[PlaceTableEntry(**vars(r)) for r in rows(**over)])
    node._on_place_table(msg)


def run_goal(node, part_class="BOLT_A", generation=0):
    """관리 목표 하나를 돌린다."""
    request = rec.managed_request(node)
    request.part_class = request.place_bin = part_class
    request.place_table_generation = generation
    return node._execute(rec.FakeHandle(request))


def sent(node):
    """낸 BinCount (part_class, bin_id, 세대, 개수)."""
    return [(m.part_class, m.bin_id, m.place_table_generation, m.count) for m in node._bin_count_pub.sent]


def events_of(events, name):
    """실행 기록 가운데 그 사건."""
    return [r for r in events.rows if r["event"] == name]


def test_bin_count_uses_the_table_bin_id_and_generation(ros, tmp_path):
    """표가 있으면 BinCount의 bin_id·세대는 표의 값 그대로(실행기 판정 P1-A가 아님)."""
    node, _, _ = node_with(tmp_path)
    try:
        table(node, BOLT_A={"generation": 4, "pallet": "P4"})
        assert run_goal(node, "BOLT_A", 4).status == "SUCCEEDED"
        assert sent(node) == [("BOLT_A", "P4/sort_bin_bolt_a", 4, 1)]
    finally:
        node.destroy_node()


def test_bin_or_generation_change_counts_from_zero(ros, tmp_path):
    """표의 상자나 세대가 바뀌면 그 종류는 0부터, 다른 종류는 이어서 센다."""
    node, _, events = node_with(tmp_path)
    try:
        table(node)
        run_goal(node, "BOLT_A")
        run_goal(node, "BOLT_A")
        run_goal(node, "BOLT_B")
        table(node, BOLT_A={"generation": 2, "pallet": "P2"})
        run_goal(node, "BOLT_A")
        run_goal(node, "BOLT_B")
        assert sent(node) == [("BOLT_A", "P1/sort_bin_bolt_a", 1, 1), ("BOLT_A", "P1/sort_bin_bolt_a", 1, 2),
                              ("BOLT_B", "P1/sort_bin_bolt_b", 1, 1), ("BOLT_A", "P2/sort_bin_bolt_a", 2, 1),
                              ("BOLT_B", "P1/sort_bin_bolt_b", 1, 2)]
        changed = events_of(events, "place_table_changed")
        assert [sorted(r["entries"]) for r in changed] == [["BOLT_A", "BOLT_B", "NUT"], ["BOLT_A"]]
        assert changed[-1]["entries"]["BOLT_A"]["bin_id"] == "P2/sort_bin_bolt_a"
    finally:
        node.destroy_node()


def test_generation_check_uses_the_table_generation(ros, tmp_path):
    """세대 검사 기준은 표의 세대. 계획(set_sort_plan)의 세대가 달라도 표를 따른다."""
    node, _, _ = node_with(tmp_path)
    try:
        rp.set_plan(node, ("BOLT_A", "PLACE", 9))
        table(node, BOLT_A={"generation": 3})
        assert run_goal(node, "BOLT_A", 3).status == "SUCCEEDED"
        assert run_goal(node, "BOLT_A", 9).reason == "PLACE_TABLE_STALE"
        assert run_goal(node, "BOLT_A", 0).status == "SUCCEEDED"       # 0 = 모름(#535 r1) 그대로
    finally:
        node.destroy_node()


def test_table_change_while_holding_fails_before_place(ros, tmp_path):
    """받을 때는 표 세대가 맞았는데 집은 뒤 표의 그 종류 세대가 바뀜: 놓기 직전 확인이 거짓."""
    node, backend, _ = node_with(tmp_path)
    try:
        table(node, BOLT_A={"generation": 3})
        checks = []

        def plan(*_):
            table(node, BOLT_A={"generation": 4})
            checks.append(backend.check())
            return 5
        backend.plan = plan
        original = backend.execute

        def execute(request, publish, cancel_requested, *args, **kwargs):
            backend.check = kwargs["place_table_current"]
            return original(request, publish, cancel_requested, *args, **kwargs)
        backend.execute = execute
        run_goal(node, "BOLT_A", 3)
        assert checks == [False]
    finally:
        node.destroy_node()


# #739: 쥔 채 표가 바뀌면 새 표의 같은 종류 상자로. 표 가짜의 slot_id는 CELL_<종류>이므로 그 이름으로 기준값을 둔다.
SLOT_BINS = {"CELL_BOLT_A": {"BOLT_A": (.085, .35), "BOLT_B": (.235, .35)}}


def holding_switch(node, backend, **new_table):
    """실행기 가짜: 집은 뒤 표를 `new_table`로 바꾸고, 놓기 직전 확인·새 놓을 곳을 차례로 부른다.
    돌려주는 것: 실행기가 본 (확인 결과, 새 놓을 곳) 목록."""
    seen = []

    def execute(request, publish, cancel_requested, *args, **kwargs):
        backend.calls.append("execute")
        table(node, stamp=2, **new_table)
        current = kwargs["place_table_current"]()
        target = None if current else kwargs["place_retarget"]()
        seen.append((current, target))
        if not current and target is None:
            raise SM.SortFailure("PLACE_TABLE_STALE")
        if target is not None:
            backend.placed_bin_id = "P2-A"
            current = kwargs["place_table_current"]()     # 바꾼 뒤에는 새 세대가 기준
            seen.append((current, None))
        return 5
    backend.execute = execute
    return seen


def test_table_change_while_holding_places_in_new_bin_and_counts_there(ros, tmp_path):
    """#739: 집은 뒤 BOLT_A 세대 3(P1) → 4(P2). 새 놓을 곳은 새 표의 자리 기준값, 개수는 새 bin_id·새 세대로 낸다.
    「표 바뀜 → 새 상자」가 실행 기록에 남고 목표는 성공한다."""
    node, backend, events = node_with(tmp_path)
    node._slot_bins = SLOT_BINS
    try:
        table(node, BOLT_A={"generation": 3})
        seen = holding_switch(node, backend, BOLT_A={"generation": 4, "pallet": "P2"})
        assert run_goal(node, "BOLT_A", 3).status == "SUCCEEDED"

        target = seen[0][1]
        assert seen[0][0] is False and seen[1] == (True, None)
        assert (target.bin_id, target.generation, target.slot_id, target.center_xy_m) == \
            ("P2/sort_bin_bolt_a", 4, "CELL_BOLT_A", (.085, .35))
        assert target.switch_zone is None
        assert sent(node) == [("BOLT_A", "P2/sort_bin_bolt_a", 4, 1)]
        row_ = events_of(events, "place_retarget")
        assert len(row_) == 1 and row_[0]["reason"] == "표 바뀜 → 새 상자"
        assert (row_[0]["goal_generation"], row_[0]["place_table_generation"]) == (3, 4)
    finally:
        node.destroy_node()


@pytest.mark.parametrize("new_table, slot_bins, why", [
    ({"BOLT_A": {"generation": 4, "active": False}}, SLOT_BINS, "class_on_hold"),
    ({"BOLT_A": {"generation": 4, "pallet": "P2"}}, {}, "no_bin_for_slot"),
])
def test_table_change_while_holding_without_new_bin_fails(ros, tmp_path, new_table, slot_bins, why):
    """#739: 새 표의 그 종류가 active = false이거나 그 자리의 상자 기준값이 없으면 새 놓을 곳 없음 →
    지금처럼 PLACE_TABLE_STALE로 실패, 개수는 내지 않는다. 거부 사유가 실행 기록에 남는다."""
    node, backend, events = node_with(tmp_path)
    node._slot_bins = slot_bins
    try:
        table(node, BOLT_A={"generation": 3})
        seen = holding_switch(node, backend, **new_table)
        assert run_goal(node, "BOLT_A", 3).reason == "PLACE_TABLE_STALE"
        assert seen == [(False, None)] and sent(node) == []
        assert [r["why"] for r in events_of(events, "place_retarget_refused")] == [why]
    finally:
        node.destroy_node()


def test_retarget_needs_known_goal_generation(ros, tmp_path):
    """#739: 목표의 세대가 0(모름)이면 바뀐 것인지 알 수 없으므로 새 놓을 곳을 정하지 않는다."""
    node, _, events = node_with(tmp_path)
    node._slot_bins = SLOT_BINS
    try:
        table(node, BOLT_A={"generation": 3})
        request = rec.managed_request(node)
        request.part_class, request.place_table_generation = "BOLT_A", 0
        assert node._place_retarget(request, {"generation": 0}) is None
        assert [r["why"] for r in events_of(events, "place_retarget_refused")] == ["goal_generation_unknown"]
    finally:
        node.destroy_node()


def test_inactive_class_is_refused_like_hold(ros, tmp_path):
    """active = false인 종류의 새 목표는 팔을 움직이지 않고 PART_CLASS_ON_HOLD. 다른 종류는 계속된다."""
    node, backend, _ = node_with(tmp_path)
    try:
        table(node, BOLT_A={"active": False})
        assert run_goal(node, "BOLT_A").reason == "PART_CLASS_ON_HOLD"
        assert "execute" not in backend.calls
        assert run_goal(node, "BOLT_B").status == "SUCCEEDED"
    finally:
        node.destroy_node()


def test_stale_table_refuses_new_goals_and_is_recorded(ros, tmp_path):
    """물류 연동 켬: 표를 아직 못 받았거나 3 s 넘게 못 받으면 PLACE_TABLE_TIMEOUT(임시 이름), 팔은 그대로.
    오래됨은 한 번 기록되고, 다시 받으면 받음(recovered)이 기록되고 목표를 받는다."""
    node, backend, events = node_with(tmp_path)
    try:
        assert run_goal(node, "BOLT_A").reason == "PLACE_TABLE_TIMEOUT"
        table(node)
        assert run_goal(node, "BOLT_A").status == "SUCCEEDED"
        backend.now += STALE_AFTER_NS + 1
        node._check_place_table_stale()
        node._check_place_table_stale()
        assert run_goal(node, "BOLT_B").reason == "PLACE_TABLE_TIMEOUT"
        assert backend.calls.count("execute") == 1
        table(node, stamp=2)
        assert run_goal(node, "BOLT_B").status == "SUCCEEDED"
        assert len(events_of(events, "place_table_stale")) == 1
        received = events_of(events, "place_table_received")
        assert [(r["first"], r["recovered"]) for r in received] == [(True, False), (False, True)]
    finally:
        node.destroy_node()


def test_bad_table_is_rejected_and_recorded(ros, tmp_path):
    """종류가 빠진 표는 버리고 기록한다. 앞 표와 받은 시각은 그대로."""
    from eyetoarm_interfaces.msg import PlaceTable, PlaceTableEntry
    node, _, events = node_with(tmp_path)
    try:
        table(node, BOLT_A={"generation": 2})
        node._on_place_table(PlaceTable(publish_stamp_ns=5, entries=[PlaceTableEntry(**vars(row("BOLT_A", 7)))]))
        assert events_of(events, "place_table_rejected")[0]["error"].startswith("missing part_class")
        assert run_goal(node, "BOLT_A", 2).status == "SUCCEEDED"
    finally:
        node.destroy_node()


def test_logistics_off_ignores_the_table(ros, tmp_path):
    """물류 연동 끔(기본): 표를 구독하지 않고, 개수 bin_id는 실행기가 판정한 이름, 오래됨 거부도 없다."""
    node, _, _ = node_with(tmp_path, logistics=False)
    try:
        assert node._place_table is None
        assert not [s for s in node.subscriptions if s.topic_name == "/central_agent/place_table"]
        assert run_goal(node, "BOLT_A").status == "SUCCEEDED"
        assert sent(node) == [("BOLT_A", "P1-A", 0, 1)]
    finally:
        node.destroy_node()


def test_logistics_switch_is_off_by_default():
    """--logistics는 기본 끔이고 관리 실행(--run-state)에서만 쓸 수 있다."""
    import inspect
    assert inspect.signature(SM.SortGoalReceiver.__init__).parameters["logistics"].default is False
    source = inspect.getsource(SM.main)
    assert '"--logistics"' in source and '"--logistics requires --run-state"' in source


def test_table_arrives_over_ros_with_the_agent_qos(ros, tmp_path):
    """E와 같은 QoS(RELIABLE, TRANSIENT_LOCAL, 깊이 1)로 먼저 낸 표도 늦게 붙은 수신기가 받는다."""
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from eyetoarm_interfaces.msg import PlaceTable, PlaceTableEntry
    sender = rclpy.create_node(f"place_table_sender_{rec.uuid.uuid4().hex[:8]}")
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = sender.create_publisher(PlaceTable, "/central_agent/place_table", qos)
    pub.publish(PlaceTable(publish_stamp_ns=7, entries=[PlaceTableEntry(**vars(r))
                                                       for r in rows(BOLT_B={"generation": 6})]))
    node, _, _ = node_with(tmp_path, counter=False)
    executor = SingleThreadedExecutor()
    executor.add_node(sender)
    executor.add_node(node)
    try:
        for _ in range(100):
            executor.spin_once(timeout_sec=0.05)
            if node._place_table.has_table():
                break
        assert node._place_table.entry("BOLT_B").generation == 6
        assert node._place_table.publish_stamp_ns() == 7
    finally:
        executor.shutdown()
        node.destroy_node()
        sender.destroy_node()
