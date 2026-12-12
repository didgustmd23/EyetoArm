"""#749: 팔 구역 임대 갱신·놓을 상자 표 오래됨의 시계와 임대 번호 결함.

1. 시계: C 실행 관리자는 팔 노드 시계(목표를 실행할 때만 `/clock`을 받음)로 임대 갱신과 표 오래됨을 쟀다. 그래서 목표
   사이에 시계가 멈춰 갱신이 빠지고(E가 만료로 풂), 다시 돌 때 표가 「오래됨」으로 잘못 판정됐다. 고친 뒤에는 늘 도는
   SIM 시계(`table_clock`, main은 `SimClock`)로 잰다.
2. 번호: E가 옛 임대를 푼 뒤 옛 lease_id로 갱신하면 E는 빈 구역이라 새 임대를 준다. C는 응답 lease_id를 보지 않아 옛
   번호를 들고 있다가 다음 갱신에서 LEASE_MISMATCH가 났다. 고친 뒤에는 첫 갱신 응답에서 잃음으로 처리한다.

순수 시험은 #578 가짜 E(`FakeE`, E `zonelock.acquire` 규칙을 줄임), 수신기 시험은 가짜 실행기(시계가 멈춘 팔 노드 흉내)와
따로 흐르는 table_clock, ROS 시험은 `/clock`을 내는 노드와 `SimClock`으로 본다. Gazebo 없음.
"""
from __future__ import annotations

import inspect

import pytest

import test_arm_zone_lock_578 as zl
from robot_server_package.arm_zone_lock import LEASE_REISSUED, ArmZoneLock, ArmZoneLockTiming, LockReply

SEC = zl.SEC
LEASE_NS = zl.LEASE_NS


def expire_in_e(e, zone="HZ_CELL_2"):
    """E가 임대를 만료로 푼 것을 흉내 낸다(팔이 구역 밖·빈손일 때 E planner.arm_lease_done)."""
    e.zones[zone].holder, e.zones[zone].lease_id, e.zones[zone].until = "NONE", "", 0


def status_log():
    """on_status 기록 목록과 콜백."""
    seen = []
    return seen, lambda state, zone, held, reason, detail: seen.append((state, zone, held, reason, detail))


# ---------------------------------------------------------------- (나) 임대 번호(순수)

def test_renew_reply_with_other_lease_id_drops_lease_at_once():
    """만료 뒤 옛 번호 L1로 갱신했는데 E가 새 번호 L2를 주면, 그 응답에서 바로 잃음 처리: 표에서 빼고 기록·화면 REFUSED.
    고치기 전에는 L1을 그대로 들고 있다가 20 s 뒤 LEASE_MISMATCH로만 드러났다."""
    lock, e, records, _ = zl.make()
    seen, on_status = status_log()
    lock._on_status = on_status
    assert lock.ensure("CELL_2").ok and lock.held()[1] == "L1"

    # E가 L1을 만료로 풂 → 갱신 시점에 옛 번호로 ACQUIRE → E는 빈 구역이라 L2를 새로 줌
    expire_in_e(e)
    e.now += LEASE_NS - SEC
    lock.renew_due()
    assert e.actions()[-1] == ("HZ_CELL_2", "ACQUIRE", "L1")
    assert e.zones["HZ_CELL_2"].lease_id == "L2"

    assert lock.held() is None
    failed = [f for name, f in records if name == "zone_lock_renew_failed"]
    assert failed == [{"zone_id": "HZ_CELL_2", "lease_id": "L1", "reason": LEASE_REISSUED,
                       "detail": failed[0]["detail"], "reply_lease_id": "L2"}]
    state, zone, held, code, note = seen[-1]
    assert (state, zone, held, code) == ("REFUSED", "HZ_CELL_2", "", "RENEW_FAILED")
    assert note.startswith(LEASE_REISSUED) and "L2" in note and "L1" in note

    # 갱신 스레드는 더 갱신하지 않음(잃은 임대)
    calls = len(e.calls)
    e.now += LEASE_NS
    lock.renew_due()
    assert len(e.calls) == calls


def test_after_reissue_next_goal_acquires_fresh_and_never_mismatches():
    """잃음 처리 뒤 다음 목표는 빈 lease_id로 새로 요청한다(E는 이미 ARM이 쥔 L2를 연장해 돌려줌). 그 뒤 갱신은 L2로
    나가 LEASE_MISMATCH가 나지 않는다."""
    lock, e, records, _ = zl.make()
    lock.ensure("CELL_2")
    expire_in_e(e)
    e.now += LEASE_NS - SEC
    lock.renew_due()

    assert lock.ensure("CELL_2").ok
    assert e.actions()[-1] == ("HZ_CELL_2", "ACQUIRE", "")
    assert lock.held()[:2] == ("HZ_CELL_2", "L2")

    e.now += LEASE_NS - SEC
    lock.renew_due()
    assert e.actions()[-1] == ("HZ_CELL_2", "ACQUIRE", "L2")
    assert lock.held()[1] == "L2"
    assert [f["reason"] for name, f in records if name == "zone_lock_renew_failed"] == [LEASE_REISSUED]


def test_reissue_found_at_goal_time_refuses_that_goal():
    """목표 받을 때 임대가 끝나 있어 갱신했더니 다른 번호: 그 목표는 거부(RENEW LEASE_REISSUED), 다음 목표에서 새로 받음."""
    lock, e, _, _ = zl.make()
    lock.ensure("CELL_1")
    expire_in_e(e, "HZ_CELL_1")
    e.now += LEASE_NS + SEC

    result = lock.ensure("CELL_1")
    assert not result.ok and LEASE_REISSUED in result.detail and lock.held() is None
    assert lock.ensure("CELL_1").ok and lock.held()[1] == "L2"


def test_old_server_reply_without_lease_id_is_kept_as_renewal():
    """옛 서버 호환: 허가 응답에 lease_id가 없으면 번호를 검사할 수 없어 예전처럼 같은 임대의 연장으로 받는다. 임대마다
    한 번만 경고·기록한다."""
    e = zl.FakeE()
    records = []

    def old_server(zone_id, action, lease_id, requester, serial):
        reply = e(zone_id, action, lease_id, requester, serial)
        return LockReply(reply.granted, "" if lease_id else reply.lease_id, reply.lease_until_ns, reply.holder,
                         reply.reason)

    lock = ArmZoneLock(old_server, lambda: e.now, zl.ZONES, lambda: True,
                       timing=ArmZoneLockTiming(retry_interval_s=0.01, max_wait_s=0.05),
                       record=lambda event, **f: records.append((event, f)), monotonic=zl.Clock())
    lock.ensure("CELL_1")
    for _ in range(3):
        e.now += LEASE_NS - SEC
        lock.renew_due()

    assert lock.held() == ("HZ_CELL_1", "L1", e.now + LEASE_NS)
    assert zl.events(records).count("zone_lock_renew_without_lease_id") == 1
    assert "zone_lock_renew_failed" not in zl.events(records)


def test_same_lease_id_renewal_is_unchanged():
    """회귀: 같은 번호가 오는 보통 갱신은 그대로 연장(경고·기록 없음)."""
    lock, e, records, _ = zl.make()
    lock.ensure("CELL_1")
    e.now += LEASE_NS - SEC
    lock.renew_due()
    assert lock.held() == ("HZ_CELL_1", "L1", e.now + LEASE_NS)
    assert zl.events(records) == ["zone_lock_acquired"]


# ---------------------------------------------------------------- 시계 모름(0)

def test_unknown_clock_renews_instead_of_trusting_the_lease():
    """시계가 0 이하(SIM 시계를 아직 모름)면 여유를 잴 수 없으므로 갱신 스레드는 갱신하고, 목표 받기 전에도 갱신해
    E에 확인한다."""
    e = zl.FakeE()
    clock = {"now": e.now}
    lock = ArmZoneLock(e, lambda: clock["now"], zl.ZONES, lambda: True,
                       timing=ArmZoneLockTiming(retry_interval_s=0.01, max_wait_s=0.05), monotonic=zl.Clock())
    lock.ensure("CELL_1")

    clock["now"] = 0
    lock.renew_due()
    assert e.actions()[-1] == ("HZ_CELL_1", "ACQUIRE", "L1")

    calls = len(e.calls)
    assert lock.ensure("CELL_1").ok
    assert len(e.calls) == calls + 1 and e.actions()[-1] == ("HZ_CELL_1", "ACQUIRE", "L1")


# ---------------------------------------------------------------- 수신기(ROS 맥락, 실제 토픽 없음)

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("action_msgs.msg")
import test_place_table_538 as pt  # noqa: E402  (표 수신기 가짜)
import test_stop_recovery as rec  # noqa: E402  (목표 가짜, rclpy 맥락)

from robot_server_package import sort_manager as SM  # noqa: E402

ros = rec.ros          # rclpy 맥락 fixture


class SimTime:
    """늘 도는 SIM 시계 가짜(table_clock)."""

    def __init__(self, now):
        self.now = now

    def __call__(self):
        return self.now


def clock_node(tmp_path, e, sim):
    """잠금을 켠 관리 수신기. 실행기 시계(backend.now)는 시험이 멈춰 두고, table_clock은 sim이 따로 흐른다."""
    from std_srvs.srv import Trigger
    backend, events = pt.TableBackend(), rec.Records()
    node = SM.SortGoalReceiver(f"/sort_part_test_749_{rec.uuid.uuid4().hex[:8]}", backend,
                               tmp_path / "run.sqlite", None, events, logistics=True,
                               zone_lock_enabled=True, zone_of_slot=zl.ZONES, zone_lock_call=e,
                               zone_lock_timing=zl.FAST, table_clock=sim)
    node._start_timer.cancel()
    node._home_checked = True
    node._discard_vision_detections = lambda reason: (True, "ok")
    assert node._start_run(None, Trigger.Response()).message == "RUN_STARTED"
    return node, backend, events


def test_receiver_renews_between_goals_while_arm_clock_is_frozen(ros, tmp_path):
    """(가) 목표가 끝난 뒤 팔 노드 시계는 멈춰도 SIM 시간은 흐른다. 갱신은 table_clock으로 재므로 임대 끝 5 s 전부터
    만료 전에 같은 번호로 나간다. 고치기 전(실행기 시계)에는 멈춘 시계로 「여유 있음」이라 갱신하지 않았다."""
    e = zl.FakeE()
    sim = SimTime(e.now)
    node, backend, _ = clock_node(tmp_path, e, sim)
    try:
        zl.slot_table(node, a="CELL_2", b="CELL_2")
        assert pt.run_goal(node, "BOLT_A").status == "SUCCEEDED"
        assert node._zone_lock.held()[:2] == ("HZ_CELL_2", "L1")
        until = node._zone_lock.held()[2]
        frozen = backend.now

        # 목표 사이: SIM은 임대 끝 6 s 전 → 갱신 없음, 4 s 전 → 갱신(실행기 시계는 그대로)
        e.now = sim.now = until - 6 * SEC
        node._zone_lock.renew_due()
        assert e.actions()[-1] == ("HZ_CELL_2", "ACQUIRE", "")
        e.now = sim.now = until - 4 * SEC
        node._zone_lock.renew_due()
        assert backend.now == frozen
        assert e.actions()[-1] == ("HZ_CELL_2", "ACQUIRE", "L1")
        assert node._zone_lock.held() == ("HZ_CELL_2", "L1", sim.now + LEASE_NS)
    finally:
        node.destroy_node()


def test_receiver_table_not_stale_when_arm_clock_was_frozen(ros, tmp_path):
    """(다) 목표 사이 팔 노드 시계가 멈춘 동안에도 E는 표를 1 s마다 다시 낸다. 받은 시각·오래됨을 table_clock으로 재므로,
    17 s 쉰 뒤 팔 시계가 한꺼번에 따라잡아도 표 오래됨이 나지 않고 다음 목표를 받는다. 고치기 전에는 받은 시각이 멈춘 값
    으로 적혀 「PlaceTable stale(age 17 s)」이 났다(lease_l2_report §3)."""
    e = zl.FakeE()
    sim = SimTime(e.now)
    node, backend, events = clock_node(tmp_path, e, sim)
    try:
        zl.slot_table(node)
        assert pt.run_goal(node, "BOLT_A").status == "SUCCEEDED"

        # 목표 없음 17 s: SIM만 흐르고 표는 1 s마다 옴, 그동안 오래됨 점검 타이머도 돎
        for step in range(1, 18):
            sim.now += SEC
            zl.slot_table(node, stamp=1 + step)
            node._check_place_table_stale()

        # 다음 목표: 팔 시계가 따라잡음
        backend.now = sim.now
        node._check_place_table_stale()
        assert pt.run_goal(node, "BOLT_B").status == "SUCCEEDED"
        assert pt.events_of(events, "place_table_stale") == []
    finally:
        node.destroy_node()


def test_receiver_table_goes_stale_on_the_running_clock(ros, tmp_path):
    """회귀: 표가 정말 끊기면 목표가 없어도 table_clock으로 3 s 뒤 오래됨이 기록되고 새 목표를 거부한다."""
    from robot_server_package.place_table import STALE_AFTER_NS
    e = zl.FakeE()
    sim = SimTime(e.now)
    node, _, events = clock_node(tmp_path, e, sim)
    try:
        zl.slot_table(node)
        sim.now += STALE_AFTER_NS + 1
        node._check_place_table_stale()
        assert len(pt.events_of(events, "place_table_stale")) == 1
        assert pt.run_goal(node, "BOLT_A").reason == "PLACE_TABLE_TIMEOUT"
    finally:
        node.destroy_node()


def test_receiver_unknown_clock_refuses_goal_as_stale(ros, tmp_path):
    """시계 모름(table_clock 0): 표는 오래됨으로 보고 목표를 거부한다(팔은 움직이지 않음)."""
    e = zl.FakeE()
    sim = SimTime(0)
    node, backend, _ = clock_node(tmp_path, e, sim)
    try:
        zl.slot_table(node)
        assert pt.run_goal(node, "BOLT_A").reason == "PLACE_TABLE_TIMEOUT"
        assert "execute" not in backend.calls and e.calls == []
    finally:
        node.destroy_node()


def test_receiver_without_table_clock_keeps_the_executor_clock(ros, tmp_path):
    """회귀(호환): table_clock을 주지 않으면 예전처럼 실행기 시계를 쓴다(기존 시험·받기만 실행)."""
    node, backend, _ = pt.node_with(tmp_path, counter=False)
    try:
        backend.now = 123 * SEC
        assert node._table_now_ns() == 123 * SEC
    finally:
        node.destroy_node()


def test_main_passes_the_running_sim_clock_for_logistics_runs():
    """main은 물류 연동 Gazebo 실행에서 SimClock을 만들어 table_clock으로 넘기고, 끝날 때 닫는다(Gazebo 없이 띄울 수
    없어 소스로 확인)."""
    source = inspect.getsource(SM.main)
    assert "sim_clock = SimClock()" in source
    assert "table_clock=sim_clock.now_ns if sim_clock is not None else None" in source
    assert "sim_clock.close()" in source


# ---------------------------------------------------------------- SimClock(실제 /clock)

def test_sim_clock_follows_clock_topic_without_other_spin(ros):
    """SimClock은 자기 실행기 스레드로 /clock을 받는다. 시험 쪽은 아무 노드도 spin하지 않는데 /clock 발행 시각을 따라간다.
    받기 전에는 0(시각 모름)."""
    import time
    from rosgraph_msgs.msg import Clock
    from builtin_interfaces.msg import Time
    from robot_server_package.sim_clock import SimClock

    pub_node = rclpy.create_node(f"clock_pub_749_{rec.uuid.uuid4().hex[:8]}")
    pub = pub_node.create_publisher(Clock, "/clock", 10)
    clock = SimClock(f"c_sort_sim_clock_test_{rec.uuid.uuid4().hex[:8]}")
    try:
        assert clock.now_ns() == 0

        def wait_for(sec):
            """/clock을 sec로 내고 SimClock이 따라올 때까지 기다림(벽시계 상한 5 s)."""
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                pub.publish(Clock(clock=Time(sec=sec)))
                if clock.now_ns() == sec * SEC:
                    return True
                time.sleep(0.02)
            return False

        assert wait_for(10)
        assert wait_for(30)
    finally:
        clock.close()
        pub_node.destroy_node()
