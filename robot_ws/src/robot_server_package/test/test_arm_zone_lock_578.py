"""#578(로봇 실행 설계 §5.5·§5.6·§9.6 D9, E 협업 요청 EA-07 ①, A 결정 2026-12-04 「가」): 분류 팔(C 실행 관리자)이
놓을 상자 표 항목 `slot_id`의 교대 구역 잠금을 쥐고, 갱신하고, 넘김 요청·파레트 교체 때 HOME 확인 뒤 반납한다.

#578 전 코드에는 잠금이 없어서 잠금을 못 받아도 목표를 실행한다. 그래서 거부·반납 시험이 실패한다. 순수 시험은 E
`central_agent/zonelock.py` 규칙을 줄인 가짜 E로, ROS 시험은 가짜 ZoneLock 서비스와 zone_lock_state 발행으로 본다.
Gazebo 없음.
"""
from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace as N

import pytest

from robot_server_package.arm_zone_lock import (REFUSE_NOT_GRANTED, REFUSE_UNKNOWN_SLOT, ArmZoneLock,
                                                ArmZoneLockTiming, LockReply, ZoneLockCallError, ZoneTableError,
                                                load_zone_table)

SEC = 1_000_000_000
LEASE_NS = 20 * SEC                      # 임대 20 s(12/2 팀 회의 결정)
ZONES = {"CELL_1": "HZ_CELL_1", "CELL_2": "HZ_CELL_2", "CELL_NUT": ""}
REPO = Path(__file__).resolve().parents[4]


class FakeE:
    """E 잠금 서비스 가짜(E zonelock.py의 acquire·release 규칙을 줄임). 부른 기록과 바꿔 낄 응답을 가진다."""

    def __init__(self):
        self.now = 100 * SEC
        self.zones = {z: N(holder="NONE", lease_id="", until=0, handover=False) for z in ("HZ_CELL_1", "HZ_CELL_2")}
        self.calls = []
        self.seq = 0
        self.off = False
        self.fail = None                 # 부르기 실패(ZoneLockCallError 사유)
        self.renew_reason = None         # 갱신을 이 사유로 거절

    def __call__(self, zone_id, action, lease_id, requester, serial):
        """요청 하나(ZoneLock.srv)."""
        self.calls.append((zone_id, action, lease_id, requester, serial))
        if self.fail:
            raise ZoneLockCallError(self.fail, "가짜")
        zone = self.zones.get(zone_id)
        if zone is None:
            return LockReply(False, reason="UNKNOWN_ZONE")

        if action == "RELEASE":
            if zone.holder == "NONE" or lease_id != zone.lease_id:
                return LockReply(False, holder=zone.holder, reason="LEASE_MISMATCH")
            zone.holder, zone.lease_id, zone.until = "NONE", "", 0
            return LockReply(True, holder="NONE")

        if self.off:
            return LockReply(False, holder=zone.holder, reason="AGENT_OFF")
        if zone.holder == "ARM":
            if self.renew_reason:
                return LockReply(False, holder="ARM", reason=self.renew_reason)
            if lease_id and lease_id != zone.lease_id:
                return LockReply(False, holder="ARM", reason="LEASE_MISMATCH")
            zone.until = self.now + LEASE_NS
            return LockReply(True, zone.lease_id, zone.until, "ARM")
        if zone.holder != "NONE":
            return LockReply(False, holder=zone.holder, reason="HELD_BY_OTHER")
        if zone.handover:
            return LockReply(False, holder="NONE", reason="QUEUED")
        self.seq += 1
        zone.holder, zone.lease_id, zone.until = "ARM", f"L{self.seq}", self.now + LEASE_NS
        return LockReply(True, zone.lease_id, zone.until, "ARM")

    def actions(self):
        """부른 (구역, 동작, lease_id)."""
        return [(z, a, l) for z, a, l, _r, _s in self.calls]


class Clock:
    """벽시계 가짜: 기다림(stop.wait)은 실제로 짧게 기다리므로 단조 시계만 앞으로 감는다."""

    def __init__(self):
        self.t = 0.0

    def __call__(self):
        self.t += 0.02
        return self.t


def make(e=None, home=True, **timing):
    """가짜 E와 잠금 모듈. 돌려주는 것: (잠금, E, 기록 목록, HOME 부른 횟수 목록)."""
    e = e or FakeE()
    records, homes = [], []

    def go_home():
        homes.append(1)
        return home if not callable(home) else home()

    lock = ArmZoneLock(e, lambda: e.now, ZONES, go_home,
                       timing=ArmZoneLockTiming(**{"retry_interval_s": 0.01, "max_wait_s": 0.05, **timing}),
                       record=lambda event, **f: records.append((event, f)), monotonic=Clock())
    return lock, e, records, homes


def events(records):
    """사건 이름만."""
    return [name for name, _ in records]


# ---------------------------------------------------------------- 구역 표

def test_zone_table_from_d_layout():
    """D layout.yaml v0에서 slot_id → zone_id: 셀 두 자리는 자리별 구역, 너트 자리는 빈 값(잠금 필요 없음)."""
    table = load_zone_table(REPO / "config/logistics/layout.yaml")
    assert table["CELL_1"] == "HZ_CELL_1" and table["CELL_2"] == "HZ_CELL_2"
    assert table["CELL_NUT"] == ""


@pytest.mark.parametrize("text, message", [
    ("slots: []\n", "slots 목록이 없음"),
    ("slots:\n  - {zone_id: HZ}\n", "slot_id가 빈 자리"),
    ("slots:\n  - {slot_id: A, zone_id: 3}\n", "zone_id가 글자가 아님"),
    ("slots:\n  - {slot_id: A}\n  - {slot_id: A}\n", "slot_id 중복"),
])
def test_zone_table_rejects_bad_layout(tmp_path, text, message):
    """틀린 구역 표는 읽지 않는다(잠금을 조용히 끄지 않게)."""
    path = tmp_path / "layout.yaml"
    path.write_text(text, encoding="utf-8")
    with pytest.raises(ZoneTableError, match=message):
        load_zone_table(path)


def test_slot_bins_from_d_layout():
    """#739: D layout.yaml에서 자리별 볼트 상자 기준 중심(m). CELL_1·CELL_2는 A·B 상자 자리가 서로 반대."""
    from robot_server_package.place_retarget import load_slot_bins
    bins = load_slot_bins(REPO / "config/logistics/layout.yaml")
    assert bins["CELL_1"] == {"BOLT_A": (.235, -.35), "BOLT_B": (.085, -.35)}
    assert bins["CELL_2"] == {"BOLT_A": (.085, .35), "BOLT_B": (.235, .35)}


@pytest.mark.parametrize("text, message", [
    ("slots: []\n", "slots 목록이 없음"),
    ("slots:\n  - {zone_id: HZ}\n", "slot_id가 빈 자리"),
    ("slots:\n  - {slot_id: A}\n  - {slot_id: A}\n", "slot_id 중복"),
    ("slots:\n  - {slot_id: A, bins: [{part_class: BOLT_A, ref_center_m: [.1, .nan]}]}\n", "수 두 개"),
    ("slots:\n  - {slot_id: A, bins: [{part_class: BOLT_A, ref_center_m: [.1, .2]},"
     " {part_class: BOLT_A, ref_center_m: [.3, .2]}]}\n", "상자가 둘"),
])
def test_slot_bins_reject_bad_layout(tmp_path, text, message):
    """#739: 틀린 자리 기준값은 읽지 않는다(엉뚱한 곳에 놓지 않게)."""
    from robot_server_package.place_retarget import SlotBinError, load_slot_bins
    path = tmp_path / "layout.yaml"
    path.write_text(text, encoding="utf-8")
    with pytest.raises(SlotBinError, match=message):
        load_slot_bins(path)


# ---------------------------------------------------------------- 받기(목표 받기 전)

def test_acquire_once_then_hold_without_asking_again():
    """첫 목표에서 ACQUIRE(requester ARM, serial 빈 값)로 받고, 같은 구역의 다음 목표는 다시 묻지 않는다(D9)."""
    lock, e, records, _ = make()
    assert lock.ensure("CELL_1").ok
    assert lock.ensure("CELL_1").ok
    assert e.calls == [("HZ_CELL_1", "ACQUIRE", "", "ARM", "")]
    assert lock.held() == ("HZ_CELL_1", "L1", e.now + LEASE_NS)
    assert events(records) == ["zone_lock_acquired"]


def test_slot_without_zone_needs_no_lock():
    """구역이 빈 자리(너트)는 서비스를 부르지 않고 받는다."""
    lock, e, _, _ = make()
    assert lock.ensure("CELL_NUT").ok and e.calls == []


@pytest.mark.parametrize("slot_id", ["", "CELL_9"])
def test_unknown_or_missing_slot_is_refused(slot_id):
    """slot_id가 비었거나 구역 표에 없으면 조용히 들어가지 않고 ZONE_LOCK_UNKNOWN_SLOT."""
    lock, e, _, _ = make()
    result = lock.ensure(slot_id)
    assert not result.ok and result.reason == REFUSE_UNKNOWN_SLOT and e.calls == []


def test_waits_on_queued_then_gets_it():
    """HELD_BY_OTHER를 받으면 간격을 두고 다시 묻고, 그 사이 풀리면 받는다."""
    e = FakeE()
    e.zones["HZ_CELL_1"].holder = "AMR"
    answers = iter([False, True])

    def call(*args):
        if next(answers):
            e.zones["HZ_CELL_1"].holder = "NONE"
        return e(*args)
    lock, _, _, _ = make(e, max_wait_s=1.0)
    lock._call = call
    assert lock.ensure("CELL_1").ok
    assert [a for _z, a, _l in e.actions()] == ["ACQUIRE", "ACQUIRE"]


def test_wait_limit_refuses_goal():
    """다른 쪽이 계속 쥐고 있으면 기다림 상한에서 ZONE_LOCK_NOT_GRANTED(마지막 사유를 설명에)."""
    e = FakeE()
    e.zones["HZ_CELL_1"].holder = "AMR"
    lock, _, records, _ = make(e)
    result = lock.ensure("CELL_1")
    assert not result.ok and result.reason == REFUSE_NOT_GRANTED
    assert "WAIT_TIMEOUT" in result.detail and "HELD_BY_OTHER" in result.detail
    assert len(e.calls) >= 2 and lock.held() is None
    assert events(records) == ["zone_lock_not_granted"]


@pytest.mark.parametrize("setup, reason", [
    (lambda e: setattr(e, "off", True), "AGENT_OFF"),
    (lambda e: setattr(e, "fail", "SERVICE_UNAVAILABLE"), "SERVICE_UNAVAILABLE"),
    (lambda e: setattr(e, "fail", "TIMEOUT"), "TIMEOUT"),
])
def test_unretryable_reasons_refuse_at_once(setup, reason):
    """AGENT_OFF·서비스 없음·응답 없음은 다시 묻지 않고 바로 거부."""
    e = FakeE()
    setup(e)
    lock, _, _, _ = make(e)
    result = lock.ensure("CELL_1")
    assert not result.ok and result.reason == REFUSE_NOT_GRANTED and reason in result.detail
    assert len(e.calls) == 1


# ---------------------------------------------------------------- 갱신

def test_renew_before_lease_end_with_same_lease_id():
    """임대 끝 5 s 전까지는 갱신하지 않고, 여유 안에 들면 같은 lease_id로 ACQUIRE해 끝 시각을 늘린다(SIM_TIME)."""
    lock, e, _, _ = make()
    lock.ensure("CELL_1")
    e.now += LEASE_NS - 6 * SEC
    lock.renew_due()
    assert len(e.calls) == 1
    e.now += 2 * SEC
    lock.renew_due()
    assert e.calls[-1][:3] == ("HZ_CELL_1", "ACQUIRE", "L1")
    assert lock.held() == ("HZ_CELL_1", "L1", e.now + LEASE_NS)


def test_renew_failure_refuses_new_goals_until_renewed():
    """갱신 실패(AGENT_OFF)는 기록하고 다음 목표를 받지 않는다. E가 돌아오면 그 목표 때 다시 갱신해 받는다."""
    lock, e, records, _ = make()
    lock.ensure("CELL_1")
    e.now += LEASE_NS - SEC
    e.renew_reason = "AGENT_OFF"
    lock.renew_due()
    assert "zone_lock_renew_failed" in events(records)

    result = lock.ensure("CELL_1")
    assert not result.ok and result.reason == REFUSE_NOT_GRANTED and "AGENT_OFF" in result.detail

    e.renew_reason = None
    assert lock.ensure("CELL_1").ok and lock.held()[1] == "L1"


def test_lease_mismatch_drops_lease_and_refuses():
    """갱신이 LEASE_MISMATCH면 임대를 잃은 것으로 빼고 그 목표를 거부한다. 다음 목표는 새로 요청한다."""
    lock, e, _, _ = make()
    lock.ensure("CELL_1")
    e.zones["HZ_CELL_1"].lease_id = "L9"            # E 쪽 임대가 바뀜
    e.now += LEASE_NS - SEC
    lock.renew_due()
    assert lock.held() is None

    e.zones["HZ_CELL_1"].holder = "NONE"
    assert lock.ensure("CELL_1").ok and lock.held()[:2] == ("HZ_CELL_1", "L2")
    assert e.actions()[-1] == ("HZ_CELL_1", "ACQUIRE", "")


def test_mismatch_found_at_goal_time_refuses_that_goal():
    """목표 받을 때 임대가 끝나 있어 갱신했더니 LEASE_MISMATCH: 그 목표는 거부."""
    lock, e, _, _ = make()
    lock.ensure("CELL_1")
    e.zones["HZ_CELL_1"].lease_id = "L9"
    e.now += LEASE_NS + SEC
    result = lock.ensure("CELL_1")
    assert not result.ok and "LEASE_MISMATCH" in result.detail and lock.held() is None


# ---------------------------------------------------------------- 넘김 요청

def test_handover_finishes_then_home_release_and_refuses_until_granted():
    """넘김 요청: 진행 중 한 건 동안은 쥔 채(갱신은 계속), 끝난 뒤 settle에서 HOME 확인 → RELEASE. 그 뒤 그 구역
    목표는 QUEUED로 거부되고, E가 넘김을 마치면 다시 받는다."""
    lock, e, records, homes = make()
    lock.ensure("CELL_1")

    # 1) 넘김 요청이 옴(진행 중 한 건은 부르는 쪽이 끝까지 함: 그동안 반납하지 않음)
    e.zones["HZ_CELL_1"].handover = True
    lock.on_state("HZ_CELL_1", "ARM", True)
    assert lock.handover_pending() and lock.held() is not None
    e.now += LEASE_NS - SEC
    lock.renew_due()
    assert e.actions()[-1] == ("HZ_CELL_1", "ACQUIRE", "L1")

    # 2) 한 건이 끝남: HOME 확인 뒤 반납
    lock.settle()
    assert homes == [1] and lock.held() is None
    assert e.actions()[-1] == ("HZ_CELL_1", "RELEASE", "L1")
    assert events(records)[1:3] == ["zone_lock_handover_requested", "zone_lock_released"]

    # 3) 다시 받을 때까지 새 목표 거부
    result = lock.ensure("CELL_1")
    assert not result.ok and result.reason == REFUSE_NOT_GRANTED and "QUEUED" in result.detail

    # 4) 이동 로봇이 끝내 넘김이 풀림: 다시 받음
    e.zones["HZ_CELL_1"].handover = False
    lock.on_state("HZ_CELL_1", "NONE", False)
    assert lock.ensure("CELL_1").ok and lock.held()[0] == "HZ_CELL_1"


def test_handover_pending_at_goal_time_releases_first():
    """settle 주기 전에 새 목표가 오면, 그 목표를 받기 전에 넘김(HOME → 반납)을 먼저 하고 그 목표는 거부."""
    lock, e, _, homes = make()
    lock.ensure("CELL_1")
    e.zones["HZ_CELL_1"].handover = True
    lock.on_state("HZ_CELL_1", "ARM", True)
    result = lock.ensure("CELL_1")
    assert not result.ok and homes == [1]
    assert ("HZ_CELL_1", "RELEASE", "L1") in e.actions()


def test_handover_without_home_keeps_lease_and_refuses():
    """HOME을 확인하지 못하면 반납하지 않고(든 채 넘기지 않음) 새 목표도 받지 않는다."""
    lock, e, records, _ = make(home=False)
    lock.ensure("CELL_1")
    lock.on_state("HZ_CELL_1", "ARM", True)
    lock.settle()
    lock.settle()
    assert lock.held() is not None and "RELEASE" not in [a for _z, a, _l in e.actions()]
    assert events(records).count("zone_lock_release_deferred") == 1      # 주기마다 쌓지 않음
    result = lock.ensure("CELL_1")
    assert not result.ok and "HANDOVER_PENDING" in result.detail


def test_handover_for_other_zone_or_other_holder_is_ignored():
    """쥐지 않은 구역의 넘김 요청, 쥔 쪽이 팔이 아닌 상태는 반납하지 않는다."""
    lock, e, _, homes = make()
    lock.ensure("CELL_1")
    lock.on_state("HZ_CELL_2", "ARM", True)
    lock.on_state("HZ_CELL_1", "AMR", True)
    lock.settle()
    assert homes == [] and lock.held()[0] == "HZ_CELL_1"


# ---------------------------------------------------------------- 파레트 교체(slot_id 바뀜)

def test_slot_change_releases_old_zone_then_acquires_new():
    """표의 slot_id가 CELL_1 → CELL_2: HOME 확인 → 옛 구역 RELEASE → 새 구역 ACQUIRE. 두 구역을 함께 쥐지 않음."""
    lock, e, records, homes = make()
    lock.ensure("CELL_1")
    assert lock.ensure("CELL_2").ok
    assert e.actions() == [("HZ_CELL_1", "ACQUIRE", ""), ("HZ_CELL_1", "RELEASE", "L1"),
                           ("HZ_CELL_2", "ACQUIRE", "")]
    assert homes == [1] and lock.held()[0] == "HZ_CELL_2"
    assert e.zones["HZ_CELL_1"].holder == "NONE"
    assert events(records) == ["zone_lock_acquired", "zone_lock_released", "zone_lock_acquired"]


def test_slot_change_without_home_keeps_old_zone():
    """HOME을 확인하지 못하면 옛 구역을 쥔 채 새 구역을 요청하지 않고 거부."""
    lock, e, _, _ = make(home=False)
    lock.ensure("CELL_1")
    result = lock.ensure("CELL_2")
    assert not result.ok and lock.held()[0] == "HZ_CELL_1"
    assert [z for z, _a, _l in e.actions()] == ["HZ_CELL_1"]


def test_slot_change_uses_the_given_home_check():
    """#739: ensure에 준 HOME 확인(쥔 채 바꾸기용)을 기본 확인 대신 쓴다. 거짓이면 옛 구역을 쥔 채 거부."""
    lock, e, _, homes = make()
    lock.ensure("CELL_1")
    asked = []
    assert not lock.ensure("CELL_2", go_home=lambda: asked.append(1) or False).ok
    assert lock.held()[0] == "HZ_CELL_1" and asked == [1] and homes == []
    assert lock.ensure("CELL_2", go_home=lambda: True).ok and lock.held()[0] == "HZ_CELL_2" and homes == []


def test_nut_goal_keeps_bolt_zone():
    """너트(구역 없음) 목표는 쥔 볼트 구역을 반납하지 않는다."""
    lock, e, _, homes = make()
    lock.ensure("CELL_1")
    assert lock.ensure("CELL_NUT").ok and lock.held()[0] == "HZ_CELL_1" and homes == []


# ---------------------------------------------------------------- 수신기(ROS)

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("action_msgs.msg")
import test_place_table_538 as pt  # noqa: E402  (표 수신기 가짜)
import test_stop_recovery as rec  # noqa: E402  (목표 가짜, rclpy 맥락)

from robot_server_package import sort_manager as SM  # noqa: E402

ros = rec.ros          # rclpy 맥락 fixture
FAST = ArmZoneLockTiming(retry_interval_s=0.01, max_wait_s=0.05)


def zone_node(tmp_path, call=None, logistics=True, enabled=True):
    """잠금을 켠 관리 수신기(실행 시작함, 개수 세기 없음). 돌려주는 것: (노드, 실행기, 기록)."""
    from std_srvs.srv import Trigger
    backend, events_ = pt.TableBackend(), rec.Records()
    node = SM.SortGoalReceiver(f"/sort_part_test_578_{rec.uuid.uuid4().hex[:8]}", backend,
                               tmp_path / "run.sqlite", None, events_, logistics=logistics,
                               zone_lock_enabled=enabled, zone_of_slot=ZONES, zone_lock_call=call,
                               zone_lock_timing=FAST)
    node._start_timer.cancel()
    node._home_checked = True
    node._discard_vision_detections = lambda reason: (True, "ok")
    assert node._start_run(None, Trigger.Response()).message == "RUN_STARTED"
    return node, backend, events_


def slot_table(node, a="CELL_1", b="CELL_1", nut="CELL_NUT", stamp=1, generation=1):
    """놓을 상자 표(가짜 발행): 종류별 slot_id를 정함."""
    from eyetoarm_interfaces.msg import PlaceTable, PlaceTableEntry
    entries = []
    for part, slot in (("BOLT_A", a), ("BOLT_B", b), ("NUT", nut)):
        raw = pt.row(part, generation)
        entries.append(PlaceTableEntry(**{**vars(raw), "slot_id": slot}))
    node._on_place_table(PlaceTable(publish_stamp_ns=stamp, entries=entries))


def state(node, zone, holder, handover):
    """zone_lock_state 하나(가짜 발행)."""
    from eyetoarm_interfaces.msg import ZoneLockState
    node._on_zone_lock_state(ZoneLockState(zone_id=zone, holder=holder, handover_requested=handover))


def test_receiver_refuses_goal_without_lock_and_does_not_move(ros, tmp_path):
    """이동 로봇이 구역을 쥐고 있으면 목표는 ZONE_LOCK_NOT_GRANTED, 팔은 실행하지 않음. 풀리면 받는다."""
    e = FakeE()
    e.zones["HZ_CELL_1"].holder = "AMR"
    node, backend, events_ = zone_node(tmp_path, e)
    try:
        slot_table(node)
        assert pt.run_goal(node, "BOLT_A").reason == "ZONE_LOCK_NOT_GRANTED"
        assert "execute" not in backend.calls
        assert pt.events_of(events_, "zone_lock_goal_refused")[0]["zone_id"] == "HZ_CELL_1"

        e.zones["HZ_CELL_1"].holder = "NONE"
        assert pt.run_goal(node, "BOLT_A").status == "SUCCEEDED"
        calls = len(e.calls)
        assert pt.run_goal(node, "BOLT_B").status == "SUCCEEDED"     # 볼트 A·B는 같은 구역: 다시 묻지 않음
        assert len(e.calls) == calls
        assert pt.events_of(events_, "zone_lock_acquired")[0]["zone_id"] == "HZ_CELL_1"
    finally:
        node.destroy_node()


def test_receiver_refuses_unknown_slot_and_passes_nut(ros, tmp_path):
    """구역 표에 없는 slot_id는 ZONE_LOCK_UNKNOWN_SLOT. 너트 자리(구역 없음)는 서비스 없이 실행."""
    e = FakeE()
    node, backend, _ = zone_node(tmp_path, e)
    try:
        slot_table(node, a="CELL_9")
        assert pt.run_goal(node, "BOLT_A").reason == "ZONE_LOCK_UNKNOWN_SLOT"
        assert pt.run_goal(node, "NUT").status == "SUCCEEDED"
        assert e.calls == [] and backend.calls.count("execute") == 1
    finally:
        node.destroy_node()


def test_receiver_handover_after_goal_homes_releases_and_refuses(ros, tmp_path):
    """한 건 진행 중 넘김 요청: 그 건은 끝까지 성공, 끝난 뒤 settle에서 HOME 확인(기존 홈 확인) → 반납, 다음 목표는
    거부. 넘김이 끝나면 다시 받는다."""
    e = FakeE()
    node, backend, events_ = zone_node(tmp_path, e)
    try:
        slot_table(node)

        def plan(*_):
            e.zones["HZ_CELL_1"].handover = True
            state(node, "HZ_CELL_1", "ARM", True)
            node._zone_lock_settle()          # 진행 중이라 실행 잠금을 못 잡음: 반납하지 않음
            assert node._zone_lock.held() is not None
            return 5
        backend.plan = plan
        assert pt.run_goal(node, "BOLT_A").status == "SUCCEEDED"
        backend.plan = None

        node._zone_lock_settle()
        assert ("HZ_CELL_1", "RELEASE", "L1") in e.actions()
        assert backend.calls[-2:] == ["at_home", "refresh_hold"]          # _home_check 경로
        assert pt.events_of(events_, "zone_lock_released")[0]["why"] == "handover"

        assert pt.run_goal(node, "BOLT_B").reason == "ZONE_LOCK_NOT_GRANTED"
        e.zones["HZ_CELL_1"].handover = False
        state(node, "HZ_CELL_1", "NONE", False)
        assert pt.run_goal(node, "BOLT_B").status == "SUCCEEDED"
    finally:
        node.destroy_node()


def test_receiver_slot_change_switches_zone(ros, tmp_path):
    """표가 CELL_1 → CELL_2로 넘어가면 다음 목표 전에 옛 구역 반납·새 구역 요청."""
    e = FakeE()
    node, _, _ = zone_node(tmp_path, e)
    try:
        slot_table(node)
        assert pt.run_goal(node, "BOLT_A", 1).status == "SUCCEEDED"
        slot_table(node, a="CELL_2", b="CELL_2", stamp=2, generation=2)
        assert pt.run_goal(node, "BOLT_B", 2).status == "SUCCEEDED"
        assert e.actions() == [("HZ_CELL_1", "ACQUIRE", ""), ("HZ_CELL_1", "RELEASE", "L1"),
                               ("HZ_CELL_2", "ACQUIRE", "")]
    finally:
        node.destroy_node()


def holding_zone_switch(node, backend, at_home=True):
    """실행기 가짜: 집은 뒤 표를 CELL_2(세대 2)로 바꾸고, 새 놓을 곳의 구역 바꾸기를 HOME에서 부른다.
    HOME 판정은 `at_home`(관절 기준 확인). 돌려주는 것: 새 놓을 곳 목록."""
    seen = []
    backend.home = at_home

    def execute(request, publish, cancel_requested, *args, **kwargs):
        backend.calls.append("execute")
        backend.holding_object = True
        slot_table(node, a="CELL_2", b="CELL_2", stamp=2, generation=2)
        assert kwargs["place_table_current"]() is False
        target = kwargs["place_retarget"]()
        seen.append(target)
        target.switch_zone()
        backend.holding_object = False
        return 5
    backend.execute = execute
    return seen


def test_receiver_switches_zone_while_holding_for_new_bin(ros, tmp_path):
    """#739: 쥔 채 표가 CELL_1 → CELL_2. 새 놓을 곳에 구역 바꾸기가 붙고, HOME(관절 기준)에서 옛 구역 반납 →
    새 구역 받기. 부품을 쥐고 있어도 잠그지 않고 목표는 성공한다."""
    e = FakeE()
    node, backend, events_ = zone_node(tmp_path, e)
    node._slot_bins = {"CELL_1": {"BOLT_A": (.235, -.35)}, "CELL_2": {"BOLT_A": (.085, .35)}}
    try:
        slot_table(node)
        seen = holding_zone_switch(node, backend)
        assert pt.run_goal(node, "BOLT_A", 1).status == "SUCCEEDED"
        assert seen[0].slot_id == "CELL_2" and seen[0].center_xy_m == (.085, .35)
        assert e.actions() == [("HZ_CELL_1", "ACQUIRE", ""), ("HZ_CELL_1", "RELEASE", "L1"),
                               ("HZ_CELL_2", "ACQUIRE", "")]
        assert pt.events_of(events_, "place_retarget")[0]["zone_switch"] is True
    finally:
        node.destroy_node()


def test_receiver_zone_switch_refused_while_holding_fails_with_zone_reason(ros, tmp_path):
    """#739: 새 구역을 이동 로봇이 쥐고 있으면 쥔 채 구역 바꾸기가 ZONE_LOCK_NOT_GRANTED로 실패. 옛 구역은
    반납했고(HOME 확인됨) 새 구역은 못 받았으며, 거부가 holding = True로 기록된다."""
    e = FakeE()
    e.zones["HZ_CELL_2"].holder = "AMR"
    node, backend, events_ = zone_node(tmp_path, e)
    node._slot_bins = {"CELL_2": {"BOLT_A": (.085, .35)}}
    try:
        slot_table(node)
        holding_zone_switch(node, backend)
        result = pt.run_goal(node, "BOLT_A", 1)
        assert result.reason == "ZONE_LOCK_NOT_GRANTED"
        refused = pt.events_of(events_, "zone_lock_goal_refused")
        assert refused and refused[-1]["holding"] is True
    finally:
        node.destroy_node()


def test_receiver_agent_off_refuses(ros, tmp_path):
    """E가 꺼짐(AGENT_OFF): 새 목표 거부, 팔은 그대로."""
    e = FakeE()
    e.off = True
    node, backend, _ = zone_node(tmp_path, e)
    try:
        slot_table(node)
        assert pt.run_goal(node, "BOLT_A").reason == "ZONE_LOCK_NOT_GRANTED"
        assert "execute" not in backend.calls
    finally:
        node.destroy_node()


@pytest.mark.parametrize("logistics, enabled", [(False, True), (True, False)])
def test_receiver_lock_off_never_calls(ros, tmp_path, logistics, enabled):
    """잠금 꺼짐, 또는 물류 연동 꺼짐(켜도 무시·경고 기록): 서비스를 부르지 않고 지금처럼 실행."""
    e = FakeE()
    node, backend, events_ = zone_node(tmp_path, e, logistics=logistics, enabled=enabled)
    try:
        if logistics:
            slot_table(node)
        assert node._zone_lock is None
        assert pt.run_goal(node, "BOLT_A").status == "SUCCEEDED"
        assert e.calls == []
        assert bool(pt.events_of(events_, "zone_lock_ignored")) == (not logistics)
    finally:
        node.destroy_node()


def test_receiver_real_service_and_state_topic(ros, tmp_path):
    """실제 ROS: 가짜 ZoneLock 서비스(E 이름)와 E와 같은 QoS의 zone_lock_state 발행으로 받기·넘김·거부를 본다."""
    import threading
    import time
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from eyetoarm_interfaces.msg import ZoneLockState
    from eyetoarm_interfaces.srv import ZoneLock

    e = FakeE()
    server = rclpy.create_node("fake_central_agent_578")

    def on_lock(req, resp):
        reply = e(req.zone_id, req.action, req.lease_id, req.requester, req.serial)
        resp.granted, resp.lease_id, resp.lease_until_ns = reply.granted, reply.lease_id, reply.lease_until_ns
        resp.holder, resp.reason = reply.holder, reply.reason
        return resp
    server.create_service(ZoneLock, "/central_agent/zone_lock", on_lock)
    qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = server.create_publisher(ZoneLockState, "/central_agent/zone_lock_state", qos)
    spin = MultiThreadedExecutor(num_threads=2)
    spin.add_node(server)

    node, backend, _ = zone_node(tmp_path, call=None)
    spin.add_node(node)
    thread = threading.Thread(target=spin.spin, daemon=True)
    thread.start()
    try:
        slot_table(node)
        assert pt.run_goal(node, "BOLT_A").status == "SUCCEEDED"
        assert e.calls[0] == ("HZ_CELL_1", "ACQUIRE", "", "ARM", "")

        # 넘김 요청 발행 → 구독이 받으면 settle 타이머가 반납
        e.zones["HZ_CELL_1"].handover = True
        pub.publish(ZoneLockState(zone_id="HZ_CELL_1", holder="ARM", lease_id="L1", handover_requested=True))
        deadline = time.monotonic() + 5.0
        while node._zone_lock.held() is not None and time.monotonic() < deadline:
            time.sleep(0.05)
        assert node._zone_lock.held() is None and e.actions()[-1] == ("HZ_CELL_1", "RELEASE", "L1")
        assert pt.run_goal(node, "BOLT_A").reason == "ZONE_LOCK_NOT_GRANTED"
    finally:
        spin.shutdown()
        thread.join(timeout=2.0)
        node.destroy_node()
        server.destroy_node()
