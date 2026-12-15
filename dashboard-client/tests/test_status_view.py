"""물류 관제 재배치(#846)의 순수 표시 값 시험. PySide6 없이 돈다."""

import pytest

from eyetoarm.gui.logistics import (
    ALERT_ACTION_ARM, ALERT_ACTION_NUT, ALERT_ACTION_TASK, AlertItem, LogisticsDisplay,
)
from eyetoarm.gui.status_view import (
    OFF_HINT, PAUSED_HINT, READY_REASON_LABELS, STOPPING_HINT, AlertTracker, FinishedTasks,
    alert_accessible_name, alert_age_text, duration_text, elapsed_text, open_task_rows, ready_chip_text,
    run_state_view, task_badge, task_name, task_selector_text,
)

SEC = 10**9


def base_status(**updates):
    """알림 없는 최소 AgentStatus."""
    status = {"status_seq": 1, "run_id": "r1", "mode": "RUNNING", "blocked_task_ids": [], "tasks": [],
              "pallets": [], "robots": [], "arm_lock_waiting_user": False, "auto_recovery": True}
    status.update(updates)
    return status


def task(task_id="T1", state="RUNNING", kind="MOVE_PALLET", pallet_id="P1", reason="", **updates):
    """central_agent core.py 작업 사전과 같은 필드의 작업."""
    item = {"task_id": task_id, "kind": kind, "plan_id": "", "priority": 0, "robot_serial": "amr_1",
            "pallet_id": pallet_id, "from_slot": "SHIP_2", "to_slot": "CELL_1", "needs_zone_lock": False,
            "state": state, "order_id": "", "order_update_id": 0, "attempts": 1, "max_attempts": 3,
            "fail_reason": reason, "created_stamp_ns": 1 * SEC, "dispatched_stamp_ns": 2 * SEC,
            "finished_stamp_ns": 0}
    item.update(updates)
    return item


def pallet(pallet_id="P1", state="ACTIVE", counts=(4, 5)):
    """상자 개수를 정한 파레트."""
    return {"pallet_id": pallet_id, "state": state, "slot_id": "CELL_1", "on_robot_serial": "",
            "bins": [{"part_class": part, "count": count, "max_count": 10}
                     for part, count in zip(("BOLT_A", "BOLT_B"), counts)]}


# ── 알림 할 일 ──────────────────────────────────────────────────────────────

def test_failed_task_alert_has_retry_or_cancel_action():
    """아는 사유로 실패한 작업 알림은 「작업 재시도 또는 작업 취소」를 붙인다."""
    status = base_status(tasks=[task("T3", "FAILED", reason="NODE_UNREACHABLE")])
    item = LogisticsDisplay.from_status(status).alert_items[0]
    assert item == AlertItem("물류 작업 T3 · 목적지 도달 실패", ALERT_ACTION_TASK)
    assert item.line == "물류 작업 T3 · 목적지 도달 실패 — 작업 재시도 또는 작업 취소"


def test_blocked_task_alert_uses_task_action():
    """막힌 작업(blocked_task_ids)도 같은 할 일을 붙인다."""
    status = base_status(tasks=[task("T4", "BLOCKED", reason="ACTION_FAILED")], blocked_task_ids=["T4"])
    assert LogisticsDisplay.from_status(status).alert_items[0].action == ALERT_ACTION_TASK


def test_unknown_reason_alert_has_no_action():
    """모르는 사유는 내용만 보이고 할 일을 짓지 않는다."""
    status = base_status(tasks=[task("T5", "FAILED", reason="SOMETHING_NEW")])
    item = LogisticsDisplay.from_status(status).alert_items[0]
    assert item.action == ""
    assert item.line == "물류 작업 T5 · SOMETHING_NEW"


def test_arm_recovery_alert_action():
    """분류 팔 복구 대기는 「확인 뒤 RECOVER 복구」."""
    status = base_status(arm_lock_waiting_user=True, arm_lock_cause="GRIPPER_JAMMED")
    item = LogisticsDisplay.from_status(status).alert_items[0]
    assert item.text == "분류 팔 복구 대기 · 그리퍼 걸림"
    assert item.action == ALERT_ACTION_ARM


def test_arm_unknown_cause_has_no_action():
    """원인을 모르는 팔 복구 대기는 할 일 없이 내용만."""
    status = base_status(arm_lock_waiting_user=True, arm_lock_cause="")
    assert LogisticsDisplay.from_status(status).alert_items[0].action == ""


def test_nut_box_full_alert_action():
    """너트 상자 가득 참은 「너트 상자 비움 확인」, 기존 알림 글(alerts)도 그대로 둔다."""
    nut = {"pallet_id": "PN", "state": "FULL_WAITING", "slot_id": "CELL_NUT", "on_robot_serial": "",
           "bins": [{"bin_id": "PN-NUT", "part_class": "NUT", "count": 10, "max_count": 10}]}
    display = LogisticsDisplay.from_status(base_status(pallets=[nut]))
    assert display.alert_items[0].action == ALERT_ACTION_NUT
    assert "너트 상자 비우기" in display.alerts[0]
    assert len(display.alerts) == len(display.alert_items)


# ── 처음 본 시각·지난 시간·새 알림·마지막 알림 ─────────────────────────────

@pytest.mark.parametrize("seconds, text", [(0, "0초"), (12.9, "12초"), (59, "59초"), (60, "1분"),
                                            (185, "3분"), (-4, "0초")])
def test_elapsed_text(seconds, text):
    """1분 미만은 초, 넘으면 분. 시계가 거꾸로 가도 음수를 쓰지 않는다."""
    assert elapsed_text(seconds) == text


def test_alert_age_text_switches_after_a_minute():
    """1분 미만이면 「n초 전 새로 옴」, 넘으면 「n분 전」."""
    assert alert_age_text(12) == "12초 전 새로 옴"
    assert alert_age_text(61) == "1분 전"


def test_tracker_first_seen_and_age():
    """알림 글을 처음 본 시각을 기억하고, 계속 있으면 그 시각에서 지난 시간을 센다."""
    tracker = AlertTracker()
    tracker.update(["A"], now=100.0)
    tracker.update(["A", "B"], now=130.0)
    assert tracker.first_seen("A") == 100.0
    assert tracker.age_text("A", 130.0) == "30초 전 새로 옴"
    assert tracker.age_text("B", 142.0) == "12초 전 새로 옴"
    assert tracker.age_text("A", 220.0) == "2분 전"
    assert tracker.age_text("없음", 220.0) == ""


def test_tracker_new_keys_drive_blink():
    """직전 목록에 없던 알림만 새 알림(깜빡임 조건)이다. 같은 목록을 다시 받으면 새 알림이 없다."""
    tracker = AlertTracker()
    assert tracker.update(["A"], 1.0).new_keys == ("A",)
    assert tracker.update(["A"], 2.0).new_keys == ()
    assert tracker.update(["A", "B"], 3.0).new_keys == ("B",)
    assert tracker.update(["B", "A"], 4.0).new_keys == ()


def test_tracker_reappearing_alert_is_new_again():
    """사라졌다가 다시 나온 알림은 새 알림이고 처음 본 시각도 새로 잡는다."""
    tracker = AlertTracker()
    tracker.update(["A"], 1.0)
    tracker.update([], 5.0)
    assert tracker.update(["A"], 9.0).new_keys == ("A",)
    assert tracker.first_seen("A") == 9.0


def test_last_resolved_text_only_after_an_alert_was_seen():
    """알림을 본 적 없으면 마지막 알림 글이 없고, 풀리면 해결 뒤 지난 시간을 붙인다."""
    tracker = AlertTracker()
    tracker.update([], 0.0)
    assert tracker.last_resolved_text(10.0) == ""
    tracker.update(["물류 작업 T3 · 목적지 도달 실패"], 20.0)
    update = tracker.update([], 30.0)
    assert update.resolved_keys == ("물류 작업 T3 · 목적지 도달 실패",)
    assert tracker.last_resolved_text(30.0 + 125) == "마지막 알림: 물류 작업 T3 · 목적지 도달 실패 (2분 전 해결)"


def test_alert_accessible_name():
    """알림 띠 접근성 이름: 「알림 N건: …」, 없으면 「알림 없음」."""
    assert alert_accessible_name(["가 — 나", "다"]) == "알림 2건: 가 — 나; 다"
    assert alert_accessible_name([]) == "알림 없음"


# ── 상태 칩 한국어 ──────────────────────────────────────────────────────────

def test_ready_chip_translates_known_codes():
    """C 미준비 사유 코드를 한국어로 바꾼다."""
    assert ready_chip_text(["RECOVERY_FAILED"]) == "미준비 · 복구 실패"
    assert ready_chip_text(["COMMAND_ACTIVE", "FEEDBACK_STALE"]) == "미준비 · 명령 실행 중, 관절 피드백 오래됨"


def test_ready_chip_keeps_unknown_code_and_empty():
    """모르는 코드는 원문 그대로, 사유가 없으면 「미준비」만."""
    assert ready_chip_text(["NEW_CODE"]) == "미준비 · NEW_CODE"
    assert ready_chip_text([]) == "미준비"


def test_ready_reason_table_covers_spec_codes():
    """명세서 §6.3·§14.5의 17개 코드가 모두 표에 있다."""
    codes = {"COMMAND_ACTIVE", "ROS_DISCONNECTED", "SIM_PAUSED", "CONTROLLER_INACTIVE", "TRAJECTORY_ACTIVE",
             "ACTION_STATUS_UNKNOWN", "FEEDBACK_STALE", "NOT_STOPPED", "SCENE_NOT_READY", "RECOVERING",
             "RECOVERY_FAILED", "LOG_UNAVAILABLE", "SORT_RUN_ACTIVE", "RUN_LOCKED", "HOLDING_OBJECT",
             "HOLD_UNKNOWN", "RUN_STATE_UNKNOWN"}
    assert set(READY_REASON_LABELS) == codes


# ── 물류 작업 상태 다섯 단계 ────────────────────────────────────────────────

def test_run_state_running_is_green_with_recovery_and_seq():
    """운영 중: 초록, 「자동 복구 켬 · 상태 순번 N」, 권하는 명령 없음."""
    view = run_state_view(base_status(status_seq=672))
    assert (view.text, view.level, view.suggested) == ("운영 중", "ok", None)
    assert view.hint == "자동 복구 켬 · 상태 순번 672"
    assert run_state_view(base_status(auto_recovery=False)).hint.startswith("자동 복구 끔")


def test_run_state_paused_orange_suggests_resume():
    """일시정지: 주황, 코드 근거 안내, 재개 강조."""
    view = run_state_view(base_status(mode="PAUSED"))
    assert (view.text, view.level, view.hint, view.suggested) == ("일시정지", "warn", PAUSED_HINT, "RESUME")


def test_run_state_stopping_red():
    """정지 중: 빨강, 코드 근거 안내, 권하는 명령 없음."""
    view = run_state_view(base_status(mode="STOPPING"))
    assert (view.text, view.level, view.hint, view.suggested) == ("정지 중", "fail", STOPPING_HINT, None)


def test_run_state_off_grey_suggests_start():
    """꺼짐: 회색, 「시작을 누르면 운영 시작」, 시작 강조."""
    view = run_state_view(base_status(mode="OFF"))
    assert (view.text, view.level, view.hint, view.suggested) == ("꺼짐", "idle", OFF_HINT, "START")


def test_run_state_stale_keeps_dash_and_shows_age():
    """수신 끊김: 큰 글은 「—」, 안내에 마지막 상태 지난 시간."""
    view = run_state_view(None, 18.4)
    assert (view.text, view.level) == ("—", "idle")
    assert view.hint == "수신 끊김 · 마지막 상태 18초 전 · 연결 확인"
    assert run_state_view(None).hint == ""


def test_run_state_unknown_mode_shows_raw():
    """모르는 모드는 원문 회색."""
    view = run_state_view(base_status(mode="NEW_MODE"))
    assert (view.text, view.level, view.suggested) == ("NEW_MODE", "idle", None)


# ── 작업 이름·배지 ─────────────────────────────────────────────────────────

def test_task_name_empty_pallet_is_return():
    """빈 파레트를 옮기는 MOVE_PALLET은 「빈 P1 되돌리기」."""
    assert task_name(task(pallet_id="P1"), [pallet("P1", "EMPTY_READY")]) == "빈 P1 되돌리기"
    assert task_name(task(pallet_id="P1"), [pallet("P1", "STAGED", (0, 0))]) == "빈 P1 되돌리기"


def test_task_name_loaded_pallet_is_ship_out():
    """부품이 든 파레트는 「P2 내보내기」."""
    assert task_name(task(pallet_id="P2"), [pallet("P2", "IN_TRANSIT", (9, 10))]) == "P2 내보내기"


def test_task_name_falls_back_to_kind():
    """파레트를 모르면 종류 원문, 충전·이동·모르는 종류도 상태 필드만으로 정한다."""
    assert task_name(task(pallet_id="P9"), []) == "MOVE_PALLET P9"
    assert task_name(task(pallet_id="P1"), [pallet("P1", "STAGED", (None, 0))]) == "MOVE_PALLET P1"
    assert task_name(task(kind="CHARGE", pallet_id=""), []) == "충전"
    assert task_name(task(kind="GO_TO", pallet_id=""), []) == "자리 이동"
    assert task_name(task(kind="NEW_KIND", pallet_id=""), []) == "NEW_KIND"


@pytest.mark.parametrize("state, badge", [("RUNNING", ("진행 중", "info")), ("DISPATCHED", ("진행 중", "info")),
                                          ("PENDING", ("대기", "idle")), ("WAIT_LOCK", ("구역 대기", "idle")),
                                          ("SUCCEEDED", ("완료", "ok")), ("FAILED", ("실패", "fail")),
                                          ("CANCELED", ("취소", "idle")), ("ODD", ("ODD", "idle"))])
def test_task_badges(state, badge):
    """배지 색: 진행 중 파랑, 대기·구역 대기 회색, 완료 초록, 실패 빨강, 취소 회색."""
    assert task_badge(state) == badge


def test_duration_text():
    """걸린 시간은 분·초, 시각이 없으면 빈 글."""
    assert duration_text(2 * SEC, 102 * SEC) == "1분 40초"
    assert duration_text(2 * SEC, 44 * SEC) == "42초"
    assert duration_text(0, 44 * SEC) == ""
    assert duration_text(50 * SEC, 44 * SEC) == ""


def test_task_selector_text_shows_state_and_reason():
    """작업 고르기 칸에 상태와 사유를 한국어로."""
    assert task_selector_text("T3", "FAILED", "NODE_UNREACHABLE") == "T3 · 실패 · 목적지 도달 실패"
    assert task_selector_text("T5", "PENDING", "") == "T5 · 대기"


# ── 진행 중·끝난 작업 ───────────────────────────────────────────────────────

def test_open_rows_keep_failed_and_blocked_but_not_done():
    """FAILED·BLOCKED는 사용자 결정을 기다리므로 진행 중 쪽, SUCCEEDED·CANCELED는 끝난 작업."""
    status = base_status(tasks=[task("T1", "SUCCEEDED"), task("T2", "FAILED", reason="NODE_UNREACHABLE"),
                                task("T3", "RUNNING"), task("T4", "CANCELED")])
    rows = open_task_rows(status)
    assert [row.task_id for row in rows] == ["T2", "T3"]
    assert rows[0].detail == "목적지 도달 실패"
    assert rows[1].line == "T3 · 진행 중 · MOVE_PALLET P1 · SHIP_2 → CELL_1 · amr_1"


def done_status(*tasks_, run_id="r1"):
    """끝난 작업만 담은 상태."""
    return base_status(run_id=run_id, tasks=list(tasks_))


def test_finished_tasks_accumulate_with_duration_and_reason():
    """끝난 작업은 에이전트가 빼도 남고, 완료는 걸린 시간, 취소는 사유를 붙인다."""
    history = FinishedTasks()
    history.update(done_status(task("T1", "SUCCEEDED", finished_stamp_ns=84 * SEC)), now=1.0)
    history.update(done_status(task("T2", "CANCELED", reason="USER_CANCEL", finished_stamp_ns=90 * SEC)), now=2.0)
    history.update(done_status(), now=20.0)   # 10초 뒤 에이전트 상태에서 빠짐
    rows = history.rows()
    assert [row.task_id for row in rows] == ["T2", "T1"]
    assert rows[0].detail == "사용자 취소"
    assert rows[1].detail == "1분 22초"


def test_finished_tasks_dedupe_by_task_and_run():
    """같은 (task_id, run_id)는 한 번만, 다른 실행의 같은 번호는 따로 쌓는다."""
    history = FinishedTasks()
    done = task("T1", "SUCCEEDED", finished_stamp_ns=10 * SEC)
    history.update(done_status(done), now=1.0)
    history.update(done_status(done), now=2.0)
    assert len(history.rows()) == 1
    history.update(done_status(done, run_id="r2"), now=3.0)
    assert [row.key for row in history.rows()] == [("T1", "r2"), ("T1", "r1")]


def test_finished_tasks_cap_drops_oldest():
    """상한을 넘으면 가장 먼저 본 것부터 버린다."""
    history = FinishedTasks(limit=3)
    for number in range(1, 6):
        history.update(done_status(task(f"T{number}", "SUCCEEDED", finished_stamp_ns=number * SEC)),
                       now=float(number))
    assert [row.task_id for row in history.rows()] == ["T5", "T4", "T3"]


def test_finished_tasks_same_tick_ordered_by_agent_finish_time():
    """한 상태에 여러 개가 함께 오면 에이전트가 늦게 끝낸 것이 먼저."""
    history = FinishedTasks()
    history.update(done_status(task("T1", "SUCCEEDED", finished_stamp_ns=5 * SEC),
                               task("T2", "SUCCEEDED", finished_stamp_ns=9 * SEC)), now=1.0)
    assert [row.task_id for row in history.rows()] == ["T2", "T1"]


def test_finished_tasks_ignore_open_and_bad_items():
    """끝나지 않은 작업·사전이 아닌 항목·번호 없는 작업은 쌓지 않는다."""
    history = FinishedTasks()
    history.update(done_status(task("T1", "RUNNING"), "bad", task("", "SUCCEEDED")), now=1.0)
    assert history.rows() == ()
