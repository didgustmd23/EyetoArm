"""물류 관제 재배치(#846) 창 시험: 알림 띠·운영 상태 칸·작업 목록·명령 칸. PySide6가 없으면 건너뛴다."""

import json
import os
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("PySide6")
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication  # noqa: E402

from eyetoarm.gui import motion  # noqa: E402
from eyetoarm.gui import window as gui  # noqa: E402
from eyetoarm.gui.agent_mqtt import AgentStatusSubscriber  # noqa: E402
from eyetoarm.gui.demo import DemoLink, DemoView  # noqa: E402

LOGISTICS = gui.PAGES.index("물류 관제")


@pytest.fixture
def dashboard(monkeypatch):
    """MQTT 물류 상태를 받는 창과 조작 가능한 monotonic 시계."""
    app = QApplication.instance() or QApplication([])
    clock = SimpleNamespace(now=100.0)
    monkeypatch.setattr(gui, "time", SimpleNamespace(monotonic=lambda: clock.now))
    subscriber = AgentStatusSubscriber("127.0.0.1", 1883)
    monkeypatch.setattr(subscriber, "start", Mock())
    monkeypatch.setattr(subscriber, "stop", Mock())
    monkeypatch.setattr(subscriber, "publish_command", Mock(return_value=True))
    window = gui.MainWindow(DemoLink(), DemoView(), demo=True, agent_status=subscriber)
    try:
        window._show_agent_transport(True, "브로커 연결됨")
        yield window, clock
    finally:
        window.close()
        app.processEvents()


def task(task_id, state, reason="", **updates):
    """core.py 작업 사전 필드를 갖춘 작업."""
    item = {"task_id": task_id, "kind": "MOVE_PALLET", "plan_id": "", "priority": 0, "robot_serial": "amr_1",
            "pallet_id": "P1", "from_slot": "SHIP_2", "to_slot": "CELL_1", "needs_zone_lock": False,
            "state": state, "order_id": "", "order_update_id": 0, "attempts": 1, "max_attempts": 3,
            "fail_reason": reason, "created_stamp_ns": 10**9, "dispatched_stamp_ns": 2 * 10**9,
            "finished_stamp_ns": 0}
    item.update(updates)
    return item


def send(window, sequence, mode="RUNNING", tasks=(), blocked=(), arm_cause=None):
    """새 AgentStatus 한 번을 창에 넣는다."""
    status = {"status_seq": sequence, "run_id": "test", "mode": mode, "auto_recovery": True,
              "blocked_task_ids": list(blocked), "tasks": list(tasks), "pallets": [],
              "arm_lock_waiting_user": arm_cause is not None, "arm_lock_cause": arm_cause or "",
              "robots": []}
    window._show_agent_status(json.dumps(status).encode(), retained=False)


def test_banner_shows_alert_lines_with_action_and_age(dashboard):
    """알림이 오면 띠가 「알림 N건」과 「내용 — 할 일」, 처음 본 뒤 지난 시간을 보인다."""
    window, clock = dashboard
    send(window, 1, tasks=[task("T3", "FAILED", "NODE_UNREACHABLE")])
    clock.now += 12
    send(window, 2, tasks=[task("T3", "FAILED", "NODE_UNREACHABLE")], arm_cause="GRIPPER_JAMMED")
    window._update_status()

    banner = window.alert_banner
    assert banner.state == "alert"
    assert banner.title.text() == "알림 2건"
    assert banner.lines[0].text() == "물류 작업 T3 · 목적지 도달 실패 — 작업 재시도 또는 작업 취소"
    assert banner.lines[1].text() == "분류 팔 복구 대기 · 그리퍼 걸림 — 확인 뒤 RECOVER 복구"
    assert banner.ages[0].text() == "12초 전 새로 옴"
    assert banner.ages[1].text() == "0초 전 새로 옴"
    assert banner.accessibleName().startswith("알림 2건: 물류 작업 T3")


def test_new_alert_blinks_but_same_alert_does_not(dashboard, monkeypatch):
    """직전에 없던 알림이 오면 테두리를 깜빡이고, 같은 알림이 다시 오면 깜빡이지 않는다."""
    window, _clock = dashboard
    monkeypatch.setattr(motion, "is_reduced", lambda: False)
    send(window, 1, tasks=[task("T3", "FAILED", "NODE_UNREACHABLE")])
    assert window.alert_banner.blinking
    window.alert_banner._stop_blink()
    send(window, 2, tasks=[task("T3", "FAILED", "NODE_UNREACHABLE")])
    assert not window.alert_banner.blinking


def test_reduced_motion_does_not_blink(dashboard, monkeypatch):
    """모션 줄이기면 새 알림이어도 깜빡이지 않는다(내용은 그대로 보인다)."""
    window, _clock = dashboard
    monkeypatch.setattr(motion, "is_reduced", lambda: True)
    send(window, 1, tasks=[task("T3", "FAILED", "NODE_UNREACHABLE")])
    assert window.alert_banner.state == "alert"
    assert not window.alert_banner.blinking


def test_quiet_banner_shows_last_resolved_alert(dashboard):
    """알림이 풀리면 「알림 없음」과 「마지막 알림: … (n분 전 해결)」을 보인다."""
    window, clock = dashboard
    send(window, 1)
    assert window.alert_banner.state == "none"
    assert window.alert_banner.last.isHidden()   # 켠 뒤 본 알림이 없으면 마지막 알림 글을 쓰지 않는다

    send(window, 2, tasks=[task("T3", "FAILED", "NODE_UNREACHABLE")])
    send(window, 3)
    clock.now += 2   # 다음 상태 전에 오래되지 않게 2분을 나눠 센다
    send(window, 4)
    clock.now += 120
    window._refresh_alert_banner()
    assert window.alert_banner.title.text() == "알림 없음"
    assert window.alert_banner.last.text() == "마지막 알림: 물류 작업 T3 · 목적지 도달 실패 (2분 전 해결)"


def test_stale_status_makes_banner_unknown_not_quiet(dashboard):
    """상태가 끊기면 알림을 모르는 것이지 「알림 없음」이 아니다. 큰 글은 「—」, 안내에 지난 시간."""
    window, clock = dashboard
    send(window, 1, tasks=[task("T3", "FAILED", "NODE_UNREACHABLE")])
    clock.now += 18
    window._update_status()
    assert window.alert_banner.state == "unknown"
    assert window.logistics_run_value.text() == gui.NO_VALUE
    assert window.logistics_run_hint.text() == "수신 끊김 · 마지막 상태 18초 전 · 연결 확인"


def test_banner_visibility_by_page(dashboard):
    """물류 관제 화면에서는 늘 보이고, 다른 화면에서는 알림이 있을 때만 보인다."""
    window, _clock = dashboard
    send(window, 1)
    window._show_page(LOGISTICS, animate=False)
    assert not window.alert_banner.isHidden()
    window._show_page(1, animate=False)
    assert window.alert_banner.isHidden()
    send(window, 2, tasks=[task("T3", "FAILED", "NODE_UNREACHABLE")])
    assert not window.alert_banner.isHidden()


@pytest.mark.parametrize("mode, level, suggested", [("RUNNING", "ok", None), ("PAUSED", "warn", "RESUME"),
                                                    ("STOPPING", "fail", None), ("OFF", "idle", "START")])
def test_run_card_level_and_suggested_button(dashboard, mode, level, suggested):
    """운영 상태 색 등급과 권하는 명령 단추 강조(OFF → 시작, PAUSED → 재개)."""
    window, _clock = dashboard
    send(window, 1, mode=mode)
    assert window.logistics_run_value.level == level
    assert window.logistics_run_hint.text()
    marked = [command for command, button in window.logistics_mode_buttons.items() if button.property("suggested")]
    assert marked == ([suggested] if suggested else [])


def test_task_list_sections_and_history(dashboard):
    """진행 중(FAILED 포함)은 위, 끝난 작업은 에이전트가 빼도 대시보드가 쌓아 아래에 남는다."""
    window, clock = dashboard
    send(window, 1, tasks=[task("T1", "SUCCEEDED", finished_stamp_ns=84 * 10**9),
                           task("T3", "FAILED", "NODE_UNREACHABLE"), task("T4", "RUNNING")])
    clock.now += 11
    send(window, 2, tasks=[task("T3", "FAILED", "NODE_UNREACHABLE"), task("T4", "RUNNING")])

    view = window.logistics_task_list
    assert not window.logistics_task_scroll.isHidden()
    assert window.logistics_tasks.isHidden()
    assert [row.accessibleName().split(" · ")[0] for row in view.open_rows] == ["T3", "T4"]
    assert [row.accessibleName() for row in view.done_rows] == ["T1 · 완료 · MOVE_PALLET P1 · SHIP_2 → CELL_1 · amr_1 · 1분 22초"]


def test_command_card_groups_keep_controls_and_names(dashboard):
    """명령 칸을 묶어도 기존 단추·신호가 남고, 작업 고르기 칸에 상태·사유를 한국어로 쓴다."""
    window, _clock = dashboard
    send(window, 1, tasks=[task("T3", "FAILED", "NODE_UNREACHABLE")])
    assert window.agent_task_selector.itemText(0) == "T3 · 실패 · 목적지 도달 실패"
    assert window.agent_task_selector.itemData(0) == ("T3", "FAILED")
    assert window.agent_retry_button.isEnabled()
    assert window.logistics_mode_buttons["STOP"].accessibleName() == "물류 운영 정지"
    assert window.agent_task_selector.accessibleName() == "재시도·취소할 작업"
    assert window.logistics_connection_value.toolTip() == "E 서버 연결: 브로커 연결됨 · 상태 수신 이력 있음"
