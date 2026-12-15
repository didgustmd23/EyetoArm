"""물류 관제 두 열 배치(#853) 창 시험: 왼쪽 지도, 오른쪽 상태·로봇 → 작업 목록 → 적재함 → 명령. PySide6가 없으면 건너뛴다."""

import json
import os
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("PySide6")
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtCore import QPoint, QRect  # noqa: E402
from PySide6.QtWidgets import QAbstractButton, QApplication, QComboBox, QFrame  # noqa: E402

from eyetoarm.gui import motion  # noqa: E402
from eyetoarm.gui import window as gui  # noqa: E402
from eyetoarm.gui.agent_mqtt import AgentStatusSubscriber  # noqa: E402
from eyetoarm.gui.demo import DemoLink, DemoView  # noqa: E402

LOGISTICS = gui.PAGES.index("물류 관제")


def make_window(monkeypatch, mqtt=True, demo=True, theme_name="dark"):
    """물류 관제 화면을 띄운 창. mqtt=False면 명령 칸이 없는 실행(demo=True면 로컬 모의).
    실제 실행처럼 앱 전체 스타일시트(테마)를 건다. 걸지 않으면 칸 여백·글자가 실제 화면보다 작게 잡힌다."""
    QApplication.instance() or QApplication([])
    motion.set_reduced(True)
    subscriber = None
    if mqtt:
        subscriber = AgentStatusSubscriber("127.0.0.1", 1883)
        monkeypatch.setattr(subscriber, "start", Mock())
        monkeypatch.setattr(subscriber, "stop", Mock())
        monkeypatch.setattr(subscriber, "publish_command", Mock(return_value=True))
    monkeypatch.setattr(gui, "time", SimpleNamespace(monotonic=lambda: 100.0))
    window = gui.MainWindow(DemoLink(), DemoView(), demo=demo, agent_status=subscriber)
    if mqtt:
        window._show_agent_transport(True, "브로커 연결됨")
    window.set_theme(theme_name, save=False)
    window.show()
    window._show_page(LOGISTICS, animate=False)
    return window


@pytest.fixture
def windows():
    """시험이 만든 창을 끝에 닫는다."""
    made = []
    yield made
    for window in made:
        window.close()
    QApplication.processEvents()


def task(task_id, state):
    """core.py 작업 사전 필드를 갖춘 작업."""
    return {"task_id": task_id, "kind": "MOVE_PALLET", "plan_id": "", "priority": 0, "robot_serial": "amr_1",
            "pallet_id": "P1", "from_slot": "SHIP_2", "to_slot": "CELL_1", "needs_zone_lock": False,
            "state": state, "order_id": "", "order_update_id": 0, "attempts": 1, "max_attempts": 3,
            "fail_reason": "", "created_stamp_ns": 10**9, "dispatched_stamp_ns": 2 * 10**9,
            "finished_stamp_ns": 3 * 10**9 if state == "SUCCEEDED" else 0}


def pallet(pallet_id, state, slot_id, robot, counts):
    """상자 개수·상한 쌍으로 파레트 하나. 상자가 둘이면 볼트 A·B, 하나면 너트."""
    parts = ("BOLT_A", "BOLT_B") if len(counts) == 2 else ("NUT",)
    return {"pallet_id": pallet_id, "state": state, "slot_id": slot_id, "on_robot_serial": robot,
            "bins": [{"bin_id": f"{pallet_id}/{part.lower()}", "part_class": part, "count": count,
                      "max_count": max_count} for part, (count, max_count) in zip(parts, counts)]}


def fill(window):
    """파레트 3개·로봇 1대·작업 4개(진행 1, 끝 3)를 넣는다. 끝난 작업은 진행 → 완료로 두 번 보낸다."""
    robot = {"serial": "amr_1", "connection": "ONLINE", "stale": False, "localized": True,
             "map_id": window.logistics_map.map_id, "x": -0.48, "y": -0.55, "theta": 0.0, "order_id": "T45#1",
             "order_update_id": 0, "driving": False, "state_of_charge": 37.0, "charging": False, "estop": False}
    pallets = [pallet("P1", "IN_TRANSIT", "", "amr_1", ((0, 10), (0, 10))),
               pallet("P2", "ACTIVE", "CELL_2", "", ((6, 10), (7, 10))),
               pallet("PN", "ACTIVE", "CELL_NUT", "", ((5, 10),))]
    first = [task("T42", "RUNNING"), task("T43", "RUNNING"), task("T44", "RUNNING"), task("T45", "RUNNING")]
    last = [task("T42", "SUCCEEDED"), task("T43", "SUCCEEDED"), task("T44", "SUCCEEDED"), task("T45", "RUNNING")]
    for sequence, tasks in ((1, first), (2, last)):
        status = {"status_seq": sequence, "run_id": "test", "mode": "RUNNING", "auto_recovery": True,
                  "blocked_task_ids": [], "tasks": tasks, "pallets": pallets, "arm_lock_waiting_user": False,
                  "arm_lock_cause": "", "robots": [robot]}
        window._show_agent_status(json.dumps(status).encode(), retained=False)


def settle(window, width, height):
    """창 크기를 바꾸고 배치가 끝나게 이벤트를 돌린다."""
    window.resize(width, height)
    for _ in range(6):
        QApplication.processEvents()


def card_of(widget):
    """위젯을 담은 카드."""
    while widget is not None and not (isinstance(widget, QFrame) and widget.objectName() == "Card"):
        widget = widget.parentWidget()
    return widget


def rect_in(widget, window) -> QRect:
    """위젯 사각형을 창 좌표로."""
    return QRect(widget.mapTo(window, QPoint(0, 0)), widget.size())


def right_cards(window):
    """오른쪽 열 카드: 상태, 로봇, 작업 목록, 적재함, (있으면) 명령."""
    cards = [card_of(window.logistics_run_value), card_of(window.logistics_robot_chips),
             card_of(window.logistics_task_list), card_of(window.logistics_pallets)]
    if hasattr(window, "agent_task_selector"):
        cards.append(card_of(window.agent_task_selector))
    return cards


def map_card(window):
    """창고 지도 카드(로컬 모의면 지도 대신 경로 모의를 담는다)."""
    for card in window.findChildren(QFrame, "Card"):
        titles = [child.text() for child in card.findChildren(gui.QLabel) if child.objectName() == "CardTitle"]
        if titles[:1] == ["창고 지도"]:
            return card
    raise AssertionError("창고 지도 카드 없음")


def test_map_fills_left_column_and_right_column_order(windows, monkeypatch):
    """지도 칸이 왼쪽 열 위에서 아래 끝까지 차고, 오른쪽 열은 상태|로봇 줄 → 작업 목록 → 적재함 → 명령 순서다."""
    window = make_window(monkeypatch)
    windows.append(window)
    fill(window)
    settle(window, 1794, 1258)

    scroll = window.logistics_right_scroll
    left, right = rect_in(map_card(window), window), rect_in(scroll, window)
    assert left.top() == right.top() and left.bottom() == right.bottom()
    assert left.right() < right.left() and left.width() > right.width()

    run, robot, tasks, bins, commands = right_cards(window)
    assert all(scroll.isAncestorOf(card) for card in (run, robot, tasks, bins, commands))
    run_rect, robot_rect = rect_in(run, window), rect_in(robot, window)
    assert run_rect.top() == robot_rect.top() and run_rect.right() < robot_rect.left()
    assert run_rect.width() < robot_rect.width()
    tops = [rect_in(card, window).top() for card in (robot, tasks, bins, commands)]
    assert tops == sorted(tops) and len(set(tops)) == 4


@pytest.mark.parametrize("theme_name", ["dark", "light"])
@pytest.mark.parametrize("size", [(1794, 1258), (1366, 768)])
def test_no_overlap_or_clipped_controls(windows, monkeypatch, size, theme_name):
    """1794×1258·1366×768, 다크·라이트에서 칸끼리 겹치지 않고, 명령 칸 단추·고르기 칸이 최소 폭 이상이며 오른쪽 열 안에 다 보인다."""
    window = make_window(monkeypatch, theme_name=theme_name)
    windows.append(window)
    fill(window)
    settle(window, *size)

    # 지도 칸과 오른쪽 열(창 좌표), 오른쪽 열 카드끼리(스크롤 안 좌표)
    content = window.logistics_right_scroll.widget()
    assert not rect_in(map_card(window), window).intersects(rect_in(window.logistics_right_scroll, window))
    rects = [rect_in(card, content) for card in right_cards(window)]
    for index, first in enumerate(rects):
        for second in rects[index + 1:]:
            assert not first.intersects(second)

    viewport = window.logistics_right_scroll.viewport().width()
    commands = card_of(window.agent_task_selector)
    controls = commands.findChildren(QAbstractButton) + commands.findChildren(QComboBox)
    assert controls
    for control in controls:
        if not control.isVisible():
            continue
        assert control.width() >= control.minimumSizeHint().width(), control.text() if hasattr(control, "text") else ""
        left = control.mapTo(content, QPoint(0, 0)).x()
        assert 0 <= left and left + control.width() <= viewport


def test_small_window_scrolls_right_column_only(windows, monkeypatch):
    """1366×768에서는 오른쪽 열만 세로로 스크롤하고, 지도 칸은 화면 높이에 맞춘다(바깥 화면은 스크롤하지 않음)."""
    window = make_window(monkeypatch)
    windows.append(window)
    fill(window)
    settle(window, 1366, 768)

    assert window.logistics_right_scroll.verticalScrollBar().maximum() > 0
    outer = window.logistics_right_scroll
    while not (isinstance(outer, gui.QScrollArea) and outer is not window.logistics_right_scroll
               and outer.widget().isAncestorOf(window.logistics_right_scroll)):
        outer = outer.parentWidget()
    assert outer.verticalScrollBar().maximum() == 0
    assert rect_in(map_card(window), window).bottom() <= window.height()


def natural_height(card) -> int:
    """카드가 지금 폭에서 바라는 높이(줄바꿈 글이 있으면 폭에 따라 달라진다)."""
    return card.heightForWidth(card.width()) if card.hasHeightForWidth() else card.sizeHint().height()


def test_large_window_gives_spare_height_to_tasks_and_bins(windows, monkeypatch):
    """큰 창에서는 오른쪽 열이 스크롤 없이 들어가고, 상태·로봇 줄과 명령 칸은 내용 높이, 남는 높이는 작업 목록·적재함이 갖는다."""
    window = make_window(monkeypatch)
    windows.append(window)
    fill(window)
    settle(window, 1794, 1258)
    run, robot, tasks, bins, commands = right_cards(window)
    assert window.logistics_right_scroll.verticalScrollBar().maximum() == 0
    assert robot.height() == max(natural_height(robot), natural_height(run))
    assert commands.height() == natural_height(commands)

    settle(window, 1794, 1500)
    assert robot.height() == max(natural_height(robot), natural_height(run))
    assert commands.height() == natural_height(commands)
    assert tasks.height() > natural_height(tasks) and bins.height() > natural_height(bins)


def test_robot_head_text_elides_with_full_tooltip(windows, monkeypatch):
    """로봇 칸 머리 오른쪽 연결 글은 한 줄로 줄이고, 전체 글은 풍선 도움말에 남는다."""
    window = make_window(monkeypatch)
    windows.append(window)
    settle(window, 1366, 768)
    value = window.logistics_connection_value
    assert value.text().startswith("브로커 연결됨")
    assert value.toolTip() == f"E 서버 연결: {value.text()}"
    assert value.height() == value.fontMetrics().lineSpacing() + value.contentsMargins().top() + value.contentsMargins().bottom()


@pytest.mark.parametrize("demo", [False, True])
def test_without_mqtt_layout_has_no_command_card(windows, monkeypatch, demo):
    """MQTT가 꺼진 실행(연동 전·로컬 모의)은 명령 칸 없이 같은 두 열 배치다."""
    window = make_window(monkeypatch, mqtt=False, demo=demo)
    windows.append(window)
    settle(window, 1366, 768)

    assert not hasattr(window, "agent_task_selector")
    cards = right_cards(window)
    assert len(cards) == 4
    scroll = window.logistics_right_scroll
    assert all(scroll.isAncestorOf(card) for card in cards)
    left, right = rect_in(map_card(window), window), rect_in(scroll, window)
    assert left.right() < right.left() and left.top() == right.top()
    tops = [rect_in(card, window).top() for card in cards[1:]]
    assert tops == sorted(tops)
