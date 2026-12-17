"""창고 지도 파레트·로봇 색(#847·#848) 창 시험: 지도 픽셀, 칩 색, 상태 연동. PySide6가 없으면 건너뛴다."""

import json
import os
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("PySide6")
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtGui import QColor, QImage  # noqa: E402
from PySide6.QtWidgets import QApplication  # noqa: E402

from eyetoarm.gui import theme  # noqa: E402
from eyetoarm.gui import window as gui  # noqa: E402
from eyetoarm.gui.agent_mqtt import AgentStatusSubscriber  # noqa: E402
from eyetoarm.gui.demo import DemoLink, DemoView  # noqa: E402
from eyetoarm.gui.map_overlay import ChargerMarker, PalletMarker, RobotMarker, SlotMarker, load_layout, robot_color  # noqa: E402
from eyetoarm.gui.map_view import StaticMap  # noqa: E402

MAP_PATH = (Path(__file__).resolve().parents[2] / "evaluation" / "logistics" /
            "map_coords" / "warehouse_slam_v1" / "map" / "sort_warehouse_racks_v1.yaml")
LEGACY = QColor("#075bd7")
CENTER = (112, 112)     # 424×424 창에서 지도 좌표 (−4.975, 2.5)의 화면 점(test_map_preview와 같은 값)


@pytest.fixture
def qt_app():
    """다크 테마 QApplication."""
    app = QApplication.instance() or QApplication([])
    theme.apply("dark")
    return app


def render(widget) -> QImage:
    """지도 위젯을 424×424로 그린 그림."""
    widget.resize(424, 424)
    output = QImage(widget.size(), QImage.Format.Format_RGB32)
    widget.render(output)
    return output


def close(color: QColor, expected: str, tolerance: int = 40) -> bool:
    """두 색이 채널마다 tolerance 안인지(테두리 부드럽게 그리기 오차 허용)."""
    target = QColor(expected)
    return all(abs(a - b) <= tolerance for a, b in ((color.red(), target.red()), (color.green(), target.green()),
                                                     (color.blue(), target.blue())))


def test_colored_robot_dot_replaces_legacy_marker(qt_app):
    """로봇 색 표시가 있으면 그 자리에 옛 파랑 표시를 겹쳐 그리지 않고 로봇 색 점을 그린다."""
    widget = StaticMap(MAP_PATH)
    widget.set_robot_poses(((-4.975, 2.5, 0.0),))
    assert render(widget).pixelColor(*CENTER) == LEGACY

    widget.set_robot_markers((RobotMarker("amr_1", -4.975, 2.5, 0.0, 1),))
    image = render(widget)
    assert close(image.pixelColor(*CENTER), robot_color(1, "dark"))
    assert image.pixelColor(*CENTER) != LEGACY
    assert "로봇 amr_1" in widget.accessibleDescription()


def test_carried_pallet_square_has_robot_color_border(qt_app):
    """운반 중이면 로봇 점 대신 파랑 네모, 테두리는 로봇 색이다. 접근성 설명에 운반 중 파레트 이름이 있다."""
    widget = StaticMap(MAP_PATH)
    widget.set_robot_markers((RobotMarker("amr_1", -4.975, 2.5, 0.0, 0, "P2"),))
    image = render(widget)
    side = widget._pallet_side(widget.rect().adjusted(12, 12, -12, -12).toRectF()) + 4
    x, y = CENTER
    assert close(image.pixelColor(int(x - side / 2 + 3), int(y - side / 2 + 3)), theme.INFO)
    assert close(image.pixelColor(int(x - side / 2), y), robot_color(0, "dark"))
    assert "로봇 amr_1 P2 운반 중" in widget.accessibleDescription()


def test_pallet_and_empty_slot_markers_draw_and_clear(qt_app):
    """자리 파레트는 상태 색 네모로 그리고, 지우면 지도만 남는다."""
    widget = StaticMap(MAP_PATH)
    before = render(widget)
    widget.set_pallet_markers((PalletMarker("P1", "CELL_1", -4.975, 2.5, "ok", "분류 중"),),
                              (SlotMarker("SHIP_1", -3.975, 2.5),))
    image = render(widget)
    side = widget._pallet_side(widget.rect().adjusted(12, 12, -12, -12).toRectF())
    x, y = CENTER
    assert close(image.pixelColor(int(x - side / 2 + 3), int(y - side / 2 + 3)), theme.OK)
    assert image != before
    widget.set_pallet_markers(())
    assert render(widget) == before


def test_route_segments_use_robot_color(qt_app):
    """색 번호가 붙은 경로는 로봇 색으로, 번호가 없으면 옛 색으로 그린다. 길이가 어긋난 색 묶음은 버린다."""
    widget = StaticMap(MAP_PATH)
    segment = ((-5.975, 2.5), (-3.975, 2.5), False, True)
    widget.set_order_segments((segment,), (2,))
    assert widget._segment_colors == (2,)
    assert close(render(widget).pixelColor(*CENTER), robot_color(2, "dark"))
    widget.set_order_segments((segment,), (0, 1))
    assert widget._segment_colors == ()
    assert close(render(widget).pixelColor(*CENTER), "#a63e00")


# ── 창 연동 ──────────────────────────────────────────────────────────────
@pytest.fixture
def dashboard(monkeypatch):
    """MQTT 물류 상태를 받는 창과 조작 가능한 monotonic 시계."""
    app = QApplication.instance() or QApplication([])
    clock = SimpleNamespace(now=100.0)
    monkeypatch.setattr(gui, "time", SimpleNamespace(monotonic=lambda: clock.now))
    subscriber = AgentStatusSubscriber("127.0.0.1", 1883)
    monkeypatch.setattr(subscriber, "start", Mock())
    monkeypatch.setattr(subscriber, "stop", Mock())
    window = gui.MainWindow(DemoLink(), DemoView(), demo=True, agent_status=subscriber)
    try:
        window._show_agent_transport(True, "브로커 연결됨")
        yield window, clock
    finally:
        window.close()
        app.processEvents()


def robot(window, serial, x, y, **changes):
    """지도에 그릴 수 있는 로봇."""
    values = {"serial": serial, "connection": "ONLINE", "stale": False, "localized": True,
              "map_id": window.logistics_map.map_id, "x": x, "y": y, "theta": 0.0, "order_id": "",
              "order_update_id": 0, "driving": True, "state_of_charge": 80.0, "charging": False, "estop": False}
    values.update(changes)
    return values


def send(window, sequence, robots, pallets=()):
    """새 AgentStatus 한 번을 창에 넣는다."""
    status = {"status_seq": sequence, "run_id": "test", "mode": "RUNNING", "blocked_task_ids": [], "tasks": [],
              "pallets": list(pallets), "arm_lock_waiting_user": False, "robots": list(robots)}
    window._show_agent_status(json.dumps(status).encode(), retained=False)


def pallet(pallet_id, state, slot_id, on_robot=""):
    """AgentStatus 파레트."""
    return {"pallet_id": pallet_id, "state": state, "slot_id": slot_id, "on_robot_serial": on_robot, "bins": []}


def test_default_layout_path_is_candidate_layout():
    """설정의 map.layout_path가 실제 후보 배치 파일을 가리킨다."""
    path = gui._configured_layout_path()
    assert path.name == "candidate_layout.yaml" and path.is_file()


def test_missing_layout_key_shows_reason_without_fallback(monkeypatch):
    """ED-07 1번: map.layout_path가 없으면 예비 경로 없이 빈 표와 읽기 실패 사유가 된다."""
    monkeypatch.setattr(gui, "_configured_repo_path", lambda key: None)
    path = gui._configured_layout_path()
    assert "evaluation" not in str(path)
    table = load_layout(path)
    assert not table.ok and "배치 파일을 읽지 못함" in table.reason


def test_window_draws_pallets_carry_and_clears_when_stale(dashboard):
    """상태를 받으면 지도에 파레트·운반 표시를 그리고, 상태가 오래되면 지운다."""
    window, clock = dashboard
    assert window._map_layout.ok
    send(window, 1, [robot(window, "amr_1", -2.0, 1.0)],
         [pallet("P1", "ACTIVE", "CELL_1"), pallet("P2", "IN_TRANSIT", "", "amr_1"), pallet("PN", "ACTIVE", "CELL_NUT")])
    view = window.logistics_map
    assert [(mark.pallet_id, mark.slot_id) for mark in view._pallet_markers] == [("P1", "CELL_1"), ("PN", "CELL_NUT")]
    assert [(mark.serial, mark.carried) for mark in view._robot_markers] == [("amr_1", "P2")]
    assert {slot.slot_id for slot in view._slot_markers} == {"CELL_2", "SHIP_1", "SHIP_2"}
    assert "네모 = 파레트(색은 적재함 상태)" in window.order_route_note.text()

    clock.now += 20
    window._update_status()
    assert view._robot_markers == () and view._pallet_markers == () and view._slot_markers == ()


def test_chip_and_map_share_robot_color_and_keep_it(dashboard):
    """칩과 지도는 같은 로봇 색을 쓰고, 로봇이 빠졌다 돌아와도 색이 그대로다."""
    window, _ = dashboard
    send(window, 1, [robot(window, "amr_2", 1.0, 1.0), robot(window, "amr_1", -2.0, 1.0)])
    chips = {chip.name.text(): chip for chip in window.logistics_robot_chips.chips}
    teal, purple = robot_color(0, theme.name), robot_color(1, theme.name)
    assert teal in chips["amr_1"].styleSheet() and teal in chips["amr_1"].name.styleSheet()
    assert purple in chips["amr_2"].styleSheet()
    assert {mark.serial: mark.color_index for mark in window.logistics_map._robot_markers} == {"amr_1": 0, "amr_2": 1}
    assert "amr_1" in chips["amr_1"].accessibleName()

    send(window, 2, [robot(window, "amr_2", 1.0, 1.0)])
    send(window, 3, [robot(window, "amr_2", 1.0, 1.0), robot(window, "amr_1", -2.0, 1.0)])
    assert {mark.serial: mark.color_index for mark in window.logistics_map._robot_markers} == {"amr_1": 0, "amr_2": 1}


def test_stale_robot_chip_is_grey_except_left_bar(dashboard):
    """오래된 로봇 칩은 테두리·이름표를 회색으로 낮추고 왼쪽 막대만 로봇 색으로 둔다."""
    window, _ = dashboard
    send(window, 1, [robot(window, "amr_1", -2.0, 1.0, stale=True)])
    (chip,) = window.logistics_robot_chips.chips
    teal = robot_color(0, theme.name)
    assert f"border-left: 5px solid {teal}" in chip.styleSheet()
    assert f"border: 1px solid {theme.LINE}" in chip.styleSheet()
    assert teal not in chip.name.styleSheet()
    assert window.logistics_map._robot_markers == ()


def test_empty_slot_label_reads_map_occupancy(qt_app):
    """빈 자리 이름 자리는 지도 회색 값으로 고르며, 지도 영상 바이트 길이가 줄 수 × 한 줄 바이트와 맞는다."""
    widget = StaticMap(MAP_PATH)
    assert len(widget._occupancy) >= widget.image.bytesPerLine() * widget.image.height()
    before = render(widget)
    widget.set_pallet_markers((), (SlotMarker("CELL_NUT", 0.55, 3.07),))
    assert render(widget) != before



# ── 충전소·대기 자리·가린 파레트 이름 ────────────────────────────────────
def test_charger_bolt_turns_green_only_while_charging(qt_app):
    """충전소 번개는 평소 회색, 충전 중이면 초록(OK)이다."""
    widget = StaticMap(MAP_PATH)
    widget.set_site_markers((), (ChargerMarker("CHARGER_1", -4.975, 2.5, "충전소"),))
    assert close(render(widget).pixelColor(*CENTER), "#8A8F99")
    widget.set_site_markers((), (ChargerMarker("CHARGER_1", -4.975, 2.5, "충전소", charging=True),))
    assert close(render(widget).pixelColor(*CENTER), theme.OK)


def test_pallet_name_tag_only_when_uncarried_robot_covers_it(qt_app, monkeypatch):
    """운반 전 로봇 점이 파레트 네모를 덮으면 그 파레트 이름표를 따로 그리고, 멀거나 운반 중이면 그리지 않는다."""
    widget = StaticMap(MAP_PATH)
    tags = []
    monkeypatch.setattr(widget, "_draw_pallet_tag", lambda painter, center, side, name, above: tags.append((name, above)))
    widget.set_pallet_markers((PalletMarker("P1", "CELL_1", -4.975, 2.5, "ok", "사용 중"),))

    # 로봇이 아래(−y, 화면 아래쪽)를 보고 파레트 위에 서면 이름표는 네모 위
    widget.set_robot_markers((RobotMarker("amr_1", -4.975, 2.5, -1.5708, 0),))
    render(widget)
    assert tags == [("P1", True)]

    # 로봇이 위를 보면 화살촉을 피해 아래
    tags.clear()
    widget.set_robot_markers((RobotMarker("amr_1", -4.975, 2.5, 1.5708, 0),))
    render(widget)
    assert tags == [("P1", False)]

    # 멀리 있거나 운반 중(점 대신 파레트 네모)이면 이름표가 없다
    for marker in (RobotMarker("amr_1", -2.0, 1.0, 0.0, 0), RobotMarker("amr_1", -4.975, 2.5, 0.0, 0, "P2")):
        tags.clear()
        widget.set_robot_markers((marker,))
        render(widget)
        assert tags == []


def test_window_draws_park_slots_and_lit_charger(dashboard):
    """창이 대기 자리 PARK_A·PARK_B와 충전소를 지도에 넘기고, 충전 중 로봇이 충전소에 있으면 충전소를 강조한다."""
    window, _ = dashboard
    send(window, 1, [robot(window, "amr_1", -6.225, 3.60, charging=True, driving=False)])
    view = window.logistics_map
    assert [slot.slot_id for slot in view._park_markers] == ["PARK_A", "PARK_B"]
    assert [(mark.slot_id, mark.label, mark.charging) for mark in view._charger_markers] == [("CHARGER_1", "충전소", True)]
    assert {slot.slot_id for slot in view._slot_markers} == {"CELL_1", "CELL_2", "CELL_NUT", "SHIP_1", "SHIP_2"}


def test_map_size_stays_when_route_note_changes(dashboard):
    """경로 있음/없음·파레트 사유 유무로 안내 글이 바뀌어도 지도 위젯 크기와 안내 높이가 그대로다."""
    window, _ = dashboard
    window.resize(1440, 900)
    window.show()
    QApplication.processEvents()
    view, note = window.logistics_map, window.order_route_note

    def settle():
        """배치를 다시 계산하게 하고 (지도 크기, 안내 높이)를 돌려준다."""
        QApplication.processEvents()
        return view.size(), note.height()

    # 경로 없음
    status = robot(window, "amr_1", -4.0, 2.0, order_id="T1#1", order_update_id=0)
    task = {"task_id": "T1", "robot_serial": "amr_1", "order_id": "T1#1", "state": "RUNNING"}
    send(window, 1, [status])
    no_route = settle()
    assert "표시할 주문 경로 없음" in note.text()

    # 경로 있음
    route = {"version": "0.1", "serialNumber": "amr_1", "mapId": view.map_id, "orderId": "T1#1", "orderUpdateId": 0,
             "status": "running", "currentStep": 0,
             "nodes": [{"nodeId": "a", "x": -4, "y": 2}, {"nodeId": "b", "x": -3, "y": 2}],
             "edges": [{"startNodeId": "a", "endNodeId": "b", "motion": "navigate"}]}
    window._show_order_route("amr_1", json.dumps(route).encode())
    full = {"status_seq": 2, "run_id": "test", "mode": "RUNNING", "blocked_task_ids": [], "tasks": [task],
            "pallets": [pallet("PX", "ACTIVE", "NO_SUCH_SLOT")], "arm_lock_waiting_user": False, "robots": [status]}
    window._show_agent_status(json.dumps(full).encode(), retained=False)
    assert view._order_segments and "표시할 주문 경로 없음" not in note.text()
    assert "배치 파일에 없는 자리" in note.text()
    with_route = settle()

    # 다시 경로 없음 + 사유(둘째 줄이 길어짐)
    send(window, 3, [status], [pallet("PX", "ACTIVE", "NO_SUCH_SLOT")])
    again = settle()
    assert "표시할 주문 경로 없음 · 배치 파일에 없는 자리" in note.text()
    assert no_route == with_route == again
    assert note.text().count("\n") == 1 and note.toolTip() == note.text()
