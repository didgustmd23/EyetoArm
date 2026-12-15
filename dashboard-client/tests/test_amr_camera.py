"""이동 로봇 카메라 창(A 결정 12-16) 시험: 지도 로봇 누르기, 카메라 창, 창 연결. PySide6가 없으면 건너뛴다."""

import os
from pathlib import Path
from unittest.mock import Mock

import pytest

pytest.importorskip("PySide6")
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtCore import QEvent, QPointF, Qt  # noqa: E402
from PySide6.QtGui import QColor, QImage, QKeyEvent, QMouseEvent  # noqa: E402
from PySide6.QtWidgets import QApplication  # noqa: E402

from eyetoarm.gui import theme  # noqa: E402
from eyetoarm.gui import window as gui  # noqa: E402
from eyetoarm.gui.agent_mqtt import AgentStatusSubscriber  # noqa: E402
from eyetoarm.gui.amr_camera_view import NOT_RELAY_TEXT, STALE_S, AmrCameraWindow  # noqa: E402
from eyetoarm.gui.demo import DemoLink, DemoView  # noqa: E402
from eyetoarm.gui.map_overlay import RobotMarker  # noqa: E402
from eyetoarm.gui.map_view import StaticMap  # noqa: E402

MAP_PATH = (Path(__file__).resolve().parents[2] / "evaluation" / "logistics" /
            "map_coords" / "warehouse_slam_v1" / "map" / "sort_warehouse_racks_v1.yaml")
CENTER = (112, 112)     # 424×424 창에서 지도 좌표 (−4.975, 2.5)의 화면 점(test_map_colors와 같은 값)


@pytest.fixture
def qt_app():
    """라이트 테마 QApplication."""
    app = QApplication.instance() or QApplication([])
    theme.apply("light")
    return app


def map_with(*robots):
    """로봇 표시를 둔 424×424 지도."""
    widget = StaticMap(MAP_PATH)
    widget.resize(424, 424)
    widget.set_robot_markers(tuple(robots))
    return widget


def press(widget, x, y, button=Qt.MouseButton.LeftButton):
    """위젯 점 (x, y)를 누른다."""
    event = QMouseEvent(QEvent.Type.MouseButtonPress, QPointF(x, y), QPointF(x, y), button, button,
                        Qt.KeyboardModifier.NoModifier)
    QApplication.sendEvent(widget, event)


def clicks(widget):
    """robot_clicked 로 나온 일련번호 목록(계속 쌓임)."""
    got = []
    widget.robot_clicked.connect(got.append)
    return got


def frame(color="#3080c0"):
    """작은 단색 영상."""
    image = QImage(64, 48, QImage.Format.Format_RGB32)
    image.fill(QColor(color))
    return image


def envelope(serial="amr_1", stream="color", **extra):
    """수신기가 넘기는 amr 영상 메타(필요한 키만)."""
    value = {"serial": serial, "stream": stream, "stamp_sec": 12, "stamp_nanosec": 500_000_000,
             "depth_near_m": None, "depth_far_m": None}
    if stream == "depth":
        value.update(depth_near_m=0.05, depth_far_m=5.0)
    value.update(extra)
    return value


class Clock:
    """조작 가능한 monotonic 시계."""

    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


# ── 지도에서 로봇 누르기 ────────────────────────────────────────

def test_press_on_robot_emits_serial(qt_app):
    """로봇 점 위(16 px 안)를 누르면 그 일련번호 하나가 나온다."""
    widget = map_with(RobotMarker("amr_1", -4.975, 2.5, 0.0, 1))
    got = clicks(widget)

    press(widget, CENTER[0] + 10, CENTER[1] - 6)
    assert got == ["amr_1"]


def test_press_outside_radius_or_right_button_does_nothing(qt_app):
    """16 px 밖·빈 곳·오른쪽 단추는 아무 신호도 내지 않는다."""
    widget = map_with(RobotMarker("amr_1", -4.975, 2.5, 0.0, 1))
    got = clicks(widget)

    press(widget, CENTER[0] + 17, CENTER[1])
    press(widget, 300, 300)
    press(widget, *CENTER, button=Qt.MouseButton.RightButton)
    assert got == []


def test_press_between_two_robots_picks_nearest(qt_app):
    """두 로봇 판정 원이 겹치면 더 가까운 로봇을 고른다."""
    widget = map_with(RobotMarker("amr_1", -4.975, 2.5, 0.0, 1), RobotMarker("amr_2", -4.975, 2.3, 0.0, 2))
    second = widget._map_point(-4.975, 2.3, widget._target_rect())
    assert 0 < second.y() - CENTER[1] < 32   # 두 원이 겹치는 자리에 둔다
    got = clicks(widget)

    press(widget, CENTER[0], CENTER[1] + 3)
    press(widget, second.x(), second.y() - 3)
    assert got == ["amr_1", "amr_2"]


def test_carried_robot_square_is_clickable(qt_app):
    """운반 중이면 파레트 네모 모서리 근처를 눌러도 그 로봇이다."""
    widget = map_with(RobotMarker("amr_1", -4.975, 2.5, 0.0, 1, "P2"))
    got = clicks(widget)

    press(widget, CENTER[0] + 10, CENTER[1] + 10)   # 네모(한 변 22 px) 모서리 안쪽
    assert got == ["amr_1"]


def test_map_without_image_or_robots_never_emits(qt_app, tmp_path):
    """지도 그림을 못 읽었거나 로봇이 없으면 눌러도 신호가 없다."""
    missing = StaticMap(tmp_path / "none.yaml")
    missing.resize(424, 424)
    missing.set_robot_markers((RobotMarker("amr_1", -4.975, 2.5, 0.0, 1),))
    empty = map_with()
    got = clicks(missing) + clicks(empty)

    press(missing, *CENTER)
    press(empty, *CENTER)
    assert missing.image is None and got == [] and missing.robot_at(QPointF(*CENTER)) is None


def test_selected_robot_gets_orange_ring(qt_app):
    """고른 로봇 둘레에 주황(theme.NEAR) 고리가 그려지고, 고르지 않으면 없다."""
    widget = map_with(RobotMarker("amr_1", -4.975, 2.5, 0.0, 1))
    ring = (CENTER[0], CENTER[1] - 12)   # 점 반지름 8 + 틈 4

    def color_at():
        image = QImage(widget.size(), QImage.Format.Format_RGB32)
        widget.render(image)
        return image.pixelColor(*ring)

    before = color_at()
    widget.set_selected_robot("amr_1")
    after = color_at()
    widget.set_selected_robot(None)

    target = QColor(theme.NEAR)
    assert abs(after.red() - target.red()) < 40 and abs(after.green() - target.green()) < 40
    assert before != after and color_at() == before


def test_hover_on_robot_shows_hand_cursor(qt_app):
    """로봇 위에 올리면 손 모양 커서, 벗어나면 되돌린다. 접근성 설명에 누르면 카메라 영상임을 적는다."""
    widget = map_with(RobotMarker("amr_1", -4.975, 2.5, 0.0, 1))

    def move(x, y):
        event = QMouseEvent(QEvent.Type.MouseMove, QPointF(x, y), QPointF(x, y), Qt.MouseButton.NoButton,
                            Qt.MouseButton.NoButton, Qt.KeyboardModifier.NoModifier)
        QApplication.sendEvent(widget, event)

    move(*CENTER)
    assert widget.cursor().shape() == Qt.CursorShape.PointingHandCursor
    move(300, 300)
    assert widget.cursor().shape() == Qt.CursorShape.ArrowCursor
    assert "누르면 카메라 영상" in widget.accessibleDescription()


# ── 카메라 창 ───────────────────────────────────────────────

@pytest.fixture
def camera(qt_app):
    """중계 경로의 카메라 창, 요청 기록, 시계."""
    clock = Clock()
    window = AmrCameraWindow(relay=True, clock=clock)
    requests = []
    window.view_requested.connect(lambda serial, stream: requests.append((serial, stream)))
    try:
        yield window, requests, clock
    finally:
        window.close()
        window.deleteLater()


def test_open_requests_color_once_and_same_robot_only_raises(camera):
    """처음 열면 색 영상을 한 번 요청하고, 열린 채 같은 로봇을 누르면 다시 요청하지 않는다. 제목은 「amr_1 카메라」."""
    window, requests, _clock = camera

    window.show_robot("amr_1")
    window.show_robot("amr_1")
    assert requests == [("amr_1", "color")]
    assert window.isVisible() and window.windowTitle() == "amr_1 카메라"
    assert window.title_label.text() == "amr_1 카메라" and window.size_label.text() == "640 × 480 · 15 Hz"
    assert not window.isModal()


def test_other_robot_swaps_and_stream_toggle_requests(camera):
    """다른 로봇을 누르면 같은 창이 그 로봇으로, 「깊이」를 누르면 깊이만 다시 요청한다."""
    window, requests, _clock = camera

    window.show_robot("amr_1")
    window.show_robot("amr_2")
    window.stream_buttons["depth"].click()
    window.stream_buttons["depth"].click()   # 같은 것을 다시 누르면 요청 없음
    assert requests == [("amr_1", "color"), ("amr_2", "color"), ("amr_2", "depth")]
    assert window.stream_buttons["depth"].isChecked() and not window.stream_buttons["color"].isChecked()
    assert window.size_label.text() == "640 × 480 · 15 Hz · 0.05~5 m"


def test_frames_of_other_robot_or_stream_are_dropped(camera):
    """지금 고른 로봇·영상이 아닌 영상(바꾼 직후 늦게 온 것)은 버린다. 닫힌 창도 받지 않는다."""
    window, _requests, _clock = camera

    assert not window.show_frame(frame(), envelope())   # 아직 안 열림
    window.show_robot("amr_2")
    assert not window.show_frame(frame(), envelope("amr_1"))
    assert not window.show_frame(frame(), envelope("amr_2", "depth"))
    assert window.pane.image is None
    assert window.show_frame(frame(), envelope("amr_2"))
    assert window.pane.image is not None and window.pane.stamp_text == "sim 12.50 s"


def test_depth_frame_shows_legend_range(camera):
    """깊이 영상은 메타의 범위로 범례를 그리고, 범위 없는 깊이는 버린다."""
    window, _requests, _clock = camera
    window.show_robot("amr_1")
    window.select_stream("depth")

    assert not window.show_frame(frame(), envelope(stream="depth", depth_near_m=None))
    assert window.show_frame(frame("#fcfdbf"), envelope(stream="depth", depth_near_m=0.1, depth_far_m=4.0))
    assert window.pane.depth_range == (0.1, 4.0)
    assert window.size_label.text().endswith("0.1~4 m")

    image = QImage(window.pane.size(), QImage.Format.Format_RGB32)
    window.pane.render(image)   # 범례·시각 겹쳐 그리기가 예외 없이 돈다


def test_status_waiting_receiving_then_stale(camera):
    """상태 줄: 수신 대기(요청 n초 전) → 수신 중 · fps → 3초 넘게 없으면 끊김(빨강 점)."""
    window, _requests, clock = camera
    window.show_robot("amr_1")

    clock.now += 2
    assert window.status_text() == ("수신 대기 (요청 보냄 2초 전)", theme.IDLE)
    for _ in range(16):
        window.show_frame(frame(), envelope())
        clock.now += 1 / 15
    text, color = window.status_text()
    assert text.startswith("수신 중 · 15.0 fps") and color == theme.OK

    clock.now += STALE_S
    window._refresh_status()
    assert window.status_label.text() == "끊김 3초" and window.status_dot.color == QColor(theme.FAIL)


def test_close_sends_off_once_and_clears(camera):
    """닫으면(Esc 포함) 끄기 요청 한 번과 closed 를 내고 영상을 버린다. 다시 열면 다시 요청한다."""
    window, requests, _clock = camera
    closed = []
    window.closed.connect(lambda: closed.append(True))
    window.show_robot("amr_1")
    window.show_frame(frame(), envelope())

    window.close()
    assert requests == [("amr_1", "color"), (None, None)] and closed == [True]
    assert window.pane.image is None and window.serial is None

    window.show_robot("amr_1")
    QApplication.sendEvent(window, QKeyEvent(QEvent.Type.KeyPress, Qt.Key.Key_Escape, Qt.KeyboardModifier.NoModifier))
    assert requests[2:] == [("amr_1", "color"), (None, None)] and not window.isVisible()


def test_not_relay_window_only_explains(qt_app):
    """영상 중계 경로가 아니면 요청을 내지 않고 「영상 중계에 연결되어 있지 않음」만 보인다."""
    window = AmrCameraWindow(relay=False)
    requests = []
    window.view_requested.connect(lambda *args: requests.append(args))
    try:
        window.show_robot("amr_1")
        assert window.status_label.text() == NOT_RELAY_TEXT and window.pane.placeholder == NOT_RELAY_TEXT
        window.close()
        assert requests == []
    finally:
        window.deleteLater()


# ── 대시보드 창 연결 ─────────────────────────────────────────

@pytest.fixture
def dashboard(monkeypatch, qt_app):
    """물류 지도가 있는 창(MQTT 상태 받는 모의 실행)."""
    subscriber = AgentStatusSubscriber("127.0.0.1", 1883)
    monkeypatch.setattr(subscriber, "start", Mock())
    monkeypatch.setattr(subscriber, "stop", Mock())
    window = gui.MainWindow(DemoLink(), DemoView(), demo=True, agent_status=subscriber)
    try:
        yield window
    finally:
        window.close()
        qt_app.processEvents()


def test_dashboard_without_relay_opens_explaining_window(dashboard):
    """모의 영상(중계 아님)에서 로봇을 누르면 창은 열리되 요청 없이 안내만 보인다. 누르기 전에는 창이 없다."""
    assert dashboard.amr_camera is None and dashboard.logistics_map is not None

    dashboard.logistics_map.robot_clicked.emit("amr_1")
    assert dashboard.amr_camera.isVisible() and not dashboard.amr_camera.relay
    assert dashboard.amr_camera.status_label.text() == NOT_RELAY_TEXT


def test_dashboard_relay_click_requests_and_routes_amr_frames(dashboard):
    """중계 경로: 누르면 수신기에 요청, amr 영상은 카메라 창으로만 가고 3채널 표시에는 넣지 않는다. 닫으면 끄기와 고리 지움."""
    dashboard.relay = True
    dashboard.view.request_amr_view = Mock(return_value=True)
    dashboard.display.ingest_frame = Mock()

    dashboard.logistics_map.robot_clicked.emit("amr_1")
    dashboard.view.request_amr_view.assert_called_once_with("amr_1", "color")
    assert dashboard.logistics_map._selected_serial == "amr_1"

    dashboard._on_display_frame("amr", frame(), envelope())
    assert dashboard.amr_camera.pane.image is not None
    dashboard.display.ingest_frame.assert_not_called()

    dashboard.amr_camera.close()
    dashboard.view.request_amr_view.assert_called_with(None, None)
    assert dashboard.logistics_map._selected_serial is None


def test_dashboard_without_click_drops_amr_frames(dashboard):
    """창을 연 적이 없으면 amr 영상은 버려지고 표시 모델에도 들어가지 않는다."""
    dashboard.display.ingest_frame = Mock()
    dashboard._on_display_frame("amr", frame(), envelope())
    assert dashboard.amr_camera is None
    dashboard.display.ingest_frame.assert_not_called()
