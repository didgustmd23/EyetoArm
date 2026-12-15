"""이동 로봇 카메라 창(A 결정 12-16).

창고 지도에서 로봇을 누르면 열리는 모달 아닌 창 하나. 「색 | 깊이」 중 하나만 골라 영상 중계(C display_relay)에
요청하고, 받은 영상을 비율을 지켜 그린다. 창은 하나뿐이다: 다른 로봇을 누르면 같은 창이 그 로봇으로 바뀐다.

- 요청은 이 창이 직접 보내지 않는다. view_requested(일련번호 또는 None, 영상) 신호를 window.py 가 중계 수신기로 넘긴다.
- 창을 닫으면(X·Esc) 끄기 요청(None)을 내고 받은 영상을 버린다.
- 지금 고른 로봇·영상과 다른 패킷(바꾼 직후 늦게 온 영상)은 버린다.
- 깊이 영상은 중계가 가까울수록 밝게 칠해 보낸다(magma). 오른쪽 위 범례의 그라데이션 색은 그 칠 색이라
  theme 색이 아니다(테마 색 규칙의 예외).
"""

from __future__ import annotations

import time
from collections import deque

from PySide6.QtCore import QPointF, QRectF, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QFont, QImage, QLinearGradient, QPainter, QPen
from PySide6.QtWidgets import QButtonGroup, QHBoxLayout, QLabel, QVBoxLayout, QWidget

from eyetoarm.gui import theme
from eyetoarm.gui.widgets import label, pill

STREAMS = {"color": "색", "depth": "깊이"}
FRAME_SIZE_TEXT = "640 × 480 · 15 Hz"   # 카메라 설정(scripts/amr_sdf.py CAMERA_*)과 같은 값
DEPTH_RANGE_TEXT = "0.05~5 m"           # 깊이 칠 범위 기본값(메타에 범위가 오면 그 값을 쓴다)
STALE_S = 3.0                           # 이만큼 영상이 안 오면 「끊김」
STATUS_TICK_MS = 500                    # 상태 줄 갱신 주기
FPS_WINDOW_S = 2.0                      # fps 를 셀 최근 구간
NOT_RELAY_TEXT = "영상 중계에 연결되어 있지 않음"
# 깊이 범례: 중계의 cv2.COLORMAP_MAGMA 와 같은 색을 가까움(밝음) → 멂(어두움) 순서로 둔다(테마 예외)
MAGMA_NEAR_TO_FAR = ("#fcfdbf", "#fe9f6d", "#de4968", "#8c2981", "#3b0f70", "#1a0b3d")
OVERLAY_BG = QColor(17, 19, 24, 184)    # 영상 위 범례·시각 바탕(어두운 반투명, 영상 표시면 색 계열)


def _sim_time_text(envelope: dict) -> str:
    """촬영 시각(시뮬레이션 시각) 글. 시각이 없으면 빈 글."""
    sec, nanosec = envelope.get("stamp_sec"), envelope.get("stamp_nanosec")
    if sec is None:
        return ""
    return f"sim {sec + (nanosec or 0) / 1e9:.2f} s"


class _ImagePane(QWidget):
    """영상 한 칸. 비율을 지켜 가운데 그리고, 깊이면 오른쪽 위에 범례, 왼쪽 아래에 촬영 시각을 겹친다."""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.image: QImage | None = None
        self.depth_range: tuple[float, float] | None = None   # 깊이 영상일 때만 (가까움 m, 멂 m)
        self.stamp_text = ""
        self.placeholder = ""
        self.setMinimumSize(320, 240)

    def clear(self, placeholder: str) -> None:
        """영상을 지우고 가운데에 안내 글을 둔다."""
        self.image, self.depth_range, self.stamp_text, self.placeholder = None, None, "", placeholder
        self.update()

    def set_image(self, image: QImage, depth_range: tuple[float, float] | None, stamp_text: str) -> None:
        """새 영상으로 바꾼다."""
        self.image, self.depth_range, self.stamp_text = image, depth_range, stamp_text
        self.update()

    def paintEvent(self, event) -> None:  # noqa: N802
        with QPainter(self) as painter:
            area = QRectF(self.rect())
            painter.fillRect(area, QColor(theme.DISPLAY_BG))
            if self.image is None or self.image.isNull():
                painter.setPen(QColor(theme.DISPLAY_DIM))
                painter.drawText(area, Qt.AlignmentFlag.AlignCenter | Qt.TextFlag.TextWordWrap, self.placeholder)
                return

            size = self.image.size().scaled(area.size().toSize(), Qt.AspectRatioMode.KeepAspectRatio)
            target = QRectF(0, 0, size.width(), size.height())
            target.moveCenter(area.center())
            painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, True)
            painter.drawImage(target, self.image)

            painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
            font = QFont(painter.font())
            font.setPixelSize(11)
            painter.setFont(font)
            if self.depth_range is not None:
                self._draw_legend(painter, target)
            if self.stamp_text:
                self._draw_tag(painter, QPointF(target.left() + 8, target.bottom() - 8), self.stamp_text)

    def _draw_legend(self, painter: QPainter, target: QRectF) -> None:
        """오른쪽 위 깊이 범례: 「가까움 ─ 멂」 그라데이션과 범위(m)."""
        near, far = self.depth_range
        box = QRectF(target.right() - 148, target.top() + 8, 140, 44)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(OVERLAY_BG)
        painter.drawRoundedRect(box, 6, 6)

        bar = QRectF(box.left() + 10, box.top() + 18, box.width() - 20, 8)
        gradient = QLinearGradient(bar.topLeft(), bar.topRight())
        for index, color in enumerate(MAGMA_NEAR_TO_FAR):
            gradient.setColorAt(index / (len(MAGMA_NEAR_TO_FAR) - 1), QColor(color))
        painter.setBrush(gradient)
        painter.drawRoundedRect(bar, 4, 4)

        painter.setPen(QColor(theme.DISPLAY_TEXT))
        top = QRectF(box.left() + 10, box.top() + 3, box.width() - 20, 14)
        painter.drawText(top, Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter, "가까움")
        painter.drawText(top, Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter, "멂")
        bottom = QRectF(box.left() + 10, bar.bottom() + 2, box.width() - 20, 14)
        painter.drawText(bottom, Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter, f"{near:g} m")
        painter.drawText(bottom, Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter, f"{far:g} m")

    @staticmethod
    def _draw_tag(painter: QPainter, bottom_left: QPointF, text: str) -> None:
        """왼쪽 아래 작은 글 상자(촬영 시각)."""
        width = painter.fontMetrics().horizontalAdvance(text) + 12
        box = QRectF(bottom_left.x(), bottom_left.y() - 18, width, 18)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(OVERLAY_BG)
        painter.drawRoundedRect(box, 5, 5)
        painter.setPen(QColor(theme.DISPLAY_TEXT))
        painter.drawText(box, Qt.AlignmentFlag.AlignCenter, text)


class _StatusDot(QWidget):
    """상태 줄 앞 작은 점(수신 중 초록·대기 회색·끊김 빨강)."""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.color = QColor(theme.IDLE)
        self.setFixedSize(10, 10)

    def set_color(self, color: str) -> None:
        """점 색을 바꾼다."""
        self.color = QColor(color)
        self.update()

    def paintEvent(self, event) -> None:  # noqa: N802
        with QPainter(self) as painter:
            painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
            painter.setPen(QPen(Qt.PenStyle.NoPen))
            painter.setBrush(self.color)
            painter.drawEllipse(QRectF(1, 1, 8, 8))


class AmrCameraWindow(QWidget):
    """이동 로봇 카메라 창. GUI 스레드에서만 쓴다.

    relay=False 면 영상 중계가 아닌 화면 경로라 요청을 내지 않고 안내만 보인다."""

    view_requested = Signal(object, object)   # (일련번호 또는 None(끄기), "color"|"depth"|None)
    closed = Signal()

    def __init__(self, parent=None, *, relay: bool = True, clock=time.monotonic) -> None:
        super().__init__(parent, Qt.WindowType.Window)
        self.setWindowModality(Qt.WindowModality.NonModal)
        self.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose, False)   # 닫아도 다시 열 수 있게 창을 남긴다
        self.relay = relay
        self._clock = clock
        self.serial: str | None = None
        self.stream = "color"
        self._requested_at: float | None = None
        self._last_frame_at: float | None = None
        self._frame_times: deque[float] = deque(maxlen=64)

        self.title_label = label("", "CardTitle")
        self.size_label = label("", "Dim")
        self.status_dot = _StatusDot()
        self.status_label = label("", "Dim")
        self.pane = _ImagePane()

        self.stream_buttons: dict[str, object] = {}
        group = QButtonGroup(self)
        group.setExclusive(True)
        toggle = QHBoxLayout()
        toggle.setSpacing(4)
        for stream, text in STREAMS.items():
            button = pill(text, "small", f"{text} 영상만 받습니다", checkable=True)
            button.clicked.connect(lambda _checked=False, s=stream: self.select_stream(s))
            group.addButton(button)
            toggle.addWidget(button)
            self.stream_buttons[stream] = button
        self.stream_buttons[self.stream].setChecked(True)

        tools = QHBoxLayout()
        tools.addLayout(toggle)
        tools.addStretch(1)
        tools.addWidget(self.size_label)

        status = QHBoxLayout()
        status.addWidget(self.status_dot)
        status.addWidget(self.status_label, 1)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(16, 12, 16, 12)
        layout.addWidget(self.title_label)
        layout.addLayout(tools)
        layout.addWidget(self.pane, 1)
        layout.addLayout(status)

        self._timer = QTimer(self)
        self._timer.setInterval(STATUS_TICK_MS)
        self._timer.timeout.connect(self._refresh_status)
        self.resize(560, 500)
        self._refresh_labels()

    # ── 열기·바꾸기·닫기 ─────────────────────────────────────────

    def show_robot(self, serial: str) -> None:
        """그 로봇 카메라로 창을 연다. 열린 채 같은 로봇이면 앞으로 가져오기만 한다."""
        same = self.isVisible() and serial == self.serial
        if not same:
            self.serial = serial
            self._restart()
        self.show()
        self.raise_()
        self.activateWindow()

    def select_stream(self, stream: str) -> None:
        """「색 | 깊이」 바꾸기: 새 영상만 받도록 다시 요청하고 지금 영상은 버린다."""
        if stream not in STREAMS:
            raise ValueError(f"stream {stream!r} 불허")
        self.stream_buttons[stream].setChecked(True)
        if stream == self.stream:
            return
        self.stream = stream
        if self.serial is not None and self.isVisible():
            self._restart()
        else:
            self._refresh_labels()

    def _restart(self) -> None:
        """지금 로봇·영상으로 요청을 내고 받은 영상·속도 기록을 지운다."""
        self._last_frame_at = None
        self._frame_times.clear()
        if self.relay:
            self._requested_at = self._clock()
            self.pane.clear("영상 기다리는 중")
            self.view_requested.emit(self.serial, self.stream)
            self._timer.start()
        else:
            self._requested_at = None
            self.pane.clear(NOT_RELAY_TEXT)
        self._refresh_labels()

    def closeEvent(self, event) -> None:  # noqa: N802
        """닫으면 끄기 요청을 내고 받은 영상을 버린다. 다음에 누르면 다시 요청한다."""
        if self.serial is not None and self.relay:
            self.view_requested.emit(None, None)
        self.serial = None
        self._requested_at = self._last_frame_at = None
        self._frame_times.clear()
        self._timer.stop()
        self.pane.clear("")
        self.closed.emit()
        super().closeEvent(event)

    def keyPressEvent(self, event) -> None:  # noqa: N802
        """Esc 로 닫는다."""
        if event.key() == Qt.Key.Key_Escape:
            self.close()
            return
        super().keyPressEvent(event)

    # ── 영상 받기 ───────────────────────────────────────────────

    def show_frame(self, image: QImage, envelope: dict) -> bool:
        """amr 채널 영상 한 장. 지금 고른 로봇·영상이 아니거나 창이 닫혔으면 버리고 False."""
        if not self.isVisible() or self.serial is None or image is None or image.isNull():
            return False
        if envelope.get("serial") != self.serial or envelope.get("stream") != self.stream:
            return False   # 바꾼 직후 늦게 온 예전 선택의 영상

        depth_range = None
        if self.stream == "depth":
            near, far = envelope.get("depth_near_m"), envelope.get("depth_far_m")
            if near is None or far is None:
                return False   # 수신기가 깊이 범위를 필수로 검사한다. 범위 없는 깊이는 범례를 틀리게 그리므로 버린다
            depth_range = (near, far)

        now = self._clock()
        self._last_frame_at = now
        self._frame_times.append(now)
        self.pane.set_image(image, depth_range, _sim_time_text(envelope))
        if depth_range is not None:
            self.size_label.setText(f"{FRAME_SIZE_TEXT} · {depth_range[0]:g}~{depth_range[1]:g} m")
        self._refresh_status()
        return True

    # ── 글 ───────────────────────────────────────────────────

    def _refresh_labels(self) -> None:
        """제목·크기 글·상태 줄을 지금 선택에 맞춘다."""
        name = self.serial or "이동 로봇"
        self.title_label.setText(f"{name} 카메라")
        self.setWindowTitle(f"{name} 카메라")
        self.size_label.setText(FRAME_SIZE_TEXT + (f" · {DEPTH_RANGE_TEXT}" if self.stream == "depth" else ""))
        self._refresh_status()

    def status_text(self) -> tuple[str, str]:
        """(상태 글, 점 색). 수신 대기 → 수신 중 · fps → 끊김 n초."""
        if not self.relay:
            return NOT_RELAY_TEXT, theme.IDLE
        if self.serial is None or self._requested_at is None:
            return "", theme.IDLE
        now = self._clock()
        if self._last_frame_at is None:
            return f"수신 대기 (요청 보냄 {now - self._requested_at:.0f}초 전)", theme.IDLE

        age = now - self._last_frame_at
        if age >= STALE_S:
            return f"끊김 {age:.0f}초", theme.FAIL
        recent = [t for t in self._frame_times if now - t <= FPS_WINDOW_S]
        fps = (len(recent) - 1) / (recent[-1] - recent[0]) if len(recent) >= 2 and recent[-1] > recent[0] else 0.0
        return f"수신 중 · {fps:.1f} fps (마지막 영상 {age:.1f}초 전)", theme.OK

    def _refresh_status(self) -> None:
        """0.5 s 마다 상태 줄을 다시 쓴다."""
        text, color = self.status_text()
        self.status_label.setText(text)
        self.status_dot.set_color(color)
