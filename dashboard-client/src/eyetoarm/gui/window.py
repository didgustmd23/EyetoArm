"""D 운영 GUI 창: TCP 1.1 수동 이동과 TCP 1.2 실행 제어.

실행 (Windows, conda 환경 eyetoarm, 저장소 루트에서):
  set PYTHONPATH=dashboard-client/src
  python -m eyetoarm.gui.window --host <C PC 숫자 IP>
                                           실제 C 서버(명령 47090) + C 3채널 원본 영상(기본 view relay: 같은 IP 의
                                           47092, 시제품 ETV1, C display_relay 필요. 다르면 --view-host/--view-port).
  python -m eyetoarm.gui.window --view window  영상 대신 화면에 떠 있는 Gazebo 창(같은 PC 일 때만)
  python -m eyetoarm.gui.window --view camera  D 임시 단일 카메라 중계(127.0.0.1:47091, gz_view_relay.py 필요)
                                           링크 raw/detect/center 를 누르면 영상 연결(47092)로 SET_DISPLAY_VARIANT 요청을
                                           보낸다(임시 형식). 해당 영상 수신으로 확인하며, 그 종류의 C 프레임이 오기 전에는 수신 대기다
  python -m eyetoarm.gui.window --demo     모의 분류 조작·상태 확인 (아무 것도 보내지 않음)
  python -m eyetoarm.gui.window             실제 모드 기본은 TCP 1.2: 같은 TCP 연결로 START/STOP/E-STOP/RECOVER 송수신.
                                           C의 TCP 1.2 지원과 관리 실행(auto_sort:=true)이 필요하다.
                                           이 모드에서 수동 MOVE·CANCEL 은 비활성.
  python -m eyetoarm.gui.window --tcp-version 1.1  기존 TCP 1.1 경로(준비 조회·수동 MOVE·CANCEL, 분류 버튼은 미전송)
  python -m eyetoarm.gui.window --no-motion  모션 줄이기 상태로 시작
  python -m eyetoarm.gui.window --theme light  라이트 테마로 시작 (오른쪽 위 「다크 / 라이트」로 실행 중 전환)
  python -m eyetoarm.gui.window --no-cover  표지 화면(UR5e 인사, cover.py) 없이 바로 연다
1일차 진단 CLI(python -m eyetoarm.gui)는 그대로다. 이 창은 별도 진입점이다.

┌─ 화면 구역과 연동 파트 ────────────────────────────────────────────────────┐
│ 구역              │ 지금 표시하는 것              │ 연동 파트 · 계약 상태    │
│───────────────────┼───────────────────────────────┼──────────────────────────│
│ 상태띠 명령 TCP   │ 연결 상태(실제)               │ C · TCP 1.1 확정         │
│ 상태띠 유효STATUS │ 최근 준비 응답 수신 여부(실제)│ C · TCP 1.1 확정         │
│ 상태띠 로봇 준비  │ robot_ready · 사유(실제)      │ C · TCP 1.1 확정         │
│ 상태띠 분류 상태  │ 실제 모드 — / 모의 내부 상태   │ C · 부록 A 미승인        │
│ 상태띠 표시 연결  │ 3채널 각각의 신선도(relay)    │ C 시제품 ETV1(계약 미승인)│
│ 메인·보조 3칸     │ 탑뷰·그리퍼·링크 raw(기본 relay)│ C display_relay · 47092  │
│                   │ 또는 Gazebo 창(--view window)  │ D 임시 경로 · gz_window.py│
│                   │ 또는 단일 중계(--view camera)  │ D 임시 경로 · gz_view.py │
│ 링크 detect/center│ 요청 송신 · 그 종류 프레임 대기│ 영상 수신으로 확인 · 미합의│
│ 측정·보정 상세    │ 실제 — / D 모의 값            │ A·B 결과 → C 중계 · 미결 │
│ 공정 단계 · 수량  │ 실제 미확인 · — / 모의 사건 집계│ C 도착 확인 · 미결       │
│ START/STOP/RECOVER│ TCP 1.2 실행 제어             │ C ROS 관리 실행 필요    │
│ CANCEL(수동 이동) │ 현재 명령 추적 중 활성         │ C · TCP 1.1              │
│ TX/RX 기록        │ 실제 송수신(준비 조회)        │ C · TCP 1.1 확정         │
└────────────────────────────────────────────────────────────────────────────┘
「—」와 비활성은 고장이 아니다. 계약이 정해지지 않아 값을 만들지 않은 자리다.

[공통 상태] 연결 객체(StatusLink 와 화면 수신기 GzWindowCapture/GzViewReceiver)는 창에 하나씩만 있고 세 화면이 함께 쓴다.
  화면을 바꿔도 연결·수신·기록이 초기화되지 않는다(D 상세설계 §A.2).
[보내는 신호] 준비/명령 GET_STATUS, 사용자 확정 수동 MOVE, 기존 ID의 CANCEL. 모의 분류는 TCP를 사용하지 않는다.
  영상 연결(relay)에는 링크 종류 선택 시와 재접속 시 마지막 명시 선택을 SET_DISPLAY_VARIANT로 보낸다.
"""

from __future__ import annotations

import argparse
import csv
import io
import json
import sys
import time
from pathlib import Path

if not __package__:
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from PySide6.QtCore import QIODevice, QPoint, QPointF, QRect, QRectF, QSaveFile, QSettings, Qt, QTimer
from PySide6.QtGui import QColor, QImage, QKeySequence, QPainter, QPen, QPolygonF, QShortcut
from PySide6.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QFrame, QGridLayout, QSizePolicy, QHBoxLayout, QLabel, QLineEdit, QMainWindow, QMessageBox, QPushButton, QScrollArea, QStackedWidget,
    QVBoxLayout, QWidget,
)

from eyetoarm.gui import motion, theme
from eyetoarm.gui.client import ACK_METRIC_BOUNDARY
from eyetoarm.gui.gz_view_relay import DEFAULT_PORT as VIEW_PORT
from eyetoarm.gui.logistics import (
    SCENES, LogisticsDisplay, OrderRoute, PalletCard, RobotCard, load_example_status, map_robot_poses,
)
from eyetoarm.gui.map_overlay import LayoutTable, RobotColors, build_overlay, load_layout, robot_color, split_route_segments
from eyetoarm.gui.amr_camera_view import AmrCameraWindow
from eyetoarm.gui.map_view import PALLET_LEVEL_COLOR, StaticMap
from eyetoarm.gui.relay_view import DEFAULT_PORT as RELAY_PORT
from eyetoarm.gui.status_view import (
    AlertTracker, FinishedTasks, open_task_rows, ready_chip_text, run_state_view, task_selector_text,
)
from eyetoarm.gui.widgets import (
    Card, DisplayStage, KeyHint, LinesLabel, NavRail, PageZoom, RingProgress, StageStrip, StatusChip, ThemeWipe, TrafficTable, VerticalScroll, label, pill,
)
from eyetoarm.tcp.protocol import MoveTarget

PAGES = ["조작·설정", "운영 대시보드", "물류 관제", "평가·기록"]
NOT_APPROVED = "TCP 명세 부록 A(분류 명령 개정 제안)가 C 승인 전입니다. 승인 전에는 실제 서버로 보내지 않습니다."
NO_VALUE = "—"
ACTION_NAMES = {"START": "START", "STOP": "STOP 정지", "RECOVER": "RECOVER"}
VARIANT_NAMES = {"raw": "Raw", "detect": "Detect", "center": "Center"}   # 링크 표시 종류의 화면 표기(프로토콜 값은 소문자 그대로)
# 버튼 누름 효과 색(theme 이름). 미전송은 IDLE. 결과 효과는 C 응답(ACCEPTED·CONFIRMED=OK, REJECTED=FAIL, 그 밖=WARN)
PRESS_COLOR = {"START": "ACCENT", "STOP": "FAIL", "RECOVER": "DIM", "E_STOP": "FAIL"}
RESULT_COLOR = {"ACCEPTED": "OK", "CONFIRMED": "OK", "REJECTED": "FAIL"}
# 「다음에 누를 버튼」 안내 네온 색(theme 이름). START(재가동)는 초록, 그 밖의 다음 조작은 노랑
GUIDE_COLOR = {"START": "OK", "STOP": "WARN", "RECOVER": "WARN"}
REQUEST_IDLE_11 = "분류·E-STOP 버튼: 누를 수 있으나 미전송 · C TCP 1.2 필요"
REQUEST_IDLE_12 = "분류·E-STOP 버튼: 누름 = 요청 시도 · 준비·정지 확인 아님"
# 분류 START·STOP 정지(STOP)·E-STOP 은 로봇과 컨베이어 벨트를 함께 다룬다(사용자 지정 2026-11-24). 실제 동작은 C 가 정한다
START_HINT = "START: 로봇+컨베이어 분류 시작 요청. C 순서대로 운전하며 벨트 연속 운전을 약속하지 않습니다."
STOP_HINT = "STOP 정지(STOP): 로봇+컨베이어 분류 정지 요청. 부품 해제·정지 완료가 아닙니다(정지 확인은 C 상태로만)."
E_STOP_HINT = ("E-STOP 응용 요청(D 제안 · C 미합의): 로봇+컨베이어 비상 정지를 C 에 요청만 하고 실제 동작은 C 가 정합니다. "
               "현재 C(1.1)는 이 요청을 처리하지 않으며, 이 화면은 안전 장치가 아닙니다.")
CHANNEL_NAMES = {"fixed": "탑뷰", "gripper": "그리퍼", "link": "링크"}
# E publishes every simulation second. Share the existing map timeout with controls.
AGENT_STATUS_TIMEOUT_S = 15.0
ARM_REASON_LABELS = {
    "MISSED": "부품을 집지 못함",
    "ZONE_LOCK_NOT_GRANTED": "교대 구역을 확보하지 못함",
    "QUEUED": "구역 순서 대기",
    "HELD_BY_OTHER": "다른 작업이 구역 사용 중",
    "HANDOVER_PENDING": "이전 구역 반납 대기",
    "REFUSE_UNKNOWN_SLOT": "구역 설정에 없는 작업 위치",
    "OLD_ZONE_RELEASE_DEFERRED": "이전 구역 반납 확인 필요",
}


# ── 이동 로봇 칩(#844) ─────────────────────────────────────────────────────
# 배터리 단계별 색(theme 이름). warn은 주황 강조색, 값 없음·오래된 상태는 회색
ROBOT_LEVEL_COLOR = {"ok": "OK", "warn": "NEAR_INK", "low": "FAIL", "unknown": "IDLE"}


def _ink_on(face: str) -> str:
    """색 면 위 글자 색: 밝은 면이면 검정, 어두운 면이면 흰색."""
    color = QColor(face)
    luminance = 0.299 * color.red() + 0.587 * color.green() + 0.114 * color.blue()
    return "#111318" if luminance > 150 else "#FFFFFF"


def _robot_level_color(level: str) -> str:
    """배터리 단계를 현재 테마 색으로 바꾼다. 모르는 단계는 회색."""
    return getattr(theme, ROBOT_LEVEL_COLOR.get(level, "IDLE"))


class BatteryIcon(QWidget):
    """작은 배터리 그림. 잔량만큼 단계 색으로 채운다. 값이 없으면 빈 몸통만 그린다."""

    def __init__(self) -> None:
        super().__init__()
        self._pct: float | None = None
        self._level = "unknown"
        self.setFixedSize(30, 16)

    def set_value(self, pct: float | None, level: str) -> None:
        """잔량(0~100 또는 None)과 색 단계를 바꾸고 다시 그린다."""
        self._pct, self._level = pct, level
        self.update()

    def paintEvent(self, _event) -> None:  # noqa: N802
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)

        # 몸통 테두리와 오른쪽 꼭지
        body = QRectF(0.75, 0.75, self.width() - 5.5, self.height() - 1.5)
        painter.setPen(QPen(QColor(theme.DIM), 1.5))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawRoundedRect(body, 3.0, 3.0)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor(theme.DIM))
        painter.drawRoundedRect(QRectF(body.right() + 1.0, body.center().y() - 3.0, 2.5, 6.0), 1.0, 1.0)

        # 잔량 채움. 0보다 크면 최소 한 줄은 보이게 한다
        if self._pct is not None and self._pct > 0.0:
            inner = body.adjusted(2.5, 2.5, -2.5, -2.5)
            width = max(1.5, inner.width() * min(self._pct, 100.0) / 100.0)
            painter.setBrush(QColor(_robot_level_color(self._level)))
            painter.drawRoundedRect(QRectF(inner.left(), inner.top(), width, inner.height()), 1.5, 1.5)


class RobotChip(QFrame):
    """로봇 한 대의 세 줄 칩: (1) 점·이름·주행·주문 (2) 배터리 그림·잔량·충전 (3) 위치."""

    def __init__(self) -> None:
        super().__init__()
        self.setObjectName("RobotChip")
        self._card: RobotCard | None = None
        self._color_index: int | None = None   # 로봇 고유 색 번호(#848). 없으면 옛 회색 테두리

        # 첫 줄: 점 · 이름 · 주행·주문 · (연결 글) · (비상정지)
        self.dot = QLabel("●")
        self.name = QLabel()
        self.status = QLabel()
        self.estop = QLabel("비상정지")
        first = QHBoxLayout()
        first.setSpacing(6)
        for widget in (self.dot, self.name, self.status, self.estop):
            first.addWidget(widget)
        first.addStretch(1)

        # 둘째 줄: 배터리 그림 · 잔량 % · 충전
        self.battery = BatteryIcon()
        self.percent = QLabel()
        self.charge = QLabel()
        second = QHBoxLayout()
        second.setSpacing(8)
        second.addWidget(self.battery, 0, Qt.AlignmentFlag.AlignVCenter)
        second.addWidget(self.percent, 0, Qt.AlignmentFlag.AlignVCenter)
        second.addWidget(self.charge, 0, Qt.AlignmentFlag.AlignVCenter)
        second.addStretch(1)

        # 셋째 줄: 위치
        self.position = QLabel()

        for widget in (self.dot, self.name, self.status, self.estop, self.percent, self.charge, self.position):
            widget.setTextFormat(Qt.TextFormat.PlainText)
        column = QVBoxLayout(self)
        column.setContentsMargins(12, 8, 14, 9)
        column.setSpacing(3)
        column.addLayout(first)
        column.addLayout(second)
        column.addWidget(self.position)

    def set_card(self, card: RobotCard, color_index: int | None = None) -> None:
        """칩 값을 바꾼다. 접근성 이름·풍선 도움말에는 기존 한 줄 요약 글(로봇 이름 포함)을 넣는다."""
        self._card = card
        self._color_index = color_index
        self.name.setText(card.serial)
        status_parts = [card.connection] if card.connection else []
        self.status.setText(" · ".join(["", *status_parts, card.motion, card.order]))
        self.estop.setVisible(card.estop)

        self.battery.set_value(card.battery_pct, card.level)
        self.percent.setText("배터리 미확인" if card.battery_pct is None else f"{card.battery_pct:.0f}%")
        if card.stale or card.connection:
            self.charge.setText("충전 미확인")
        else:
            self.charge.setText("충전 중" if card.charging else "충전 안 함")
        self.position.setText(f"위치 {card.position}" if card.position else card.position_note)

        self.setAccessibleName(card.summary)
        self.setToolTip(card.summary)
        self.refresh_theme()

    def refresh_theme(self) -> None:
        """현재 테마 색으로 칩 테두리·글자 색을 다시 건다. 오래된 상태면 칩 전체를 회색으로 낮춘다."""
        card = self._card
        stale = card is None or card.stale
        level_color = _robot_level_color(card.level if card else "unknown")
        text = theme.IDLE if stale else theme.TEXT
        dim = theme.IDLE if stale else theme.DIM

        # 로봇 고유 색(#848): 왼쪽 굵은 막대·테두리·이름표 바탕. 오래된·끊긴 로봇은 왼쪽 막대만 원래 색
        robot = robot_color(self._color_index, theme.name) if self._color_index is not None else None
        offline = stale or bool(card is not None and card.connection)
        if robot is None:
            self.setStyleSheet(f"QFrame#RobotChip {{ background: {theme.SURFACE_2}; border: 1px solid {theme.LINE};"
                               f" border-radius: {theme.RADIUS_SMALL}px; }}")
            self.name.setStyleSheet(f"color: {text}; font-size: 13px; font-weight: 800;")
        else:
            edge = theme.LINE if offline else robot
            self.setStyleSheet(f"QFrame#RobotChip {{ background: {theme.SURFACE_2}; border: 1px solid {edge};"
                               f" border-left: 5px solid {robot}; border-radius: {theme.RADIUS_SMALL}px; }}")
            if offline:
                self.name.setStyleSheet(f"color: {text}; background: {theme.SURFACE}; border: 1px solid {theme.LINE};"
                                        " border-radius: 9px; padding: 0px 7px; font-size: 13px; font-weight: 800;")
            else:
                ink = _ink_on(robot)
                self.name.setStyleSheet(f"color: {ink}; background: {robot}; border: 1px solid {robot};"
                                        " border-radius: 9px; padding: 0px 7px; font-size: 13px; font-weight: 800;")
        self.dot.setStyleSheet(f"color: {level_color}; font-size: 11px;")
        self.dot.setVisible(robot is None)   # 색 이름표가 있으면 점은 겹치는 표시라 숨긴다
        self.status.setStyleSheet(f"color: {dim}; font-size: 12px; font-weight: 600;")
        self.estop.setStyleSheet(f"color: {theme.FAIL}; font-size: 12px; font-weight: 800;")
        if card is not None and card.battery_pct is None:
            self.percent.setStyleSheet(f"color: {dim}; font-size: 13px; font-weight: 700;")
        else:
            self.percent.setStyleSheet(f"color: {level_color}; font-size: 22px; font-weight: 800;")
        self.charge.setStyleSheet(f"color: {dim}; font-size: 12px; font-weight: 600;")
        self.position.setStyleSheet(f"color: {dim}; font-size: 11px; font-weight: 600;")
        self.battery.update()


class RobotChipRow(QWidget):
    """E 서버 연결 칸의 로봇 칩 줄. 칩은 가로로 놓고, 대수가 바뀔 때만 칩을 더하거나 뺀다."""

    def __init__(self) -> None:
        super().__init__()
        self.chips: list[RobotChip] = []
        self._row = QHBoxLayout(self)
        self._row.setContentsMargins(0, 2, 0, 0)
        self._row.setSpacing(8)
        self._row.addStretch(1)

    def set_cards(self, cards: tuple[RobotCard, ...], colors: dict[str, int | None] | None = None) -> None:
        """칩 수를 cards 수에 맞추고 각 칩 값을 바꾼다. 빈 튜플이면 칩을 모두 뺀다. colors는 로봇 이름 → 색 번호."""
        while len(self.chips) > len(cards):
            chip = self.chips.pop()
            self._row.removeWidget(chip)
            # deleteLater는 이벤트 루프가 돌 때 지우므로, 그 전까지 옛 칩이 남아 보이지 않게 바로 숨긴다
            chip.hide()
            chip.deleteLater()
        while len(self.chips) < len(cards):
            chip = RobotChip()
            self._row.insertWidget(len(self.chips), chip)
            self.chips.append(chip)

        for chip, card in zip(self.chips, cards):
            chip.set_card(card, (colors or {}).get(card.serial))
        self.setVisible(bool(cards))


# ── 적재함 파레트 칸(#845) ─────────────────────────────────────────────────
# 파레트 상태 배지 색과 상자 막대 색(theme 이름)
PALLET_BADGE_COLOR = PALLET_LEVEL_COLOR   # 지도 파레트 네모(#847)와 같은 표를 쓴다
BIN_BAR_COLOR = {"ok": "OK", "warn": "NEAR", "full": "FAIL", "unknown": "IDLE"}
BIN_COUNT_COLOR = {"ok": "TEXT", "warn": "NEAR_INK", "full": "FAIL", "unknown": "TEXT"}   # 개수 글자 색
BIN_LEGEND = "막대 색: 초록 여유 · 주황 80% 이상 · 빨강 가득 참"


def _theme_color(table: dict[str, str], level: str) -> str:
    """등급을 표의 theme 이름으로 찾아 현재 테마 색으로 돌려준다. 모르는 등급은 회색."""
    return getattr(theme, table.get(level, "IDLE"))


def _badge_style(level: str) -> str:
    """상태 배지(알약) 스타일. 회색 배지는 옅은 면에 보조 글자, 나머지는 색 면에 대비 글자."""
    if level == "idle":
        return (f"background: {theme.SURFACE_2}; color: {theme.DIM}; border: 1px solid {theme.LINE};"
                " border-radius: 9px; padding: 1px 8px; font-size: 11px; font-weight: 700;")
    ink = "#FFFFFF" if theme.name == "light" else theme.BG   # 라이트는 진한 색 면, 다크는 밝은 색 면
    if level == "warn":
        ink = theme.ON_ACCENT   # 주황 면은 밝아서 흰 글자 대비가 모자라므로 두 테마 모두 어두운 글자
    face = _theme_color(PALLET_BADGE_COLOR, level)
    # 테두리를 면과 같은 색으로 둔다. border: none이면 Qt가 둥근 모서리 없이 면을 칠한다
    return (f"background: {face}; color: {ink}; border: 1px solid {face};"
            " border-radius: 9px; padding: 1px 8px; font-size: 11px; font-weight: 700;")


class BinBar(QWidget):
    """상자 하나의 진행 막대. 바탕 홈 위에 count/max 만큼 등급 색으로 채운다. 값 이상이면 홈만 그린다."""

    def __init__(self) -> None:
        super().__init__()
        self._ratio: float | None = None
        self._level = "unknown"
        self._dim = False
        self.setFixedHeight(10)
        self.setMinimumWidth(60)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)

    def set_value(self, count, max_count, level: str, dim: bool) -> None:
        """막대 값을 바꾼다. 등급이 unknown이면 채우지 않는다. dim이면 채움을 흐리게 그린다."""
        self._ratio = None if level == "unknown" else min(count / max_count, 1.0)
        self._level, self._dim = level, dim
        self.update()

    def paintEvent(self, _event) -> None:  # noqa: N802
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.setPen(Qt.PenStyle.NoPen)
        radius = self.height() / 2.0

        # 바탕 홈
        painter.setBrush(QColor(theme.LINE))
        painter.drawRoundedRect(QRectF(self.rect()), radius, radius)

        # 채움. 운반 중 파레트는 흐리게
        if self._ratio:
            fill = QColor(_theme_color(BIN_BAR_COLOR, self._level))
            if self._dim:
                fill.setAlphaF(0.45)
            painter.setBrush(fill)
            width = max(self.height(), self.width() * self._ratio)
            painter.drawRoundedRect(QRectF(0, 0, width, self.height()), radius, radius)


class PalletPanel(QFrame):
    """파레트 한 칸: 머리(이름·자리·상태 배지·가득 참 또는 거의 참 배지)와 상자마다 줄(부품·막대·n / max)."""

    def __init__(self, bin_count: int) -> None:
        super().__init__()
        self.setObjectName("PalletPanel")
        self._card: PalletCard | None = None

        # 머리 줄
        self.name = QLabel()
        self.place = QLabel()
        self.state_badge = QLabel()
        self.full_badge = QLabel("가득 참")
        self.near_full_badge = QLabel("거의 참")
        header = QHBoxLayout()
        header.setSpacing(8)
        for widget in (self.name, self.place, self.state_badge, self.full_badge, self.near_full_badge):
            header.addWidget(widget, 0, Qt.AlignmentFlag.AlignVCenter)
        header.addStretch(1)

        # 상자 줄: 부품 이름 · 막대 · 개수
        grid = QGridLayout()
        grid.setHorizontalSpacing(12)
        grid.setVerticalSpacing(6)
        grid.setColumnStretch(1, 1)
        self.parts: list[QLabel] = []
        self.bars: list[BinBar] = []
        self.counts: list[QLabel] = []
        for row in range(bin_count):
            part, bar, count = QLabel(), BinBar(), QLabel()
            part.setMinimumWidth(52)
            count.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            count.setMinimumWidth(56)
            grid.addWidget(part, row, 0)
            grid.addWidget(bar, row, 1, Qt.AlignmentFlag.AlignVCenter)
            grid.addWidget(count, row, 2)
            self.parts.append(part)
            self.bars.append(bar)
            self.counts.append(count)

        for widget in (self.name, self.place, self.state_badge, self.full_badge, self.near_full_badge,
                       *self.parts, *self.counts):
            widget.setTextFormat(Qt.TextFormat.PlainText)
        column = QVBoxLayout(self)
        column.setContentsMargins(12, 9, 12, 10)
        column.setSpacing(8)
        column.addLayout(header)
        column.addLayout(grid)

    def set_card(self, card: PalletCard) -> None:
        """칸 값을 바꾼다. 상자 수는 만들 때 정해지므로 같아야 한다. 접근성 이름에는 기존 상자 글을 넣는다."""
        self._card = card
        self.name.setText(f"파레트 {card.pallet_id}")
        self.place.setText(card.on_robot or card.slot)
        self.state_badge.setText(card.state_label)
        self.full_badge.setVisible(card.full)
        self.near_full_badge.setVisible(card.near_full)
        for part, count, row in zip(self.parts, self.counts, card.bins):
            part.setText(row.part)
            count.setText(f"{row.count} / {row.max_count}")

        self.setAccessibleName(card.summary or f"파레트 {card.pallet_id}")
        self.setToolTip(card.summary)
        self.refresh_theme()

    def refresh_theme(self) -> None:
        """현재 테마 색으로 칸을 다시 칠한다. 운반 중 파레트는 이름·부품·개수를 흐리게 한다."""
        card = self._card
        dim = card is not None and card.on_robot is not None
        text = theme.IDLE if dim else theme.TEXT

        self.setStyleSheet(f"QFrame#PalletPanel {{ background: {theme.SURFACE_2}; border: 1px solid {theme.LINE};"
                           f" border-radius: {theme.RADIUS_SMALL}px; }}")
        self.name.setStyleSheet(f"color: {text}; font-size: 14px; font-weight: 800;")
        self.place.setStyleSheet(f"color: {theme.IDLE if dim else theme.DIM}; font-size: 11px; font-weight: 600;")
        self.state_badge.setStyleSheet(_badge_style(card.state_level if card else "idle"))
        self.full_badge.setStyleSheet(_badge_style("fail"))
        self.near_full_badge.setStyleSheet(_badge_style("warn"))
        if card is None:
            return

        for part, bar, count, row in zip(self.parts, self.bars, self.counts, card.bins):
            part.setStyleSheet(f"color: {text}; font-size: 12px; font-weight: 600;")
            number = text if dim else _theme_color(BIN_COUNT_COLOR, row.level)
            count.setStyleSheet(f"color: {number}; font-size: 13px; font-weight: 800;")
            bar.set_value(row.count, row.max_count, row.level, dim)


class PalletPanelList(QWidget):
    """적재함 현황 칸의 파레트 칸 목록과 막대 색 범례. 파레트 구성이 바뀔 때만 칸을 새로 만든다."""

    def __init__(self) -> None:
        super().__init__()
        self.panels: list[PalletPanel] = []
        self._shape: tuple = ()
        self._column = QVBoxLayout(self)
        self._column.setContentsMargins(0, 0, 0, 0)
        self._column.setSpacing(8)
        self.legend = QLabel(BIN_LEGEND)
        self.legend.setObjectName("Caption")
        self._column.addWidget(self.legend)

    def set_cards(self, cards: tuple[PalletCard, ...]) -> None:
        """파레트 칸을 cards에 맞춘다. 파레트 이름·상자 수가 같으면 값만 바꾸고, 다르면 칸을 다시 만든다."""
        shape = tuple((card.pallet_id, len(card.bins)) for card in cards)
        if shape != self._shape:
            for panel in self.panels:
                self._column.removeWidget(panel)
                # deleteLater 전까지 옛 칸이 남아 보이지 않게 바로 숨긴다
                panel.hide()
                panel.deleteLater()
            self.panels = []
            for index, card in enumerate(cards):
                panel = PalletPanel(len(card.bins))
                self._column.insertWidget(index, panel)
                self.panels.append(panel)
            self._shape = shape

        for panel, card in zip(self.panels, cards):
            panel.set_card(card)
        self.setVisible(bool(cards))


# ── 물류 관제 재배치(#846) ─────────────────────────────────────────────────

# 운영 상태 큰 글 색(theme 이름). 회색은 큰 글이 읽히도록 보조 글자색(DIM)을 쓴다
RUN_LEVEL_COLOR = {"ok": "OK", "warn": "ACCENT_INK", "fail": "FAIL", "idle": "DIM"}
ALERT_BLINKS = 3            # 새 알림이 오면 테두리를 깜빡이는 횟수
ALERT_BLINK_MS = 260        # 깜빡임 반 주기


class LevelValue(QLabel):
    """등급 색을 입힌 큰 값(#Value). 테마가 바뀌면 같은 등급의 새 색으로 다시 칠한다."""

    def __init__(self, text: str) -> None:
        super().__init__(text)
        self.setObjectName("Value")
        self.level = "idle"
        self.refresh_theme()

    def set_level(self, level: str) -> None:
        """색 등급(ok·warn·fail·idle)을 바꾼다. 모르는 등급은 회색."""
        if level != self.level:
            self.level = level
            self.refresh_theme()

    def refresh_theme(self) -> None:
        """현재 테마 색으로 글자색을 다시 건다."""
        self.setStyleSheet(f"color: {_theme_color(RUN_LEVEL_COLOR, self.level)};")


class AlertBanner(QFrame):
    """헤더 아래 전체 폭 알림 띠. 상태는 alert(빨강) · none(알림 없음) · unknown(물류 상태 없음).

    alert: 빨강 기운 바탕·테두리·왼쪽 막대, 경고 삼각형, 「알림 N건」, 줄마다 「내용 — 할 일」과 지난 시간.
    none: 얇은 회색 띠, 초록 점, 「알림 없음」과 마지막 알림(있을 때만).
    새 알림이 오면 blink()로 테두리를 ALERT_BLINKS번 깜빡이고 멈춘다(모션 줄이기면 깜빡이지 않는다).
    """

    def __init__(self) -> None:
        super().__init__()
        self.setObjectName("AlertBanner")
        self.state = "unknown"
        self._flash_left = 0          # 남은 깜빡임 반 주기 수
        self._dim_border = False      # 깜빡임 중 테두리를 옅게 그리는 반 주기
        self._blink_timer = QTimer(self, interval=ALERT_BLINK_MS)
        self._blink_timer.timeout.connect(self._blink_step)

        row = QHBoxLayout(self)
        row.setContentsMargins(18, 6, 14, 6)
        row.setSpacing(10)
        self._mark = QWidget()        # 삼각형·점은 paintEvent가 이 자리에 그린다
        self._mark.setFixedWidth(30)
        row.addWidget(self._mark)

        column = QVBoxLayout()
        column.setContentsMargins(0, 0, 0, 0)
        column.setSpacing(2)
        head = QHBoxLayout()
        head.setSpacing(10)
        self.title = QLabel("")
        self.title.setTextFormat(Qt.TextFormat.PlainText)
        head.addWidget(self.title)
        self.last = QLabel("")        # 알림 없음 때 「마지막 알림: …」
        self.last.setObjectName("Caption")
        self.last.setTextFormat(Qt.TextFormat.PlainText)
        head.addWidget(self.last, 1)
        column.addLayout(head)
        self._rows = QGridLayout()
        self._rows.setContentsMargins(0, 0, 0, 0)
        self._rows.setHorizontalSpacing(16)
        self._rows.setVerticalSpacing(2)
        self._rows.setColumnStretch(0, 1)
        column.addLayout(self._rows)
        row.addLayout(column, 1)
        self.lines: list[QLabel] = []
        self.ages: list[QLabel] = []
        self.set_unknown("물류 상태 수신 전 · 알림 확인 불가")

    def set_alerts(self, rows: list[tuple[str, str]]) -> None:
        """알림 줄 (내용 — 할 일, 지난 시간)을 보인다. rows가 비면 부르지 않는다(set_quiet 사용)."""
        restyle = self.state != "alert" or len(rows) > len(self.lines)
        self.state = "alert"
        self.title.setText(f"알림 {len(rows)}건")
        self.last.hide()
        while len(self.lines) < len(rows):
            line, age = QLabel(""), QLabel("")
            line.setTextFormat(Qt.TextFormat.PlainText)
            line.setWordWrap(True)
            age.setObjectName("Caption")
            age.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            self._rows.addWidget(line, len(self.lines), 0)
            self._rows.addWidget(age, len(self.ages), 1)
            self.lines.append(line)
            self.ages.append(age)

        for index, (line, age) in enumerate(zip(self.lines, self.ages)):
            shown = index < len(rows)
            line.setVisible(shown)
            age.setVisible(shown)
            if shown:
                line.setText(rows[index][0])
                age.setText(rows[index][1])
        self.setAccessibleName(f"알림 {len(rows)}건: " + "; ".join(text for text, _age in rows))
        if restyle:   # 250 ms마다 불리므로 상태·줄 수가 바뀔 때만 스타일을 다시 건다
            self.refresh_theme()

    def set_quiet(self, last_text: str) -> None:
        """알림 없음. last_text는 「마지막 알림: … (n분 전 해결)」 또는 빈 글(본 적 없음)."""
        self._show_single("none", "알림 없음", last_text)

    def set_unknown(self, text: str) -> None:
        """물류 상태가 없어 알림을 알 수 없다(알림 없음과 구분한다)."""
        self._show_single("unknown", text, "")

    def _show_single(self, state: str, title: str, last_text: str) -> None:
        """한 줄 띠(알림 없음·확인 불가)로 바꾼다."""
        if (self.state, self.title.text(), self.last.text()) == (state, title, last_text):
            return   # 250 ms마다 불리므로 바뀐 것이 없으면 그대로 둔다
        self.state = state
        self._stop_blink()
        self.title.setText(title)
        self.last.setText(last_text)
        self.last.setVisible(bool(last_text))
        for widget in (*self.lines, *self.ages):
            widget.hide()
        self.setAccessibleName(f"{title}. {last_text}" if last_text else title)
        self.refresh_theme()

    def blink(self) -> None:
        """새 알림 표시: 테두리를 몇 번 깜빡이고 멈춘다. 모션 줄이기면 테두리를 그대로 둔다."""
        if motion.is_reduced() or self.state != "alert":
            return
        self._flash_left = ALERT_BLINKS * 2
        self._dim_border = True
        self._blink_timer.start()
        self.update()

    @property
    def blinking(self) -> bool:
        """깜빡이는 중인지(시험용)."""
        return self._blink_timer.isActive()

    def _blink_step(self) -> None:
        """반 주기마다 테두리 진하기를 바꾼다. 다 깜빡이면 진한 테두리로 멈춘다."""
        self._flash_left -= 1
        self._dim_border = not self._dim_border and self._flash_left > 0
        if self._flash_left <= 0:
            self._stop_blink()
        self.update()

    def _stop_blink(self) -> None:
        """깜빡임을 멈추고 진한 테두리로 둔다."""
        self._blink_timer.stop()
        self._flash_left = 0
        self._dim_border = False

    def refresh_theme(self) -> None:
        """상태와 테마에 맞춰 글자 색·크기와 띠 높이를 다시 건다."""
        alert = self.state == "alert"
        color = theme.FAIL if alert else theme.TEXT if self.state == "none" else theme.DIM
        size = 17 if alert else 13
        self.title.setStyleSheet(f"color: {color}; font-size: {size}px; font-weight: 700;")
        for line in self.lines:
            line.setStyleSheet(f"color: {theme.TEXT}; font-size: 13px; font-weight: 600;")
        self.layout().setContentsMargins(18, 8 if alert else 4, 14, 8 if alert else 4)
        self._mark.setFixedHeight(30 if alert else 14)
        self.update()

    def paintEvent(self, event) -> None:  # noqa: N802
        """바탕·테두리·왼쪽 막대와 삼각형·점을 그린다."""
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        rect = QRectF(self.rect()).adjusted(1, 1, -1, -1)

        if self.state == "alert":
            fail = QColor(theme.FAIL)
            face = QColor(fail)
            face.setAlpha(46 if theme.name == "dark" else 26)
            edge = QColor(fail)
            if self._dim_border:
                edge.setAlpha(60)
            painter.setPen(QPen(edge, 2))
            painter.setBrush(face)
            painter.drawRoundedRect(rect, 10, 10)
            # 왼쪽 막대
            painter.setPen(Qt.PenStyle.NoPen)
            painter.setBrush(fail)
            painter.drawRoundedRect(QRectF(rect.left(), rect.top(), 6, rect.height()), 3, 3)
            # 경고 삼각형과 느낌표
            mark = QRectF(self._mark.geometry())
            side = min(mark.width(), mark.height(), 28.0)
            center = mark.center()
            top = QPointF(center.x(), center.y() - side / 2)
            painter.drawPolygon(QPolygonF([top, QPointF(center.x() + side / 2, center.y() + side / 2),
                                           QPointF(center.x() - side / 2, center.y() + side / 2)]))
            painter.setPen(QPen(QColor("#FFFFFF"), 2.6, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
            painter.drawLine(QPointF(center.x(), center.y() - side * 0.12), QPointF(center.x(), center.y() + side * 0.2))
            painter.drawPoint(QPointF(center.x(), center.y() + side * 0.36))
        else:
            painter.setPen(QPen(QColor(theme.LINE), 1))
            painter.setBrush(QColor(theme.SURFACE_2))
            painter.drawRoundedRect(rect, 8, 8)
            mark = QRectF(self._mark.geometry())
            painter.setPen(Qt.PenStyle.NoPen)
            painter.setBrush(QColor(theme.OK if self.state == "none" else theme.IDLE))
            painter.drawEllipse(mark.center(), 5, 5)
        painter.end()


class TaskListView(QWidget):
    """작업 목록: 위 「진행 중」(끝나지 않은 작업), 아래 「끝난 작업 (최근 순)」. 내용이 바뀔 때만 줄을 다시 만든다."""

    def __init__(self) -> None:
        super().__init__()
        self._column = QVBoxLayout(self)
        self._column.setContentsMargins(0, 0, 4, 0)
        self._column.setSpacing(4)
        self.open_title = label("진행 중", "Caption")
        self.done_title = label("끝난 작업 (최근 순)", "Caption")
        self.open_rows: list[QFrame] = []
        self.done_rows: list[QFrame] = []
        self._badges: list[tuple[QLabel, str]] = []
        self._shown: tuple = (None, None)
        self._open_note = label("", "Caption", wrap=True)
        self._done_note = label("", "Caption", wrap=True)
        for widget in (self.open_title, self._open_note, self.done_title, self._done_note):
            self._column.addWidget(widget)
        self._column.addStretch(1)

    def set_rows(self, open_rows: tuple | None, done_rows: tuple) -> None:
        """open_rows가 None이면 지금 작업을 모른다(물류 상태 없음). done_rows는 대시보드가 쌓은 끝난 작업."""
        if (open_rows, done_rows) == self._shown:
            return
        self._shown = (open_rows, done_rows)
        for row in (*self.open_rows, *self.done_rows):
            self._column.removeWidget(row)
            row.hide()
            row.deleteLater()
        self._badges = []

        self.open_rows = [self._make_row(item, True) for item in open_rows or ()]
        self.done_rows = [self._make_row(item, False) for item in done_rows]
        start = self._column.indexOf(self._open_note)
        for offset, row in enumerate(self.open_rows):
            self._column.insertWidget(start + 1 + offset, row)
        start = self._column.indexOf(self._done_note)
        for offset, row in enumerate(self.done_rows):
            self._column.insertWidget(start + 1 + offset, row)

        self._open_note.setText("물류 상태 없음 · 지금 작업 확인 불가" if open_rows is None else "진행 중인 작업 없음")
        self._open_note.setVisible(not self.open_rows)
        self._done_note.setText("대시보드를 켠 뒤 끝난 작업 없음")
        self._done_note.setVisible(not self.done_rows)
        lines = [item.line for item in (*(open_rows or ()), *done_rows)]
        self.setAccessibleName("작업 목록: " + ("; ".join(lines) if lines else "작업 없음"))

    def _make_row(self, item, current: bool) -> QFrame:
        """한 줄: 상태 배지 · 작업 번호 · 이름 · 출발 → 도착 · 로봇 · 걸린 시간 또는 사유."""
        row = QFrame()
        row.setObjectName("TaskRowOpen" if current else "TaskRow")
        line = QHBoxLayout(row)
        line.setContentsMargins(8 if current else 2, 4 if current else 1, 8, 4 if current else 1)
        line.setSpacing(8)
        badge = QLabel(item.badge)
        badge.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed)
        self._badges.append((badge, item.level))
        line.addWidget(badge)
        title = QLabel(f"{item.task_id}  {item.name}")
        title.setTextFormat(Qt.TextFormat.PlainText)
        title.setStyleSheet("font-weight: 700;" if current else "")
        line.addWidget(title)
        detail = label(" · ".join(part for part in (item.route, item.robot, item.detail) if part), "Caption")
        detail.setTextFormat(Qt.TextFormat.PlainText)
        line.addWidget(detail, 1)
        row.setToolTip(item.line)
        row.setAccessibleName(item.line)
        self._paint_row(row, badge, item.level)
        return row

    def _paint_row(self, row: QFrame, badge: QLabel, level: str) -> None:
        """배지 색과 진행 중 줄 바탕을 현재 테마로 칠한다."""
        badge.setStyleSheet(_badge_style(level))
        if row.objectName() == "TaskRowOpen":
            row.setStyleSheet(f"QFrame#TaskRowOpen {{ background: {theme.SURFACE_2}; border: 1px solid {theme.LINE};"
                              " border-radius: 8px; }")

    def refresh_theme(self) -> None:
        """배지·줄 바탕을 새 테마 색으로."""
        for badge, level in self._badges:
            self._paint_row(badge.parentWidget(), badge, level)


class MainWindow(QMainWindow):
    def __init__(self, link, view, demo: bool = False, store=None, agent_status=None) -> None:
        super().__init__()
        self.link, self.view, self.demo = link, view, demo
        self.agent_status = agent_status
        self._agent_subscribed = False
        self._agent_status_seq = -1
        self._agent_run_id = None
        self._agent_snapshot: dict | None = None
        self._order_routes: dict[str, OrderRoute] = {}
        self._agent_status_received_at = 0.0
        self._arm_status_available: bool | None = None
        self._agent_pending_commands: dict[str, tuple[str, float]] = {}
        self._agent_max_dirty = False
        self._agent_auto_dirty = False
        self._agent_auto_target: bool | None = None
        # 알림 띠·작업 목록(#846). 대시보드가 켜진 동안만 기억한다(GUI 스레드 전용)
        self._alert_tracker = AlertTracker()
        self._alert_items: tuple = ()
        self._alerts_known = False          # 지금 알림 목록을 아는지(물류 상태가 있는지)
        self._finished_tasks = FinishedTasks(20)
        # 로봇 고유 색(#848). 한 번 붙은 색은 대시보드가 켜진 동안 유지한다(GUI 스레드 전용)
        self._robot_colors = RobotColors()
        self._map_layout = LayoutTable(reason="배치 파일 미사용")
        self._logistics_active = agent_status is not None or demo   # 물류 관제 화면에 자료가 오는 실행인지
        self.store = None if demo else store   # 적용한 서버 주소 저장소(QSettings). 없으면 저장하지 않는다
        self.display = None
        # 3채널 표시 모델: 모의 영상(--demo) 또는 C 3채널 중계(--view relay, RelayViewReceiver)
        self.relay = not demo and getattr(view, "is_relay", False) is True
        if demo or self.relay:
            from eyetoarm.gui.display import DisplayModel
            self.display = DisplayModel(self)
        self.mode_buttons: list = []
        self.amr_camera: AmrCameraWindow | None = None   # 지도에서 로봇을 누르면 처음 만든다(창은 하나)
        self.sort_demo = self.tally = self.supplier = None
        self._sort_logged = None
        self._fx_seen: set[str] = set()   # 결과 효과를 이미 보인 request_id(한 번만 보인다)
        # TCP 1.2 run-control 실제 송수신. 모의(--demo)와 함께 쓰지 않는다
        self.live_run = not demo and getattr(link, "version", None) == "1.2"
        if demo:
            from eyetoarm.gui.sort_demo import DemoProcessSupplier, DemoSortController, SortTally
            self.sort_demo = DemoSortController(self)
            # 5일차 모의 공정: 공급자는 자기 사건으로만 권위 집합을 만들고, 집계는 조작 상태와 따로 둔다
            self.supplier = DemoProcessSupplier()
            self.tally = SortTally(self.supplier.scope)
        self._cycle_timer = QTimer(self, interval=250)   # 모의 1주기 사건 공급. 실제 도착 근거가 아니다
        self._cycle_timer.timeout.connect(self._cycle_step)
        # 송수신 카드 꼬리표. 모의 모드에서는 「실제」라고 적지 않는다
        self._live_tag = "모의 · 실제 아님" if demo else "실제 송수신"
        self.setWindowTitle("Eye To Arms · D 운영 GUI (모의 분류)" if demo else
                            "Eye To Arms · D 운영 GUI (TCP 1.2 실행 제어)" if self.live_run else
                            "Eye To Arms · D 운영 GUI (TCP 1.1)")
        self.resize(1440, 960)
        self.setMinimumSize(1180, 760)

        root = QWidget(objectName="Root")
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)

        # ── 맨 위: 화면 선택 띠(상표 · 탭 · 출처 · 테마 · 모션 줄이기) ─────
        self.nav = NavRail(PAGES)
        self.source = label("", "Tag")
        self.reduce = QCheckBox("모션 줄이기")
        self.reduce.setChecked(motion.is_reduced())
        self.reduce.toggled.connect(motion.set_reduced)
        # 테마 선택(다크·라이트). 고르면 즉시 바뀌고 다음 실행 때도 유지된다
        theme_row = QHBoxLayout()
        theme_row.setSpacing(6)
        self.theme_buttons: dict[str, QWidget] = {}
        for key, text in theme.THEME_LABELS.items():
            button = pill(text, "small", f"{text} 테마로 바꿉니다. 영상 표시면은 항상 어둡습니다.", checkable=True)
            button.setAutoExclusive(True)
            button.setChecked(key == theme.name)
            button.clicked.connect(lambda _checked, k=key: self.set_theme(k))
            self.theme_buttons[key] = button
            theme_row.addWidget(button)
        # 테마 전환 효과 선택(번짐 ↔ 잠식). 누를 때마다 바뀌고 다음 실행 때도 유지된다
        self.theme_wipe = ThemeWipe(root)
        self.reduce.toggled.connect(lambda reduced: self.theme_wipe.stop() if reduced else None)
        self.fx_button = pill("", "small", "테마를 바꿀 때의 전환 효과를 고릅니다(번짐 → 잠식 → 타일).")
        styles = list(ThemeWipe.STYLES)
        self.fx_button.clicked.connect(
            lambda: self.set_theme_fx(styles[(styles.index(self.theme_wipe.style) + 1) % len(styles)]))
        theme_row.addWidget(self.fx_button)
        self.set_theme_fx("ink", save=False)
        self.nav.footer.addWidget(self.source, 0, Qt.AlignmentFlag.AlignVCenter)
        self.nav.footer.addLayout(theme_row)
        self.nav.footer.addWidget(self.reduce)
        outer.addWidget(self.nav)

        # ── 아래: 제목줄 · 상태띠 · 화면 ───────────────────────────────
        right = QVBoxLayout()
        right.setContentsMargins(20, 10, 20, 14)
        right.setSpacing(10)
        outer.addLayout(right, 1)
        right.addLayout(self._build_header())
        right.addWidget(self.request_note)
        self.request_note.setVisible(not demo)
        # 다음 조작 안내: C 스냅샷의 allowed 로 지금 눌러야 할 버튼을 적고, 그 버튼 테두리에 네온을 돌린다(TCP 1.2)
        self.next_note = label("", "Caption", wrap=True)
        self.next_note.setAccessibleName("다음 조작 안내")
        self.next_note.setMinimumWidth(0)
        right.addWidget(self.next_note)
        self.next_note.setVisible(self.live_run)
        # 알림 띠(#846): 물류 관제 화면에서는 늘 보이고, 다른 화면에서는 알림이 있을 때만 보인다
        self.alert_banner = AlertBanner()
        self.alert_banner.hide()
        right.addWidget(self.alert_banner)
        right.addLayout(self._build_status_strip())

        self.traffic_full = TrafficTable()      # 평가·기록 화면의 전체 기록
        self.traffic_recent = TrafficTable()    # 운영 대시보드의 최근 기록(같은 내용을 함께 받는다)
        self.stage = DisplayStage(demo=demo)    # 메인 디스플레이. 창에 하나만 있고 화면 사이를 옮겨 다닌다
        self.pages = QStackedWidget()
        self.page_zoom = PageZoom(self.pages)   # 화면 전환 모션(떠나는 화면의 그림이 줌되며 옅어진다)
        self.key_hint = KeyHint(root)           # 단축키 표시(Ctrl+1~4)
        self._page_cards: list[list[QWidget]] = []
        for build in (self._build_setup_page, self._build_operate_page, self._build_logistics_page, self._build_record_page):
            page, cards = build()
            self.pages.addWidget(page)
            self._page_cards.append(cards)
        right.addWidget(self.pages, 1)

        # ── 연결과 화면을 잇는다 ───────────────────────────────────────
        self.nav.selected.connect(self._show_page)
        self.nav.shortcut_used.connect(lambda index: self.key_hint.flash(f"Ctrl+{index + 1}  ·  {PAGES[index]}"))
        self.link.traffic.connect(self.traffic_full.add_entry)
        self.link.traffic.connect(self.traffic_recent.add_entry)
        self.link.status_received.connect(self._on_status)
        if hasattr(self.link, "arm_status_received"):
            self.link.arm_status_received.connect(self._on_arm_status)
        if hasattr(self.link, "command_changed"):
            self.link.command_changed.connect(self._on_command)
            self.link.log_error.connect(self._on_log_error)
        self._csv_file = None
        self._export_timer = QTimer(self, interval=0)
        self._export_timer.timeout.connect(self._export_chunk)
        self.view.frame_received.connect(self._on_frame)
        if self.display is not None:
            self.view.display_session.connect(self.display.begin_session)
            self.view.display_frame.connect(self._on_display_frame)
            if hasattr(self.view, "display_result"):   # C 중계는 center 프레임에 실린 B 결과만 보낸다. 결과를 지어내지 않는다
                self.view.display_result.connect(self._on_display_result)
            self.display.changed.connect(self._update_display)
            self.view.state_changed.connect(lambda state: self.display.set_connected(state == "connected"))
        if self.sort_demo is not None:
            self.sort_demo.changed.connect(self._update_sort_controls)
            self.link.state_changed.connect(self._on_demo_connection)
        if not demo:
            # 실제 모드에서는 연결되면 네 버튼을 누를 수 있다. 1.1 은 미전송 사유만 보이고, 1.2 는 계약 검사를 통과할 때만 보낸다
            self.estop_button.clicked.connect(self._request_e_stop)
            self.request_note.setText(REQUEST_IDLE_12 if self.live_run else REQUEST_IDLE_11)
        if self.live_run:
            self.link.run_changed.connect(self._update_live_sort)
            self.link.state_changed.connect(self._update_live_sort)
        self._status: dict | None = None
        self._frame_size = ""

        self._refresh = QTimer(self, interval=250)   # 경과 시간·노후 판정을 다시 그린다. 통신은 하지 않는다
        self._refresh.timeout.connect(self._update_status)
        self._refresh.start()
        self._agent_command_timer = QTimer(self, interval=250)
        self._agent_command_timer.timeout.connect(self._expire_agent_commands)
        self._agent_command_timer.start()

        self._show_page(1, animate=False)
        self._update_status()
        self.link.start()
        self.view.start()
        if self.agent_status is not None:
            self.agent_status.transport_changed.connect(
                self._show_agent_transport, Qt.ConnectionType.QueuedConnection)
            self.agent_status.status_received.connect(
                self._show_agent_status, Qt.ConnectionType.QueuedConnection)
            self.agent_status.order_route_received.connect(
                self._show_order_route, Qt.ConnectionType.QueuedConnection)
            self.agent_status.command_reply_received.connect(
                self._show_agent_command_reply, Qt.ConnectionType.QueuedConnection)
            self.agent_status.start()

    # ══ 제목줄: 화면 이름 + 분류 조작 버튼 ══════════════════════════════════

    def _build_header(self) -> QHBoxLayout:
        row = QHBoxLayout()
        row.setSpacing(8)
        self.title = label("", "PageTitle")
        row.addWidget(self.title)
        row.addStretch(1)
        # 분류·E-STOP 버튼 누름 결과(송신/미전송 사유). 누를 수 있다는 것은 준비·정지·비상정지 확인이 아니다
        self.request_note = label("", "Caption", wrap=True)   # 제목줄 아래 별도 줄(작은 창에서 버튼을 밀지 않게)
        self.request_note.setAccessibleName("분류·E-STOP 요청 결과")
        self.request_note.setMinimumWidth(0)
        # TCP 1.2 분류 시작·정지·복구 요청
        self.start_button = pill("START 시작", "primary", NOT_APPROVED + " " + START_HINT)
        self.start_button.setAccessibleDescription(START_HINT)
        # 「STOP 정지」 = 기존 분류 STOP 요청 그대로. 부품 해제·정지 완료를 뜻하지 않는다(정지 확인은 C 상태로만)
        self.stop_button = pill("STOP 정지", "stop", NOT_APPROVED + " " + STOP_HINT + " 수동 이동 취소(CANCEL)와 다릅니다.")
        self.stop_button.setAccessibleDescription(STOP_HINT)
        # E-STOP 자리만 둔다. 저장소에 C 안전(비상정지) 인터페이스가 없어 실제·모의 모두 항상 비활성이며 어떤 신호도 보내지 않는다
        self.estop_button = pill("E-STOP", "stop", "E-STOP 사용 불가 · C 안전 연동 없음(로봇+컨베이어 비상정지 인터페이스 미정의). "
                                 "이 버튼은 아무것도 보내지 않으며 STOP 정지(STOP)으로 대신하지 않습니다.")
        self.estop_button.setAccessibleDescription("사용 불가: C 안전 연동 없음. 로봇·컨베이어에 아무것도 보내지 않습니다.")
        self.recover_button = pill("RECOVER 복구", "", NOT_APPROVED)
        for action, button in (("START", self.start_button), ("STOP", self.stop_button), ("RECOVER", self.recover_button)):
            button.clicked.connect(lambda _checked=False, command=action: self._request_sort(command))
        # [C 연동 · TCP 1.1] 현재 명령 ID의 취소 요청. 정지 확인과 구분한다.
        self.cancel_button = pill("CANCEL 취소 · 미구현", "", "현재 ID로 취소 요청. 전송만으로 정지 완료가 되지 않습니다.")
        self.cancel_button.clicked.connect(lambda: self.link.cancel() if hasattr(self.link, "cancel") else None)
        for button in (self.start_button, self.stop_button, self.estop_button, self.recover_button, self.cancel_button):
            button.setEnabled(False)   # 비활성 사유는 툴팁과 「조작·설정」의 명령 계약 표에 있다. E-STOP 은 다시 켜지 않는다
            row.addWidget(button)
        return row

    # ══ 상태띠: 항목마다 따로 표시한다(연결됨 ≠ 준비됨 ≠ 분류 중) ═══════════

    def _build_status_strip(self) -> QHBoxLayout:
        row = QHBoxLayout()
        row.setSpacing(8)
        self.chip_tcp = StatusChip("명령 TCP")        # [C] 47090 연결
        self.chip_view = StatusChip("표시 연결")      # [D 임시] Gazebo 창 캡처 또는 카메라 중계
        self.chip_status = StatusChip("유효 STATUS")  # [C] 검사를 통과한 최근 준비 응답
        self.chip_ready = StatusChip("로봇 준비")     # [C] robot_ready · not_ready_reasons
        self.chip_sort = StatusChip("분류 상태")      # [C 예정] 부록 A 미승인
        self.chip_age = StatusChip("마지막 수신")     # 이 PC 시계 기준 경과
        for chip in (self.chip_tcp, self.chip_view, self.chip_status, self.chip_ready, self.chip_sort, self.chip_age):
            row.addWidget(chip)
        self.chip_sort.set_state("idle", "— 계약 미승인")
        return row

    # ══ 화면 1: 조작·설정 ═══════════════════════════════════════════════════

    def _build_setup_page(self) -> tuple[QWidget, list[QWidget]]:
        page = QWidget()
        grid = QGridLayout(page)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setSpacing(10)

        self.setup_display_slot = QVBoxLayout()   # 이 화면이 보일 때 메인 디스플레이가 여기로 온다
        display_card = Card("영상", "모의 · 실제 아님" if self.demo else "C 3채널 중계 시제품" if self.relay else "D 임시 경로")
        display_card.body.addLayout(self.setup_display_slot, 1)
        channel = QHBoxLayout()
        channel.addWidget(label("링크 채널", "Caption"))
        self._add_mode_buttons(channel)
        channel.addStretch(1)
        display_card.body.addLayout(channel)
        grid.addWidget(display_card, 0, 0, 2, 2)

        link_card = Card("연결", "입력 주소 적용·로컬 저장")
        self.link_value, *_rest, source_value = self._rows(link_card, [
            ("명령 TCP (C 서버)", f"{self.link.host}:{self.link.port}"),
            ("준비 조회 주기", f"{self.link.config['readiness_poll_ms']} ms"),
            ("STATUS 유효 한도", f"{self.link.config['status_watchdog_ms']} ms"),
            ("재접속 간격", f"{self.link.config['reconnect_ms']} ms"),
            ("Gazebo 화면 원본", self.view.title),
        ])
        # 긴 중계 주소(제목)가 카드를 넓히지 않게 줄임표로 맞춘다. 전체 문장은 툴팁에 둔다(_fit_line)
        self.view_value = self._elidable(source_value, self.view.title)
        self._fit_labels = [self.view_value]
        self._build_endpoint_inputs(link_card)
        link_card.body.addStretch(1)
        grid.addWidget(link_card, 0, 2)

        command_card = Card("모의 분류 조작" if self.demo else "명령 계약 상태", "실제 전송 없음" if self.demo else "D ↔ C")
        if self.live_run:
            rows = [
                ("GET_STATUS (준비 조회)", "TCP 1.2 · 실행 상태 포함"),
                ("MOVE · CANCEL", "1.2 모드에서 비활성"),
                ("START · STOP 정지(STOP) · RECOVER", "TCP 1.2 · 로봇+컨베이어"),
                ("E-STOP (응용 요청)", "미지원 · C 알림 없음"),
                ("링크 채널 선택", "누를 때 영상 연결로 요청 · 임시 형식 · 프레임 도착으로 확인" if self.relay else "부록 B 미승인 · 미전송"),
            ]
            values = self._rows(command_card, rows)
            for value, (_name, text) in zip(values, rows):
                self._fit_labels.append(self._elidable(value, text))
            self.estop_value = values[3]   # E-STOP 지원 여부·현재 결과(C 보고)
            self.sort_detail = label("C 실행 상태 미확인", "Caption", wrap=True)
            self.sort_confirm = QCheckBox("복구 조건을 확인했습니다 (RECOVER 확정)")
            self.sort_confirm.setToolTip("체크한 뒤 RECOVER 를 누를 때만 user_confirmed=true 로 보냅니다. 보낸 뒤 해제됩니다.")
            self.sort_confirm.toggled.connect(self._update_live_sort)
            command_card.body.addWidget(self.sort_detail)
            command_card.body.addWidget(self.sort_confirm)
            command_card.body.addWidget(label("부록 A.6 후보이며 C 승인 전입니다. 실행 상태는 C 스냅샷으로만 표시합니다.", "Caption", wrap=True))
        elif not self.demo:
            rows = [
                ("GET_STATUS (준비 조회)", "사용 중 · TCP 1.1"),
                ("MOVE · CANCEL", "미구현"),
                ("START · STOP · RECOVER", "미전송 · TCP 1.2 필요"),
                ("E-STOP", "미전송 · TCP 1.2 필요"),
                ("링크 채널 선택", "누를 때 영상 연결로 요청 · 임시 형식 · 프레임 도착으로 확인" if self.relay else "부록 B 미승인 · 미전송"),
            ]
            for value, (_name, text) in zip(self._rows(command_card, rows), rows):
                self._fit_labels.append(self._elidable(value, text))   # 1180 폭에서도 칸을 넓히지 않게
        grid.addWidget(command_card, 1, 2)
        if self.demo:
            self.sort_detail = label("모의 분류 상태 대기", "Caption", wrap=True)
            self.sort_confirm = QCheckBox("모의 복구 조건을 확인했습니다")
            self.sort_confirm.toggled.connect(self._update_sort_controls)
            command_card.body.addWidget(self.sort_detail)
            command_card.body.addWidget(self.sort_confirm)
            self.sort_fault_button = pill("모의 보유 상태 불명", tooltip="실제 장치에 영향 없이 복구 잠금 상태를 재현합니다.")
            self.sort_fault_button.clicked.connect(self._inject_demo_recovery)
            self.sort_connection_button = pill("모의 연결 끊기", tooltip="실제 TCP 연결이 없는 내부 대역의 연결 상태를 바꿉니다.")
            self.sort_connection_button.clicked.connect(lambda: self.link.set_connected(self.link.state != "connected"))
            self.sort_cycle_button = pill("모의 1주기", tooltip="모의 RUNNING에서 볼트 A·볼트 B·너트 정상 단계·도착 사건을 내부에서만 재현합니다. 실제 전송 없음.")
            self.sort_cycle_button.clicked.connect(self._start_cycle)
            scenarios = QVBoxLayout()
            scenarios.addWidget(self.sort_fault_button)
            scenarios.addWidget(self.sort_connection_button)
            scenarios.addWidget(self.sort_cycle_button)
            command_card.body.addLayout(scenarios)
            self.process_detail = label("모의 공정 대기", "Caption", wrap=True)   # 인식·로봇·벨트·그리퍼·보유·실패
            command_card.body.addWidget(self.process_detail)
            command_card.body.addWidget(label("실제 모드 분류 명령은 부록 A 승인 대기입니다.", "Caption", wrap=True))
        command_card.body.addStretch(1)

        input_card = Card("입력·보정", "D 모의" if self.demo else "A·B 결과 미수신")
        self.input_values = self._rows(input_card, [("소스 · 모드", NO_VALUE), ("보정", NO_VALUE), ("상태 · 사유", NO_VALUE)])
        input_card.body.addWidget(label("D 내부 모의 값입니다. 실제 A·B 측정값이 아닙니다." if self.demo else "B 값은 C 중계 center 영상에 실려 옵니다(시제품). 그 프레임과 일치할 때만 보이고 그 외에는 비워 둡니다.", "Caption", wrap=True))
        input_card.body.addStretch(1)
        grid.addWidget(input_card, 2, 0)

        target_card = Card("수동 이동", "미구현")
        self.target_inputs = []
        for name, lower, upper in (("X mm", -10000, 10000), ("Y mm", -10000, 10000), ("θ °", 0, 179.999)):
            line = QHBoxLayout()
            line.addWidget(label(name, "Dim"))
            spin = QDoubleSpinBox()
            spin.setRange(lower, upper)
            spin.setDecimals(3)
            spin.setAccessibleName(name)
            spin.valueChanged.connect(self._target_edited)
            self.target_inputs.append(spin)
            line.addWidget(spin)
            target_card.body.addLayout(line)
        self.target_confirm = QCheckBox("수동 시험 목표를 확인했습니다")
        self.target_confirm.setToolTip("A/B 측정값이 아닙니다. C 작업 범위를 확인한 수동 목표만 사용하세요.")
        self.move_button = pill("MOVE 목표 전송", "primary", "새 준비 조회 통과 후 확정한 수동 목표를 보냅니다.")
        self.move_button.clicked.connect(self._execute_manual)
        self.target_confirm.toggled.connect(self._update_command_controls)
        self.command_label = label("명령 없음", "Caption", wrap=True)
        target_card.body.addWidget(self.target_confirm)
        target_card.body.addWidget(self.move_button)
        target_card.body.addWidget(self.command_label)
        self.resolve_button = pill("미확인 기록 보존·새 목표 확인", tooltip="C가 준비됨을 보고한 경우에만 이전 결과 미확인을 보존하고 새 목표를 확인할 수 있습니다. 자동 재송신하지 않습니다.")
        self.resolve_button.clicked.connect(self._resolve_unconfirmed)
        target_card.body.addWidget(self.resolve_button)
        target_card.body.addStretch(1)
        grid.addWidget(target_card, 2, 1)

        shape_card = Card("로봇 외형")
        self._rows(shape_card, [("모델명", "UR5e")])
        shape_card.body.addStretch(1)
        grid.addWidget(shape_card, 2, 2)

        grid.setColumnStretch(0, 4)   # 영상 송출이 주인공이다. 영상 쪽 두 열이 폭의 8/11 을 쓴다(사용자 지정 2026-11-20)
        grid.setColumnStretch(1, 4)
        grid.setColumnStretch(2, 3)   # 오른쪽 카드(연결·조작·로봇 외형)는 좁게
        grid.setRowStretch(0, 1)   # 남는 높이는 영상과 오른쪽 두 카드가 나눠 갖는다
        grid.setRowStretch(1, 1)
        grid.setRowStretch(2, 0)   # 아래 줄(입력·보정 / 수동 명령 목표 / 로봇 외형)은 내용 높이만 쓴다
        # 최소 창(1180x760)에서는 카드 최소 높이 합이 본문보다 커서 글자·입력칸이 잘린다. 줄이지 않고 세로로 넘긴다
        scroll = QScrollArea()
        scroll.setWidget(page)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setStyleSheet("QScrollArea, QScrollArea > QWidget > QWidget { background: transparent; }")
        return scroll, [display_card, link_card, command_card, input_card, target_card, shape_card]

    # ══ 화면 2: 운영 대시보드 ═══════════════════════════════════════════════

    def _build_operate_page(self) -> tuple[QWidget, list[QWidget]]:
        page = QWidget()
        column = QVBoxLayout(page)
        column.setContentsMargins(0, 0, 0, 0)
        column.setSpacing(10)

        self.operate_display_slot = QVBoxLayout()
        holder = QWidget()
        holder_layout = QVBoxLayout(holder)
        holder_layout.setContentsMargins(0, 0, 0, 0)
        holder_layout.setSpacing(8)
        tools = QHBoxLayout()
        self.detail_button = pill("측정·보정 상세", checkable=True, tooltip="탑뷰 화면 위에 상세 팝업을 펼칩니다.")
        self.detail_button.toggled.connect(self.stage.popup.toggle)
        # 팝업이 열려 있을 때만 켠다. 닫혀 있으면 Escape 는 입력칸 등 다른 위젯이 그대로 받는다
        self.close_popup_shortcut = QShortcut(QKeySequence(Qt.Key.Key_Escape), self)
        self.close_popup_shortcut.setEnabled(False)
        self.close_popup_shortcut.activated.connect(self._close_detail_popup)
        self.detail_button.toggled.connect(self.close_popup_shortcut.setEnabled)
        tools.addWidget(self.detail_button)
        if self.relay:   # 링크가 큰 칸이든 보조 칸이든 운영 화면에서도 표시 종류를 고른다
            tools.addWidget(label("링크 표시", "Caption"))
            self._add_mode_buttons(tools)
        view_caption = label(f"탑뷰 원본: {self.view.title}. 검출 주석이 없는 화면입니다.", "Caption")
        self._fit_labels.append(self._elidable(view_caption, view_caption.text()))
        tools.addWidget(view_caption, 1)
        tools.addStretch(1)
        holder_layout.addLayout(tools)
        holder_layout.addLayout(self.operate_display_slot, 1)
        column.addWidget(holder, 1)

        cards = QHBoxLayout()
        cards.setSpacing(10)

        measure_card = Card("현재 측정", "D 모의" if self.demo else "미구현")
        self.measure_values = self._rows(measure_card, [("(u, v) px", NO_VALUE), ("(X, Y) mm", NO_VALUE), ("θ °", NO_VALUE)])
        measure_card.body.addStretch(1)

        stage_card = Card("공정 단계", "모의 · 실제 아님" if self.demo else "C 단계 대기")
        self.stage_tag = stage_card.findChild(QLabel, "Tag")
        stage_card.body.setSpacing(8)
        self.bolt_caption = label("볼트 · 단계 미확인", "Caption")
        self.bolt_caption.setMinimumWidth(40)   # 긴 부품 ID가 카드를 넓히지 않게. 말줄임은 _fit_line
        stage_card.body.addWidget(self.bolt_caption)
        self.bolt_stages = StageStrip(["집기", "운반", "도착"])
        self.bolt_stages.setToolTip("종류별 가장 최근 부품 하나의 단계입니다. 각 단계는 C가 확인한 사건이 있을 때만 강조하며 순서를 강제하지 않습니다.\n"
                                    "도착은 상자 도착 결과로 표시합니다.\n"
                                    "정상 집기에서 벨트를 멈추는 뜻이 아닙니다.")
        stage_card.body.addWidget(self.bolt_stages)
        self.nut_caption = label("너트 · 단계 미확인", "Caption")
        self.nut_caption.setMinimumWidth(40)
        stage_card.body.addWidget(self.nut_caption)
        self.nut_stages = StageStrip(["통과", "도착"])
        self.nut_stages.setToolTip("도착은 E AgentStatus의 현재 너트 상자 count가 0보다 클 때만 표시합니다. 통과 이벤트는 제공되지 않아 강조하지 않습니다.")
        stage_card.body.addWidget(self.nut_stages)
        # 전체 분류 상태(상단 「분류 상태」)·부품별 진행(이 카드)·수동 MOVE(TCP 1.1)는 서로 다른 근거다
        self.stage_scope = label("모의 · 동기화 전" if self.demo else "C 팔 진행 대기 · 너트 도착은 E 수량 기준", "Caption", wrap=True)
        self.stage_scope.setToolTip("부품별 진행의 출처·범위·세대·사건 경계. 전체 분류 상태는 상단 「분류 상태」, 수동 MOVE는 TCP 1.1 STATUS로 따로 봅니다.")
        stage_card.body.addWidget(self.stage_scope)
        self.stage_note = label("모의 사건으로 확인된 단계만 강조합니다." if self.demo
                                else "C가 확인한 단계만 강조합니다. 지금은 전부 미확인입니다.", "Caption", wrap=True)
        stage_card.body.addWidget(self.stage_note)
        self.arm_zone_note = label("분류 팔 진행 정보 없음", "Caption", wrap=True)
        self.arm_zone_note.setAccessibleName("분류 팔 및 교대 구역 상태")
        stage_card.body.addWidget(self.arm_zone_note)
        stage_card.body.addStretch(1)

        count_card = Card("수량", "모의 · 미확인" if self.demo else "미구현")
        self.count_tag = count_card.findChild(QLabel, "Tag")
        self.count_values = dict(zip(("BOLT_A", "BOLT_B", "NUT", "QUARANTINE", "EXCEPTION"), self._rows(count_card, [
            ("볼트 A 현재 파레트", NO_VALUE), ("볼트 B 현재 파레트", NO_VALUE), ("너트 현재 파레트", NO_VALUE), ("격리", NO_VALUE),
            ("오분류 / 미판정", NO_VALUE)])))
        self.count_values["EXCEPTION"].setToolTip("예외 도착: 오분류(WRONG_BIN) / 미판정(UNRESOLVED). 정상 상자 수량에는 포함하지 않습니다.")
        self.count_note = label("현재 파레트 개수 / 상한 · 전체 등록 상자 합은 도구 설명", "Caption", wrap=True)
        self.count_note.setToolTip("화면 수량은 현재 사용 중인 파레트 개수 / 상한입니다. 각 수량의 도구 설명에는 AgentStatus에 등록된 해당 종류 전체 상자의 합계를 표시합니다. 격리·오분류·미판정 집계 필드는 현재 상태 메시지에 없습니다.")
        count_card.body.addWidget(self.count_note)
        count_card.body.addStretch(1)

        recent_card = Card("최근 TX/RX", self._live_tag)
        recent_card.body.addWidget(self.traffic_recent, 1)

        for card, stretch in ((measure_card, 2), (stage_card, 4), (count_card, 2), (recent_card, 5)):
            card.setFixedHeight(232)   # 단계 ID·실패 줄과 수량 5줄이 최소 창에서도 잘리지 않는 높이
            cards.addWidget(card, stretch)
        column.addLayout(cards)
        scroll = QScrollArea()
        scroll.setWidget(page)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setStyleSheet("QScrollArea, QScrollArea > QWidget > QWidget { background: transparent; }")
        return scroll, [holder, measure_card, stage_card, count_card, recent_card]

    # ══ 화면 3: 물류 관제 ═══════════════════════════════════════════════════

    def _build_logistics_page(self) -> tuple[QWidget, list[QWidget]]:
        """물류 관제 화면과 모의 모드의 AgentStatus 장면 선택을 구성한다."""
        page = QWidget()
        column = QVBoxLayout(page)
        column.setContentsMargins(0, 0, 0, 0)
        column.setSpacing(10)

        mqtt_enabled = self.agent_status is not None
        local_demo = self.demo and not mqtt_enabled
        if local_demo:
            scene_row = QHBoxLayout()
            scene_label = label("모의 장면", "Caption")
            self.logistics_scene = QComboBox()
            scene_label.setBuddy(self.logistics_scene)
            self.logistics_scene.setAccessibleName("물류 관제 모의 장면")
            for name, filename in SCENES:
                self.logistics_scene.addItem(name, filename)
            scene_row.addWidget(scene_label)
            scene_row.addWidget(self.logistics_scene)
            scene_row.addStretch(1)
            column.addLayout(scene_row)

        data_tag = "MQTT" if mqtt_enabled else "모의" if local_demo else "연동 전"
        run_card = Card("물류 작업 상태", data_tag)
        self.logistics_run_value = LevelValue("—")
        self.logistics_run_value.setAccessibleName("물류 작업 상태 값")
        run_card.body.addWidget(self.logistics_run_value)
        # 상태별 한 줄 안내(#846): 운영 중이면 자동 복구·상태 순번, 멈춤·정지 중이면 실제 동작, 끊기면 지난 시간
        self.logistics_run_hint = label("", "Caption", wrap=True)
        self.logistics_run_hint.setAccessibleName("물류 작업 상태 안내")
        self.logistics_run_hint.hide()
        run_card.body.addWidget(self.logistics_run_hint)
        self.logistics_status_note = label("작업 상태 데이터 연결 후 표시됩니다.", "Caption", wrap=True)
        run_card.body.addWidget(self.logistics_status_note)
        run_card.body.addStretch(1)

        # 로봇 칸(#844 칩). 서버 연결 글은 칸 머리 오른쪽 작은 글과 툴팁으로 옮긴다(#846).
        # 오른쪽 열로 옮기며 칸이 좁아지므로(#853) 한 줄로 두고 넘치면 끝을 줄인다(전체 글은 툴팁)
        connection_card = Card("로봇", data_tag)
        self.logistics_connection_value = LinesLabel(
            "브로커 접속 중" if mqtt_enabled else "미연결" if local_demo else "연동 전", lines=1,
            align=Qt.AlignmentFlag.AlignRight)
        self.logistics_connection_value.setAccessibleName("E 서버 연결 상태")
        self.logistics_connection_value.setTextFormat(Qt.TextFormat.PlainText)
        head = connection_card.body.itemAt(0).layout()
        head.insertWidget(head.count() - 1, self.logistics_connection_value, 1, Qt.AlignmentFlag.AlignVCenter)
        self.logistics_robot_status = label("이동 로봇 상태 수신 대기", "Caption", wrap=True)
        self.logistics_robot_status.setAccessibleName("이동 로봇 상태")
        connection_card.body.addWidget(self.logistics_robot_status)
        # 로봇별 세 줄 칩(#844). 로봇이 있으면 칩을 보이고 위 글은 숨긴다. 없거나 대기 중이면 위 글만 보인다
        self.logistics_robot_chips = RobotChipRow()
        self.logistics_robot_chips.setAccessibleName("이동 로봇 칩")
        self.logistics_robot_chips.hide()
        connection_card.body.addWidget(self.logistics_robot_chips)
        if local_demo:
            connection_card.body.addWidget(label("로컬 JSON 예제 사용", "Caption"))
        connection_card.body.addStretch(1)
        self._set_connection_text(self.logistics_connection_value.text())

        # 창고 지도(왼쪽 열 전체 높이, #853). 지도 칸은 스크롤하지 않는다
        map_card = Card("창고 지도", "모의 경로" if local_demo else "후보 지도")
        map_path = _configured_map_path()
        self.logistics_map: StaticMap | None = None
        if local_demo:
            from eyetoarm.gui.route_demo import RouteDemo
            map_card.body.addWidget(RouteDemo(map_path), 1)
        else:
            self.logistics_map = StaticMap(map_path)
            self.logistics_map.robot_clicked.connect(self._open_amr_camera)   # 로봇을 누르면 그 로봇 카메라 창
            map_card.body.addWidget(self.logistics_map, 1)
            if mqtt_enabled:
                # 자리 좌표(#847). 읽지 못하면 빈 표와 사유를 지도 아래 안내에 보인다
                self._map_layout = load_layout(_configured_layout_path())
                # 안내는 늘 두 줄 높이(1줄 범례, 2줄 경로 유무·사유). 글이 바뀌어도 지도 높이가 흔들리지 않는다
                self.order_route_note = LinesLabel("주문 경로 수신 대기", lines=2)
                map_card.body.addWidget(self.order_route_note)

        # 작업 목록(#846): 진행 중 위, 끝난 작업(대시보드가 쌓은 최근 20개) 아래. 넘치면 칸 안에서 스크롤
        tasks_card = Card("작업 목록", data_tag)
        self.logistics_tasks = label("작업 정보 연결 후 목록을 표시합니다.", "Caption", wrap=True)
        tasks_card.body.addWidget(self.logistics_tasks)
        self.logistics_task_list = TaskListView()
        self.logistics_task_list.hide()
        task_scroll = QScrollArea()
        task_scroll.setWidget(self.logistics_task_list)
        task_scroll.setWidgetResizable(True)
        task_scroll.setFrameShape(QFrame.Shape.NoFrame)
        task_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        task_scroll.setStyleSheet("QScrollArea, QScrollArea > QWidget > QWidget { background: transparent; }")
        task_scroll.setMinimumHeight(150)
        self.logistics_task_scroll = task_scroll
        task_scroll.hide()
        tasks_card.body.addWidget(task_scroll, 1)
        tasks_card.body.addStretch(1)

        bins_card = Card("적재함 현황", data_tag)
        self.logistics_bin_caption = label("자리 · 상태 · 운반 로봇 · 현재 개수 / 상한", "Caption", wrap=True)
        bins_card.body.addWidget(self.logistics_bin_caption)
        self.logistics_bin_count = label("— / —", "Caption", wrap=True)
        self.logistics_bin_count.setAccessibleName("현재 적재량과 최대 적재량")
        bins_card.body.addWidget(self.logistics_bin_count)
        # 파레트별 칸(#845). 파레트가 있으면 칸과 범례를 보이고 위 글 두 개는 숨긴다
        self.logistics_pallets = PalletPanelList()
        self.logistics_pallets.setAccessibleName("파레트별 적재함")
        self.logistics_pallets.hide()
        bins_card.body.addWidget(self.logistics_pallets)
        bins_card.body.addStretch(1)

        # 알림은 아래 칸 대신 헤더 아래 알림 띠(#846, self.alert_banner)에 보인다

        extra_cards = []
        controls_card = None
        if mqtt_enabled:
            controls_card = self._build_agent_controls_card()
            extra_cards.append(controls_card)
            self._refresh_agent_controls()

        # 배치(#853): 왼쪽 열 = 지도(위에서 아래 끝까지), 오른쪽 열 = 상태·로봇 줄 → 작업 목록 → 적재함 → 명령.
        # 오른쪽 열은 높이가 모자라면 그 열만 세로로 스크롤한다. 남는 높이는 작업 목록·적재함이 나눠 가진다
        top_row = QHBoxLayout()
        top_row.setSpacing(10)
        top_row.addWidget(run_card, 2)
        top_row.addWidget(connection_card, 3)

        right = QWidget()
        right.setObjectName("LogisticsRightColumn")
        right_column = QVBoxLayout(right)
        right_column.setContentsMargins(0, 0, 0, 0)
        right_column.setSpacing(10)
        right_column.addLayout(top_row, 0)
        right_column.addWidget(tasks_card, 1)
        right_column.addWidget(bins_card, 1)
        if controls_card is not None:
            right_column.addWidget(controls_card, 0)
        self.logistics_right_scroll = VerticalScroll(right)

        content = QHBoxLayout()
        content.setSpacing(10)
        content.addWidget(map_card, 3)
        content.addWidget(self.logistics_right_scroll, 2)
        column.addLayout(content, 1)

        for value in (self.logistics_run_value, self.logistics_status_note, self.logistics_robot_status,
                      self.logistics_tasks,
                      self.logistics_bin_count):
            value.setTextFormat(Qt.TextFormat.PlainText)
        if local_demo:
            self.logistics_scene.currentIndexChanged.connect(self._show_logistics_example)
            self._show_logistics_example()

        scroll = QScrollArea()
        scroll.setWidget(page)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setStyleSheet("QScrollArea, QScrollArea > QWidget > QWidget { background: transparent; }")
        return scroll, [run_card, connection_card, map_card, tasks_card, bins_card, *extra_cards]

    def _build_agent_controls_card(self) -> Card:
        """중앙 에이전트 명령 칸. 오른쪽 열에 맞게 묶음을 위아래로 둔다(#853):
        작업(고르기·재시도·취소, 너트 상자 비움 확인) → 운영(시작·일시정지·재개·정지) → 설정 → 명령 결과 안내.
        묶음 이름은 각 묶음 첫 줄 왼쪽에 둔다."""
        controls_card = Card("중앙 에이전트 명령", "MQTT")
        # 묶음 이름은 왼쪽 열, 단추 줄은 오른쪽 열. 이름을 따로 한 줄씩 두지 않아 오른쪽 열 높이를 아낀다
        groups = QGridLayout()
        groups.setHorizontalSpacing(12)
        groups.setColumnStretch(1, 1)

        def add_group_row(row: int, title: str, line: QHBoxLayout) -> None:
            """묶음 이름(첫 줄에만)과 단추 줄 하나를 표에 넣는다."""
            if title:
                groups.addWidget(label(title, "Caption"), row, 0, Qt.AlignmentFlag.AlignVCenter)
            groups.addLayout(line, row, 1)

        # 작업: 고른 작업(상태·사유 표시) 재시도·취소, 너트 상자 비움 확인
        task_row = QHBoxLayout()
        self.agent_task_selector = QComboBox()
        self.agent_task_selector.setAccessibleName("재시도·취소할 작업")
        self.agent_task_selector.setMinimumWidth(180)
        self.agent_retry_button = QPushButton("작업 재시도")
        self.agent_cancel_button = QPushButton("작업 취소")
        self.agent_retry_button.clicked.connect(
            lambda: self._send_selected_task_command("RETRY"))
        self.agent_cancel_button.clicked.connect(
            lambda: self._send_selected_task_command("CANCEL"))
        task_row.addWidget(self.agent_task_selector, 1)
        task_row.addWidget(self.agent_retry_button)
        task_row.addWidget(self.agent_cancel_button)
        add_group_row(0, "작업", task_row)
        nut_row = QHBoxLayout()
        self.agent_empty_nut_button = QPushButton("너트 상자 비움 확인")
        self.agent_empty_nut_button.clicked.connect(
            lambda: self._send_agent_command("EMPTY_BIN", part_class="NUT"))
        nut_row.addWidget(self.agent_empty_nut_button)
        nut_row.addStretch(1)
        add_group_row(1, "", nut_row)

        # 운영: 시작·일시정지·재개·정지. 지금 상태에서 권하는 단추는 테두리로 강조한다
        self.logistics_mode_buttons = {}
        mode_row = QHBoxLayout()
        for command, title in (("START", "시작"), ("PAUSE", "일시정지"),
                               ("RESUME", "재개"), ("STOP", "정지")):
            button = QPushButton(title)
            button.setObjectName("AgentButton")
            button.setAccessibleName(f"물류 운영 {title}")
            button.clicked.connect(lambda _checked=False, cmd=command: self._send_agent_command(cmd))
            self.logistics_mode_buttons[command] = button
            mode_row.addWidget(button)
        add_group_row(2, "운영", mode_row)

        # 설정: 자동 복구, 부품별 최대 개수
        recovery_row = QHBoxLayout()
        self.agent_auto_recovery = QCheckBox("자동 복구 허용")
        self.agent_auto_recovery.clicked.connect(
            lambda _checked: setattr(self, "_agent_auto_dirty", True))
        recovery_row.addWidget(self.agent_auto_recovery)
        self.agent_auto_recovery_button = QPushButton("자동 복구 설정 적용")
        self.agent_auto_recovery_button.clicked.connect(self._apply_auto_recovery)
        recovery_row.addWidget(self.agent_auto_recovery_button)
        recovery_row.addStretch(1)
        add_group_row(3, "설정", recovery_row)

        count_row = QHBoxLayout()
        self.agent_part_selector = QComboBox()
        self.agent_part_selector.setAccessibleName("최대 개수를 정할 부품")
        for part_class, title in (("BOLT_A", "볼트 A"), ("BOLT_B", "볼트 B"), ("NUT", "너트")):
            self.agent_part_selector.addItem(title, part_class)
        self.agent_max_count = QDoubleSpinBox()
        self.agent_max_count.setAccessibleName("상자 최대 개수")
        self.agent_max_count.setDecimals(0)
        self.agent_max_count.setRange(1, (1 << 32) - 1)
        self.agent_max_count.setValue(10)
        self.agent_max_count.valueChanged.connect(lambda _value: setattr(self, "_agent_max_dirty", True))
        self.agent_part_selector.currentIndexChanged.connect(self._select_agent_part)
        self.agent_set_max_button = QPushButton("최대 개수 설정")
        self.agent_set_max_button.clicked.connect(self._apply_max_count)
        count_row.addWidget(self.agent_part_selector)
        count_row.addWidget(self.agent_max_count)
        count_row.addWidget(self.agent_set_max_button)
        count_row.addStretch(1)
        add_group_row(4, "", count_row)
        controls_card.body.addLayout(groups)

        for button in (self.agent_auto_recovery_button, self.agent_set_max_button, self.agent_retry_button,
                       self.agent_cancel_button, self.agent_empty_nut_button):
            button.setObjectName("AgentButton")
        for field in (self.agent_task_selector, self.agent_part_selector, self.agent_max_count):
            field.setObjectName("AgentField")

        self.logistics_command_note = label(
            "상태를 수신하면 명령 조건을 확인해 사용할 수 있습니다. 명령 접수 응답은 실제 동작 완료를 뜻하지 않습니다.",
            "Caption", wrap=True)
        controls_card.body.addWidget(self.logistics_command_note)
        return controls_card

    def _show_logistics_example(self) -> None:
        filename = self.logistics_scene.currentData()
        try:
            status = load_example_status(filename)
            display = LogisticsDisplay.from_status(status)
        except (OSError, ValueError, KeyError, TypeError) as error:
            self.logistics_status_note.setText(f"{filename} 예제를 읽을 수 없습니다. {error}")
            self.logistics_status_note.show()
            self._clear_logistics_data()
            return
        self.logistics_status_note.hide()
        self._render_logistics(display, status.get("robots", []))
        self._render_run_state(status)
        self._finished_tasks = FinishedTasks(20)   # 장면마다 따로 본다(다른 장면의 끝난 작업을 섞지 않는다)
        self._render_task_list(status)
        self._render_agent_sort_counts(status)
        self._render_agent_nut_stage(status)

    def _show_agent_transport(self, subscribed: bool, message: str) -> None:
        self._agent_subscribed = subscribed
        self._order_routes.clear()
        self._agent_snapshot = None
        self._agent_status_seq = -1
        self._agent_run_id = None
        self._agent_status_received_at = 0.0
        self._set_connection_text(message)
        self.logistics_status_note.setText("새 상태 수신 대기" if subscribed else "물류 상태 미확인")
        self.logistics_status_note.show()
        self._clear_logistics_data()
        self._refresh_agent_controls()

    def _show_order_route(self, serial: str, payload: bytes) -> None:
        try:
            route = OrderRoute.from_payload(serial, payload)
        except (ValueError, TypeError, KeyError, OverflowError):
            route = None
        if route is None:
            self._order_routes.pop(serial, None)
        else:
            self._order_routes[serial] = route
        self._render_order_routes()

    def _render_order_routes(self) -> None:
        """지도 겹침 표시를 다시 그린다: 로봇별 색 주문 경로(#848)와 로봇·파레트·빈 자리(#847)."""
        if self.logistics_map is None or not hasattr(self, "order_route_note"):
            return
        status = self._agent_snapshot if self._agent_status_is_fresh() else None
        by_serial: dict[str, tuple] = {}
        if status:
            active_orders = {(task.get("robot_serial"), task.get("order_id")) for task in status["tasks"]
                             if task.get("state") in {"RUNNING", "DISPATCHED"}}
            for robot in status.get("robots", []):
                serial = robot.get("serial")
                route = self._order_routes.get(serial)
                if (route is not None and robot.get("connection") == "ONLINE"
                        and robot.get("stale") is False and robot.get("localized") is True
                        and route.map_id == robot.get("map_id") == self.logistics_map.map_id
                        and (serial, route.order_id) in active_orders and route.order_id == robot.get("order_id")
                        and route.order_update_id == robot.get("order_update_id")):
                    by_serial[serial] = route.segments
        overlay = build_overlay(status, self._map_layout, self.logistics_map.map_id, self._robot_colors)
        segments, colors = split_route_segments(by_serial, self._robot_colors)
        self.logistics_map.set_order_segments(segments, colors)
        self.logistics_map.set_robot_markers(overlay.robots)
        self.logistics_map.set_pallet_markers(overlay.pallets, overlay.empty_slots)
        self.logistics_map.set_site_markers(overlay.park_slots, overlay.chargers)

        legend = "점 색 = 로봇(칩 색과 같음) · 네모 = 파레트(색은 적재함 상태) · 진한 선 남은 경로 · 흐린 선 지난 구간"
        if any(segment[2] for segment in segments):
            legend += " · 점선 통로 대략 경로"
        # 둘째 줄: 경로 유무와 파레트 사유를 한 줄에 둔다(줄 수가 바뀌지 않게)
        second = [] if segments else ["표시할 주문 경로 없음"]
        if overlay.note:
            second.append(overlay.note)
        self.order_route_note.setText(f"{legend}\n{' · '.join(second)}")

    def _show_agent_status(self, payload: bytes, retained: bool) -> None:
        if not self._agent_subscribed:
            return
        if not payload:
            # MQTT retained-message deletion is a reset marker, not an AgentStatus.
            self._order_routes.clear()
            self._agent_status_seq = -1
            self._agent_run_id = None
            self._agent_snapshot = None
            self._agent_status_received_at = 0.0
            self.logistics_status_note.setText("새 상태 수신 대기")
            self.logistics_status_note.show()
            self._clear_logistics_data()
            self._refresh_agent_controls()
            return
        try:
            status = json.loads(payload.decode("utf-8"))
            sequence = status["status_seq"]
            if type(sequence) is not int or sequence < 0:
                raise ValueError("잘못된 status_seq")
            run_id = status.get("run_id")
            if not retained and run_id == self._agent_run_id and sequence <= self._agent_status_seq:
                return
            display = LogisticsDisplay.from_status(status)
        except (ValueError, KeyError, TypeError) as error:
            self.logistics_status_note.setText(f"잘못된 상태 메시지 · {error}")
            self.logistics_status_note.show()
            return
        if retained:
            if self._agent_status_seq == -1:
                self.logistics_status_note.setText("브로커 보관 상태 수신 · 새 상태 수신 대기")
            return
        if self._agent_status_seq != -1 and run_id != self._agent_run_id:
            self._order_routes.clear()
        self._agent_status_seq = sequence
        self._agent_run_id = run_id
        self._agent_snapshot = status
        self._agent_status_received_at = time.monotonic()
        if (self._agent_auto_dirty and self._agent_auto_target is not None
                and status.get("auto_recovery") is self._agent_auto_target):
            self._agent_auto_dirty = False
        self._set_connection_text("브로커 연결됨 · 상태 수신 이력 있음")
        self.logistics_status_note.setText(f"AgentStatus 수신 · 순번 {sequence}")
        self.logistics_status_note.show()
        self._render_logistics(display, status.get("robots", []))
        self._render_run_state(status)
        self._render_task_list(status)
        self._render_agent_sort_counts(status)
        self._render_agent_nut_stage(status)
        if self.logistics_map is not None:
            poses = map_robot_poses(status.get("robots", []), self.logistics_map.map_id)
            self.logistics_map.set_robot_poses(poses)
        self._render_order_routes()
        self._refresh_agent_controls()

    def _clear_logistics_data(self) -> None:
        for value in (self.logistics_run_value, self.logistics_tasks,
                      self.logistics_robot_status, self.logistics_bin_count):
            value.setText(NO_VALUE)
        self._render_run_state(None)
        self._render_task_list(None)
        self._render_alerts((), known=False)
        self.logistics_robot_chips.set_cards(())
        self.logistics_robot_status.show()
        self._show_pallets(())
        if not self.demo:
            for part in ("BOLT_A", "BOLT_B", "NUT"):
                self.count_values[part].setText("수량 확인 불가")
            for part in ("QUARANTINE", "EXCEPTION"):
                self.count_values[part].setText("미제공")
            self.count_tag.setText("MQTT · 수량 확인 불가")
            self._render_agent_nut_stage(None)
        if self.logistics_map is not None:
            self.logistics_map.set_robot_poses(())
        self._render_order_routes()

    def _render_logistics(self, display: LogisticsDisplay, robots=()) -> None:
        """물류 상태 글·칩·적재함·알림을 채운다. robots(상태의 robots[])로 로봇 고유 색을 붙인다(#848)."""
        self._robot_colors.assign(robot.get("serial") for robot in robots if isinstance(robot, dict))
        self.logistics_run_value.setText(display.mode)
        self.logistics_robot_status.setText("\n".join(display.robots) or "이동 로봇 상태가 없습니다.")
        # 칩이 있으면 한 줄 글은 숨긴다(글은 그대로 채워 두어 기존 쓰임을 지킨다)
        self.logistics_robot_chips.set_cards(display.robot_cards,
                                             {card.serial: self._robot_colors.index(card.serial)
                                              for card in display.robot_cards})
        self.logistics_robot_status.setVisible(not display.robot_cards)
        self.logistics_tasks.setText("\n".join(display.tasks) or "표시할 작업이 없습니다.")
        self.logistics_bin_count.setText("\n".join(display.bins) or "표시할 적재함이 없습니다.")
        self._show_pallets(display.pallet_cards)
        self._render_alerts(display.alert_items)

    def _set_connection_text(self, text: str) -> None:
        """로봇 칸 머리 오른쪽 작은 글(E 서버 연결). 잘리지 않은 전체 글은 툴팁에 둔다."""
        self.logistics_connection_value.setText(text)
        self.logistics_connection_value.setToolTip(f"E 서버 연결: {text}")

    def _place_alert_banner(self) -> None:
        """알림 띠는 물류 관제 화면에서는 늘, 다른 화면에서는 알림이 있을 때만 보인다."""
        on_page = self.pages.currentIndex() == PAGES.index("물류 관제") and self._logistics_active
        self.alert_banner.setVisible(on_page or bool(self._alert_items))

    def _render_alerts(self, items, known: bool = True) -> None:
        """새 알림 목록을 받는다. known=False면 물류 상태가 없어 알림을 모른다(해결로 보지 않는다)."""
        new_keys = ()
        if known:
            new_keys = self._alert_tracker.update([item.text for item in items], time.monotonic()).new_keys
        self._alert_items = tuple(items) if known else ()
        self._alerts_known = known
        self._refresh_alert_banner()
        if new_keys:
            self.alert_banner.blink()

    def _refresh_alert_banner(self) -> None:
        """지난 시간 글을 다시 쓴다. 250 ms마다와 알림 목록이 바뀔 때 부른다."""
        now = time.monotonic()
        if self._alert_items:
            self.alert_banner.set_alerts(
                [(item.line, self._alert_tracker.age_text(item.text, now)) for item in self._alert_items])
        elif self._alerts_known:
            self.alert_banner.set_quiet(self._alert_tracker.last_resolved_text(now))
        else:
            self.alert_banner.set_unknown("물류 상태 없음 · 알림 확인 불가")
        self._place_alert_banner()

    def _render_run_state(self, status: dict | None, last_age_s: float | None = None) -> None:
        """물류 작업 상태 칸의 큰 글·색·한 줄 안내. status가 없고 last_age_s가 있으면 수신 끊김."""
        view = run_state_view(status, last_age_s)
        self.logistics_run_value.setText(view.text)
        self.logistics_run_value.set_level(view.level)
        self.logistics_run_hint.setText(view.hint)
        self.logistics_run_hint.setVisible(bool(view.hint))

    def _render_task_list(self, status: dict | None) -> None:
        """작업 목록을 그린다. status가 없으면 진행 중은 모름, 끝난 작업은 쌓아 둔 것을 그대로 보인다."""
        if status is not None:
            self._finished_tasks.update(status, time.monotonic())
        done = self._finished_tasks.rows()
        self.logistics_task_list.set_rows(None if status is None else open_task_rows(status), done)
        shown = status is not None or bool(done)
        self.logistics_task_list.setVisible(shown)
        self.logistics_task_scroll.setVisible(shown)
        self.logistics_tasks.setVisible(not shown)

    def _show_pallets(self, cards: tuple[PalletCard, ...]) -> None:
        """파레트 칸이 있으면 칸을 보이고 기존 글(머리말·상자 글)을 숨긴다. 없으면 기존 글로 돌아간다."""
        self.logistics_pallets.set_cards(cards)
        self.logistics_bin_caption.setVisible(not cards)
        self.logistics_bin_count.setVisible(not cards)

    def _render_agent_sort_counts(self, status: dict) -> None:
        """현재 상자 수와 AgentStatus에 등록된 모든 상자의 합계를 같이 표시한다."""
        if self.demo:
            return
        parts = ("BOLT_A", "BOLT_B", "NUT")
        pallets = status.get("pallets", [])
        all_known = True
        for part in parts:
            bins = [item for pallet in pallets for item in pallet.get("bins", [])
                    if item.get("part_class") == part]
            valid_total = bool(bins) and all(type(item.get("count")) is int and item["count"] >= 0
                                             for item in bins)
            total = sum(item["count"] for item in bins) if valid_total else None
            current_states = {"ACTIVE", "FULL_WAITING"} if part == "NUT" else {"ACTIVE"}
            current = [item for pallet in pallets if pallet.get("state") in current_states
                       for item in pallet.get("bins", []) if item.get("part_class") == part]
            current_count = (current[0]["count"] if len(current) == 1
                             and type(current[0].get("count")) is int and current[0]["count"] >= 0 else None)
            current_max = (current[0].get("max_count") if len(current) == 1
                           and type(current[0].get("max_count")) is int
                           and current[0]["max_count"] > 0 else None)
            if current_count is None or current_max is None:
                self.count_values[part].setText(
                    f"{current_count if current_count is not None else '확인 불가'} / "
                    f"{current_max if current_max is not None else '확인 불가'}")
                all_known = False
            else:
                self.count_values[part].setText(
                    f"{current_count} / {current_max if current_max is not None else '확인 불가'}")
            self.count_values[part].setToolTip(
                f"현재 상자: {current_count if current_count is not None else '확인 불가'} · "
                f"현재 파레트 상한: {current_max if current_max is not None else '확인 불가'} · "
                f"전체 등록 상자 합: {total if total is not None else '확인 불가'}")
        self.count_values["QUARANTINE"].setText("미제공")
        self.count_values["EXCEPTION"].setText("미제공")
        self.count_tag.setText("MQTT · 현재 / 상한" if all_known else "MQTT · 일부 수량 미확인")

    def _render_agent_nut_stage(self, status: dict | None) -> None:
        """E의 현재 너트 상자 count로 도착 이력만 표시한다. 통과 단계는 추정하지 않는다."""
        if self.demo:
            return
        if not status:
            caption = "너트 · 도착 상태 미확인"
            self.nut_stages.set_stage(None)
            self.nut_caption.setToolTip("E AgentStatus 미수신 또는 오래된 상태")
        else:
            bins = [item for pallet in status.get("pallets", [])
                    if pallet.get("state") in {"ACTIVE", "FULL_WAITING"}
                    for item in pallet.get("bins", []) if item.get("part_class") == "NUT"]
            count = bins[0].get("count") if len(bins) == 1 else None
            if type(count) is not int or count < 0:
                caption = "너트 · 도착 상태 미확인"
                self.nut_stages.set_stage(None)
                self.nut_caption.setToolTip("현재 너트 상자를 하나로 특정할 수 없어 도착 단계를 표시하지 않습니다.")
            elif count == 0:
                caption = "너트 · 현재 상자 도착 대기"
                self.nut_stages.set_stage(None)
                self.nut_caption.setToolTip("현재 너트 상자 count=0. 통과 이벤트는 AgentStatus에 없습니다.")
            else:
                caption = f"너트 · 현재 상자 누적 도착 {count}개"
                self.nut_stages.set_stage(1)
                self.nut_caption.setToolTip(
                    "E AgentStatus의 현재 NUT 상자 count로 도착 이력을 표시합니다. "
                    "개별 너트의 통과 이벤트는 수신하지 않아 추정하지 않습니다.")
        self.nut_caption._full = caption
        self._fit_line(self.nut_caption)

    # ══ 화면 4: 평가·기록 ═══════════════════════════════════════════════════

    def _agent_status_is_fresh(self) -> bool:
        return (self._agent_subscribed and self._agent_snapshot is not None
                and time.monotonic() - self._agent_status_received_at <= AGENT_STATUS_TIMEOUT_S)

    def _refresh_agent_controls(self) -> None:
        if not hasattr(self, "logistics_mode_buttons"):
            return
        status = self._agent_snapshot
        fresh = self._agent_status_is_fresh()
        if status is not None and not fresh:
            self._agent_snapshot = None
            self._clear_logistics_data()
            self.logistics_status_note.setText(
                f"물류 상태 갱신 중단 · {AGENT_STATUS_TIMEOUT_S:g}초 넘게 새 상태 없음")
        if not fresh and self._agent_subscribed and self._agent_status_received_at > 0:
            # 수신 끊김: 마지막으로 받은 때부터 지난 시간을 계속 고쳐 쓴다
            self._render_run_state(None, time.monotonic() - self._agent_status_received_at)
        suggested = run_state_view(status).suggested if fresh else None
        pending = {command for command, _sent_at in self._agent_pending_commands.values()}
        mode = status.get("mode") if fresh else None
        for command, button in self.logistics_mode_buttons.items():
            enabled = fresh and command not in pending and (
                (command == "START" and mode == "OFF")
                or (command == "PAUSE" and mode == "RUNNING")
                or (command == "RESUME" and mode == "PAUSED")
                or (command == "STOP" and mode in {"RUNNING", "PAUSED"}))
            button.setEnabled(bool(enabled))
            mark = bool(enabled) and command == suggested
            if button.property("suggested") != mark:   # 권하는 명령 강조(#846): OFF → 시작, PAUSED → 재개
                button.setProperty("suggested", mark)
                button.style().unpolish(button)
                button.style().polish(button)
        self.agent_auto_recovery.setEnabled(fresh and "SET_AUTO_RECOVERY" not in pending)
        self.agent_auto_recovery_button.setEnabled(fresh and "SET_AUTO_RECOVERY" not in pending)
        if fresh and "SET_AUTO_RECOVERY" not in pending and not self._agent_auto_dirty:
            self.agent_auto_recovery.setChecked(status.get("auto_recovery") is True)

        tasks = status.get("tasks", []) if fresh else []
        previous = self.agent_task_selector.currentData()
        self.agent_task_selector.blockSignals(True)
        self.agent_task_selector.clear()
        for task in tasks:
            if task.get("state") in {"PENDING", "BLOCKED", "FAILED"}:
                task_id = task.get("task_id")
                if isinstance(task_id, str) and task_id:
                    self.agent_task_selector.addItem(
                        task_selector_text(task_id, task.get("state"), task.get("fail_reason")),
                        (task_id, task.get("state")))
        if previous:
            for index in range(self.agent_task_selector.count()):
                item = self.agent_task_selector.itemData(index)
                if item and item[0] == previous[0]:
                    self.agent_task_selector.setCurrentIndex(index)
                    break
        self.agent_task_selector.blockSignals(False)
        selected = self.agent_task_selector.currentData()
        task_id = selected[0] if selected else None
        state = selected[1] if selected else None
        self.agent_retry_button.setEnabled(
            bool(fresh and task_id and state in {"BLOCKED", "FAILED"} and "RETRY" not in pending))
        self.agent_cancel_button.setEnabled(
            bool(fresh and task_id and "CANCEL" not in pending))
        self.agent_task_selector.setEnabled(bool(fresh and self.agent_task_selector.count()))
        self.agent_part_selector.setEnabled(bool(fresh and "SET_MAX_COUNT" not in pending))
        self.agent_max_count.setEnabled(bool(fresh and "SET_MAX_COUNT" not in pending))
        self.agent_set_max_button.setEnabled(bool(fresh and "SET_MAX_COUNT" not in pending))
        if fresh and not self._agent_max_dirty:
            selected_part = self.agent_part_selector.currentData()
            candidates = [
                bin_info.get("max_count")
                for pallet in status.get("pallets", [])
                for bin_info in pallet.get("bins", [])
                if bin_info.get("part_class") == selected_part and pallet.get("state") == "ACTIVE"
            ]
            if not candidates:
                candidates = [
                    bin_info.get("max_count")
                    for pallet in status.get("pallets", [])
                    for bin_info in pallet.get("bins", [])
                    if bin_info.get("part_class") == selected_part
                ]
            if candidates and type(candidates[0]) is int and 1 <= candidates[0] <= (1 << 32) - 1:
                self.agent_max_count.setValue(candidates[0])
        nut_fixed = any(
            pallet.get("slot_id") == "CELL_NUT"
            and any(bin_info.get("part_class") == "NUT" for bin_info in pallet.get("bins", []))
            for pallet in (status.get("pallets", []) if fresh else []))
        self.agent_empty_nut_button.setEnabled(
            bool(fresh and nut_fixed and "EMPTY_BIN" not in pending))

    def _send_selected_task_command(self, command: str) -> None:
        selected = self.agent_task_selector.currentData()
        if selected:
            self._send_agent_command(command, task_id=selected[0])

    def _apply_auto_recovery(self) -> None:
        self._agent_auto_target = self.agent_auto_recovery.isChecked()
        self._send_agent_command("SET_AUTO_RECOVERY", flag=self._agent_auto_target)

    def _apply_max_count(self) -> None:
        self._send_agent_command(
            "SET_MAX_COUNT", part_class=self.agent_part_selector.currentData(),
            max_count=int(self.agent_max_count.value()))

    def _select_agent_part(self, _index: int) -> None:
        self._agent_max_dirty = False
        self._refresh_agent_controls()

    def _send_agent_command(self, command: str, **fields) -> None:
        if self.agent_status is None:
            return
        if not self._agent_status_is_fresh():
            self.logistics_command_note.setText("최신 AgentStatus가 없어 명령을 보내지 않았습니다.")
            self._refresh_agent_controls()
            return
        confirmation = None
        if command == "START":
            confirmation = ("물류 운전 시작", "중앙 에이전트가 새 물류 작업을 시작합니다. 계속할까요?")
        elif command == "RETRY":
            confirmation = ("작업 재시도", "선택한 작업을 다시 대기열에 넣습니다. 새 이동 명령이 생길 수 있습니다. 계속할까요?")
        elif command == "CANCEL":
            confirmation = ("작업 취소", "선택한 물류 작업의 취소를 요청합니다. 계속할까요?")
        elif command == "SET_AUTO_RECOVERY" and fields.get("flag") is True:
            confirmation = ("자동 복구 허용", "중앙 에이전트가 정해진 조건에서 자동 복구를 요청하도록 허용합니다. 계속할까요?")
        elif command == "SET_MAX_COUNT":
            confirmation = ("최대 개수 변경", "운전 중 현재 개수가 새 상한에 도달하면 교체 판단에 즉시 들어갈 수 있습니다. 적용할까요?")
        if confirmation:
            answer = QMessageBox.question(
                self, confirmation[0], confirmation[1],
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No)
            if answer != QMessageBox.StandardButton.Yes:
                return
        if command == "STOP":
            answer = QMessageBox.question(
                self, "물류 운전 정지", "중앙 에이전트에 물류 작업 정지를 요청할까요?\n"
                "이 명령은 하드웨어 비상 정지 기능이 아닙니다.",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No)
            if answer != QMessageBox.StandardButton.Yes:
                return
        elif command == "EMPTY_BIN":
            answer = QMessageBox.question(
                self, "너트 상자 개수 초기화",
                "고정 너트 상자를 사람이 비운 것을 확인했습니까? 확인 후 개수를 0으로 초기화합니다.",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No)
            if answer != QMessageBox.StandardButton.Yes:
                return
        # A status can expire or the broker can disconnect while the dialog is open.
        if not self._agent_status_is_fresh():
            self.logistics_command_note.setText("최신 AgentStatus가 없어 명령을 보내지 않았습니다.")
            self._refresh_agent_controls()
            return
        try:
            from eyetoarm.gui.agent_commands import build_request
            request = build_request(command, **fields)
        except ValueError as error:
            self.logistics_command_note.setText(str(error))
            return
        if not self.agent_status.publish_command(request):
            self.logistics_command_note.setText(
                "명령을 MQTT 발행 큐에 넣지 못했습니다. 명령 결과는 미확인입니다.")
            if command == "SET_AUTO_RECOVERY":
                self._agent_auto_dirty = False
                self._refresh_agent_controls()
            return
        self._agent_pending_commands[request["request_id"]] = (command, time.monotonic())
        self.logistics_command_note.setText(
            f"{command} 요청 전송 · 응답 대기 중 (ID {request['request_id']})")
        self._refresh_agent_controls()

    def _show_agent_command_reply(self, payload: bytes) -> None:
        try:
            reply = json.loads(payload.decode("utf-8"))
            request_id = reply["request_id"]
            if not isinstance(request_id, str):
                raise ValueError("request_id 형식 오류")
            if type(reply.get("accepted")) is not bool:
                raise ValueError("accepted 형식 오류")
        except (UnicodeDecodeError, ValueError, KeyError, TypeError):
            self.logistics_command_note.setText("명령 응답 JSON을 읽을 수 없습니다.")
            return
        pending = self._agent_pending_commands.pop(request_id, None)
        if pending is None:
            return
        command, _sent_at = pending
        if reply.get("accepted") is True:
            self.logistics_command_note.setText(
                f"{command} 접수됨 · 실제 상태 변경은 다음 AgentStatus에서 확인합니다.")
        else:
            reason = reply.get("reason") or "거절 사유 없음"
            self.logistics_command_note.setText(f"{command} 거절 · {reason}")
            if command == "SET_AUTO_RECOVERY":
                self._agent_auto_dirty = False
        self._refresh_agent_controls()

    def _expire_agent_commands(self) -> None:
        now = time.monotonic()
        expired = [request_id for request_id, (_command, sent_at)
                   in self._agent_pending_commands.items() if now - sent_at > 5.0]
        for request_id in expired:
            command, _sent_at = self._agent_pending_commands.pop(request_id)
            self.logistics_command_note.setText(
                f"{command} 응답 시간 초과 · 실행 여부 미확인. 자동 재전송하지 않았습니다.")
            if command == "SET_AUTO_RECOVERY":
                self._agent_auto_dirty = False
        if expired:
            self._refresh_agent_controls()

    def _build_record_page(self) -> tuple[QWidget, list[QWidget]]:
        page = QWidget()
        row = QHBoxLayout(page)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(10)

        log_card = Card("TX/RX 기록", "GUI-03 · " + self._live_tag)
        tools = QHBoxLayout()
        filters = []
        self.record_filters = filters
        for text, direction in (("전체", ""), ("TX 보냄", "TX"), ("RX 받음", "RX"), ("EV 연결 사건", "EV")):
            button = pill(text, checkable=True)
            button.setAutoExclusive(True)
            button.toggled.connect(lambda on, d=direction: on and self.traffic_full.set_filter(d))
            filters.append(button)
            tools.addWidget(button)
        filters[0].setChecked(True)
        tools.addStretch(1)
        log_card.body.addLayout(tools)
        tools = QHBoxLayout()   # 동작 버튼은 둘째 줄. 한 줄이면 1180 폭에서 필터 버튼 글자가 잘린다
        tools.addStretch(1)
        clear = pill("화면 비우기", tooltip="화면 표만 비웁니다. 세션 JSONL 파일과 모의 수량 집계는 유지합니다.")
        self.clear_records_button = clear
        clear.clicked.connect(lambda: self.traffic_full.setRowCount(0))
        tools.addWidget(clear)
        self.export_button = pill("CSV 내보내기", tooltip="선택한 현재 화면의 요약 기록을 저장합니다. 전체 원문은 세션 JSONL에 있습니다.")
        self.export_button.clicked.connect(self._choose_export)
        self.export_progress = RingProgress()
        self.export_progress.hide()
        tools.addWidget(self.export_button)
        tools.addWidget(self.export_progress)
        log_card.body.addLayout(tools)
        session_log = getattr(self.link, "log", None)
        log_path = getattr(session_log, "path", None)
        self.log_location = label(f"세션 JSONL: {log_path}" if log_path else "모의/시험: 파일 기록 없음", "Caption", wrap=True)
        self.export_message = label("CSV: 현재 화면의 최대 500건 요약", "Caption", wrap=True)
        self.log_notice = label(getattr(session_log, "write_error", ""), "Caption", wrap=True)
        log_card.body.addWidget(self.log_location)
        log_card.body.addWidget(self.log_notice)
        log_card.body.addWidget(self.export_message)
        log_card.body.addWidget(self.traffic_full, 1)
        row.addWidget(log_card, 5)

        side = QVBoxLayout()
        side.setSpacing(10)
        metric_card = Card("평가", "측정 전")
        self.ack_metric_value, _rate, self.reach_error_value = self._rows(
            metric_card, [("사용자 실행 → ACK 지연", NO_VALUE), ("명령 성공률", NO_VALUE), ("도달 오차", NO_VALUE)])
        # 현재 추적 MOVE 의 C 보고 reach_error 만 쓴다. D 가 계산하지 않는다(TCP 1.1 §4.6)
        self.reach_error_value.setToolTip("C 가 STATUS reach_error 로 보낸 현재 MOVE 의 위치·회전 오차. 없으면 —")
        self.ack_metric_note = label("모의: 실제 ACK 없음 · 측정 안 함" if self.demo else "명령 없음", "Caption", wrap=True)
        tip = "모의 분류는 TCP 를 쓰지 않아 측정하지 않습니다." if self.demo else ACK_METRIC_BOUNDARY
        self.ack_metric_value.setToolTip(tip)
        self.ack_metric_note.setToolTip(tip)
        metric_card.body.addWidget(self.ack_metric_note)
        metric_card.body.addWidget(label("정답·관측이 없는 지표는 계산하지 않고 —로 둡니다.", "Caption", wrap=True))
        side.addWidget(metric_card)
        error_card = Card("명령·오류 상세", "TCP 1.1")
        self.error_detail = label("명령 없음", "Dim", wrap=True)
        error_card.body.addWidget(self.error_detail)
        error_card.body.addStretch(1)
        side.addWidget(error_card, 1)
        row.addLayout(side, 2)
        return page, [log_card, metric_card, error_card]

    def _build_endpoint_inputs(self, card: Card) -> None:
        """서버 주소 입력. 적용 버튼을 누를 때만 연결을 바꾼다. 영상 IP 빈칸은 명령 IP를 따른다."""
        relay_port = getattr(self.view, "port", RELAY_PORT) if self.relay else RELAY_PORT
        view_host = getattr(self.view, "host", "") if self.relay else ""
        self.endpoint_edits = {}
        for key, name, value, hint, width in (
                ("host", "명령 IP", self.link.host, "숫자 IP", 80), ("port", "포트", str(self.link.port), "47090", 56),
                ("view_host", "영상 IP", "" if view_host == self.link.host else view_host, "빈칸 = 명령 IP", 80),
                ("view_port", "포트", str(relay_port), str(RELAY_PORT), 56)):
            if key in ("host", "view_host"):
                line = QHBoxLayout()
                card.body.addLayout(line)
            edit = QLineEdit(value)
            edit.setPlaceholderText(hint)
            edit.setAccessibleName(name if key in ("host", "view_host") else f"{'명령' if key == 'port' else '영상'} {name}")
            if key in ("host", "view_host"):
                edit.setMinimumWidth(width)   # 남는 폭은 IP 칸이 쓴다. 카드(열) 폭을 넓히지 않는다
                edit.setMaxLength(45)         # IPv6 문자열 최대 길이
            else:
                edit.setFixedWidth(width)
                edit.setMaxLength(5)
            edit.returnPressed.connect(self._apply_endpoint)
            self.endpoint_edits[key] = edit
            line.addWidget(label(name, "Dim"))
            line.addWidget(edit, 1 if key in ("host", "view_host") else 0)
        self.endpoint_keep = QCheckBox("결과 미확인 보존 후 다른 서버로 전환")
        self.endpoint_keep.setToolTip("이전 서버가 끊겨 결과를 확인할 수 없을 때만 씁니다. 그 명령은 미확인으로 기록에 남고 다시 보내지 않습니다.")
        card.body.addWidget(self.endpoint_keep)
        self.endpoint_button = pill("적용·재접속", tooltip="입력한 주소를 검사한 뒤 지금 연결을 끊고 그 주소로 다시 접속합니다. 앱을 다시 켤 필요가 없습니다.")
        self.endpoint_button.clicked.connect(self._apply_endpoint)
        card.body.addWidget(self.endpoint_button)
        self.endpoint_note = label("", "Caption", wrap=True)
        card.body.addWidget(self.endpoint_note)
        if self.demo:
            note = "모의 모드: 실제 서버 주소를 쓰지 않습니다(소켓 없음)."
        elif not self.relay:
            note = "영상 주소 입력은 C 3채널 중계(--view relay)에서만 씁니다."
        else:
            note = ""
        for key, edit in self.endpoint_edits.items():
            edit.setEnabled(not self.demo and (self.relay or key in ("host", "port")))
        self.endpoint_button.setEnabled(not self.demo)
        self.endpoint_keep.setEnabled(not self.demo)
        self.endpoint_note.setText(note)

    def _apply_endpoint(self) -> None:
        """입력 검사 → 명령 진행 검사 → 명령·영상 재접속 → 저장. 앞 단계에서 막히면 아무것도 바꾸지 않는다."""
        if self.demo:
            return
        from eyetoarm.gui.client import endpoint_error

        def port_of(key: str) -> int | None:
            text = self.endpoint_edits[key].text().strip()
            return int(text) if text.isascii() and text.isdigit() else None

        host, port = self.endpoint_edits["host"].text().strip(), port_of("port")
        error = endpoint_error(host, port) if port is not None else "명령 포트는 1~65535 정수"
        view_host, view_port = "", None
        if not error and self.relay:
            view_host = self.endpoint_edits["view_host"].text().strip()
            view_port = port_of("view_port")
            error = (endpoint_error(view_host or host, view_port) if view_port is not None
                     else "영상 포트는 1~65535 정수")
            error = f"영상: {error}" if error else ""
        # 명령·영상 어느 쪽도 바꾸기 전에 막는다(명령 결과를 지키는 쪽이 우선)
        keep = self.endpoint_keep.isChecked()
        error = (error or self.link.endpoint_busy(host, port, keep)
                 or self.link.set_endpoint(host, port, keep_unconfirmed=keep))
        if error:
            self.endpoint_note.setText(f"적용 안 함 · {error}. 지금 연결과 저장값은 그대로입니다.")
            return
        self.endpoint_keep.setChecked(False)   # 한 번의 전환에만 쓴다
        self._status = None   # 이전 서버의 준비 상태를 새 연결의 값처럼 보이지 않게 한다
        if self.relay:
            if self.view.set_endpoint(view_host or host, view_port):
                # 다른 서버: 이전 서버의 run_id·순번·결과 기록을 버린다. 같은 주소 재접속은 보존한다
                self.display.reset_session("주소 변경 · 새 서버 영상 대기")
            self.view_value._full = self.view.title
            self.view_value.setToolTip(self.view.title)
        self.link_value.setText(f"{self.link.host}:{self.link.port}")
        saved = "저장 안 함(이 실행만)"
        if self.store is not None:
            values = {"host": host, "port": port}
            if self.relay:
                values.update(view_host=view_host, view_port=view_port)
            for key, value in values.items():
                self.store.setValue(f"endpoint/{key}", value)
            self.store.sync()
            saved = "저장함" if self.store.status() == QSettings.Status.NoError else "저장 실패(다음 실행에는 이전 주소)"
        # 요청만 했다는 뜻이다. 실제 수신·로봇 준비는 상태띠(명령 TCP·유효 STATUS·표시 연결)로 확인한다
        self.endpoint_note.setText(f"연결 요청함 · 명령 {self.link.host}:{self.link.port}"
                                   + (f" · 영상 {self.view.host}:{self.view.port}" if self.relay else "")
                                   + f" · {saved}. 수신·준비 여부는 상태띠에서 확인")
        self._update_status()

    @staticmethod
    def _rows(card: Card, rows: list[tuple[str, str]]) -> list[QLabel]:
        """「이름 ……… 값」 줄을 카드에 넣고 값 라벨을 돌려준다(동적 갱신용)."""
        values = []
        for name, value in rows:
            line = QHBoxLayout()
            line.addWidget(label(name, "Dim"))
            line.addStretch(1)
            values.append(label(value, "CardTitle" if value != NO_VALUE else "Dim"))
            line.addWidget(values[-1])
            card.body.addLayout(line)
        return values

    # ══ 화면 전환 ═══════════════════════════════════════════════════════════

    def _target_edited(self, *_args) -> None:
        if hasattr(self, "target_confirm"):
            self.target_confirm.setChecked(False)
            if hasattr(self.link, "invalidate_target"):
                self.link.invalidate_target("수동 목표 변경")

    def _update_command_controls(self, *_args) -> None:
        available = not self.demo and hasattr(self.link, "can_execute") and self.link.can_execute()
        self.move_button.setEnabled(bool(available and self.target_confirm.isChecked()))
        record = getattr(self.link, "current_record", None)
        self.cancel_button.setEnabled(bool(not self.demo and self.link.state == "connected" and record
                                           and record.attempts and not record.finished))
        self.resolve_button.setEnabled(bool(not self.demo and record and not record.finished
                                            and record.acceptance == "unconfirmed" and not self.link.is_stale()
                                            and (getattr(self.link, "last_status", None) or {}).get("robot_ready")))

    def _resolve_unconfirmed(self) -> None:
        if self.resolve_button.isEnabled() and self.link.confirm_new_command():
            self.target_confirm.setChecked(False)

    def _execute_manual(self) -> None:
        if not self.move_button.isEnabled():
            return
        x, y, theta = (spin.value() for spin in self.target_inputs)
        now = time.monotonic_ns() // 1_000_000
        target = MoveTarget((x, y), theta, "manual_gui", 0, now, "PC_RECEIVE", "manual_test", created_monotonic_ms=now)
        self.link.execute(target)
        self.target_confirm.setChecked(False)
        self._update_command_controls()

    def _on_command(self, record) -> None:
        reach = getattr(record, "reach_error", None)   # 새 명령이면 None 이라 이전 명령 값이 남지 않는다
        reach_text = (NO_VALUE if not reach else   # 0 은 유효값이므로 is None 으로만 비운다
                      f"{NO_VALUE if reach.get('position_mm') is None else reach['position_mm']} mm · "
                      f"{NO_VALUE if reach.get('rotation_deg') is None else reach['rotation_deg']} °")
        text = (f"ID: {record.command_id}\n{record.result}\n"
                f"state={record.state or '—'} / stage={record.stage or '—'}\n"
                f"code={record.code or '—'} / 시도={record.attempts}\n"
                f"reach_error={reach_text}\n{record.detail or ''}")
        self.command_label.setText(text)
        self.error_detail.setText(text)
        self.reach_error_value.setText(reach_text)
        self.reach_error_value.setObjectName("Dim" if not reach else "CardTitle")
        self.reach_error_value.style().polish(self.reach_error_value)
        latency, reason = record.ack_metric()
        self.ack_metric_value.setText(NO_VALUE if latency is None else f"{latency} ms")
        self.ack_metric_value.setObjectName("Dim" if latency is None else "CardTitle")
        self.ack_metric_value.style().polish(self.ack_metric_value)
        self.ack_metric_note.setText(f"{record.command_id[:8]} · {reason or '같은 연결 첫 송신의 첫 ACK'}")
        self._update_command_controls()

    def _add_mode_buttons(self, row) -> None:
        """링크 raw/detect/center 선택. 모의와 C 중계에서만 켠다. 중계면 누를 때 영상 연결로 요청을 보낸다."""
        for mode, name in (("raw", "Raw 원본"), ("detect", "Detect 검출"), ("center", "Center 중심점")):
            tip = ("D 내부 모의 영상 선택" if self.demo else
                   "영상 연결로 C 에 링크 표시 요청을 보냅니다(임시 형식, 해당 영상 수신으로 확인). 그 종류 영상이 오기 전에는 수신 대기로 보입니다."
                   if self.relay else "C 표시 연결 형식 미결")
            button = pill(name, tooltip=tip, checkable=True)   # 눌린 상태가 지금 고른 표시 종류다
            button.setEnabled(self.display is not None)
            button.setChecked(self.display is not None and self.display.mode == mode)
            button._mode = mode
            if self.display is not None:
                button.clicked.connect(lambda _checked=False, m=mode: self._select_link_mode(m))
            row.addWidget(button)
            self.mode_buttons.append(button)

    def _select_link_mode(self, mode: str) -> None:
        if self.relay and mode != self.display.mode:
            # 실제 전환: 이전 링크 프레임·순번·확인 기록을 버린다. 고른 종류의 새 패킷이 와야 다시 보인다
            # (종류마다 순번·세대·설정이 따로라 이전 기록이 새 종류를 막지 않게도 한다). 보조 칸은 그대로다
            self.view.reset_link()
            if self.display.link_source_id:
                self.display.reset_source(self.display.link_source_id, f"링크 {VARIANT_NAMES[mode]} 선택 · 해당 영상 대기")
        self.display.set_mode(mode)   # 화면은 고른 종류만 보이고, 그 영상이 올 때까지 수신 대기다
        if self.relay:
            self.view.request_variant(mode)
        for button in self.mode_buttons:   # 조작·설정과 운영 화면의 선택을 같게 맞춘다
            button.setChecked(button._mode == mode)

    def _close_detail_popup(self) -> None:
        if self.detail_button.isChecked():
            self.detail_button.setChecked(False)
            self.detail_button.setFocus(Qt.FocusReason.ShortcutFocusReason)

    def _on_log_error(self, text: str) -> None:
        self.log_notice.setText(f"로그 저장 오류: {text}" if text else "")

    def _choose_export(self) -> None:
        path, _ = QFileDialog.getSaveFileName(self, "현재 화면 기록 저장", "records.csv", "CSV (*.csv)")
        if path:
            self._start_export(path)

    def _start_export(self, path: str) -> bool:
        if self._csv_file is not None:
            return False
        table = self.traffic_full
        self._csv_rows = []
        for row in range(table.rowCount()):
            if not table.isRowHidden(row):
                values = [table.item(row, col).text() for col in range(4)]
                values.append(table.item(row, 0).toolTip())
                self._csv_rows.append(values)
        output = QSaveFile(path, self)
        if not output.open(QIODevice.OpenModeFlag.WriteOnly):
            self.export_message.setText(f"CSV 저장 실패: {output.errorString()}")
            output.deleteLater()
            return False
        self._csv_file = output
        self._csv_index = 0
        self._csv_header = True
        self._export_path = path
        self._export_lock(True)
        self.export_progress.set_value(0)
        self.export_progress.show()
        self.export_message.setText("현재 화면 요약 CSV 생성 중 · 원문 전체는 JSONL 참조")
        self._export_timer.start()
        return True

    def _export_lock(self, busy: bool) -> None:
        for widget in [*self.record_filters, self.clear_records_button, self.export_button]:
            widget.setEnabled(not busy)

    def _export_chunk(self) -> None:
        if self._csv_file is None:
            return
        try:
            buffer = io.StringIO(newline="")
            writer = csv.writer(buffer, lineterminator="\r\n")
            if self._csv_header:
                buffer.write("\ufeff")
                writer.writerow(["시각", "방향", "종류", "내용", "원문 요약"])
                self._csv_header = False
            end = min(self._csv_index + 50, len(self._csv_rows))
            for row in self._csv_rows[self._csv_index:end]:
                writer.writerow(["'" + cell if cell.lstrip().startswith(("=", "+", "-", "@"))
                                 or cell.startswith(("\t", "\r")) else cell for cell in row])
            data = buffer.getvalue().encode("utf-8")
            if self._csv_file.write(data) != len(data):
                raise OSError(self._csv_file.errorString())
            self._csv_index = end
            self.export_progress.set_value(int(100 * end / max(1, len(self._csv_rows))))
            if end == len(self._csv_rows):
                if not self._csv_file.commit():
                    raise OSError(self._csv_file.errorString())
                self.export_progress.set_value(100)
                self.export_message.setText(f"CSV 저장 완료: {self._export_path} ({end}건)")
                self._finish_export()
        except (OSError, ValueError) as error:
            self._csv_file.cancelWriting()
            self.export_message.setText(f"CSV 저장 실패: {error}")
            self.export_progress.hide()
            self._finish_export()

    def _finish_export(self) -> None:
        self._export_timer.stop()
        self._csv_file.deleteLater()
        self._csv_file = None
        self._export_lock(False)

    def _show_page(self, index: int, animate: bool = True) -> None:
        """본문은 즉시 바뀐다. 떠나는 화면의 그림이 줌되며 옅어지고, 새 화면의 카드가 차례로 등장한다. 연결·기록은 건드리지 않는다."""
        previous = self.pages.currentIndex()
        if index != previous:
            self.theme_wipe.stop()
        # 떠나는 화면을 그림으로 찍어 둔다(영상 칸을 옮기기 전에). 새 화면은 그 아래에서 바로 살아 있다
        snapshot = (self.pages.grab() if animate and index != previous and self.pages.isVisible() and not motion.is_reduced()
                    else None)
        if index != 1 and self.detail_button.isChecked():
            self.detail_button.setChecked(False)
        # 메인 디스플레이는 하나뿐이다. 영상 칸이 있는 화면으로 옮긴다(수신은 끊기지 않는다)
        slot = {0: self.setup_display_slot, 1: self.operate_display_slot}.get(index)
        if slot is not None:
            if slot.indexOf(self.stage) < 0:
                slot.addWidget(self.stage)
            self.stage.set_operating_layout(index == 1)
        self.pages.setCurrentIndex(index)
        if snapshot is not None:
            self.page_zoom.play(snapshot, forward=index > previous)
        self.title.setText(PAGES[index])
        self._place_alert_banner()
        self.nav.select(index, animate)
        if animate:
            motion.stagger(self._page_cards[index], theme.MS_PAGE, theme.MS_STAGGER)

    def play_entrance(self) -> None:
        """표지가 닫힌 뒤 한 번: 상태띠 칸과 지금 화면의 카드가 차례로 떠오른다. 값·연결은 건드리지 않는다."""
        chips = [self.chip_tcp, self.chip_view, self.chip_status, self.chip_ready, self.chip_sort, self.chip_age]
        motion.stagger(chips + self._page_cards[self.pages.currentIndex()], theme.MS_PAGE, theme.MS_STAGGER)

    # ══ 테마 ═══════════════════════════════════════════════════════════════

    def set_theme(self, name: str, save: bool = True) -> None:
        """다크·라이트 전환. 연결·수신·기록은 건드리지 않는다. 표시 문구와 값은 그대로이고 색만 바뀐다.

        1) theme.apply 로 색 상수와 QSS 를 바꾼다
        2) 앱 전체 스타일시트를 다시 건다(QSS 로 꾸민 위젯)
        3) 색을 보관해 둔 위젯(refresh_theme 가 있는 것)을 맞추고, 직접 그리는 위젯을 다시 그린다
        """
        previous = theme.name
        root = self.centralWidget()
        # 옛 테마의 창 그림. 전환 효과(ThemeWipe)가 새 테마 위에 잠깐 겹쳐 쓴다
        snapshot = root.grab() if name != previous and self.isVisible() and not motion.is_reduced() else None
        theme.apply(name)
        QApplication.instance().setStyleSheet(theme.QSS)
        if snapshot is not None and theme.name != previous:
            button = self.theme_buttons[theme.name]
            keep = QRect(self.stage.mapTo(root, QPoint(0, 0)), self.stage.size()) if self.stage.isVisible() else None
            self.theme_wipe.play(snapshot, QPointF(button.mapTo(root, button.rect().center())), theme.name == "dark", keep)
        for widget in self.findChildren(QWidget):
            if hasattr(widget, "refresh_theme"):
                widget.refresh_theme()
            widget.update()
        self.theme_buttons[theme.name].setChecked(True)
        if save:
            settings().setValue("theme", theme.name)

    def set_theme_fx(self, style: str, save: bool = True) -> None:
        """테마 전환 효과를 고른다(ink 번짐 · venom 잠식 · tiles 타일). 모르는 이름은 ink."""
        self.theme_wipe.style = style if style in ThemeWipe.STYLES else "ink"
        self.fx_button.setText(f"전환: {ThemeWipe.STYLES[self.theme_wipe.style]}")
        if save:
            settings().setValue("theme_fx", self.theme_wipe.style)

    # ══ 값 반영 ═════════════════════════════════════════════════════════════

    def _on_demo_connection(self, state):
        self.sort_demo.set_connected(state == "connected")
        if state != "connected":
            self.sort_confirm.setChecked(False)
            return
        snapshot = self.sort_demo.snapshot or dict(epoch=1, seq=0, state="IDLE", holding="DETACHED", job_id=None, detail="모의 초기 상태")
        if snapshot["state"] in {"STARTING", "RUNNING", "STOPPING", "RECOVERING"}:
            snapshot.update(state="RECOVERY_REQUIRED", holding="HOLD_UNKNOWN", detail="모의 재접속 · 실행 결과 불명 · 복구 확인 필요")
        snapshot["seq"] += 1
        self.sort_demo.apply_snapshot(snapshot, resync=True)

    def _sort_button(self, action):
        return {"START": self.start_button, "STOP": self.stop_button, "RECOVER": self.recover_button,
                "E_STOP": self.estop_button}[action]

    def _press_fx(self, action, sent: bool) -> None:
        """누름 효과. 보냈으면 명령 색, 미전송이면 회색. 송신 판단은 바꾸지 않는다."""
        self._sort_button(action).pulse(getattr(theme, PRESS_COLOR[action] if sent else "IDLE"))

    def _result_fx(self, action, request_id, outcome) -> None:
        """결과가 처음 정해진 요청에 결과 색을 한 번 보인다(ACCEPTED·CONFIRMED=OK, REJECTED=FAIL, 그 밖=WARN)."""
        if request_id not in self._fx_seen:
            self._fx_seen.add(request_id)
            self._sort_button(action).result(getattr(theme, RESULT_COLOR.get(outcome, "WARN")))

    def _request_sort(self, action):
        name = ACTION_NAMES[action]
        if self.live_run:
            reason = self._sort_block(action)
            sent = False
            if reason:
                self._note(f"{name} 미전송 · {reason}")
            elif self.link.sort_request(action, confirmed=action == "RECOVER" and self.sort_confirm.isChecked()):
                sent = True
                if action == "RECOVER":
                    self.sort_confirm.setChecked(False)   # 확정은 한 번의 송신에만 쓴다
                self._note(f"{name} 요청 시도 · 소켓 기록·결과는 TX/RX 기록과 C 보고로(준비·정지 확인 아님)")
            else:
                self._note(f"{name} 미전송 · 송신 조건 불충족")
            self._press_fx(action, sent)
            self._update_live_sort()
            return
        if self.sort_demo is None:
            if not self.demo:   # 1.1 실제 모드: 보내지 않고 이유만 보인다
                self._note(f"{name} 미전송 · C TCP 1.2 필요(--tcp-version 1.2 와 C 지원)")
                self._press_fx(action, False)
            return
        self._press_fx(action, True)   # 모의: 실제 전송 없음. 누름만 보인다
        confirmed = action != "RECOVER" or self.sort_confirm.isChecked()
        self.sort_demo.request(action, confirmed=confirmed)
        if action == "RECOVER":
            self.sort_confirm.setChecked(False)

    def _inject_demo_recovery(self):
        snapshot = self.sort_demo.snapshot
        if snapshot and self.sort_demo.connected and self.sort_demo.synchronized:
            snapshot.update(seq=snapshot["seq"] + 1, state="RECOVERY_REQUIRED", holding="HOLD_UNKNOWN", detail="모의 보유 상태 불명 · 시작 잠금")
            self.sort_confirm.setChecked(False)
            self.sort_demo.apply_snapshot(snapshot)

    # ── 5일차 모의 공정·집계 ──────────────────────────────────────────────

    def _start_cycle(self) -> bool:
        if self.sort_demo is None or not self.sort_cycle_button.isEnabled() or not self.supplier.start_cycle():
            return False
        self.link.record_event("EV", "모의 공정", f"모의 · 실제 아님 · 범위 {self.supplier.scope} · 1주기 시작(볼트 A·볼트 B·너트)")
        self._cycle_timer.start()
        self._update_sort_controls()
        return True

    def _cycle_step(self) -> None:
        snapshot = self.sort_demo.snapshot if self.sort_demo is not None else None
        if snapshot is None or not (self.sort_demo.connected and self.sort_demo.synchronized and snapshot["state"] == "RUNNING"):
            self._stop_cycle("RUNNING 아님")
            return
        event = self.supplier.next_event(snapshot["epoch"])
        if event is not None:
            self.feed_demo_event(event)
        if not self.supplier.active:
            self._cycle_timer.stop()
            self.link.record_event("EV", "모의 공정", f"모의 · 실제 아님 · 범위 {self.supplier.scope} · 1주기 사건 공급 끝")
            self._update_sort_controls()

    def _stop_cycle(self, reason: str) -> None:
        """추가 시나리오만 멈춘다. 조작 상태·권한·수량은 건드리지 않는다. 남은 사건은 만들지 않는다."""
        self._cycle_timer.stop()
        if self.supplier is not None and self.supplier.active:
            dropped = self.supplier.abort()
            self.tally.mark_stage_unknown()
            self.link.record_event("EV", "모의 공정", f"모의 · 실제 아님 · 1주기 중단 · {reason} · 남은 사건 {dropped}건 미생성 · 단계 미확인")

    def feed_demo_event(self, event):
        """모의 사건 하나를 집계에 넣고 처분을 기록한다. 실제 모드에는 연결하지 않는다."""
        if self.tally is None:
            return None
        outcome = self.tally.process(event)
        get = event.get if isinstance(event, dict) else (lambda _key, default="?": default)
        self.link.record_event("EV", "모의 공정", " · ".join(str(part) for part in (
            "모의 · 실제 아님", f"범위 {get('scope', '?')}", f"세대 {get('epoch', '?')}", f"#{get('seq', '?')}", get("part", "?"),
            get("kind", "?"), get("spec", get("reason", "")) or "-", outcome.code, outcome.note)))
        self._update_process_view()
        return outcome

    def _sync_tally(self) -> None:
        outcome = self.tally.apply_snapshot(self.supplier.snapshot(self.sort_demo.snapshot["epoch"]))
        self.link.record_event("EV", "모의 집계", f"모의 · 실제 아님 · 범위 {self.supplier.scope} · 집계 스냅샷 {outcome.code} · {outcome.note}")

    def _update_process_view(self) -> None:
        tally, controller = self.tally, self.sort_demo
        snapshot = controller.snapshot
        trusted = controller.connected and controller.synchronized and tally.synchronized
        show_stage = trusted and tally.stage_known and snapshot is not None and snapshot["state"] != "RECOVERY_REQUIRED"
        for group, caption, strip in (("bolt", self.bolt_caption, self.bolt_stages), ("nut", self.nut_caption, self.nut_stages)):
            current = tally.display[group]
            name = "볼트" if group == "bolt" else "너트"
            if show_stage and current is not None:
                final = tally.finals.get(current["part"])   # 이 부품의 최종 범주만. 다른 부품의 도착으로 추정하지 않음
                arrival = ("도착 미확인" if final is None else "도착 확인" if final in ("BOLT_A", "BOLT_B", "NUT") and final == current["spec"]
                           else {"UNRESOLVED": "미판정 도착", "WRONG_BIN": "오분류 도착", "QUARANTINE": "격리"}.get(final, final))
                outcome = current.get("outcome")   # 같은 부품의 실패·격리. 단계는 미확인으로 둔다
                caption._full = f"{name} {current['part']} · {current['spec']} · " + (outcome.split(" · ")[0] if outcome else arrival)
                caption.setToolTip(f"모의 사건 · {current['part']} · {current['spec']} · {outcome or arrival}")
                strip.set_stage(current["stage"])
            else:
                caption._full = f"{name} · 단계 미확인" + (f" · 마지막 {current['part']}" if current else "")
                caption.setToolTip(caption._full)
                strip.set_stage(None)
            self._fit_line(caption)
        counts = tally.counts()
        for key, value in self.count_values.items():
            value.setText(f"{counts['WRONG_BIN']} / {counts['UNRESOLVED']}" if key == "EXCEPTION" else str(counts[key]))
        if not trusted:
            self.count_tag.setText("모의 · 마지막 값 · 미확인")
        else:
            self.count_tag.setText("모의 · 불일치 · 집계 미확인" if tally.conflict else "모의 · 동기화됨")
        failures = tally.failure_counts()
        failure_text = ("실패: 최근 " + (tally.last_failure or "—") + " · 사유별 "
                        + ", ".join(f"{reason} {count}" for reason, count in sorted(failures.items()))) if failures else "실패: 없음"
        summary = f"실패 {sum(failures.values())}건 · 사유 {len(failures)}종" if failures else "실패: 없음"
        self.stage_note.setText(summary if trusted else "단계 미확인 · " + summary)
        self.stage_note.setToolTip(failure_text)
        fields = {key: (value or NO_VALUE) if show_stage else "미확인" for key, value in tally.fields.items()}
        holding = snapshot["holding"] if controller.connected and controller.synchronized and snapshot else "미확인"
        self.process_detail.setText(f"모의 공정 · 인식 {fields['recognition']} · 로봇 {fields['robot']} · 벨트 {fields['belt']}"
                                    f" · 그리퍼 {fields['gripper']} · 보유 {holding}\n{failure_text}")
        # 운영 화면에도 같은 출처·상태·실패를 둔다(조작·설정 화면에만 있지 않게)
        if not controller.connected:
            scope = "모의 · 연결 끊김 · 단계 미확인"
        elif not trusted or snapshot is None:
            scope = "모의 · 동기화 전 · 단계 미확인"
        elif snapshot["state"] == "RECOVERY_REQUIRED":
            scope = "모의 · 복구 필요 · 단계 미확인"
        else:
            scope = f"모의 · 마지막 확인 단계 · 세대 {tally.epoch} · 경계 {tally.boundary}"
        self.stage_scope.setText(scope)
        self.stage_scope.setToolTip(f"모의 사건 출처 · 범위 {tally.scope} · 세대 {tally.epoch} · 스냅샷 경계 {tally.boundary}\n"
                                    f"{self.process_detail.text()}\n"
                                    "전체 분류 상태는 상단 「분류 상태」, 수동 MOVE는 TCP 1.1 STATUS로 따로 봅니다.")

    def _update_sort_controls(self):
        if self.sort_demo is None:
            return
        controller = self.sort_demo
        snapshot = controller.snapshot
        synced = controller.connected and controller.synchronized and snapshot is not None
        if synced and snapshot["epoch"] != self.tally.epoch:
            self._stop_cycle("세대 전환")
            self.tally.desync()
        running = synced and snapshot["state"] == "RUNNING"
        if self.supplier.active and not running:
            self._stop_cycle("단절" if not controller.connected else ("동기화 상실·세대 전환" if not synced else f"상태 {snapshot['state']}"))
        if not synced:
            self.tally.desync()
        elif not self.tally.synchronized:
            self._sync_tally()
        self.sort_cycle_button.setEnabled(running and self.tally.synchronized and not self.supplier.active)
        self._update_process_view()
        for action, button in (("START", self.start_button), ("STOP", self.stop_button), ("RECOVER", self.recover_button)):
            allowed, reason = controller.allowed(action)
            if action == "RECOVER" and not self.sort_confirm.isChecked():
                allowed, reason = False, "복구 조건 확인란을 선택하세요."
            button.setEnabled(allowed)
            button.setToolTip("모의 · 실제 전송 없음. " + reason)
        self.sort_fault_button.setEnabled(controller.connected and controller.synchronized)
        self.sort_connection_button.setText("모의 연결 끊기" if controller.connected else "모의 재접속")
        if not controller.connected or not controller.synchronized or snapshot is None:
            self.chip_sort.set_state("warn", "모의 · 상태 미확인")
            self.sort_detail.setText("모의 연결·스냅샷 동기화 전에는 분류 조작을 허용하지 않습니다.")
            return
        state = snapshot["state"]
        self.chip_sort.set_state("warn" if state in {"STOPPING", "RECOVERY_REQUIRED", "RECOVERING"} else "accent", "모의 · " + state)
        self.sort_detail.setText(f"모의 · {state}\n보유: {snapshot['holding']}\n{snapshot['detail']}")
        key = (snapshot["epoch"], snapshot["seq"])
        if key != self._sort_logged:
            self._sort_logged = key
            self.link.record_event("EV", "모의 분류", f"실제 전송 없음 · {state} · 보유 {snapshot['holding']} · {snapshot['detail']}")

    RUN_LABELS = {"IDLE": "대기", "RUNNING": "분류 실행 중", "STOP_REQUESTED": "정지 요청 접수 — 정지 확인 전",
                  "STOPPED": "정지 확인됨", "RECOVERY_REQUIRED": "복구 필요", "RECOVERING": "복구 진행 중 — 자동 재개 없음",
                  "UNAVAILABLE": "C 실행 관리 없음"}

    def _update_live_sort(self, *_args) -> None:
        """TCP 1.2 후보: 버튼은 link.sort_allowed(스냅샷 allowed·STOP 예외), 상태 문구는 C 스냅샷으로만 쓴다."""
        if not self.live_run:
            return
        link = self.link
        connected = link.state == "connected"
        plans = []   # 누르기 전에 보이는 「지금 누르면」 결과. 누를 수 있음 ≠ 보냄 ≠ 준비·정지 확인
        for action, button in (("START", self.start_button), ("STOP", self.stop_button), ("RECOVER", self.recover_button)):
            reason = self._sort_block(action)
            button.setEnabled(connected)
            hint = {"START": START_HINT, "STOP": STOP_HINT}.get(action, "")
            button.setToolTip("TCP 1.2 실행 제어 · " + (hint + " · " if hint else "")
                              + ("누르면 송신" if not reason else "누르면 미전송 · " + reason))
            plans.append(f"{ACTION_NAMES[action]} " + ("송신" if not reason else f"미전송({reason})"))
        allowed, reason = link.e_stop_allowed()
        self._estop_face(blocked=connected and not allowed)
        plans.append("E-STOP " + ("송신" if allowed else f"미전송({reason})"))   # 지난 결과(아래 줄)와 별개로 지금 가능 여부
        self.estop_button.setEnabled(connected)
        self.estop_button.setToolTip(E_STOP_HINT + " · " + ("누르면 C 에 요청 송신" if allowed else "누르면 미전송 · " + reason))
        e_stop = link.e_stop
        if e_stop is not None:   # C 보고와 D 판단(기한·끊김 = 결과 미확인)을 구분하고, 지난 연결 기록은 그렇게 적는다
            if e_stop.state in ("CONFIRMED", "REJECTED", "UNCONFIRMED"):
                status = f"C 보고 {e_stop.state}"
            elif e_stop.final:
                status = "결과 미확인" + (" (C 접수 REQUESTED 뒤)" if e_stop.state == "REQUESTED" else "")
            elif e_stop.state == "REQUESTED":
                status = "C 보고 REQUESTED · 접수만"
            else:
                status = "응답 대기"
            status = ("이전 연결 · " if e_stop.result.startswith("이전 연결") else "") + status
        else:
            status = "요청 가능 · C 알림" if allowed else f"요청 불가 · {reason}"
        self.estop_value._full = status
        self._fit_line(self.estop_value)
        self.estop_button.setAccessibleDescription(E_STOP_HINT)
        snapshot = None if link.is_stale() else link.run_snapshot
        if link.state != "connected":
            kind, text = "fail", "연결 끊김 — 실행 상태 미확인"
        elif not link.run_verified:
            kind, text = (("fail", "1.2 후보 미지원 서버(1.1 응답)") if link.peer_mismatch
                          else ("warn", "1.2 응답 확인 전"))
        elif snapshot is None:
            kind, text = "warn", "C 실행 상태 미확인"
        else:
            state = snapshot["run_state"]
            text = ("E-STOP 일시정지" if state == "RECOVERY_REQUIRED" and snapshot["stop_cause"] == "E_STOP"
                    else self.RUN_LABELS[state])
            if snapshot["hold_state"] == "HELD":
                text += " · 부품 보유 중 — 해제 명령 미제공"
            elif snapshot["hold_state"] == "HOLD_UNKNOWN":
                text += " · 보유 불명"
            kind = "warn" if state in {"STOP_REQUESTED", "RECOVERY_REQUIRED", "RECOVERING", "UNAVAILABLE"} else "accent"
        self.chip_sort.set_state(kind, "1.2 후보 · " + text)
        lines = [f"실행 상태(C 스냅샷): {text}", "지금 누르면: " + " · ".join(plans)]
        if snapshot is not None:
            lines.append(f"rev {snapshot['run_revision']} · 작업 {(snapshot['sort_job_id'] or NO_VALUE)[:8]} · "
                         f"epoch {snapshot['run_epoch']} · 정지 사유 {snapshot['stop_cause'] or NO_VALUE}")
        request = link.last_request
        if request is not None:   # 요청 결과는 실행 상태와 따로 적는다
            lines.append(f"마지막 요청(결과일 뿐 상태 아님): {request.result}" + (f" · {request.detail}" if request.detail else ""))
        e_stop = link.e_stop
        if e_stop is not None:   # 분류 상태와 따로: C 가 보고한 E-STOP 요청 결과만 적는다
            lines.append(f"E-STOP 응용 요청(안전 장치 아님): {e_stop.result}" + (f" · {e_stop.detail}" if e_stop.detail else ""))
        self.sort_detail.setText("\n".join(lines))
        # 버튼 효과: 응답 대기 테두리, 결과가 처음 정해질 때 한 번의 색. 표시만 바꾼다
        waiting = {action: False for action in ACTION_NAMES}
        for record in link.sort_requests.values():
            if not record.final:
                waiting[record.action] = True
            elif record.request_id not in self._fx_seen:
                self._result_fx(record.action, record.request_id, record.outcome)
        for action, on in waiting.items():
            self._sort_button(action).set_waiting(on)
        self._guide_next(snapshot, any(waiting.values()))
        self.estop_button.set_waiting(e_stop is not None and not e_stop.final)
        if e_stop is not None and e_stop.final:
            self._result_fx("E_STOP", e_stop.request_id, e_stop.state)

    def _guide_next(self, snapshot, pending: bool) -> None:
        """멈춘 뒤 다음에 누를 버튼을 안내한다. C 스냅샷 allowed 와 link.sort_allowed 만 근거로 쓴다(추정하지 않음).

        START 를 지금 보낼 수 있으면 START 테두리에 초록 네온, 복구·정지가 먼저 필요하면 그 버튼에 노랑 네온.
        분류 중·정지/복구 진행 중·응답 대기 중에는 네온을 끄고 기다리라고만 적는다.
        """
        guides, text = {}, ""
        if self.link.state != "connected" or not self.link.run_verified or snapshot is None:
            text = "다음 조작: C 실행 상태 확인 후 안내"
        elif pending:
            text = "다음 조작: 앞선 요청의 C 응답을 기다리는 중"
        else:
            state = snapshot["run_state"]
            can = [a for a in ("START", "RECOVER", "STOP") if not self._sort_block(a) or
                   (a == "RECOVER" and self.link.sort_allowed(a)[0])]
            if state == "RUNNING":
                text = "다음 조작: 분류 실행 중 · 멈추려면 STOP 또는 E-STOP"
            elif state in ("STOP_REQUESTED", "RECOVERING"):
                text = "다음 조작: " + ("정지" if state == "STOP_REQUESTED" else "복구") + " 진행 중 · C 완료 보고를 기다리세요"
            elif "START" in can:
                guides["START"] = GUIDE_COLOR["START"]
                text = "다음 조작: START 로 재가동할 수 있습니다"
                if "RECOVER" in can:
                    guides["RECOVER"] = GUIDE_COLOR["RECOVER"]
                    text += " · 보유 상태를 정리하려면 RECOVER"
            elif "RECOVER" in can:
                guides["RECOVER"] = GUIDE_COLOR["RECOVER"]
                text = ("다음 조작: RECOVER 로 복구" if self.sort_confirm.isChecked()
                        else "다음 조작: 「복구 조건 확인」 선택 → RECOVER") + " · 복구가 끝나면 START"
            elif "STOP" in can:
                guides["STOP"] = GUIDE_COLOR["STOP"]
                text = "다음 조작: STOP · C 가 지금 허용한 조작은 STOP 뿐입니다"
            else:
                text = f"다음 조작: 없음 · C allowed {snapshot['allowed']}"
        for action in ("START", "STOP", "RECOVER"):
            color = guides.get(action)
            self._sort_button(action).set_guide(getattr(theme, color) if color else None)
        if self.next_note.text() != text:
            self.next_note.setText(text)
            self.next_note.setToolTip(text)

    def _sort_block(self, action) -> str:
        """1.2 후보에서 지금 누르면 보내지 않는 사유. 빈 문자열 = 보낸다. link 검사를 그대로 쓴다."""
        allowed, reason = self.link.sort_allowed(action)
        if not allowed:
            return reason
        if action == "RECOVER" and not self.sort_confirm.isChecked():
            return "복구 조건 확인란을 먼저 선택하세요"
        return ""

    def _estop_face(self, blocked: bool) -> None:
        """연결됐지만 보낼 수 없으면 버튼 글자에 미전송을 적고 정지(빨강) 강조를 뺀다. 보낼 수 있을 때만 「E-STOP」."""
        text, role = ("E-STOP · 미전송", "") if blocked else ("E-STOP", "stop")
        if self.estop_button.text() != text:
            self.estop_button.setText(text)
            self.estop_button.setProperty("role", role)
            self.estop_button.style().unpolish(self.estop_button)
            self.estop_button.style().polish(self.estop_button)

    def _note(self, text: str) -> None:
        self.request_note.setText(text)
        self.request_note.setToolTip(text)

    def _request_e_stop(self) -> None:
        if not self.live_run:
            self._note("E-STOP 미전송 · C TCP 1.2 필요(--tcp-version 1.2 와 C 지원)")
            self._press_fx("E_STOP", False)
            return
        allowed, reason = self.link.e_stop_allowed()
        sent = False
        if not allowed:
            self._note(f"E-STOP 미전송 · {reason}")
        elif self.link.e_stop_request():
            sent = True
            self._note("E-STOP 요청 시도 · 소켓 기록·결과는 TX/RX 기록과 C 보고로 · 정지 확인 아님")
        else:
            self._note("E-STOP 미전송 · 송신 조건 불충족")
        self._press_fx("E_STOP", sent)
        self._update_live_sort()

    def _on_status(self, message: dict) -> None:
        self._status = message
        self._update_status()

    def _on_arm_status(self, message: dict) -> None:
        """Render only the C-owned ARM_STATUS report; it never changes command readiness."""
        self._arm_status_available = message.get("available") is True
        if not message.get("available"):
            self.stage_tag.setText("C 단계 미확인")
            self.stage_scope.setText("C 팔 진행 정보 없음 · 너트 도착은 E 수량 기준")
            self.bolt_caption.setText("볼트 · 단계 미확인")
            self.bolt_stages.set_stage(None)
            self.arm_zone_note.setText("분류 팔 진행 정보 없음")
            return

        self.stage_tag.setText("C 단계 수신")
        self.stage_scope.setText("C 팔 단계 · 너트 도착은 E 수량 기준")

        goal = message.get("goal")
        result = message.get("last_result")
        if goal:
            stage = goal["stage"]
            stage_index = {"EXECUTING": 0, "PLACING": 1}.get(stage)
            self.bolt_stages.set_stage(stage_index)
            stage_text = {"ACCEPTED": "목표 접수", "PLANNING": "경로 계획 중",
                          "EXECUTING": "집기 실행 중", "PLACING": "상자에 놓는 중",
                          "PAUSED": "일시정지"}.get(stage, stage)
            self.bolt_caption.setText(f"{goal['part_class']} · {stage_text} · 목표 {goal['goal_id'][:8]}")
        elif result and result["status"] == "SUCCEEDED":
            self.bolt_stages.set_stage(2)
            self.bolt_caption.setText(f"{result['part_class']} · 상자 도착 · {result['bin_id'] or '상자 미확인'}")
        elif result:
            self.bolt_stages.set_stage(None)
            reason = result.get("reason") or result["status"]
            detail = result.get("detail")
            reason_text = ARM_REASON_LABELS.get(reason, reason)
            self.bolt_caption.setText(f"{result['part_class']} · {result['status']} · {reason_text}" +
                                      (f" · {detail}" if detail else ""))
        else:
            self.bolt_stages.set_stage(None)
            self.bolt_caption.setText("볼트 · 진행 대기")

        zone = message.get("zone")
        if not zone or zone["state"] in {"FREE", "HELD"}:
            self.arm_zone_note.setText("교대 구역 대기·거절 없음")
        elif zone["state"] == "WAITING":
            self.arm_zone_note.setText(f"구역 대기 중 · {zone['zone_id'] or '구역 미확인'} · "
                                       f"{ARM_REASON_LABELS.get(zone.get('reason'), zone.get('reason') or '사유 미확인')}" +
                                       (f" · {zone['detail']}" if zone.get("detail") else ""))
        else:  # REFUSED는 다음 구역 요청 결과가 올 때까지 서버가 보낸 값을 유지한다.
            self.arm_zone_note.setText(f"구역 요청 거절 · {zone['zone_id'] or '구역 미확인'} · "
                                       f"{ARM_REASON_LABELS.get(zone.get('reason'), zone.get('reason') or '사유 미확인')}" +
                                       (f" · {zone['detail']}" if zone.get("detail") else ""))

    def _on_frame(self, image: QImage) -> None:
        self._frame_size = f"{image.width()}×{image.height()}"
        if not self.demo:
            self.stage.main.show_frame(image)

    def _open_amr_camera(self, serial: str) -> None:
        """지도에서 누른 로봇의 카메라 창을 연다. 창은 하나이고, 다른 로봇을 누르면 그 로봇으로 바꾼다."""
        if self.amr_camera is None:
            relay = self.relay and hasattr(self.view, "request_amr_view")   # 중계가 아니면 창에 안내만 보인다
            self.amr_camera = AmrCameraWindow(self, relay=relay)
            self.amr_camera.view_requested.connect(self._on_amr_view_requested)
            if self.logistics_map is not None:
                self.amr_camera.closed.connect(lambda: self.logistics_map.set_selected_robot(None))
        self.amr_camera.show_robot(serial)
        if self.logistics_map is not None:
            self.logistics_map.set_selected_robot(serial)

    def _on_amr_view_requested(self, serial, stream) -> None:
        """카메라 창의 선택(또는 끄기)을 중계 수신기로 넘긴다. 미연결이면 수신기가 기억했다가 연결되면 보낸다."""
        self.view.request_amr_view(serial, stream)

    def _on_display_frame(self, channel, image, envelope):
        if channel == "amr":   # 이동 로봇 카메라는 3채널 표시 모델을 거치지 않고 카메라 창으로만 간다
            if self.amr_camera is not None:
                self.amr_camera.show_frame(image, envelope)
            return
        if self.relay and channel == "link":
            if envelope["variant"] != self.display.mode:
                return   # 고르지 않은 종류의 링크 프레임은 순서·표시에 넣지 않는다(전환 직전 이동 중 프레임 포함)
        self.display.ingest_frame(channel, image, **envelope)

    def _on_display_result(self, result, generation, order):
        if self.relay and self.display.mode != "center":
            return   # 고르지 않은 종류의 결과는 받지 않는다(전환 직전 이동 중 center 결과 포함)
        self.display.ingest_result(result, generation=generation, order=order)

    def _update_display(self):
        if self.display is None:
            return
        tag = "C 중계 시제품" if self.relay else "D 모의"
        for channel, view in (("fixed", self.stage.main), ("gripper", self.stage.gripper), ("link", self.stage.link)):
            frame = self.display.frame(channel)
            variant = self.display.mode if channel == "link" else "raw"
            if self.display.fresh(frame):
                if getattr(view, "_display_item", None) is not frame:
                    view.show_frame(frame["image"])
                    view._display_item = frame
                view.set_footer(f"{tag} · {frame['source_id']} {VARIANT_NAMES[variant]} · 프레임 {frame['image_seq']} · "
                                f"보정 {frame['calibration_id'] or NO_VALUE}")
            elif self.relay and frame is not None and not frame.get("confirmed", True):
                if getattr(view, "_display_item", None) is not frame:   # 확인 대기: 보이되 실시간이 아닌 노후 모습으로
                    view.show_frame(frame["image"])
                    view._display_item = frame
                view.set_stale(int(max(0.0, self.display.clock() - frame["received"]) * 1000))
                view.set_footer(f"{tag} · {frame['source_id']} {VARIANT_NAMES[variant]} · 프레임 {frame['image_seq']} · "
                                "확인 대기(접속 직후 C 캐시일 수 있음 · 새 프레임 수신 전)")
            elif self.relay and frame is not None and getattr(view, "_display_item", None) is frame:
                view.set_stale(int(max(0.0, self.display.clock() - frame["received"]) * 1000))   # 마지막 모습은 노후로 표시
            else:
                view.set_placeholder(*self._display_wait(channel, variant))
                view._display_item = None
        result = self.display.matched_result()
        values = self.stage.popup.values
        def show(value):
            return NO_VALUE if value is None else str(value)
        contents = {
            "px": show(result.get("center_px")) if result else NO_VALUE,
            "mm": show(result.get("center_w_mm")) if result else NO_VALUE,
            "theta": show(result.get("theta_deg")) if result and result.get("theta_valid") else NO_VALUE,
            "calibration": show(result.get("calibration_id")) if result else NO_VALUE,
            "frame": f"{result['source_id']} · {result['image_seq']}" if result else NO_VALUE,
            "detail": (f"{'B · C 중계' if self.relay else 'D 모의'} · {show(result.get('spec'))}" if result else
                       "링크 Center 를 고르면 B 결과 표시(C 시제품)" if self.relay and self.display.mode != "center"
                       else self.display.reason),
        }
        for key, text in contents.items():
            self._set_elided(values[key], text)
        for output, key in zip(self.measure_values, ("px", "mm", "theta")):
            self._set_elided(output, contents[key])
        inputs = (f"{result['source_id']} · {VARIANT_NAMES[self.display.mode]}" if result else NO_VALUE,
                  contents["calibration"], contents["detail"])
        for output, text in zip(self.input_values, inputs):
            self._set_elided(output, text)

    def _display_wait(self, channel: str, variant: str) -> tuple[str, str]:
        """3채널 칸의 빈 화면 사유. 다른 종류 영상으로 대신 채우지 않는다."""
        if not self.relay:
            return "empty", "D 모의 영상 미수신 또는 노후"
        if self.view.state != "connected":
            return "empty", "C 영상 중계 연결 안 됨"
        if channel == "link" and variant != "raw":
            sent = ("요청 송신됨 · C 적용 미확인" if self.view.requested_variant == variant
                    else "요청 송신 대기")
            return "waiting", f"링크 {VARIANT_NAMES[variant]} {sent} · 수신 대기(Raw 로 대신 보이지 않음)"
        return "waiting", f"{CHANNEL_NAMES[channel]} 새 프레임 수신 대기 또는 노후"

    def _relay_status(self) -> None:
        """표시 연결 칩: TCP 연결만으로 정상 표시하지 않는다. 세 칸 각각의 신선한 프레임으로 판단한다."""
        self._update_display()
        errors = self.view.error_summary()   # 손상된 스트림이 카메라 없음처럼 보이지 않게 한다
        note = " · 수신 오류 있음" if errors else ""
        missing = [CHANNEL_NAMES[channel] for channel in ("fixed", "gripper", "link")
                   if not self.display.fresh(self.display.frame(channel))]
        if self.view.state != "connected":
            self.chip_view.set_state("idle" if self.view.state == "disconnected" else "warn",
                                     ("C 영상 중계 없음" if self.view.state == "disconnected" else "접속 중") + note)
        elif not missing:
            self.chip_view.set_state("ok", f"3채널 수신 · 링크 {VARIANT_NAMES[self.display.mode]}{note}")
        else:
            self.chip_view.set_state("warn" if len(missing) < 3 else "fail",
                                     f"연결됨 · 대기/노후: {', '.join(missing)}{note}")
        lines = [f"표시 연결: {self.chip_view._text}", f"C 영상 중계 {self.view.host}:{self.view.port}"]
        if errors:
            lines.append(errors)
        if self.view.socket_error:
            lines.append(f"마지막 연결 오류: {self.view.socket_error}")
        self.chip_view.setToolTip("\n".join(lines))   # 모든 상태에서 갱신한다(끊김·접속 중 포함)

    @staticmethod
    def _set_elided(value: QLabel, text: str) -> None:
        """「이름 … 값」 줄에서 이름을 뺀 실제 남은 폭으로 말줄임하고 전체 값은 툴팁에 둔다."""
        row = getattr(value, "_row", None)
        if row is None:
            row = value._row = next(r for r in value.parentWidget().findChildren(QHBoxLayout) if r.indexOf(value) >= 0)
        name = row.itemAt(0).widget()
        width = row.geometry().width() - name.sizeHint().width() - 2 * max(row.spacing(), 6)
        # 아직 배치 전이면 이전 고정 폭을 쓴다. 250 ms 갱신 때 실제 폭으로 다시 맞춘다.
        value.setText(value.fontMetrics().elidedText(text, Qt.TextElideMode.ElideRight, width if width > 0 else 110))
        value.setToolTip(text)

    @staticmethod
    def _elidable(value: QLabel, full: str) -> QLabel:
        """한 줄 라벨이 레이아웃 최소 폭을 늘리지 않게 한다. 표시는 _fit_line 이 폭에 맞춰 줄인다."""
        value._full = full
        value.setToolTip(full)
        value.setMinimumWidth(40)
        return value

    @staticmethod
    def _fit_line(value: QLabel) -> None:
        """한 줄 라벨을 지금 폭에 맞춰 말줄임한다. 전체 문장은 value._full(툴팁에도 있음)."""
        full = getattr(value, "_full", value.text())
        width = value.width() if value.isVisible() else 0
        value.setText(value.fontMetrics().elidedText(full, Qt.TextElideMode.ElideMiddle, width) if width > 0 else full)

    def _update_status(self) -> None:
        """250 ms 마다와 값 수신 때 부른다. 오래된 값은 현재값처럼 남기지 않는다."""
        self._refresh_agent_controls()
        self._refresh_alert_banner()   # 알림 지난 시간 글
        link, view = self.link, self.view
        if ((link.state != "connected" or getattr(link, "arm_status", None) is None)
                and self._arm_status_available is not None):
            self._arm_status_available = None
            self.stage_tag.setText("C 단계 대기")
            self.stage_scope.setText("C 팔 진행 대기 · 너트 도착은 E 수량 기준")
            self.bolt_caption.setText("볼트 · 단계 미확인")
            self.bolt_stages.set_stage(None)
            self.arm_zone_note.setText("분류 팔 진행 정보 없음")
        for caption in (self.bolt_caption, self.nut_caption, *self._fit_labels):   # 창 크기가 바뀌어도 폭에 다시 맞춘다
            self._fit_line(caption)
        self.source.setText("모의 데이터 · 실제 아님" if self.demo else
                            ("실제 C 서버" if link.state == "connected" else "C 서버 미연결"))

        # 명령 TCP [C]
        self.chip_tcp.set_state(*{"connected": ("ok", "연결됨"), "connecting": ("warn", "접속 중"),
                                  "disconnected": ("fail", "끊김 · 재접속 대기")}[link.state])
        # 유효 STATUS · 로봇 준비 [C]
        if link.is_stale() or self._status is None:
            self.chip_status.set_state("idle" if link.state != "connected" else "fail",
                                       "없음" if link.state != "connected" else "응답 없음 · 한도 초과")
            self.chip_ready.set_state("idle", "— STATUS 없음")   # 이전 준비 상태를 살려 두지 않는다
        else:
            self.chip_status.set_state("ok", "수신 중")
            if self._status["robot_ready"]:
                self.chip_ready.set_state("ok", "준비됨")
            else:
                codes = self._status["not_ready_reasons"]
                self.chip_ready.set_state("warn", ready_chip_text(codes))
                if codes:   # 툴팁에는 한국어 글과 원래 코드를 함께 둔다
                    self.chip_ready.setToolTip(f"로봇 준비: {ready_chip_text(codes)} ({', '.join(codes)})")
        age = link.status_age_ms()
        age_text = NO_VALUE if age is None else ("정상 · 단절 감시" if not link.is_stale() else f"{age // 1000}초 전")
        self.chip_age.set_state("idle" if age is None else "accent", age_text)
        self._update_command_controls()
        self._update_live_sort()   # 오래된 스냅샷을 현재 상태처럼 두지 않는다
        if not self.demo and not self.live_run:   # 1.1 실제 모드: 연결되면 누를 수 있으나 보내지 않는다(누르면 미전송 사유)
            for button in (self.start_button, self.stop_button, self.estop_button, self.recover_button):
                button.setEnabled(link.state == "connected")
            self._estop_face(blocked=link.state == "connected")
            self.estop_button.setToolTip("E-STOP · 누르면 미전송 · C TCP 1.2 필요. 로봇+컨베이어 비상 정지 요청은 "
                                         "--tcp-version 1.2 와 C 지원이 있을 때만 C 에 보냅니다. 이 화면은 안전 장치가 아닙니다.")

        if self.demo:
            self._update_display()
            self.chip_view.set_state("ok" if self.view.state == "connected" and not self.view.is_stale() else "fail", "D 모의 화면")
            return
        if self.relay:
            self._relay_status()
            return

        # 표시 연결 · 메인 디스플레이 [D 임시 경로]
        main = self.stage.main
        if view.state != "connected":
            self.chip_view.set_state("idle" if view.state == "disconnected" else "warn",
                                     "Gazebo 화면 없음" if view.state == "disconnected" else "접속 중")
            main.set_placeholder("waiting" if view.state == "connecting" else "empty", view.help_text)
        elif view.frame_age_ms() is None:
            self.chip_view.set_state("warn", "연결됨 · 화면 대기")
            main.set_placeholder("waiting", "Gazebo 화면 원본에 연결됐습니다. 첫 화면을 기다립니다.")
        elif view.is_stale():
            self.chip_view.set_state("fail", view.stale_label)
            main.set_stale(view.frame_age_ms())
        else:
            self.chip_view.set_state("ok", "Gazebo 수신 중")
        main.set_footer(f"{view.source_name} · {self._frame_size or NO_VALUE} · 프레임 {view.frame_count} · D 임시 확인 경로(C 표시 연결 아님)")

    def closeEvent(self, event) -> None:  # noqa: N802
        """[자원 정리] 이 창이 만든 타이머·소켓만 닫는다. C 서버·Gazebo·중계 프로세스는 건드리지 않는다."""
        self._refresh.stop()
        self._export_timer.stop()
        if self.agent_status is not None:
            self.agent_status.stop()
        self._stop_cycle("창 닫기")
        if self._csv_file is not None:
            self._csv_file.cancelWriting()
            self._csv_file.deleteLater()
            self._csv_file = None
        self.link.stop()
        if self.sort_demo is not None:
            self.sort_demo.close()
        if self.amr_camera is not None:
            self.amr_camera.close()   # 끄기 요청을 연결이 닫히기 전에 보낸다(중계는 끊김에도 스스로 끈다)
        self.view.stop()
        if self.display is not None:
            self.display.set_connected(False)
        super().closeEvent(event)


def _configured_map_path() -> Path:
    """client.json의 저장소 루트 기준 지도 YAML 경로를 읽는다."""
    return _configured_repo_path("yaml_path") or Path("__missing_map_yaml__")


# 자리 좌표 배치 파일 기본값(#847). client.json map.layout_path가 없을 때 쓴다(저장소 루트 기준)
DEFAULT_LAYOUT_PATH = "evaluation/logistics/map_coords/warehouse_slam_v1/nav2/candidate_layout.yaml"


def _configured_layout_path() -> Path:
    """client.json의 저장소 루트 기준 배치 파일(map.layout_path) 경로. 키가 없으면 후보 배치 파일."""
    return _configured_repo_path("layout_path") or (Path(__file__).resolve().parents[4] / DEFAULT_LAYOUT_PATH).resolve()


def _configured_repo_path(key: str) -> Path | None:
    """client.json map 절의 key를 저장소 루트 기준 경로로 읽는다. 설정 파일·키가 없으면 None."""
    config_path = Path(__file__).resolve().parents[3] / "config" / "gui" / "client.json"
    try:
        config = json.loads(config_path.read_text(encoding="utf-8"))
        relative = config.get("map", {}).get(key, "")
        if isinstance(relative, str) and relative.strip():
            return (Path(__file__).resolve().parents[4] / relative).resolve()
    except (OSError, ValueError, AttributeError):
        # 설정 파일이 없거나 깨졌으면 기본값으로 간다(지도·배치 파일 쪽이 읽기 실패 사유를 화면에 보인다)
        pass
    return None


def settings() -> QSettings:
    """사용자 화면 설정 저장소(Windows 레지스트리 HKCU/Software/EyeToArms/d_client). 테마와 적용한 서버 주소(endpoint/*)를 저장한다."""
    # 폴더명 변경 뒤에도 기존 테마 선택을 읽도록 저장 키는 유지한다.
    return QSettings("EyeToArms", "d_client")


def saved_endpoints(store) -> dict:
    """「적용·재접속」으로 저장한 주소. 검사를 통과한 값만 돌려준다(손상·옛 값은 무시하고 client.json 으로)."""
    from eyetoarm.gui.client import endpoint_error
    found = {}
    for host_key, port_key in (("host", "port"), ("view_host", "view_port")):
        host, port = store.value(f"endpoint/{host_key}"), store.value(f"endpoint/{port_key}")
        # 정수 또는 숫자만 있는 문자열(INI 저장형)만 받는다. bool·실수·"47090.5" 는 손상으로 보고 무시한다
        if isinstance(port, str) and port.isascii() and port.isdigit():
            port = int(port)
        elif port is not None and type(port) is not int:
            continue
        host = "" if host is None else str(host)
        if port is None or (host and endpoint_error(host, port)) or (not host and host_key == "host"):
            continue
        if not host and endpoint_error("127.0.0.1", port):   # 영상 IP 빈칸(명령 IP 따름)도 포트는 검사한다
            continue
        found[host_key], found[port_key] = host, port
    return found


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m eyetoarm.gui.window", description="D 운영 GUI (실제 기본 TCP 1.2 · 1.1 · 모의 분류)")
    parser.add_argument("--host", default=None, help="C 서버 숫자 IP (기본: config/gui/client.json)")
    parser.add_argument("--port", type=int, default=None)
    parser.add_argument("--view", choices=("relay", "window", "camera"), default="relay",
                        help="메인 디스플레이 원본. relay(기본): C display_relay 의 3채널 원본 영상(시제품 ETV1, "
                             "center 프레임에 실린 B 결과만 표시). window: 화면에 떠 있는 Gazebo 창을 그대로. "
                             "camera: Gazebo 카메라 영상 중계(2 Hz, WSL 에서 브리지와 gz_view_relay.py 필요)")
    parser.add_argument("--view-host", default=None,
                        help="중계 숫자 IP. 생략하면 relay 는 명령 서버 주소(--host 또는 client.json), camera 는 127.0.0.1")
    parser.add_argument("--view-port", type=int, default=None,
                        help=f"중계 포트 (기본: camera {VIEW_PORT}, relay {RELAY_PORT})")
    parser.add_argument("--demo", action="store_true", help="분류 조작·상태·화면을 로컬에서 모의 실행")
    parser.add_argument("--mqtt-status", action="store_true", help="MQTT에서 E 상태 구독 및 9개 명령 제어")
    parser.add_argument("--mqtt-host", default="127.0.0.1", help="MQTT 브로커 주소")
    parser.add_argument("--mqtt-port", type=int, default=1883, help="MQTT 브로커 포트")
    parser.add_argument("--tcp-version", choices=("1.1", "1.2"), default=None,
                        help="명령 TCP 버전. 실제 모드 기본 1.2(START/STOP/E-STOP/RECOVER 실행 제어, 서버 1.2 필요). "
                             "1.1 은 수동 MOVE/CANCEL 기존 경로. --demo 는 분류 TCP를 사용하지 않음")
    parser.add_argument("--no-motion", action="store_true", help="모션 줄이기 상태로 시작")
    parser.add_argument("--no-cover", action="store_true", help="표지 화면(UR5e 인사) 없이 바로 대시보드를 연다")
    parser.add_argument("--theme", choices=tuple(theme.PALETTES), default=None,
                        help="시작 테마. 생략하면 지난번에 고른 테마(없으면 dark). 이 인자로 준 값은 저장하지 않음")
    parser.add_argument("--shot", default="", help="(개발용) 창을 띄우고 --shot-after ms 뒤 이 경로에 PNG 저장 후 종료")
    parser.add_argument("--shot-after", type=int, default=2500)
    parser.add_argument("--page", type=int, default=1, choices=(0, 1, 2), help="(개발용) 시작 화면")
    parser.add_argument("--popup", action="store_true", help="(개발용) 상세 팝업을 연 채 시작")
    parser.add_argument("--log-dir", default=None, help="세션 JSONL 폴더 (기본 logs/gui)")
    parser.add_argument("--stable-count", type=int, default=3, help="동일 상태 반복 표시 억제 횟수 (기본 3)")
    parser.add_argument("--stable-ms", type=int, default=5000, help="동일 상태 반복 표시 억제 시간 ms (기본 5000)")
    args = parser.parse_args(argv)
    agent_status = None
    if args.mqtt_status:
        if not args.mqtt_host.strip() or not 1 <= args.mqtt_port <= 65535:
            parser.error("MQTT 브로커 주소와 포트(1~65535)를 확인하세요")
        try:
            from eyetoarm.gui.agent_mqtt import AgentStatusSubscriber
        except ImportError:
            parser.error("--mqtt-status 사용 환경에 paho-mqtt 2.x가 필요합니다")
    if args.stable_count < 1 or args.stable_ms < 0:
        parser.error("stable-count는 1 이상, stable-ms는 0 이상이어야 합니다")
    if args.demo and args.tcp_version == "1.2":
        parser.error("--demo 는 분류 TCP를 사용하지 않으므로 --tcp-version 1.2 와 함께 쓸 수 없습니다")
    if args.tcp_version is None:   # 생략 시 실제 모드는 1.2, 모의는 소켓이 없으므로 1.1 값 그대로(사용하지 않음)
        args.tcp_version = "1.1" if args.demo else "1.2"
    if not args.demo and args.view != "window":   # 창·소켓을 만들기 전에 중계 주소를 검사한다
        import ipaddress
        try:
            if args.view_host is not None:
                ipaddress.ip_address(args.view_host)
        except ValueError:
            parser.error(f"--view-host 는 숫자 IP 여야 합니다: {args.view_host!r}")
        if args.view_port is not None and not 1 <= args.view_port <= 65535:
            parser.error(f"--view-port 범위 밖: {args.view_port}")

    if sys.platform == "win32":
        # 작업 표시줄이 python.exe 아이콘 대신 이 앱의 아이콘을 쓰게 한다(Windows 는 프로세스 ID 로 묶는다)
        import ctypes
        ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID("EyeToArms.DashboardClient")
    app = QApplication(sys.argv[:1])
    from eyetoarm.gui.icon import app_icon
    app.setWindowIcon(app_icon())   # 좌표축과 점(icon.py). 창 제목줄·작업 표시줄에 쓴다
    store = settings()
    theme.apply(args.theme or str(store.value("theme", theme.DEFAULT_THEME)))
    app.setStyleSheet(theme.QSS)
    motion.set_reduced(args.no_motion)
    if args.demo:
        from eyetoarm.gui.demo import DemoLink, DemoView
        link, view = DemoLink(), DemoView()
    else:
        # 명시한 CLI 인자 > 「적용·재접속」으로 저장한 주소 > client.json. 칸마다 따로 고른다
        saved = saved_endpoints(store)
        args.host = args.host if args.host is not None else saved.get("host")
        args.port = args.port if args.port is not None else saved.get("port")
        if args.view == "relay":
            args.view_host = args.view_host if args.view_host is not None else (saved.get("view_host") or None)
            args.view_port = args.view_port if args.view_port is not None else saved.get("view_port")
        from eyetoarm.gui.client import StatusLink
        log_options = {}
        if args.log_dir:
            from pathlib import Path
            from eyetoarm.gui.records import SessionLog
            log_options["log_path"] = Path(args.log_dir) / SessionLog.default_path().name
        link = StatusLink(args.host, args.port, stable_count=args.stable_count, stable_ms=args.stable_ms,
                          version=args.tcp_version, **log_options)
        if args.view == "window":
            from eyetoarm.gui.gz_window import GzWindowCapture   # Win32 호출을 쓰므로 Windows 에서만 불러온다
            view = GzWindowCapture()
        elif args.view == "camera":
            from eyetoarm.gui.gz_view import GzViewReceiver
            view = GzViewReceiver(args.view_host or "127.0.0.1", args.view_port or VIEW_PORT)
        else:
            from eyetoarm.gui.relay_view import RelayViewReceiver
            # C 영상 중계는 보통 명령 서버와 같은 C PC 에서 돈다. 따로 주면 그 주소를 쓴다
            view = RelayViewReceiver(args.view_host or link.host, args.view_port or RELAY_PORT)
    if args.mqtt_status:
        agent_status = AgentStatusSubscriber(args.mqtt_host, args.mqtt_port)
    window = MainWindow(link, view, demo=args.demo, store=store, agent_status=agent_status)
    window.set_theme_fx(str(store.value("theme_fx", "ink")), save=False)
    window.show()
    if args.page != 1:
        window._show_page(args.page)
    if args.popup:
        window.detail_button.setChecked(True)
    if not args.shot and not args.no_cover:
        from eyetoarm.gui.cover import CoverScreen
        # 표지는 덮개일 뿐이다. 아래 창의 연결·수신은 이미 시작했고 표지가 막지 않는다
        CoverScreen(window.centralWidget()).finished.connect(window.play_entrance)
    if args.shot:
        def shoot() -> None:
            window.grab().save(args.shot)
            window.close()
        QTimer.singleShot(args.shot_after, shoot)
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
