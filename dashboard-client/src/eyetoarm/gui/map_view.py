"""Nav2 점유 지도에 로봇 자세와 계획 경로, 파레트·빈 자리(#847), 로봇별 색(#848)을 표시한다.

로봇 점을 누르면 robot_clicked(일련번호)를 낸다(이동 로봇 카메라 창, A 결정 12-16). 고른 로봇은 주황 고리로 표시한다."""

from __future__ import annotations

import re
from math import cos, sin
from pathlib import Path

from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QFont, QFontMetricsF, QImage, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import QToolTip, QWidget

from eyetoarm.gui import theme
from eyetoarm.gui.map_overlay import (ChargerMarker, PalletMarker, RobotMarker, SlotMarker, circle_hits_square,
                                       label_candidates, occupied_count,
                                      pick_label_side, robot_color)

# 파레트 네모 색: #845 적재함 상태 배지와 같은 등급 → theme 이름
PALLET_LEVEL_COLOR = {"ok": "OK", "info": "INFO", "idle": "IDLE", "fail": "FAIL", "warn": "NEAR"}
MARK_OUTLINE = "#1F2329"   # 흰 지도 위 표시의 바깥 선(밝은 색도 흰 바탕에서 보이게)
SLOT_GREY = "#8A8F99"      # 빈 자리 점선·자리 이름
ROBOT_DOT_RADIUS = 8       # 로봇 점 반지름(px)
ROBOT_HIT_RADIUS = 16      # 로봇 중심에서 이 거리(px) 안을 누르면 그 로봇(점 반지름 8보다 넓혀 누르기 쉽게)
SELECTED_RING_GAP = 4      # 고른 로봇 주황 고리와 점·네모 사이 틈(px)


def _ink(color: QColor) -> QColor:
    """색 면 위 글자 색: 밝은 면이면 검정, 어두운 면이면 흰색."""
    luminance = 0.299 * color.red() + 0.587 * color.green() + 0.114 * color.blue()
    return QColor("#111318" if luminance > 150 else "#FFFFFF")


def load_map(yaml_path: Path) -> tuple[QImage | None, str]:
    """Nav2 YAML의 이미지·해상도·원점을 읽고 점유 그레이스케일을 흑백으로 변환한다."""
    image, description, _, _ = _load_map(yaml_path)
    return image, description


def _load_map(yaml_path: Path) -> tuple[QImage | None, str, float, tuple[float, ...]]:
    try:
        content = yaml_path.read_text(encoding="utf-8")
        values = {}
        for line in content.splitlines():
            match = re.match(r"^\s*(image|resolution|origin|negate|occupied_thresh|free_thresh):\s*(.*?)\s*$", line)
            if match:
                values[match.group(1)] = match.group(2)
        image_name = values["image"].strip("'\"")
        resolution = float(values["resolution"])
        origin = tuple(float(value.strip()) for value in values["origin"].strip("[]").split(","))
        if resolution <= 0 or len(origin) != 3:
            raise ValueError("잘못된 해상도 또는 원점")
        source = QImage(str((yaml_path.parent / image_name).resolve()))
        if source.isNull():
            raise ValueError("지도 이미지 읽기 실패")
        gray = source.convertToFormat(QImage.Format.Format_Grayscale8)
        source_pixels = bytes(gray.constBits())
        pixels = bytearray(gray.width() * gray.height())
        negate = int(values.get("negate", "0")) != 0
        occupied = float(values.get("occupied_thresh", "0.65"))
        free = float(values.get("free_thresh", "0.196"))
        for y in range(gray.height()):
            for x in range(gray.width()):
                probability = source_pixels[y * gray.bytesPerLine() + x] / 255.0
                if negate:
                    probability = 1.0 - probability
                pixels[y * gray.width() + x] = 0 if probability <= 1 - occupied else 255 if probability >= 1 - free else 128
        rendered = QImage(bytes(pixels), gray.width(), gray.height(), gray.width(),
                          QImage.Format.Format_Grayscale8).copy()
        description = f"{yaml_path.stem} · {resolution:g} m/px · 원점 ({origin[0]:g}, {origin[1]:g}) m"
        return rendered, description, resolution, origin
    except (OSError, KeyError, ValueError, TypeError) as exc:
        return None, f"지도 파일을 읽지 못했습니다: {exc}", 0.0, ()


class StaticMap(QWidget):
    """창고 지도 한 장. 지도 이미지 위에 경로·빈 자리·파레트·로봇을 차례로 겹쳐 그린다."""

    robot_clicked = Signal(str)   # 로봇 점(또는 운반 중 네모)을 눌렀다: 그 로봇 일련번호

    def __init__(self, yaml_path: Path, parent=None, *, preview_pose: tuple[float, float, float] | None = None) -> None:
        """preview_pose는 지도 좌표(m·rad)를 사용한 모의 렌더 확인용이다."""
        super().__init__(parent)
        self.image, self.description, self._resolution, self._origin = _load_map(yaml_path)
        self.map_id = yaml_path.stem
        # 빈 자리 이름 글자 자리를 고를 때 읽는 지도 회색 값(한 줄 bytesPerLine 바이트)
        self._occupancy = bytes(self.image.constBits()) if self.image is not None else b""
        self._robot_poses = (preview_pose,) if preview_pose is not None else ()
        self._path: tuple[tuple[float, float], ...] = ()
        self._order_segments = ()
        self._segment_colors: tuple[int, ...] = ()
        self._robot_markers: tuple[RobotMarker, ...] = ()
        self._pallet_markers: tuple[PalletMarker, ...] = ()
        self._slot_markers: tuple[SlotMarker, ...] = ()
        self._park_markers: tuple[SlotMarker, ...] = ()
        self._charger_markers: tuple[ChargerMarker, ...] = ()
        self._selected_serial: str | None = None   # 카메라 창에 띄운 로봇(주황 고리)
        self._hover_serial: str | None = None
        self.setMouseTracking(True)   # 누르지 않고 올려도 손 모양·도움말을 보인다
        self.setMinimumHeight(300)
        self.setAccessibleName("창고 후보 지도")

    def set_robot_poses(self, poses: tuple[tuple[float, float, float], ...]) -> None:
        if poses != self._robot_poses:
            self._robot_poses = poses
            self.update()

    def set_path(self, points: tuple[tuple[float, float], ...]) -> None:
        if points != self._path:
            self._path = points
            self.update()

    def set_order_segments(self, segments, colors: tuple[int, ...] = ()) -> None:
        """주문 경로 구간 (시작, 끝, 대략 경로, 남은 구간) 묶음. colors는 구간별 로봇 색 번호(#848, 없으면 옛 색)."""
        colors = tuple(colors) if len(colors) == len(segments) else ()
        if (segments, colors) != (self._order_segments, self._segment_colors):
            self._order_segments, self._segment_colors = segments, colors
            self.update()

    def set_robot_markers(self, robots: tuple[RobotMarker, ...]) -> None:
        """로봇별 색으로 그릴 로봇(#848). 운반 중이면 로봇 점 대신 파레트 네모를 그린다."""
        if robots != self._robot_markers:
            self._robot_markers = robots
            self._describe()
            self.update()

    def set_pallet_markers(self, pallets: tuple[PalletMarker, ...], empty_slots: tuple[SlotMarker, ...] = ()) -> None:
        """자리에 놓인 파레트(상태 색 네모)와 빈 자리(회색 점선 네모)(#847)."""
        if (pallets, empty_slots) != (self._pallet_markers, self._slot_markers):
            self._pallet_markers, self._slot_markers = pallets, empty_slots
            self._describe()
            self.update()

    def set_site_markers(self, park_slots: tuple[SlotMarker, ...] = (), chargers: tuple[ChargerMarker, ...] = ()) -> None:
        """로봇이 서는 자리: 대기 자리(빈 자리처럼 점선 네모)와 충전소(번개 표시)."""
        if (park_slots, chargers) != (self._park_markers, self._charger_markers):
            self._park_markers, self._charger_markers = park_slots, chargers
            self.update()

    def set_selected_robot(self, serial: str | None) -> None:
        """카메라 창에 띄운 로봇을 주황 고리로 표시한다. None 이면 고리를 지운다."""
        if serial != self._selected_serial:
            self._selected_serial = serial
            self.update()

    def robot_at(self, point: QPointF) -> str | None:
        """화면 점 point 에 있는 로봇 일련번호. 지도 밖·로봇 없음이면 None. 겹치면 가장 가까운 로봇."""
        target = self._target_rect()
        if target is None:
            return None
        side = self._pallet_side(target)
        best = None
        for robot in self._robot_markers:
            center = self._map_point(robot.x, robot.y, target)
            if not target.contains(center):
                continue   # 그리지 않은 로봇은 누를 수 없다
            # 운반 중 네모가 판정 원보다 크면 네모 모서리까지 닿게 넓힌다
            reach = max(ROBOT_HIT_RADIUS, (side + 4) / 2 * 2 ** 0.5) if robot.carried else ROBOT_HIT_RADIUS
            distance = ((point.x() - center.x()) ** 2 + (point.y() - center.y()) ** 2) ** 0.5
            if distance <= reach and (best is None or distance < best[0]):
                best = (distance, robot.serial)
        return best[1] if best else None

    def mouseMoveEvent(self, event) -> None:  # noqa: N802
        """로봇 위에서는 손 모양 커서와 「… 카메라 보기」 도움말을 보인다."""
        serial = self.robot_at(event.position())
        if serial != self._hover_serial:
            self._hover_serial = serial
            if serial is None:
                self.unsetCursor()
                QToolTip.hideText()
            else:
                self.setCursor(Qt.CursorShape.PointingHandCursor)
                QToolTip.showText(event.globalPosition().toPoint(), f"{serial} 카메라 보기", self)
        super().mouseMoveEvent(event)

    def leaveEvent(self, event) -> None:  # noqa: N802
        """지도 밖으로 나가면 손 모양을 되돌린다."""
        self._hover_serial = None
        self.unsetCursor()
        super().leaveEvent(event)

    def mousePressEvent(self, event) -> None:  # noqa: N802
        """왼쪽 단추로 로봇을 누르면 robot_clicked 를 낸다. 빈 곳은 아무 일도 하지 않는다."""
        if event.button() == Qt.MouseButton.LeftButton:
            serial = self.robot_at(event.position())
            if serial is not None:
                self.robot_clicked.emit(serial)
                event.accept()
                return
        super().mousePressEvent(event)

    def _target_rect(self) -> QRectF | None:
        """지도 이미지가 그려지는 화면 사각형(paintEvent 와 같은 계산). 지도가 없으면 None."""
        if self.image is None:
            return None
        area = QRectF(self.rect()).adjusted(12, 12, -12, -12)
        size = self.image.size().scaled(area.size().toSize(), Qt.AspectRatioMode.KeepAspectRatio)
        target = QRectF(0, 0, size.width(), size.height())
        target.moveCenter(area.center())
        return target

    def _describe(self) -> None:
        """색에 기대지 않는 글(로봇 이름·파레트 이름·자리·상태)을 접근성 설명에 둔다."""
        parts = [f"로봇 {robot.serial}" + (f" {robot.carried} 운반 중" if robot.carried else "") + " (누르면 카메라 영상)"
                 for robot in self._robot_markers]
        parts += [f"파레트 {pallet.pallet_id} {pallet.slot_id} {pallet.state_text}" for pallet in self._pallet_markers]
        self.setAccessibleDescription(" · ".join(parts))

    def paintEvent(self, event) -> None:  # noqa: N802
        with QPainter(self) as painter:
            area = QRectF(self.rect()).adjusted(12, 12, -12, -12)
            painter.fillRect(area, QColor(theme.BG))
            if self.image is None:
                painter.setPen(QColor(theme.DIM))
                painter.drawText(area, Qt.AlignmentFlag.AlignCenter | Qt.TextFlag.TextWordWrap,
                                 self.description)
                return
            painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, False)
            target = self._target_rect()
            painter.drawImage(target, self.image)
            painter.setClipRect(target)
            colors = self._segment_colors or (None,) * len(self._order_segments)
            for (start, end, approximate, remaining), color_index in zip(self._order_segments, colors):
                if color_index is not None:
                    # 로봇 색(#848): 남은 구간은 진하게, 지난 구간은 같은 색을 흐리게
                    color = QColor(robot_color(color_index, theme.name))
                    if not remaining:
                        color.setAlpha(90)
                    pen = QPen(color, 4 if remaining else 3)
                else:
                    pen = QPen(QColor("#a63e00" if remaining else "#666666"), 3)
                if approximate:
                    pen.setStyle(Qt.PenStyle.DashLine)
                painter.setPen(pen)
                painter.drawLine(self._map_point(*start, target), self._map_point(*end, target))
            if self._path:
                vertices = QPolygonF([self._map_point(x, y, target) for x, y in self._path])
                painter.setPen(QPen(QColor(theme.ACCENT), 3))
                painter.drawPolyline(vertices)
                painter.setBrush(QColor(theme.ACCENT))
                painter.drawEllipse(vertices[0], 4, 4)
                painter.setBrush(QColor(theme.BG))
                painter.drawEllipse(vertices[-1], 5, 5)
            painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
            side = self._pallet_side(target)
            for slot in self._slot_markers + self._park_markers:
                self._draw_empty_slot(painter, self._map_point(slot.x, slot.y, target), side, slot.slot_id, target)
            for charger in self._charger_markers:
                self._draw_charger(painter, self._map_point(charger.x, charger.y, target), side, charger, target)
            pallet_centers = []
            for pallet in self._pallet_markers:
                center = self._map_point(pallet.x, pallet.y, target) + QPointF(8, 8) * pallet.stack
                face = QColor(getattr(theme, PALLET_LEVEL_COLOR.get(pallet.level, "IDLE")))
                self._draw_pallet(painter, center, side, face, QColor(MARK_OUTLINE), 1.5, pallet.pallet_id)
                pallet_centers.append((pallet, center))
            robot_dots = []
            for robot in self._robot_markers:
                center = self._map_point(robot.x, robot.y, target)
                if target.contains(center):
                    self._draw_colored_robot(painter, center, side, robot)
                    if robot.serial == self._selected_serial:
                        self._draw_selected_ring(painter, center, side, robot.carried)
                    if not robot.carried:
                        robot_dots.append((center, robot.yaw - self._origin[2]))
            # 운반 전 로봇 점이 파레트 네모와 겹치면 가려진 파레트 이름을 네모 밖 이름표로 다시 보인다
            for pallet, center in pallet_centers:
                hits = [heading for dot, heading in robot_dots
                        if circle_hits_square(dot.x(), dot.y(), ROBOT_DOT_RADIUS, center.x(), center.y(), side / 2)]
                if hits:
                    self._draw_pallet_tag(painter, center, side, pallet.pallet_id, above=sin(hits[0]) <= 0)
            painter.setRenderHint(QPainter.RenderHint.Antialiasing, False)
            # 색 표시가 있는 로봇은 옛 파랑 표시를 겹쳐 그리지 않는다(이름 없는 로봇은 옛 표시로 남는다)
            colored = {(robot.x, robot.y, robot.yaw) for robot in self._robot_markers}
            for x, y, yaw in self._robot_poses:
                if (x, y, yaw) in colored:
                    continue
                center = self._map_point(x, y, target)
                if target.contains(center):
                    self._draw_robot(painter, center, yaw)

    def _map_point(self, x: float, y: float, target: QRectF) -> QPointF:
        origin_x, origin_y, origin_yaw = self._origin
        dx, dy = x - origin_x, y - origin_y
        c, s = cos(origin_yaw), sin(origin_yaw)
        column = (c * dx + s * dy) / self._resolution
        row_from_bottom = (-s * dx + c * dy) / self._resolution
        return QPointF(target.left() + column * target.width() / self.image.width(),
                       target.bottom() - row_from_bottom * target.height() / self.image.height())

    def _pallet_side(self, target: QRectF) -> float:
        """파레트 네모 한 변(px). 실제 파레트 0.48 m를 화면 크기로 바꾸되 18~30 px 안에 둔다."""
        pixels_per_m = target.width() / self.image.width() / self._resolution
        return max(18.0, min(30.0, 0.48 * pixels_per_m))

    @staticmethod
    def _small_font(painter: QPainter, size: int, bold: bool = True) -> QFontMetricsF:
        """작은 표시 글꼴을 걸고 글자 크기 재기를 돌려준다."""
        font = QFont(painter.font())
        font.setPixelSize(size)
        font.setBold(bold)
        painter.setFont(font)
        return QFontMetricsF(font)

    def _draw_empty_slot(self, painter: QPainter, center: QPointF, side: float, name: str, target: QRectF) -> None:
        """빈 자리·대기 자리: 회색 점선 네모 + 작은 자리 이름(자리는 _draw_site_label이 고른다)."""
        rect = QRectF(0, 0, side, side)
        rect.moveCenter(center)
        painter.setPen(QPen(QColor(SLOT_GREY), 1.2, Qt.PenStyle.DashLine))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawRect(rect)
        self._draw_site_label(painter, center, side, name, target, QColor(SLOT_GREY))

    def _draw_charger(self, painter: QPainter, center: QPointF, side: float, charger: ChargerMarker,
                      target: QRectF) -> None:
        """충전소: 실선 둥근 네모 안 번개 표시 + 「충전소」 이름. 충전 중 로봇이 곁에 있으면 초록으로 강조한다."""
        color = QColor(theme.OK) if charger.charging else QColor(SLOT_GREY)
        rect = QRectF(0, 0, side, side)
        rect.moveCenter(center)
        face = QColor(color)
        face.setAlpha(60 if charger.charging else 0)
        painter.setPen(QPen(color, 2.0 if charger.charging else 1.2))
        painter.setBrush(face)
        painter.drawRoundedRect(rect, 4, 4)

        # 번개: 네모 크기에 맞춘 여섯 꼭짓점 다각형(위 오른쪽 → 가운데 → 아래 왼쪽)
        unit = side / 2 * 0.75
        bolt = [(0.25, -1.0), (-0.45, 0.1), (-0.02, 0.1), (-0.25, 1.0), (0.45, -0.1), (0.02, -0.1)]
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(color)
        painter.drawPolygon(QPolygonF([center + QPointF(x * unit, y * unit) for x, y in bolt]))
        self._draw_site_label(painter, center, side, charger.label, target, color)

    def _draw_site_label(self, painter: QPainter, center: QPointF, side: float, name: str, target: QRectF,
                         color: QColor) -> None:
        """자리 이름. 네모 둘레 네 곳 중 지도 점유 칸(벽·벨트 검은 선)과 가장 덜 겹치는 쪽에 두고,
        지도 바탕색 반투명 바탕을 깔아 선 위에 걸쳐도 읽히게 한다."""
        metrics = self._small_font(painter, 9, bold=False)
        width, height = metrics.horizontalAdvance(name) + 4, metrics.height()
        candidates = dict(label_candidates(center.x(), center.y(), side / 2, width, height))

        # 글자 칸 후보를 영상 px로 바꿔 점유 칸 수를 세고 가장 적은 쪽을 고른다
        scale_x, scale_y = self.image.width() / target.width(), self.image.height() / target.height()
        scores = {
            label_side: occupied_count(self._occupancy, self.image.width(), self.image.height(),
                                       self.image.bytesPerLine(),
                                       ((left - target.left()) * scale_x, (top - target.top()) * scale_y,
                                        box_width * scale_x, box_height * scale_y))
            for label_side, (left, top, box_width, box_height) in candidates.items()
        }
        left, top, box_width, box_height = candidates[pick_label_side(scores)]
        label = QRectF(left, top, box_width, box_height)

        # 지도 빈 칸 색(흰색) 반투명 바탕 위에 글자
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor(255, 255, 255, 215))
        painter.drawRoundedRect(label, 3, 3)
        painter.setPen(color)
        painter.drawText(label, Qt.AlignmentFlag.AlignCenter, name)

    def _draw_pallet_tag(self, painter: QPainter, center: QPointF, side: float, name: str, above: bool) -> None:
        """로봇 점에 가린 파레트 이름을 네모 바로 위(로봇이 위를 보면 아래)에 흰 이름표로 보인다."""
        metrics = self._small_font(painter, 9)
        width, height = metrics.horizontalAdvance(name) + 8, metrics.height() + 2
        top = center.y() - side / 2 - 2 - height if above else center.y() + side / 2 + 2
        rect = QRectF(center.x() - width / 2, top, width, height)
        painter.setPen(QPen(QColor(MARK_OUTLINE), 1))
        painter.setBrush(QColor(255, 255, 255, 235))
        painter.drawRoundedRect(rect, 3, 3)
        painter.setPen(QColor(MARK_OUTLINE))
        painter.drawText(rect, Qt.AlignmentFlag.AlignCenter, name)

    def _draw_pallet(self, painter: QPainter, center: QPointF, side: float, face: QColor,
                     border: QColor, border_width: float, name: str) -> QRectF:
        """둥근 파레트 네모 + 가운데 이름."""
        rect = QRectF(0, 0, side, side)
        rect.moveCenter(center)
        painter.setPen(QPen(border, border_width))
        painter.setBrush(face)
        painter.drawRoundedRect(rect, 3, 3)
        painter.setPen(_ink(face))
        self._small_font(painter, 10 if len(name) <= 3 else 8)
        painter.drawText(rect, Qt.AlignmentFlag.AlignCenter, name)
        return rect

    def _draw_label(self, painter: QPainter, anchor: QPointF, text: str, face: QColor) -> None:
        """로봇 색 알약 이름표. anchor는 이름표 왼쪽 아래 모서리."""
        metrics = self._small_font(painter, 10)
        rect = QRectF(anchor.x(), anchor.y() - metrics.height() - 2, metrics.horizontalAdvance(text) + 10,
                      metrics.height() + 2)
        painter.setPen(QPen(QColor(MARK_OUTLINE), 1))
        painter.setBrush(face)
        painter.drawRoundedRect(rect, rect.height() / 2, rect.height() / 2)
        painter.setPen(_ink(face))
        painter.drawText(rect, Qt.AlignmentFlag.AlignCenter, text)

    def _draw_colored_robot(self, painter: QPainter, center: QPointF, side: float, robot: RobotMarker) -> None:
        """로봇 색 점·화살촉·이름표. 운반 중이면 점 대신 로봇 색 굵은 테두리의 파랑 파레트 네모."""
        color = QColor(robot_color(robot.color_index, theme.name))
        heading = robot.yaw - self._origin[2]
        direction = QPointF(cos(heading), -sin(heading))
        normal = QPointF(-direction.y(), direction.x())

        if robot.carried:
            rect = self._draw_pallet(painter, center, side + 4, QColor(theme.INFO), color, 3.5, robot.carried)
            reach = (side + 4) / 2 + 2
        else:
            painter.setPen(QPen(QColor(MARK_OUTLINE), 1.5))
            painter.setBrush(color)
            painter.drawEllipse(center, ROBOT_DOT_RADIUS, ROBOT_DOT_RADIUS)
            rect = QRectF(center.x() - ROBOT_DOT_RADIUS, center.y() - ROBOT_DOT_RADIUS,
                          2 * ROBOT_DOT_RADIUS, 2 * ROBOT_DOT_RADIUS)
            reach = 9

        # 진행 방향 화살촉(로봇 색)
        base = center + reach * direction
        tip = center + (reach + 8) * direction
        painter.setPen(QPen(QColor(MARK_OUTLINE), 1))
        painter.setBrush(color)
        painter.drawPolygon(QPolygonF([tip, base + 5 * normal, base - 5 * normal]))

        self._draw_label(painter, QPointF(rect.right() + 4, rect.top() + 2), robot.label, color)

    @staticmethod
    def _draw_selected_ring(painter: QPainter, center: QPointF, side: float, carried: str | None) -> None:
        """카메라 창에 띄운 로봇 둘레의 주황 고리(운반 중이면 네모 둘레)."""
        painter.save()
        painter.setPen(QPen(QColor(theme.NEAR), 3))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        if carried:
            half = (side + 4) / 2 + SELECTED_RING_GAP
            painter.drawRoundedRect(QRectF(center.x() - half, center.y() - half, 2 * half, 2 * half), 4, 4)
        else:
            radius = ROBOT_DOT_RADIUS + SELECTED_RING_GAP
            painter.drawEllipse(center, radius, radius)
        painter.restore()

    def _draw_robot(self, painter: QPainter, center: QPointF, yaw: float) -> None:
        heading = yaw - self._origin[2]
        direction = QPointF(cos(heading), -sin(heading))
        side = QPointF(-direction.y(), direction.x())
        tip = center + 18 * direction
        base = center + 10 * direction
        color = QColor("#075bd7")
        painter.setPen(QPen(color, 3))
        painter.setBrush(color)
        painter.drawLine(center, base)
        painter.drawEllipse(center, 4, 4)
        painter.drawPolygon(QPolygonF([tip, base + 5 * side, base - 5 * side]))

