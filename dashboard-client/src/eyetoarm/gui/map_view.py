"""Nav2 점유 지도에 로봇 자세와 계획 경로를 표시한다."""

from __future__ import annotations

import re
from math import cos, sin
from pathlib import Path

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QImage, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import QWidget

from eyetoarm.gui import theme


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
    def __init__(self, yaml_path: Path, parent=None, *, preview_pose: tuple[float, float, float] | None = None) -> None:
        """preview_pose는 지도 좌표(m·rad)를 사용한 모의 렌더 확인용이다."""
        super().__init__(parent)
        self.image, self.description, self._resolution, self._origin = _load_map(yaml_path)
        self.map_id = yaml_path.stem
        self._robot_poses = (preview_pose,) if preview_pose is not None else ()
        self._path: tuple[tuple[float, float], ...] = ()
        self._order_segments = ()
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

    def set_order_segments(self, segments) -> None:
        if segments != self._order_segments:
            self._order_segments = segments
            self.update()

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
            size = self.image.size().scaled(area.size().toSize(), Qt.AspectRatioMode.KeepAspectRatio)
            target = QRectF(0, 0, size.width(), size.height())
            target.moveCenter(area.center())
            painter.drawImage(target, self.image)
            painter.setClipRect(target)
            for start, end, approximate, remaining in self._order_segments:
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
            for x, y, yaw in self._robot_poses:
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

