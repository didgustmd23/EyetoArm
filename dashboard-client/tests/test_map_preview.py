"""D 창고 후보 지도에서 모의 자세의 위치와 방향을 픽셀로 확인한다."""

from math import pi
from pathlib import Path

import pytest
from PySide6.QtGui import QColor, QImage
from PySide6.QtWidgets import QApplication

from eyetoarm.gui import theme
from eyetoarm.gui.map_view import StaticMap
from eyetoarm.gui.route_demo import RouteDemo


MAP_PATH = (Path(__file__).resolve().parents[2] / "evaluation" / "logistics" /
            "map_coords" / "warehouse_slam_v1" / "map" / "sort_warehouse_racks_v1.yaml")
MARKER = QColor("#075bd7")


@pytest.fixture(scope="module")
def qt_app():
    app = QApplication.instance() or QApplication([])
    theme.apply("dark")
    return app


def render(size, pose=None):
    widget = StaticMap(MAP_PATH, preview_pose=pose)
    assert widget.image is not None
    assert (widget.image.width(), widget.image.height()) == (400, 400)
    widget.resize(*size)
    output = QImage(widget.size(), QImage.Format.Format_RGB32)
    widget.render(output)
    return output


@pytest.mark.parametrize(("yaw", "dx", "dy"), [(0, 1, 0), (pi / 2, 0, -1), (pi, -1, 0), (-pi / 2, 0, 1)])
@pytest.mark.parametrize(("size", "center"), [((424, 424), (112, 112)), ((824, 624), (262, 162))])
def test_mock_pose_renders_at_known_grid_point(qt_app, size, center, yaw, dx, dy):
    # 지도 왼쪽에서 2.5 m, 위쪽에서 2.5 m인 점. 두 창 크기의 예상 좌표는 고정값으로 대조한다.
    image = render(size, (-4.975, 2.5, yaw))
    x, y = center
    assert image.pixelColor(x, y) == MARKER
    assert image.pixelColor(x + 14 * dx, y + 14 * dy) == MARKER
    assert image.pixelColor(x - 14 * dx, y - 14 * dy) != MARKER


def test_outside_pose_keeps_static_map(qt_app):
    assert render((424, 424), (-8.0, 0.0, 0.0)) == render((424, 424))


def test_live_pose_moves_and_clears_overlay(qt_app):
    widget = StaticMap(MAP_PATH)
    widget.resize(424, 424)
    before = widget.grab().toImage()
    widget.set_robot_poses(((-4.975, 2.5, 0.0),))
    assert widget.grab().toImage().pixelColor(112, 112) == MARKER
    widget.set_robot_poses(((-3.975, 2.5, 0.0),))
    moved = widget.grab().toImage()
    assert moved.pixelColor(152, 112) == MARKER
    assert moved.pixelColor(112, 112) == before.pixelColor(112, 112)
    widget.set_robot_poses(())
    assert widget.grab().toImage() == before


def test_demo_path_replaces_and_clears_on_warehouse_map(qt_app):
    demo = RouteDemo(MAP_PATH)
    demo.resize(550, 550)
    demo.show()
    qt_app.processEvents()
    background = demo.map.grab().toImage()

    def advance():
        demo.advance.click()
        return demo.map.grab().toImage()

    first = advance()
    assert first != background
    replanned = advance()
    assert replanned != first
    assert advance() == replanned
    next_goal = advance()
    assert next_goal != replanned
    assert advance() == next_goal
    assert advance() == background
    demo.close()
