"""물류 관제 「E 서버 연결」 칸의 로봇별 세 줄 칩(#844) GUI 시험. PySide6가 없으면 건너뛴다."""

import json
import os
from pathlib import Path

import pytest

pytest.importorskip("PySide6")
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication  # noqa: E402

from eyetoarm.gui import theme  # noqa: E402
from eyetoarm.gui import window as gui  # noqa: E402
from eyetoarm.gui.demo import DemoLink, DemoView  # noqa: E402
from eyetoarm.gui.logistics import LogisticsDisplay  # noqa: E402

EXAMPLES = Path(__file__).resolve().parents[2] / "docs" / "protocol" / "examples" / "agent_status"


@pytest.fixture
def app():
    """offscreen QApplication 하나를 돌려준다."""
    return QApplication.instance() or QApplication([])


def two_robot_display():
    """amr_1(100%, 주행 중)과 amr_2(28%, 충전 중, 정지)를 담은 표시 값을 만든다."""
    status = json.loads((EXAMPLES / "status_running.json").read_text(encoding="utf-8"))
    first = dict(status["robots"][0], state_of_charge=100, x=-0.6, y=2.8)
    second = dict(first, serial="amr_2", driving=False, order_id=None, state_of_charge=28, charging=True,
                  x=-6.23, y=3.6)
    status["robots"] = [first, second]
    return LogisticsDisplay.from_status(status)


def test_chip_row_shows_three_lines_per_robot(app):
    """로봇마다 칩 하나에 이름·주행·주문, 잔량·충전, 위치 세 줄이 나온다."""
    row = gui.RobotChipRow()
    row.set_cards(two_robot_display().robot_cards)

    assert len(row.chips) == 2
    first, second = row.chips
    assert first.name.text() == "amr_1"
    assert "주행 중" in first.status.text() and "주문 T1#1" in first.status.text()
    assert first.percent.text() == "100%"
    assert first.charge.text() == "충전 안 함"
    assert first.position.text() == "위치 (-0.60, 2.80)"
    assert "정지" in second.status.text() and "주문 없음" in second.status.text()
    assert (second.percent.text(), second.charge.text()) == ("28%", "충전 중")
    assert first.estop.isHidden()


def test_chip_accessible_name_is_one_line_summary(app):
    """칩 접근성 이름은 기존 한 줄 요약 글과 같다."""
    display = two_robot_display()
    row = gui.RobotChipRow()
    row.set_cards(display.robot_cards)
    assert [chip.accessibleName() for chip in row.chips] == list(display.robots)


def test_chip_percent_uses_level_color_and_follows_theme(app):
    """잔량 글자는 단계 색(주의는 「거의 참」과 같은 주황)이고, 테마를 바꾼 뒤 refresh_theme 하면 새 테마 색이 된다."""
    row = gui.RobotChipRow()
    row.set_cards(two_robot_display().robot_cards)
    try:
        theme.apply("light")
        for chip in row.chips:
            chip.refresh_theme()
        assert theme.OK in row.chips[0].percent.styleSheet()
        assert theme.NEAR_INK in row.chips[1].percent.styleSheet()

        theme.apply("dark")
        for chip in row.chips:
            chip.refresh_theme()
        assert theme.OK in row.chips[0].percent.styleSheet()
        assert theme.NEAR_INK in row.chips[1].percent.styleSheet()
    finally:
        theme.apply(theme.DEFAULT_THEME)


def test_stale_estop_chip_is_grey_with_estop_label(app):
    """오래된 상태·비상정지 칩은 회색 글자와 「오래된 상태」, 빨간 「비상정지」를 보인다."""
    display = LogisticsDisplay.from_status(json.loads(
        (EXAMPLES / "status_stale_estop.json").read_text(encoding="utf-8")))
    row = gui.RobotChipRow()
    row.set_cards(display.robot_cards)
    chip = row.chips[0]

    assert "오래된 상태" in chip.status.text()
    assert not chip.estop.isHidden()
    assert theme.FAIL in chip.estop.styleSheet()
    assert theme.IDLE in chip.name.styleSheet()
    assert chip.charge.text() == "충전 미확인"


def test_chip_row_shrinks_and_hides_when_robots_disappear(app):
    """로봇 수가 줄면 칩도 줄고, 로봇이 없으면 칩 줄을 숨긴다."""
    display = two_robot_display()
    row = gui.RobotChipRow()
    row.set_cards(display.robot_cards)
    removed = row.chips[1]
    row.set_cards(display.robot_cards[:1])
    assert len(row.chips) == 1
    assert removed.isHidden()   # 지우기 예약만 된 칩이 이벤트 루프 전에도 보이지 않는다

    row.set_cards(())
    assert row.chips == []
    assert row.isHidden()


def test_window_swaps_text_and_chips(app):
    """창은 로봇이 있으면 칩을 보이고 글을 숨기며, 로봇이 없거나 지우면 글로 돌아간다."""
    window = gui.MainWindow(DemoLink(), DemoView(), demo=True)
    try:
        window._render_logistics(two_robot_display())
        assert not window.logistics_robot_chips.isHidden()
        assert window.logistics_robot_status.isHidden()
        assert len(window.logistics_robot_chips.chips) == 2

        empty = LogisticsDisplay("운영 중", (), (), (), ())
        window._render_logistics(empty)
        assert window.logistics_robot_chips.isHidden()
        assert window.logistics_robot_status.text() == "이동 로봇 상태가 없습니다."
        assert not window.logistics_robot_status.isHidden()

        window._render_logistics(two_robot_display())
        window._clear_logistics_data()
        assert window.logistics_robot_chips.isHidden()
        assert not window.logistics_robot_status.isHidden()
    finally:
        window.close()
        app.processEvents()
