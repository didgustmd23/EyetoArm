"""물류 관제 「적재함 현황」 칸의 파레트별 칸(#845) GUI 시험. PySide6가 없으면 건너뛴다."""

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


def pallet(pallet_id, state, slot_id, robot, counts):
    """상자 개수·상한 쌍으로 파레트 하나를 만든다. 상자가 둘이면 볼트 A·B, 하나면 너트."""
    parts = ("BOLT_A", "BOLT_B") if len(counts) == 2 else ("NUT",)
    return {"pallet_id": pallet_id, "state": state, "slot_id": slot_id, "on_robot_serial": robot,
            "bins": [{"bin_id": f"{pallet_id}/{part.lower()}", "part_class": part, "count": count,
                      "max_count": max_count} for part, (count, max_count) in zip(parts, counts)]}


def screen_display():
    """그림과 같은 값: P2 CELL_2 분류 중 5/10·5/10, P1 amr_1 운반 중 0/10·0/10, PN CELL_NUT 분류 중 9/10."""
    status = json.loads((EXAMPLES / "status_running.json").read_text(encoding="utf-8"))
    status["pallets"] = [
        pallet("P2", "ACTIVE", "CELL_2", "", ((5, 10), (5, 10))),
        pallet("P1", "IN_TRANSIT", "", "amr_1", ((0, 10), (0, 10))),
        pallet("PN", "ACTIVE", "CELL_NUT", "", ((9, 10),)),
    ]
    return LogisticsDisplay.from_status(status)


def test_panels_show_header_badges_and_bin_rows(app):
    """파레트마다 칸 하나에 이름·자리·상태 배지, 상자마다 부품·n / max 줄이 나온다."""
    panels = gui.PalletPanelList()
    panels.set_cards(screen_display().pallet_cards)

    p2, p1, pn = panels.panels
    assert (p2.name.text(), p2.place.text(), p2.state_badge.text()) == ("파레트 P2", "CELL_2", "분류 중")
    assert [label.text() for label in p2.parts] == ["볼트 A", "볼트 B"]
    assert [label.text() for label in p2.counts] == ["5 / 10", "5 / 10"]
    assert p2.near_full_badge.isHidden()
    assert (p1.place.text(), p1.state_badge.text()) == ("이동 중 · amr_1", "운반 중")
    assert [label.text() for label in pn.counts] == ["9 / 10"]
    assert not pn.near_full_badge.isHidden()
    assert all(panel.full_badge.isHidden() for panel in panels.panels)


def test_full_bin_shows_red_full_badge_instead_of_near_full(app):
    """상자 하나가 가득(10/10)이면 머리에 빨강 「가득 참」만, FULL_WAITING이면 상태 배지 하나만 보인다."""
    status = json.loads((EXAMPLES / "status_running.json").read_text(encoding="utf-8"))
    status["pallets"] = [
        pallet("P1", "IN_TRANSIT", "", "amr_1", ((10, 10), (9, 10))),
        pallet("P2", "FULL_WAITING", "CELL_2", "", ((10, 10), (6, 10))),
    ]
    panels = gui.PalletPanelList()
    panels.set_cards(LogisticsDisplay.from_status(status).pallet_cards)

    p1, p2 = panels.panels
    assert not p1.full_badge.isHidden() and p1.near_full_badge.isHidden()
    assert theme.FAIL in p1.full_badge.styleSheet()
    assert p2.full_badge.isHidden() and p2.near_full_badge.isHidden()
    assert p2.state_badge.text() == "가득 참·교체 대기"
    assert theme.TEXT in p2.counts[1].styleSheet() and theme.FAIL in p2.counts[0].styleSheet()


def test_panel_colors_follow_level_and_theme(app):
    """주황 이상 개수는 그 색이고, 운반 중 칸은 흐린 글자, 배지 색은 테마를 따라간다."""
    panels = gui.PalletPanelList()
    panels.set_cards(screen_display().pallet_cards)
    try:
        for name in ("light", "dark"):
            theme.apply(name)
            for panel in panels.panels:
                panel.refresh_theme()
            p2, p1, pn = panels.panels
            assert theme.NEAR_INK in pn.counts[0].styleSheet()
            assert theme.NEAR in pn.near_full_badge.styleSheet()
            assert theme.TEXT in p2.counts[0].styleSheet()
            assert theme.IDLE in p1.name.styleSheet()
            assert theme.INFO in p1.state_badge.styleSheet()
            assert theme.OK in p2.state_badge.styleSheet()
    finally:
        theme.apply(theme.DEFAULT_THEME)


def test_panel_accessible_name_is_existing_bin_text(app):
    """칸 접근성 이름은 그 파레트의 기존 상자 글이다."""
    display = screen_display()
    panels = gui.PalletPanelList()
    panels.set_cards(display.pallet_cards)
    assert panels.panels[0].accessibleName() == "\n".join(display.bins[:2])
    assert panels.panels[2].accessibleName() == display.bins[4]


def test_panels_rebuild_when_shape_changes_and_hide_old(app):
    """파레트 구성이 바뀌면 칸을 다시 만들고, 옛 칸은 지우기 전에 바로 숨긴다. 빈 목록이면 전체를 숨긴다."""
    display = screen_display()
    panels = gui.PalletPanelList()
    panels.set_cards(display.pallet_cards)
    first = panels.panels[0]

    panels.set_cards(display.pallet_cards)
    assert panels.panels[0] is first   # 구성이 같으면 칸을 다시 쓴다

    panels.set_cards(display.pallet_cards[:1])
    assert len(panels.panels) == 1
    assert first.isHidden()

    panels.set_cards(())
    assert panels.panels == []
    assert panels.isHidden()


def test_window_swaps_bin_text_and_panels(app):
    """창은 파레트가 있으면 칸·범례를 보이고 기존 글을 숨기며, 없거나 지우면 기존 글로 돌아간다."""
    window = gui.MainWindow(DemoLink(), DemoView(), demo=True)
    try:
        window._render_logistics(screen_display())
        assert not window.logistics_pallets.isHidden()
        assert window.logistics_bin_count.isHidden()
        assert window.logistics_pallets.legend.text() == gui.BIN_LEGEND

        window._render_logistics(LogisticsDisplay("운영 중", (), (), (), ()))
        assert window.logistics_pallets.isHidden()
        assert window.logistics_bin_count.text() == "표시할 적재함이 없습니다."
        assert not window.logistics_bin_count.isHidden()

        window._render_logistics(screen_display())
        window._clear_logistics_data()
        assert window.logistics_pallets.isHidden()
        assert not window.logistics_bin_count.isHidden()
    finally:
        window.close()
        app.processEvents()
