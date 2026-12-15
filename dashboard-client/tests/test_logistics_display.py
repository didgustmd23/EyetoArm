import json
from pathlib import Path

import pytest

from eyetoarm.gui.logistics import (
    PALLET_STATE_BADGES, SCENES, LogisticsDisplay, bin_level, load_example, map_robot_poses,
)


def test_map_pose_requires_current_localization_and_matching_map():
    robot = {"connection": "ONLINE", "stale": False, "localized": True,
             "map_id": "warehouse", "x": 1.0, "y": 2.0, "theta": 0.5}
    invalid = [dict(robot, stale=True), dict(robot, localized=False),
               dict(robot, connection="OFFLINE"), dict(robot, map_id="classroom"),
               dict(robot, x=float("nan")), dict(robot, theta=True), dict(robot, y=10**400)]
    assert map_robot_poses([*invalid, robot], "warehouse") == ((1.0, 2.0, 0.5),)


EXAMPLES = Path(__file__).resolve().parents[2] / "docs" / "protocol" / "examples" / "agent_status"


def status_with_robot(**updates):
    status = json.loads((EXAMPLES / "status_running.json").read_text(encoding="utf-8"))
    status["robots"][0].update(updates)
    return status


def robot_line(**updates):
    return LogisticsDisplay.from_status(status_with_robot(**updates)).robots[0]


def test_stale_robot_does_not_claim_current_motion_or_pose():
    line = robot_line(stale=True)
    assert "오래된 상태" in line
    assert "주행 상태 미확인" in line
    assert "마지막 위치(현재 위치 아님)" in line
    assert "주행 중" not in line
    assert "위치 (0.19, -0.50)" not in line


def test_disconnected_robot_does_not_claim_motion_or_order_active():
    line = robot_line(connection="CONNECTION_BROKEN", stale=False)
    assert "연결 끊김" in line
    assert "주행 상태 미확인" in line
    assert "주문 상태 미확인" in line
    assert "주행 중" not in line
    assert "주문 T3#1" not in line


def test_unlocalized_robot_and_unknown_connection_are_explicit():
    line = robot_line(connection="MYSTERY", localized=False, stale=False)
    assert "연결 상태 미확인(MYSTERY)" in line
    assert "위치 미확정" in line


def test_invalid_battery_and_unpaired_error_levels_do_not_break_display():
    line = robot_line(state_of_charge=101, error_types=["NODE_UNREACHABLE", "CUSTOM"],
                      error_levels=["WARNING"], stale=False)
    assert "배터리 미확인" in line
    assert "NODE_UNREACHABLE (WARNING), CUSTOM" in line


def test_robot_missing_from_status_is_reported_by_empty_robot_list():
    status = json.loads((EXAMPLES / "status_running.json").read_text(encoding="utf-8"))
    status["robots"] = []
    assert LogisticsDisplay.from_status(status).robots == ()


def test_all_logistics_scenes_load_with_pallet_bin_lists():
    for _, filename in SCENES:
        assert load_example(filename).mode


def test_pallet_lines_show_location_state_robot_and_fullness():
    status = json.loads((EXAMPLES / "status_running.json").read_text(encoding="utf-8"))
    display = LogisticsDisplay.from_status(status)
    transit_line = next(line for line in display.bins if "파레트 P1" in line)

    assert "운반 로봇 amr_1" in transit_line
    assert "IN_TRANSIT" in transit_line
    assert any("가득 참" in line for line in display.bins)


def test_full_waiting_nut_bin_requests_manual_empty_confirmation():
    status = json.loads((EXAMPLES / "status_running.json").read_text(encoding="utf-8"))
    nut_pallet = next(p for p in status["pallets"] if p["slot_id"] == "CELL_NUT")
    nut_pallet["state"] = "FULL_WAITING"

    display = LogisticsDisplay.from_status(status)

    assert any("\ub108\ud2b8 \uc0c1\uc790 \ube44\uc6b0\uae30" in alert for alert in display.alerts)
    assert any("PN/sort_bin_nut" in line for line in display.bins)


def test_stale_estop_scene_marks_motion_pose_and_errors_as_last_seen():
    line = load_example("status_stale_estop.json").robots[0]
    assert "오래된 상태" in line
    assert "주행 상태 미확인" in line
    assert "마지막 위치(현재 위치 아님)" in line
    assert "비상정지(마지막 수신 기준)" in line
    assert "오류 NODE_UNREACHABLE (CRITICAL) (마지막 수신 기준)" in line
    assert "주행 중" not in line


def test_unlocalized_scene_does_not_show_last_coordinates_as_current():
    line = load_example("status_unlocalized.json").robots[0]
    assert "위치 미확정" in line
    assert "위치 (0.19, -0.50)" not in line


def test_fresh_estop_error_scene_shows_current_reported_status():
    line = load_example("status_estop_error.json").robots[0]
    assert "비상정지" in line
    assert "비상정지(마지막 수신 기준)" not in line
    assert "오류 NODE_UNREACHABLE (CRITICAL)" in line


# ── 로봇 칩 값(#844) ────────────────────────────────────────────────────────

def robot_card(**updates):
    """예제 정상 운영 상태의 첫 로봇을 고친 뒤 칩 값을 돌려준다."""
    return LogisticsDisplay.from_status(status_with_robot(**updates)).robot_cards[0]


@pytest.mark.parametrize("soc, level", [
    (100, "ok"), (50, "ok"), (49.9, "warn"), (20, "warn"), (19.9, "low"), (0, "low"),
])
def test_robot_card_battery_level_boundaries(soc, level):
    """배터리 50% 이상 ok, 20 이상 50 미만 warn, 20 미만 low로 나눈다(경계값 포함)."""
    card = robot_card(state_of_charge=soc)
    assert card.battery_pct == float(soc)
    assert card.level == level


@pytest.mark.parametrize("soc", [None, -1, -0.1, 100.1, 101, float("nan"), float("inf"), True, "50", 10**400])
def test_robot_card_rejects_invalid_battery_values(soc):
    """값 없음·음수·100 초과·NaN·무한대·bool·문자열·거대 정수는 잔량으로 쓰지 않고 unknown으로 둔다."""
    card = robot_card(state_of_charge=soc)
    assert card.battery_pct is None
    assert card.level == "unknown"


def test_robot_card_fresh_robot_shows_motion_order_and_position():
    """새 상태·ONLINE·위치 확정 로봇은 주행·주문·소수 둘째 자리 위치를 보인다."""
    card = robot_card(x=-0.6, y=2.8, charging=False)
    assert (card.serial, card.connection, card.motion, card.order) == ("amr_1", None, "주행 중", "주문 T1#1")
    assert card.position == "(-0.60, 2.80)"
    assert card.position_note == ""
    assert card.charging is False
    assert card.estop is False
    assert card.stale is False


def test_robot_card_idle_robot_without_order():
    """정지해 있고 주문이 없는 로봇은 「정지」「주문 없음」으로 보인다."""
    card = robot_card(driving=False, order_id=None, state_of_charge=28, charging=True)
    assert (card.motion, card.order) == ("정지", "주문 없음")
    assert card.charging is True
    assert card.level == "warn"


def test_robot_card_stale_hides_current_state_and_greys_battery():
    """오래된 상태는 잔량 값이 있어도 unknown이고, 주행·주문·충전·위치를 현재 값으로 주장하지 않는다."""
    card = robot_card(stale=True, state_of_charge=80, charging=True)
    assert card.stale is True
    assert card.connection == "오래된 상태"
    assert (card.motion, card.order) == ("주행 상태 미확인", "주문 상태 미확인")
    assert card.battery_pct == 80.0
    assert card.level == "unknown"
    assert card.charging is False
    assert card.position is None
    assert card.position_note == "마지막 위치(현재 위치 아님)"


def test_robot_card_disconnected_robot_does_not_claim_charging_or_position():
    """연결 끊긴 로봇은 연결 글을 보이고 충전·위치를 주장하지 않는다."""
    card = robot_card(connection="CONNECTION_BROKEN", charging=True)
    assert card.connection == "연결 끊김"
    assert card.motion == "주행 상태 미확인"
    assert card.charging is False
    assert card.position is None


@pytest.mark.parametrize("stale", [False, True])
def test_robot_card_estop_is_shown_fresh_or_stale(stale):
    """비상정지는 새 상태든 오래된 상태든 칩에 표시한다."""
    assert robot_card(estop=True, stale=stale).estop is True


@pytest.mark.parametrize("updates, note", [
    ({"localized": False}, "위치 미확정"),
    ({"x": float("nan")}, "위치 미확인"),
    ({"y": True}, "위치 미확인"),
    ({"map_id": ""}, "위치 미확인"),
])
def test_robot_card_position_requires_localized_finite_coordinates(updates, note):
    """위치는 위치 확정·유한한 좌표·지도 이름이 모두 있을 때만 보이고, 아니면 대신 쓸 글을 둔다."""
    card = robot_card(**updates)
    assert card.position is None
    assert card.position_note == note


def test_robot_cards_follow_robot_lines_and_summary_matches():
    """칩 값은 한 줄 글과 같은 순서·개수이고, 요약 글은 한 줄 글과 같다."""
    status = status_with_robot()
    status["robots"].append(dict(status["robots"][0], serial="amr_2", state_of_charge=28, charging=True))
    display = LogisticsDisplay.from_status(status)
    assert len(display.robot_cards) == len(display.robots) == 2
    assert [card.summary for card in display.robot_cards] == list(display.robots)
    assert display.robot_cards[1].serial == "amr_2"


def test_logistics_display_without_robot_cards_keeps_old_constructor():
    """robot_cards를 주지 않고 만든 LogisticsDisplay는 빈 칩 튜플을 갖는다(기존 생성 방식 보호)."""
    display = LogisticsDisplay("운영 중", (), (), (), ())
    assert display.robot_cards == ()


# ── 적재함 파레트 칸 값(#845) ───────────────────────────────────────────────


def pallet_status(pallets):
    """예제 정상 운영 상태의 파레트 목록만 바꿔 표시 값을 만든다."""
    status = status_with_robot()
    status["pallets"] = pallets
    return LogisticsDisplay.from_status(status)


def pallet(pallet_id="P2", state="ACTIVE", slot_id="CELL_2", robot="", counts=((5, 10), (5, 10))):
    """상자 개수·상한 쌍으로 파레트 하나를 만든다. 상자가 둘이면 볼트 A·B, 하나면 너트."""
    parts = ("BOLT_A", "BOLT_B") if len(counts) == 2 else ("NUT",)
    return {"pallet_id": pallet_id, "state": state, "slot_id": slot_id, "on_robot_serial": robot,
            "bins": [{"bin_id": f"{pallet_id}/{part.lower()}", "part_class": part, "count": count,
                      "max_count": max_count} for part, (count, max_count) in zip(parts, counts)]}


@pytest.mark.parametrize("state, label, level", [
    ("ACTIVE", "분류 중", "ok"),
    ("IN_TRANSIT", "운반 중", "info"),
    ("STAGED", "대기", "idle"),
    ("FULL_WAITING", "가득 참·교체 대기", "fail"),
    ("EMPTY_READY", "비움 완료", "idle"),
    ("AT_DRAIN", "비우는 곳 도착", "idle"),
    ("EMPTIED", "비움 처리 중", "idle"),
    ("SOMETHING_NEW", "SOMETHING_NEW", "idle"),
    ("", "상태 미확인", "idle"),
])
def test_pallet_state_badge_names_and_colors(state, label, level):
    """파레트 상태 코드는 한국어 배지·색 등급으로 바뀌고, 모르는 코드는 원문 그대로 회색이다."""
    card = pallet_status([pallet(state=state)]).pallet_cards[0]
    assert (card.state, card.state_label, card.state_level) == (state, label, level)


def test_pallet_state_badges_cover_every_central_agent_state():
    """배지 표는 central_agent PalletState.ALL의 일곱 상태를 모두 갖는다(model.py와 같은 목록)."""
    assert set(PALLET_STATE_BADGES) == {
        "EMPTY_READY", "STAGED", "ACTIVE", "FULL_WAITING", "IN_TRANSIT", "AT_DRAIN", "EMPTIED"}


@pytest.mark.parametrize("count, max_count, state, level", [
    (0, 10, "ACTIVE", "ok"),
    (7, 10, "ACTIVE", "ok"),
    (8, 10, "ACTIVE", "warn"),
    (9, 10, "ACTIVE", "warn"),
    (10, 10, "ACTIVE", "full"),
    (11, 10, "ACTIVE", "full"),
    (3, 10, "FULL_WAITING", "ok"),
    (6, 10, "FULL_WAITING", "ok"),
    (8, 10, "FULL_WAITING", "warn"),
    (10, 10, "FULL_WAITING", "full"),
    (5, 0, "ACTIVE", "unknown"),
    (5, -1, "ACTIVE", "unknown"),
    ("5", 10, "ACTIVE", "unknown"),
    (5, "10", "ACTIVE", "unknown"),
    (5.0, 10, "ACTIVE", "unknown"),
    (True, 10, "ACTIVE", "unknown"),
    (None, 10, "ACTIVE", "unknown"),
    (-1, 10, "ACTIVE", "unknown"),
])
def test_bin_level_boundaries(count, max_count, state, level):
    """막대 등급: 80% 미만 ok, 80% 이상 warn, 상한 이상 full(FULL_WAITING이어도 비율대로), 정수 아님·상한 0 이하는 unknown."""
    assert bin_level(count, max_count, state) == level


def test_full_waiting_with_bad_count_stays_unknown():
    """FULL_WAITING이라도 개수가 정수가 아니면 막대를 그릴 수 없으므로 unknown이다."""
    assert bin_level("x", 10, "FULL_WAITING") == "unknown"


@pytest.mark.parametrize("counts, near_full", [
    (((5, 10), (5, 10)), False),
    (((5, 10), (8, 10)), True),
    (((10, 10), (5, 10)), False),
    (((9, 10),), True),
])
def test_near_full_badge_when_any_bin_is_warn(counts, near_full):
    """파레트 안 상자 하나라도 주황(80% 이상, 가득 전)이면 「거의 참」 배지를 단다."""
    assert pallet_status([pallet(counts=counts)]).pallet_cards[0].near_full is near_full


@pytest.mark.parametrize("state, counts, full, near_full", [
    ("IN_TRANSIT", ((10, 10), (9, 10)), True, False),
    ("ACTIVE", ((9, 10), (5, 10)), False, True),
    ("ACTIVE", ((5, 10), (5, 10)), False, False),
    ("ACTIVE", ((11, 10), (2, 10)), True, False),
    ("FULL_WAITING", ((10, 10), (5, 10)), False, False),
    ("FULL_WAITING", ((9, 10), (6, 10)), False, False),
])
def test_header_badge_full_wins_over_near_full(state, counts, full, near_full):
    """상자 하나라도 가득이면 「가득 참」만, 주황만 있으면 「거의 참」, FULL_WAITING이면 상태 배지에 맡기고 둘 다 끈다."""
    card = pallet_status([pallet(state=state, counts=counts)]).pallet_cards[0]
    assert (card.full, card.near_full) == (full, near_full)


def test_pallet_in_transit_shows_robot_instead_of_slot():
    """운반 중 파레트는 「이동 중 · 로봇」을 갖고, 자리가 없으면 「자리 미확인」이다."""
    card = pallet_status([pallet("P1", "IN_TRANSIT", "", "amr_1", ((0, 10), (0, 10)))]).pallet_cards[0]
    assert card.on_robot == "이동 중 · amr_1"
    assert card.slot == "자리 미확인"
    assert [(row.part, row.count, row.max_count, row.level) for row in card.bins] == [
        ("볼트 A", 0, 10, "ok"), ("볼트 B", 0, 10, "ok")]


def test_pallet_at_slot_has_no_robot_text():
    """자리에 놓인 파레트는 운반 글이 없고 자리 이름을 그대로 갖는다."""
    card = pallet_status([pallet()]).pallet_cards[0]
    assert card.on_robot is None
    assert card.slot == "CELL_2"


def test_pallet_cards_keep_order_and_summary_matches_bin_lines():
    """파레트 칸은 원문 순서이고, 요약 글은 그 파레트의 기존 상자 글을 이은 것이다."""
    display = pallet_status([pallet(), pallet("PN", slot_id="CELL_NUT", counts=((9, 10),))])
    assert [card.pallet_id for card in display.pallet_cards] == ["P2", "PN"]
    assert display.pallet_cards[0].summary == "\n".join(display.bins[:2])
    assert display.pallet_cards[1].summary == display.bins[2]
    assert display.pallet_cards[1].bins[0].part == "너트"


def test_theme_palettes_share_the_same_tokens():
    """라이트·다크 팔레트는 같은 색 이름(새 INFO 포함)을 갖는다."""
    from eyetoarm.gui.theme import PALETTES
    assert set(PALETTES["light"]) == set(PALETTES["dark"])
    assert "INFO" in PALETTES["light"]
