"""창고 지도 파레트·빈 자리·로봇 색 표시(#847·#848)의 순수 로직 시험. PySide6 없이 돈다."""

import colorsys
from pathlib import Path

import pytest

from eyetoarm.gui import theme
from eyetoarm.gui.map_overlay import (
    CHARGER_NEAR_M, PALLET_SLOT_KINDS, ROBOT_COLORS, LayoutTable, RobotColors, build_overlay, charger_markers,
    circle_hits_square, load_layout, parse_layout_text,
    label_candidates, occupied_count, pick_label_side, robot_color, split_route_segments,
)

LAYOUT_PATH = (Path(__file__).resolve().parents[2] / "evaluation" / "logistics" / "map_coords" /
               "warehouse_slam_v1" / "nav2" / "candidate_layout.yaml")
MAP_ID = "sort_warehouse_racks_v1"

SMALL_LAYOUT = """\
map_id: test_map   # 주석
slots:
  - slot_id: CELL_1
    kind: CELL
    pose: {x: 0.16, y: -0.50, theta: 0.0}   # 자리 주석
    classroom_pose: {x: 9.0, y: 9.0, theta: 0.0}
    bins:
      - {part_class: BOLT_A, ref_center_m: [0.2, -0.3, 0.1]}
  - slot_id: SHIP_1
    kind: DRAIN
    pose: {x: -6.175, y: -3.65, theta: -1.5708}
  - slot_id: PARK_A
    kind: PARK
    pose: {x: -0.30, y: 3.85, theta: 1.5708}
"""


def layout() -> LayoutTable:
    """시험용 작은 자리표."""
    table = parse_layout_text(SMALL_LAYOUT)
    assert table.ok, table.reason
    return table


def robot(serial, x=1.0, y=2.0, theta=0.5, **changes):
    """지도에 그릴 수 있는(새 상태·ONLINE·위치 확정) 로봇."""
    values = {"serial": serial, "connection": "ONLINE", "stale": False, "localized": True,
              "map_id": "test_map", "x": x, "y": y, "theta": theta}
    values.update(changes)
    return values


def pallet(pallet_id, state="ACTIVE", slot_id="CELL_1", on_robot=""):
    """AgentStatus pallets[] 한 개."""
    return {"pallet_id": pallet_id, "state": state, "slot_id": slot_id, "on_robot_serial": on_robot, "bins": []}


def overlay(robots=(), pallets=(), table=None, map_id="test_map", colors=None):
    """상태를 만들어 지도 표시 목록을 얻는다."""
    status = {"robots": list(robots), "pallets": list(pallets)}
    return build_overlay(status, table or layout(), map_id, colors or RobotColors())


# ── 자리표 읽기 ──────────────────────────────────────────────────────────
def test_real_candidate_layout_reads_slots_and_map_id():
    """실제 후보 배치 파일에서 map_id와 여덟 자리 좌표를 읽는다."""
    table = load_layout(LAYOUT_PATH)
    assert table.ok and table.map_id == MAP_ID
    assert set(table.slots) == {"CELL_1", "CELL_2", "CELL_NUT", "CHARGER_1", "PARK_A", "PARK_B", "SHIP_1", "SHIP_2"}
    assert (table.slots["CELL_1"].x, table.slots["CELL_1"].y) == (0.16, -0.5)
    assert (table.slots["SHIP_2"].kind, table.slots["SHIP_2"].x, table.slots["SHIP_2"].y) == ("DRAIN", -5.175, -3.65)


def test_layout_ignores_comments_and_nested_poses():
    """주석과 classroom_pose·bins 같은 다른 키는 자리 좌표로 읽지 않는다."""
    table = layout()
    assert table.map_id == "test_map"
    assert (table.slots["CELL_1"].x, table.slots["CELL_1"].y, table.slots["CELL_1"].theta) == (0.16, -0.5, 0.0)
    assert table.slots["SHIP_1"].theta == -1.5708


def test_missing_layout_file_gives_empty_table_and_reason(tmp_path):
    """파일이 없으면 예외 없이 빈 표 + 파일 이름이 든 사유."""
    table = load_layout(tmp_path / "없는_배치.yaml")
    assert not table.ok and table.slots == {} and "없는_배치.yaml" in table.reason


@pytest.mark.parametrize(("text", "reason"), [
    ("slots:\n  - slot_id: A\n    pose: {x: 1, y: 2}\n", "map_id"),
    ("map_id: m\n", "slots"),
    ("map_id: m\nslots:\n  - kind: CELL\n    pose: {x: 1, y: 2}\n", "slot_id"),
    ("map_id: m\nslots:\n  - slot_id: A\n    kind: CELL\n", "pose가 없음"),
    ("map_id: m\nslots:\n  - slot_id: A\n    pose:\n      x: 1\n", "pose 형식"),
    ("map_id: m\nslots:\n  - slot_id: A\n    pose: {x: 1}\n", "x·y"),
    ("map_id: m\nslots:\n  - slot_id: A\n    pose: {x: one, y: 2}\n", "숫자가 아님"),
    ("map_id: m\nslots:\n  - slot_id: A\n    pose: {x: 1, y: 2}\n  - slot_id: A\n    pose: {x: 1, y: 2}\n", "중복"),
])
def test_bad_layout_format_gives_empty_table_and_reason(text, reason):
    """형식이 어긋나면 빈 표와 무엇이 틀렸는지 적은 사유."""
    table = parse_layout_text(text)
    assert not table.ok and table.slots == {}
    assert "형식 오류" in table.reason and reason in table.reason


@pytest.mark.parametrize("value", [".inf", "inf", "nan", ".nan", "1e400", "-1e999"])
def test_non_finite_slot_coordinate_is_rejected(value):
    """비유한 좌표(무한·NaN·넘치는 지수)는 자리표 전체를 거부한다."""
    table = parse_layout_text(f"map_id: m\nslots:\n  - slot_id: A\n    pose: {{x: {value}, y: 2}}\n")
    assert not table.ok and ("유한하지 않음" in table.reason or "숫자가 아님" in table.reason)


# ── 파레트 표시 ──────────────────────────────────────────────────────────
def test_pallet_is_drawn_at_its_slot_coordinates_with_badge_level():
    """자리에 놓인 파레트는 자리 좌표에, #845 배지와 같은 등급으로 그린다."""
    result = overlay(pallets=[pallet("P1", "ACTIVE", "CELL_1"), pallet("P2", "FULL_WAITING", "SHIP_1")])
    marks = {mark.pallet_id: mark for mark in result.pallets}
    assert (marks["P1"].x, marks["P1"].y, marks["P1"].level, marks["P1"].state_text) == (0.16, -0.5, "ok", "분류 중")
    assert (marks["P2"].x, marks["P2"].y, marks["P2"].level) == (-6.175, -3.65, "fail")


def test_unknown_or_empty_slot_is_skipped():
    """자리 이름이 표에 없거나 비었으면 그리지 않는다. 모르는 이름은 안내 글에 남긴다."""
    result = overlay(pallets=[pallet("P1", slot_id="NOWHERE"), pallet("P2", slot_id=""), pallet("P3", slot_id=None)])
    assert result.pallets == ()
    assert "NOWHERE" in result.note


def test_two_pallets_on_one_slot_get_stack_order():
    """같은 자리에 둘이면 순번(stack)을 달리해 겹치지 않게 그린다."""
    result = overlay(pallets=[pallet("P1"), pallet("P2")])
    assert [(mark.pallet_id, mark.stack) for mark in result.pallets] == [("P1", 0), ("P2", 1)]


def test_layout_map_mismatch_draws_no_pallets_and_explains():
    """배치 파일 map_id가 지도와 다르면 파레트·빈 자리를 그리지 않고 사유를 남긴다. 로봇은 그대로."""
    result = overlay(robots=[robot("amr_1", map_id="other")], pallets=[pallet("P1")], map_id="other")
    assert result.pallets == () and result.empty_slots == ()
    assert "test_map" in result.note and "other" in result.note
    assert [marker.serial for marker in result.robots] == ["amr_1"]


def test_unreadable_layout_keeps_robots_and_shows_reason():
    """자리표를 못 읽었으면 로봇만 그리고 읽지 못한 사유를 안내에 둔다."""
    table = LayoutTable(reason="배치 파일을 읽지 못함 · x.yaml")
    result = overlay(robots=[robot("amr_1")], pallets=[pallet("P1")], table=table)
    assert result.pallets == () and result.note == table.reason and len(result.robots) == 1


def test_no_status_gives_empty_overlay():
    """상태가 없으면(오래됨·끊김) 아무것도 그리지 않는다."""
    result = build_overlay(None, layout(), "test_map", RobotColors())
    assert (result.robots, result.pallets, result.empty_slots, result.note) == ((), (), (), "")


# ── 운반 중 ──────────────────────────────────────────────────────────────
def test_carried_pallet_replaces_robot_dot_and_follows_robot():
    """운반 중 파레트는 따로 그리지 않고 그 로봇 표시에 합친다. 로봇이 움직이면 함께 움직인다."""
    first = overlay(robots=[robot("amr_1", 1.0, 2.0)], pallets=[pallet("P2", "IN_TRANSIT", "", "amr_1")])
    assert first.pallets == ()
    (marker,) = first.robots
    assert (marker.x, marker.y, marker.carried, marker.label) == (1.0, 2.0, "P2", "amr_1 · P2")

    moved = overlay(robots=[robot("amr_1", -3.0, 0.5)], pallets=[pallet("P2", "IN_TRANSIT", "", "amr_1")])
    assert (moved.robots[0].x, moved.robots[0].y) == (-3.0, 0.5)


def test_dropped_pallet_goes_to_its_slot_and_robot_is_plain_again():
    """내려놓으면(on_robot_serial 없음) 파레트는 자리 색 네모, 로봇은 다시 혼자 점이다."""
    result = overlay(robots=[robot("amr_1")], pallets=[pallet("P2", "AT_DRAIN", "SHIP_1", "")])
    assert result.robots[0].carried == "" and result.robots[0].label == "amr_1"
    assert [(mark.pallet_id, mark.slot_id, mark.level) for mark in result.pallets] == [("P2", "SHIP_1", "idle")]


@pytest.mark.parametrize("changes", [
    {"stale": True}, {"connection": "OFFLINE"}, {"localized": False}, {"x": None},
    {"x": float("inf")}, {"map_id": "other"},
])
def test_carried_pallet_hidden_when_robot_pose_unknown_or_stale(changes):
    """로봇 위치를 모르거나 오래됐으면 운반 중 파레트도 그리지 않는다."""
    result = overlay(robots=[robot("amr_1", **changes)], pallets=[pallet("P2", "IN_TRANSIT", "CELL_1", "amr_1")])
    assert result.robots == () and result.pallets == ()


def test_carried_pallet_for_missing_robot_is_not_drawn():
    """운반 로봇이 상태에 없으면 운반 중 파레트를 그리지 않는다."""
    result = overlay(robots=[robot("amr_2")], pallets=[pallet("P2", "IN_TRANSIT", "", "amr_1")])
    assert result.pallets == () and [marker.carried for marker in result.robots] == [""]


# ── 빈 자리 ──────────────────────────────────────────────────────────────
def test_empty_slots_are_pallet_slots_without_a_pallet():
    """빈 자리는 파레트가 없는 셀·출하 자리뿐이다. 대기·충전 자리(로봇 자리)는 빼고, 실려 나간 자리는 비었다."""
    result = overlay(robots=[robot("amr_1")], pallets=[pallet("P1", slot_id="SHIP_1"),
                                                      pallet("P2", "IN_TRANSIT", "CELL_1", "amr_1")])
    assert [slot.slot_id for slot in result.empty_slots] == ["CELL_1"]
    assert "PARK" not in PALLET_SLOT_KINDS and "CHARGER" not in PALLET_SLOT_KINDS


def test_real_layout_empty_slots_are_cells_and_shipping():
    """실제 후보 배치에서 빈 자리로 그리는 것은 셀 셋·출하 둘이다(충전소·대기 자리 제외)."""
    status = {"robots": [], "pallets": []}
    result = build_overlay(status, load_layout(LAYOUT_PATH), MAP_ID, RobotColors())
    assert [slot.slot_id for slot in result.empty_slots] == ["CELL_1", "CELL_2", "CELL_NUT", "SHIP_1", "SHIP_2"]


# ── 로봇 색 ──────────────────────────────────────────────────────────────
def test_robot_colors_follow_name_order():
    """처음 함께 보인 로봇들은 이름 순서로 청록·보라·노랑·분홍을 받는다."""
    colors = RobotColors()
    assert colors.assign(["amr_3", "amr_1", "amr_2"]) == {"amr_3": 2, "amr_1": 0, "amr_2": 1}
    assert robot_color(0, "dark") == ROBOT_COLORS["dark"][0]


def test_robot_colors_wrap_after_four():
    """다섯째 로봇부터 다시 첫 색으로 돈다."""
    colors = RobotColors()
    indexes = colors.assign([f"amr_{number}" for number in range(1, 6)])
    assert indexes["amr_5"] == 4
    assert robot_color(4, "light") == robot_color(0, "light")


def test_robot_color_kept_after_dropout_and_return():
    """잠시 빠졌다 돌아온 로봇은 같은 색을 그대로 쓰고, 새 로봇은 다음 색을 받는다."""
    colors = RobotColors()
    colors.assign(["amr_1", "amr_2"])
    assert colors.assign(["amr_2"]) == {"amr_2": 1}
    assert colors.assign(["amr_0", "amr_1", "amr_2"]) == {"amr_0": 2, "amr_1": 0, "amr_2": 1}


def test_robot_colors_ignore_missing_names():
    """이름 없는 로봇에는 색을 붙이지 않는다."""
    colors = RobotColors()
    assert colors.assign([None, "", "amr_1"]) == {"amr_1": 0}
    assert colors.index("amr_9") is None


def _hue(color: str) -> float:
    """#RRGGBB 색의 색상각(도)."""
    red, green, blue = (int(color[index:index + 2], 16) / 255 for index in (1, 3, 5))
    return colorsys.rgb_to_hsv(red, green, blue)[0] * 360


def _hue_gap(first: str, second: str) -> float:
    """두 색의 색상각 차(0~180도)."""
    gap = abs(_hue(first) - _hue(second)) % 360
    return min(gap, 360 - gap)


@pytest.mark.parametrize("theme_name", ["light", "dark"])
def test_robot_colors_avoid_status_colors(theme_name):
    """로봇 색은 상태 색(초록·주황·빨강)과 운반 중 파랑에서 색상각 20도 넘게, 서로는 40도 넘게 떨어진다."""
    palette = theme.PALETTES[theme_name]
    status_colors = [palette[name] for name in ("OK", "ACCENT_INK", "FAIL", "INFO")]
    robots = ROBOT_COLORS[theme_name]
    for color in robots:
        assert all(_hue_gap(color, status) > 20 for status in status_colors), color
    assert all(_hue_gap(first, second) > 40 for index, first in enumerate(robots) for second in robots[index + 1:])


@pytest.mark.parametrize("theme_name", ["light", "dark"])
def test_near_full_orange_is_apart_from_fail_red(theme_name):
    """「거의 참」 주황(면·글자)은 「가득 참」 빨강과 색상각 25도 넘게 떨어진다."""
    palette = theme.PALETTES[theme_name]
    for name in ("NEAR", "NEAR_INK"):
        assert _hue_gap(palette[name], palette["FAIL"]) > 25, name


def test_overlay_robot_markers_carry_color_indexes():
    """지도 로봇 표시는 이름 순 색 번호를 가진다. 위치를 모르는 로봇도 색은 미리 받는다."""
    colors = RobotColors()
    result = overlay(robots=[robot("amr_2"), robot("amr_1", stale=True), robot("amr_3")], colors=colors)
    assert [(marker.serial, marker.color_index) for marker in result.robots] == [("amr_2", 1), ("amr_3", 2)]
    assert colors.index("amr_1") == 0


def test_route_segments_split_by_robot_color():
    """로봇별 경로 구간을 펴면 구간마다 그 로봇 색 번호가 같은 순서로 붙는다."""
    colors = RobotColors()
    colors.assign(["amr_1", "amr_2"])
    first = ((0, 0), (1, 0), False, True)
    second = ((1, 0), (2, 0), True, False)
    third = ((5, 5), (6, 5), False, True)
    segments, color_indexes = split_route_segments({"amr_2": (third,), "amr_1": (first, second)}, colors)
    assert segments == (first, second, third)
    assert color_indexes == (0, 0, 1)
    assert split_route_segments({}, colors) == ((), ())


# ── 빈 자리 이름 글자 자리 ───────────────────────────────────────────────
def grid(rows: list[str]) -> tuple[bytes, int, int]:
    """'#'은 점유(0), '.'은 빈 칸(255)인 회색 영상 바이트와 너비·높이."""
    pixels = bytes(0 if cell == "#" else 255 for row in rows for cell in row)
    return pixels, len(rows[0]), len(rows)


def test_label_candidates_surround_square():
    """후보 네 곳은 네모 아래·위·왼쪽·오른쪽에 간격을 두고 놓인다."""
    boxes = dict(label_candidates(50, 50, 10, 20, 8, gap=2))
    assert boxes["below"] == (40, 62, 20, 8)
    assert boxes["above"] == (40, 30, 20, 8)
    assert boxes["left"] == (18, 46, 20, 8)
    assert boxes["right"] == (62, 46, 20, 8)


def test_occupied_count_counts_dark_and_outside_pixels():
    """rect 안 검은 칸을 세고, 영상 밖으로 나간 칸도 점유로 센다. 회색(미확인 128)은 세지 않는다."""
    pixels, width, height = grid(["..#.", "..#.", "...."])
    assert occupied_count(pixels, width, height, width, (0, 0, 4, 3)) == 2
    assert occupied_count(pixels, width, height, width, (0, 0, 2, 3)) == 0
    assert occupied_count(pixels, width, height, width, (3, 2, 2, 2)) == 3
    assert occupied_count(bytes([128] * 4), 2, 2, 2, (0, 0, 2, 2)) == 0


def test_occupied_count_uses_stride():
    """한 줄 바이트 수(stride)가 너비보다 길어도(줄 끝 채움) 올바른 칸을 읽는다."""
    pixels = bytes([255, 0, 9, 9, 0, 255, 9, 9])   # 너비 2, stride 4
    assert occupied_count(pixels, 2, 2, 4, (0, 0, 1, 2)) == 1
    assert occupied_count(pixels, 2, 2, 4, (0, 0, 2, 2)) == 2


@pytest.mark.parametrize("scores, side", [
    ({"below": 0, "above": 0, "left": 0, "right": 0}, "below"),
    ({"below": 5, "above": 0, "left": 0, "right": 0}, "above"),
    ({"below": 5, "above": 3, "left": 1, "right": 1}, "left"),
    ({"below": 5, "above": 3, "left": 4, "right": 0}, "right"),
    ({}, "below"),
])
def test_pick_label_side_prefers_fewest_then_order(scores, side):
    """점유 칸이 가장 적은 쪽, 같으면 아래·위·왼쪽·오른쪽 순서, 점수가 없으면 아래."""
    assert pick_label_side(scores) == side


def test_label_moves_off_vertical_belt_line():
    """네모 아래와 오른쪽이 세로 벨트 선에 걸리면 덜 겹치는 위·왼쪽 중 위를 고른다(지도 영상에서 판단)."""
    rows = ["." * 30 for _ in range(30)]
    rows = [row[:16] + "##" + row[18:] for row in rows[:15]] + [row[:12] + "######" + row[18:] for row in rows[15:]]
    pixels, width, height = grid(rows)
    candidates = label_candidates(12, 12, 3, 10, 4)
    scores = {side: occupied_count(pixels, width, height, width, box) for side, box in candidates}
    assert scores["below"] > 0 and scores["right"] > 0
    assert pick_label_side(scores) == "above"



# ── 대기 자리·충전소 ─────────────────────────────────────────────────────
CHARGER_LAYOUT = """\
map_id: test_map
slots:
  - slot_id: CHARGER_1
    kind: CHARGER
    pose: {x: -6.0, y: 3.0, theta: 1.5708}
  - slot_id: CHARGER_2
    kind: CHARGER
    pose: {x: 4.0, y: 3.0, theta: 1.5708}
  - slot_id: CELL_1
    kind: CELL
    pose: {x: 0.0, y: 0.0, theta: 0.0}
"""


def charger_layout() -> LayoutTable:
    """충전소 둘·셀 하나 자리표."""
    table = parse_layout_text(CHARGER_LAYOUT)
    assert table.ok, table.reason
    return table


def test_real_layout_has_one_charger_and_two_park_slots():
    """실제 후보 배치에서 충전소 하나(「충전소」)와 대기 자리 PARK_A·PARK_B를 읽는다. 빈 자리 목록은 그대로다."""
    result = build_overlay({"robots": [], "pallets": []}, load_layout(LAYOUT_PATH), MAP_ID, RobotColors())
    assert [(mark.slot_id, mark.label, mark.charging) for mark in result.chargers] == [("CHARGER_1", "충전소", False)]
    assert (result.chargers[0].x, result.chargers[0].y) == (-6.225, 3.60)
    assert [slot.slot_id for slot in result.park_slots] == ["PARK_A", "PARK_B"]
    assert "PARK_A" not in {slot.slot_id for slot in result.empty_slots}


def test_layout_without_charger_or_park_draws_none():
    """충전소·대기 자리가 없는 자리표면 두 목록 모두 비어 있다."""
    table = parse_layout_text(CHARGER_LAYOUT.split("  - slot_id: CHARGER_1")[0]
                              + "  - slot_id: CELL_1\n    kind: CELL\n    pose: {x: 0.0, y: 0.0, theta: 0.0}\n")
    assert table.ok, table.reason
    assert charger_markers(table) == ()
    result = overlay(robots=[robot("amr_1", charging=True)], table=table)
    assert (result.chargers, result.park_slots) == ((), ())


def test_several_chargers_get_numbered_names():
    """충전소가 둘 이상이면 자리 이름 끝 번호를 붙인 「충전소 1」·「충전소 2」로 구분한다."""
    assert [mark.label for mark in charger_markers(charger_layout())] == ["충전소 1", "충전소 2"]


@pytest.mark.parametrize("changes, charging", [
    ({"charging": True}, True),                                    # 충전 중 + 충전소 위
    ({"charging": True, "x": -6.0 + CHARGER_NEAR_M, "y": 3.0}, True),   # 경계 거리는 근처
    ({"charging": True, "x": -5.0}, False),                        # 충전 중이나 1 m 떨어짐
    ({"charging": False}, False),                                  # 충전소 위지만 충전 안 함
    ({"charging": True, "stale": True}, False),                    # 오래된 상태는 믿지 않는다
    ({"charging": True, "localized": False}, False),               # 위치 미확정
    ({"charging": "yes"}, False),                                  # 참(true)만 충전 중
])
def test_charger_lights_only_for_fresh_charging_robot_nearby(changes, charging):
    """새 상태·위치 확정·charging true 로봇이 충전소 0.5 m 안에 있을 때만 그 충전소를 충전 중으로 표시한다."""
    values = {"x": -6.0, "y": 3.0}
    values.update(changes)
    result = overlay(robots=[robot("amr_1", **values)], table=charger_layout())
    assert [mark.charging for mark in result.chargers] == [charging, False]


def test_charger_and_park_skipped_when_layout_is_for_another_map():
    """배치 파일 지도가 표시 지도와 다르면 충전소·대기 자리도 그리지 않는다."""
    result = overlay(table=charger_layout(), map_id="other_map")
    assert (result.chargers, result.park_slots) == ((), ())


@pytest.mark.parametrize("circle, hit", [
    ((0, 0), True),        # 네모 가운데
    ((17, 0), True),       # 옆으로 반쯤 걸침(10 + 8 > 17)
    ((18, 0), False),      # 맞닿기만 함
    ((15, 15), True),      # 모서리 쪽 걸침(모서리까지 약 7.07 < 8)
    ((16, 16), False),     # 모서리 바깥(모서리까지 약 8.49)
])
def test_circle_hits_square(circle, hit):
    """로봇 점(반지름 8)이 파레트 네모(반 변 10)와 겹치는지: 가운데·옆·모서리 걸침은 겹치고, 맞닿음·모서리 밖은 아니다."""
    assert circle_hits_square(*circle, 8, 0, 0, 10) is hit
