"""#761·#764(로봇 실행 설계 §4.2.1, A 결정 2026-12-12): 상자 자리표의 놓는 여유 `place_margin_m`.

셀에 내려놓은 파레트가 틀어지면 상자 가운데가 자리표에서 옆으로 움직인다(D 지도·좌표 상세설계 §6.4, 최대 0.0648 m).
12-12 측정에서 P2-A가 x +17 mm 움직였고, B 놓는 점 x 0.1209(실제 상자 가운데에서 18.5 mm, 상자 안)가
예전 놓는 여유 0.025(허용 x ±0.035)를 0.9 mm 넘어 볼트 A 놓기가 모두 거절되었다.
파레트 판 표는 여유 0.010(허용 x ±0.050·y ±0.070 = 「상자 안」 경계)으로, 고정 표와 키 없는 표는 예전 0.025 그대로.

- ROS 없음: 경계·값 검사·겹침 검사·실제 설정 파일.
- 실행기(가짜 월드, rclpy·xacro 필요): 틀어진 P2 놓는 점이 움직임 단계까지 가고 도착 판정이 참인지.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from robot_server_package.bin_layout import (FIXED_LAYOUT, INSIDE_MARGIN_M, PLACE_MARGIN_M, BinLayoutError,
                                             load_layout, parse_layout)

ROOT = Path(__file__).resolve().parents[4]
PALLETS_FILE = ROOT / "config" / "robot" / "bin_layout_pallets.yaml"
PALLETS = load_layout(PALLETS_FILE)

# 12-12 측정의 B 놓는 점(볼트 A, P2-A 자리표 가운데 (0.085, 0.35)에서 x +35.9 mm)
MEASURED_PLACE_A = (.1209, .348, .28)


def _file(**over):
    """올바른 표 dict(A·B 상자 하나씩, 반폭 0.06 × 0.08)에서 일부만 바꾼 것."""
    data = {"format": "eyetoarm.c_bin_layout", "version": 1, "name": "t", "rise_first": "auto",
            "bins": [{"bin_id": "A1", "part_class": "BOLT_A", "center_xy_m": [.235, -.35], "floor_z_m": .10,
                      "size_xyz_m": [.12, .16, .08]},
                     {"bin_id": "B1", "part_class": "BOLT_B", "center_xy_m": [.085, -.35], "floor_z_m": .10,
                      "size_xyz_m": [.12, .16, .08]}]}
    data.update(over)
    return data


# ---------------------------------------------------------------- 1. 측정한 놓는 점

def test_measured_place_point_now_matches_p2_a():
    """12-12 측정의 볼트 A 놓는 점(0.1209, 0.348, 0.28)이 파레트 표에서 P2-A로 판정된다(예전 0.025 여유로는 거절)."""
    spot = PALLETS.match_place("BOLT_A", np.array(MEASURED_PLACE_A))
    assert spot is not None and spot.bin_id == "P2-A"

    old = parse_layout({**_file(), "bins": [
        {"bin_id": s.bin_id, "part_class": s.part_class, "center_xy_m": list(s.center_xy_m),
         "floor_z_m": s.floor_z_m, "size_xyz_m": list(s.size_xyz_m)} for s in PALLETS.bins]})
    assert old.match_place("BOLT_A", np.array(MEASURED_PLACE_A)) is None


# ---------------------------------------------------------------- 2. 경계

@pytest.mark.parametrize("dx, dy, accepted", [
    (.050, 0., True), (-.050, 0., True), (.0501, 0., False), (-.0501, 0., False),
    (0., .070, True), (0., -.070, True), (0., .0701, False), (0., -.0701, False),
    (.050, .070, True), (.0501, .070, False),
])
def test_pallet_place_boundary_is_the_inside_boundary(dx, dy, accepted):
    """파레트 표 놓는 xy 허용은 x ±0.050·y ±0.070(반폭 − 0.010)까지 받고 0.1 mm 넘으면 거절한다."""
    for spot in PALLETS.bins:
        cx, cy = spot.center_xy_m
        place = np.array([cx + dx, cy + dy, .28])
        got = PALLETS.match_place(spot.part_class, place)
        assert (got is not None and got.bin_id == spot.bin_id) == accepted, (spot.bin_id, dx, dy)


def test_accepted_place_xy_is_inside_for_arrival_and_hold_checks():
    """놓는 점으로 받은 xy는 경계 0.1 mm 안쪽까지 놓기 직전·도착 판정(contains_xy)에서도 상자 안이다.
    경계 바로 그 점은 놓는 판정(<=)과 상자 안 판정(<)의 부등호가 달라 갈릴 수 있다(넓이 0, 부동소수 반올림에 따라 다름)."""
    for spot in PALLETS.bins:
        cx, cy = spot.center_xy_m
        for sx in (-1, 1):
            for sy in (-1, 1):
                xy = (cx + sx * .0499, cy + sy * .0699)
                assert spot.accepts_place_xy(xy) and spot.contains_xy(xy)


# ---------------------------------------------------------------- 3. 다른 종류

def test_bolt_b_place_on_p2_a_is_still_rejected():
    """여유를 넓혀도 볼트 B를 P2-A 자리(측정 놓는 점 포함)에 놓으라 하면 맞는 상자가 없다."""
    assert PALLETS.match_place("BOLT_B", np.array(MEASURED_PLACE_A)) is None
    assert PALLETS.match_place("BOLT_B", np.array([.085, .35, .28])) is None


# ---------------------------------------------------------------- 4. 키 없는 표·고정 표

def test_fixed_layout_and_tables_without_the_key_keep_the_old_boundary():
    """고정 표와 place_margin_m 키가 없는 표는 예전 여유 0.025(x ±0.035·y ±0.055) 그대로."""
    assert PLACE_MARGIN_M == .025
    assert all(s.place_margin_m == PLACE_MARGIN_M for s in FIXED_LAYOUT.bins)

    layout = parse_layout(_file())
    assert all(s.place_margin_m == PLACE_MARGIN_M for s in layout.bins)
    spot = layout.for_part("BOLT_A")[0]
    cx, cy = spot.center_xy_m
    assert spot.accepts_place_xy((cx + .0349, cy + .0549))
    assert not spot.accepts_place_xy((cx + .0351, cy))
    assert not spot.accepts_place_xy((cx, cy + .0551))


def test_explicit_margin_goes_to_every_bin_and_the_summary():
    """표에 쓴 place_margin_m은 모든 상자에 들어가고 요약 문자열에 나온다."""
    layout = parse_layout(_file(place_margin_m=.015))
    assert [s.place_margin_m for s in layout.bins] == [.015, .015]
    assert "place_margin_m=0.015" in layout.summary()
    assert all(s.place_margin_m == .010 for s in PALLETS.bins)


# ---------------------------------------------------------------- 5. 값 검사

@pytest.mark.parametrize("margin, why", [
    (-.01, ">= 0.01"),
    (0., ">= 0.01"),
    (.0099, ">= 0.01"),
    (float("nan"), "finite"),
    (float("inf"), "finite"),
    (True, "finite"),
    ("0.01", "finite"),
    (None, "finite"),
    (.06, "half width"),          # 짧은 반폭 0.06과 같음
    (.07, "half width"),
])
def test_bad_place_margin_is_rejected(margin, why):
    """place_margin_m이 음수·0.01 미만·비유한·bool·문자열·없음 값·상자 짧은 반폭 이상이면 BinLayoutError."""
    with pytest.raises(BinLayoutError, match=why):
        parse_layout(_file(place_margin_m=margin))


def test_inside_margin_itself_is_accepted():
    """place_margin_m = 「상자 안」 여유(0.01)는 받는다(하한 포함)."""
    layout = parse_layout(_file(place_margin_m=INSIDE_MARGIN_M))
    assert all(s.place_margin_m == INSIDE_MARGIN_M for s in layout.bins)


def test_unknown_key_is_still_rejected():
    """선택 키가 생겨도 모르는 키는 그대로 거부한다."""
    with pytest.raises(BinLayoutError, match="keys"):
        parse_layout(_file(place_margin=.01))


# ---------------------------------------------------------------- 6. 같은 종류 겹침

def test_widened_margin_that_makes_same_class_regions_overlap_is_rejected():
    """같은 종류 상자 둘(가운데 x 0.09 차이)은 여유 0.025면 허용(각 ±0.035, 합 0.07)이 안 겹쳐 받고,
    0.010이면(각 ±0.050, 합 0.10) 겹쳐 거절."""
    bins = _file()["bins"] + [{**_file()["bins"][0], "bin_id": "A2", "center_xy_m": [.325, -.35]}]
    assert [s.bin_id for s in parse_layout(_file(bins=bins)).for_part("BOLT_A")] == ["A1", "A2"]
    with pytest.raises(BinLayoutError, match="overlap"):
        parse_layout(_file(bins=bins, place_margin_m=.010))


# ---------------------------------------------------------------- 8. 실제 설정 파일

def test_real_pallet_file_has_margin_0_010_and_its_boundaries():
    """config/robot/bin_layout_pallets.yaml: 여유 0.010, 네 상자 모두 x ±0.050·y ±0.070 경계, 같은 종류 겹침 없음(읽기 성공)."""
    assert {s.bin_id for s in PALLETS.bins} == {"P1-A", "P1-B", "P2-A", "P2-B"}
    for spot in PALLETS.bins:
        cx, cy = spot.center_xy_m
        assert spot.place_margin_m == .010
        assert spot.accepts_place_xy((cx + .050, cy - .070))
        assert not spot.accepts_place_xy((cx + .0501, cy))
        assert not spot.accepts_place_xy((cx, cy - .0701))


# ---------------------------------------------------------------- 7. 실행기(가짜 월드, rclpy·xacro 필요)

def test_twisted_p2_place_point_reaches_motion_and_arrives(monkeypatch):
    """틀어진 P2-B 놓는 점(자리표 가운데에서 x +35.9 mm, 예전 여유로는 INVALID_TARGET)이 팔 움직임까지 가서 성공하고,
    떨어진 부품 (0.2709, 0.35, 0.13)과 측정 부품 자리 (0.121, 0.348, 0.1055)가 각 상자 도착 판정에서 참."""
    from test_bin_layout_534 import pallet_pick, _base

    base = _base()
    result, log, ex, events = pallet_pick(monkeypatch, moving=False, place_mm=(270.9, 350., 280.), layout=PALLETS)
    assert result[0] == "ok", result
    assert ex.placed_bin_id == "P2-B"
    assert base.arm_moves(log) != []
    assert dict(events)["bin_arrival"]["bin_id"] == "P2-B"

    p2a = next(s for s in PALLETS.bins if s.bin_id == "P2-A")
    assert p2a.arrived(np.array([.121, .348, .1055]))
