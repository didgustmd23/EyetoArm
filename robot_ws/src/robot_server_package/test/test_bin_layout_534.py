"""#534(로봇 실행 설계 §4.2·§4.2.1, A 결정 2026-12-02): 파레트 위 상자(P1·P2, 각 A·B)에 맞춘 C 실행기.

- 상자 자리 표(bin_layout): 종류별 상자 여러 개 판정, 바닥 기준 놓는 높이·도착 판정, 먼저 올림 여부, 파일 읽기.
  고정 상자 표가 예전 코드의 상수 판정과 같은지 격자로 맞춰 본다. ROS 없음.
- BinCounter: 판정된 상자 이름으로 세기(상자가 바뀌면 0부터).
- 실행기: test_track_stream_tracker의 가짜 월드(가짜 팔·시계·A 추적)에 파레트 표를 넣어 한 목표를 돌린다.
  먼저 올림 순서, 판정 상자 이름, 잘못된 놓는 점 거부. rclpy·xacro가 없으면 건너뜀.
"""
from __future__ import annotations

import itertools
import math
from pathlib import Path

import numpy as np
import pytest

from robot_server_package.bin_count import BinCounter, BinCountError
from robot_server_package.bin_layout import (FIXED_LAYOUT, BinLayout, BinLayoutError, BinSpot, load_layout,
                                             parse_layout)

ROOT = Path(__file__).resolve().parents[4]
PALLETS_FILE = ROOT / "config" / "robot" / "bin_layout_pallets.yaml"
FIXED_FILE = ROOT / "config" / "robot" / "bin_layout_fixed.yaml"
PALLETS = load_layout(PALLETS_FILE)
# §4.2.1 결정 배치 ①[가운데] 표(상자 가운데 월드 xy, 바닥 0.10 = 벨트 윗면, #542). 파레트 모델 하나(pallet_bolt_ab)를 P2에서 180° 돌려
# 두므로 P2는 A·B 자리가 P1과 반대(A 결정 2026-12-02). 셀 자리 x 0.16(BD-05·BA-06, #588. 예전 0.19라 상자 x 0.115·0.265)
DESIGN_TABLE = {"P1-A": ("BOLT_A", (.235, -.35)), "P1-B": ("BOLT_B", (.085, -.35)),
                "P2-A": ("BOLT_A", (.085, .35)), "P2-B": ("BOLT_B", (.235, .35))}
OLD_BINS = {"BOLT_A": (.72, -.05), "BOLT_B": (.72, .17)}    # #534 전 PARTS의 고정 자리


# ---------------------------------------------------------------- 상자 자리 표(ROS 없음)

def test_pallet_file_matches_design_table():
    """파레트 판 설정 파일이 §4.2.1 표와 같다(상자 넷, 바닥 0.10, 월드 크기 0.12 × 0.16 × 0.08, 먼저 올림 auto)."""
    assert PALLETS.rise_first == "auto"
    assert {s.bin_id: (s.part_class, s.center_xy_m) for s in PALLETS.bins} == DESIGN_TABLE
    assert all(s.floor_z_m == .10 and s.size_xyz_m == (.12, .16, .08) for s in PALLETS.bins)


def test_fixed_file_is_the_builtin_fixed_layout():
    """비교용 고정 상자 파일 = 실행기 기본 표(인자 없이 띄울 때 쓰는 값)."""
    assert load_layout(FIXED_FILE) == FIXED_LAYOUT


def _old_place_ok(part, place):
    """#534 전 실행기 584~585행 판정."""
    bx, by = OLD_BINS[part]
    return not (np.any(np.abs(np.asarray(place[:2]) - [bx, by]) > [.035, .055]) or not .10 <= place[2] <= .24)


def test_fixed_layout_same_decisions_as_old_constants():
    """고정 상자 표: 놓는 점·도착·놓기 직전·복구 판정이 예전 상수 식과 격자 전체에서 같다(1~3주차 회귀)."""
    offsets = [-.09, -.071, -.07, -.06, -.055, -.05, -.045, -.04, -.035, -.025, 0., .025, .0349, .035, .036,
               .045, .05, .055, .056, .07, .09]
    zs = [-.01, .002, .003, .03, .069, .07, .071, .08, .081, .099, .10, .18, .24, .241, .40]
    for part, (bx, by) in OLD_BINS.items():
        spot = FIXED_LAYOUT.for_part(part)[0]
        for dx, dy, z in itertools.product(offsets, offsets, zs):
            p = np.array([bx + dx, by + dy, z])
            assert (FIXED_LAYOUT.match_place(part, p) is not None) == _old_place_ok(part, p), (part, dx, dy, z)
            old_inside = bool(np.all(np.abs(p[:2] - [bx, by]) < [.05, .07]) and .002 < z < .07)
            assert spot.arrived(p) == old_inside, (part, dx, dy, z)
            old_held_bad = bool(np.any(np.abs(p[:2] - [bx, by]) >= [.05, .07]) or z <= .08)
            assert spot.held_over(p) == (not old_held_bad), (part, dx, dy, z)
            old_recover = abs(p[0] - bx) <= .025 and abs(p[1] - by) <= .045
            assert (FIXED_LAYOUT.recover_surface_z(p[:2]) == .004) == old_recover, (part, dx, dy)


@pytest.mark.parametrize("part, place, expected", [
    ("BOLT_A", (.235, -.35, .28), "P1-A"),
    ("BOLT_A", (.085, .35, .28), "P2-A"),
    ("BOLT_B", (.085, -.35, .28), "P1-B"),
    ("BOLT_B", (.235, .35, .28), "P2-B"),
    ("BOLT_A", (.26, -.30, .28), "P1-A"),       # 허용 안(2.5 · 5 cm 벗어남)
    ("BOLT_A", (.085, -.35, .28), None),       # B 상자 자리에 A를 놓으라 함
    ("BOLT_B", (.085, .35, .28), None),        # P2의 A 상자 자리에 B
    ("BOLT_A", (.2851, -.35, .28), None),      # x 5.01 cm 벗어남(파레트 표 허용 5 cm, #764 place_margin_m 0.010)
    ("BOLT_A", (.235, -.2799, .28), None),     # y 7.01 cm 벗어남(파레트 표 허용 7 cm)
    ("BOLT_A", (.16, -.35, .28), None),        # 두 상자 사이(파레트 가운데 x)
    ("BOLT_A", (.72, -.05, .18), None),        # 예전 고정 상자 자리는 파레트 표에 없음
])
def test_pallet_layout_picks_the_matching_bin_of_the_class(part, place, expected):
    """파레트 표: 놓는 xy가 그 종류 상자 가운데 하나의 허용 안이면 그 상자, 다른 종류·벗어남·사이는 None."""
    spot = PALLETS.match_place(part, np.array(place))
    assert (None if spot is None else spot.bin_id) == expected


@pytest.mark.parametrize("z, pallet_ok, fixed_ok", [
    (.09, False, False),
    (.18, False, True),       # 1~3주차 놓는 점(바닥 0 + 0.18)
    (.19, False, True),
    (.21, True, True),        # 파레트 바닥 0.10 + 0.10 바로 위
    (.24, True, True),
    (.28, True, False),       # B 식 파레트 놓는 점(0.10 + 0.08 + 0.10)
    (.33, True, False),
    (.35, False, False),
])
def test_place_height_range_is_relative_to_the_bin_floor(z, pallet_ok, fixed_ok):
    """놓는 높이 범위는 상자 바닥 + 0.10 ~ + 0.24: 파레트 0.20~0.34(0.28 받음), 고정 0.10~0.24(그대로)."""
    assert (PALLETS.match_place("BOLT_A", np.array([.235, -.35, z])) is not None) == pallet_ok
    assert (FIXED_LAYOUT.match_place("BOLT_A", np.array([.72, -.05, z])) is not None) == fixed_ok


@pytest.mark.parametrize("z, inside", [
    (.102, False), (.1021, True), (.13, True), (.169, True), (.17, False), (.19, False), (.03, False)])
def test_arrival_is_judged_against_the_bin_floor(z, inside):
    """도착 판정: 바닥 0.10 상자는 0.102 < z < 0.17(벽 위 끝 0.18 − 0.01). 예전 고정 범위 z 0.03은 이제 밖."""
    spot = next(s for s in PALLETS.bins if s.bin_id == "P1-B")
    assert spot.arrived(np.array([.085, -.35, z])) == inside
    assert not spot.arrived(np.array([.085 + .055, -.35, .13]))           # 벽 밖(반폭 0.06 − 0.01 넘음)


def test_rise_first_modes():
    """먼저 올림: auto는 상자 윗면(파레트 0.18, 고정 0.08)이 들어 올린 높이 이상일 때만, always·never는 그대로."""
    pallet_spot, fixed_spot = PALLETS.bins[0], FIXED_LAYOUT.bins[0]
    assert not PALLETS.needs_rise(pallet_spot, .25) and not FIXED_LAYOUT.needs_rise(fixed_spot, .25)   # #542: 0.18 < 0.25
    assert PALLETS.needs_rise(pallet_spot, .18) and not PALLETS.needs_rise(pallet_spot, .19)
    always = BinLayout("x", "always", FIXED_LAYOUT.bins)
    never = BinLayout("x", "never", PALLETS.bins)
    assert always.needs_rise(fixed_spot, .25) and not never.needs_rise(pallet_spot, .25)


def _file(**over):
    """올바른 파레트 표 dict에서 일부만 바꾼 것."""
    data = {"format": "eyetoarm.c_bin_layout", "version": 1, "name": "t", "rise_first": "auto",
            "bins": [{"bin_id": "A1", "part_class": "BOLT_A", "center_xy_m": [.265, -.35], "floor_z_m": .22,
                      "size_xyz_m": [.12, .16, .08]},
                     {"bin_id": "B1", "part_class": "BOLT_B", "center_xy_m": [.115, -.35], "floor_z_m": .22,
                      "size_xyz_m": [.12, .16, .08]}]}
    data.update(over)
    return data


def _bin(**over):
    """_file의 첫 상자 항목에서 일부만 바꾼 것."""
    return {**_file()["bins"][0], **over}


@pytest.mark.parametrize("data, why", [
    (_file(extra=1), "keys"),
    (_file(version=2), "version"),
    (_file(rise_first="sometimes"), "rise_first"),
    (_file(bins=[_bin(), _file()["bins"][1], _bin(bin_id="B1", part_class="BOLT_A", center_xy_m=[.265, .35])]),
     "unique"),
    (_file(bins=[_file()["bins"][1]]), "no bin for BOLT_A"),
    (_file(bins=[_bin(), _file()["bins"][1], _bin(bin_id="A2", center_xy_m=[.265, -.27])]), "overlap"),
    (_file(bins=[_bin(part_class="NUT"), _file()["bins"][1]]), "part_class"),
    (_file(bins=[_bin(floor_z_m=float("nan")), _file()["bins"][1]]), "floor_z_m"),
    (_file(bins=[_bin(floor_z_m=True), _file()["bins"][1]]), "floor_z_m"),
    (_file(bins=[_bin(center_xy_m=[.265]), _file()["bins"][1]]), "center_xy_m"),
    (_file(bins=[_bin(center_xy_m=[1.2, 0.]), _file()["bins"][1]]), "0.9 m"),
    (_file(bins=[_bin(size_xyz_m=[.05, .16, .08]), _file()["bins"][1]]), "too small"),
    (_file(bins=[_bin(note="x"), _file()["bins"][1]]), "keys"),
    ("not a dict", "keys"),
])
def test_bad_layout_files_are_rejected(data, why):
    """잘못된 표(모르는·빠진 키, 버전, 방식, 이름 중복, 종류 빠짐, 같은 종류 허용 겹침, 너트, NaN·bool, 범위)는 거부."""
    with pytest.raises(BinLayoutError, match=why):
        parse_layout(data)


def test_same_class_bins_far_apart_are_accepted():
    """같은 종류 상자 둘이 허용 범위가 안 겹치면 받는다(파레트 둘에 A 상자 하나씩)."""
    layout = parse_layout(_file(bins=[_bin(), _file()["bins"][1], _bin(bin_id="A2", center_xy_m=[.265, .35])]))
    assert [s.bin_id for s in layout.for_part("BOLT_A")] == ["A1", "A2"]


def test_load_layout_rejects_non_yaml(tmp_path):
    """YAML이 아닌 파일은 BinLayoutError."""
    path = tmp_path / "bad.yaml"
    path.write_text("bins: [unclosed\n", encoding="utf-8")
    with pytest.raises(BinLayoutError, match="not YAML"):
        load_layout(path)


# ---------------------------------------------------------------- 판정 상자 이름으로 세기(ROS 없음)

def test_bin_counter_counts_into_the_judged_bin(tmp_path):
    """record(bin_id=…): 지금 상자와 다르면 그 상자로 바꾸고 0부터(세대 그대로), 같으면 이어서, None이면 지금 상자."""
    counter = BinCounter(tmp_path / "bin_counts.json")
    counter.assign("BOLT_A", "sort_bin_bolt_a", 3)
    first, _ = counter.record("BOLT_A", 1, "job", 1, bin_id="P1-A")
    second, _ = counter.record("BOLT_A", 2, "job", 1, bin_id="P1-A")
    third, _ = counter.record("BOLT_A", 3, "job", 1, bin_id="P2-A")
    fourth, _ = counter.record("BOLT_A", 4, "job", 1)
    assert [(r.bin_id, r.count, r.place_table_generation) for r in (first, second, third, fourth)] == [
        ("P1-A", 1, 3), ("P1-A", 2, 3), ("P2-A", 1, 3), ("P2-A", 2, 3)]
    assert BinCounter(tmp_path / "bin_counts.json").counts()[1]["BOLT_A"] == ("P2-A", 3, 2)
    with pytest.raises(BinCountError):
        counter.record("BOLT_A", 5, "job", 1, bin_id="")


# ---------------------------------------------------------------- 실행기(가짜 월드, rclpy·xacro 필요)

def _base():
    """test_track_stream_tracker(가짜 월드). rclpy·xacro가 없으면 건너뜀."""
    pytest.importorskip("rclpy")
    pytest.importorskip("action_msgs.msg")
    import test_track_stream_tracker as base
    return base


class EventLog:
    """실행기 실행 기록 대역."""

    def __init__(self):
        self.events = []

    def record(self, event, **fields):
        self.events.append((event, fields))


def pallet_pick(monkeypatch, *, moving, place_mm=(265., 350., 280.), layout=PALLETS):
    """파레트 표로 BOLT_B 한 목표(track 모드)를 돌림. 놓는 점 z 0.28 = 바닥 0.10 + 상자 0.08 + 0.10(#542).
    부품은 놓으면 그 xy, z 0.13(파레트 상자 바닥 + 0.03)에 떨어진다.
    (결과, 팔 기록, 실행기, 실행 기록)."""
    base = _base()
    world_kw = {"belt_y_mps": .01} if moving else {}
    ex, world = base.make(base.NEW, moving=moving, track=True, world_kw=world_kw, monkeypatch=monkeypatch)
    ex.bin_layout = layout
    ex.event_log = EventLog()

    def release():
        if world.attached is not None:
            p = world.part()
            world.attached = None
            world.dropped = np.r_[p[:2], .13]
    world.release = release
    result, log = base.run_pick(ex, world, base.goal(world, place_position_mm=list(place_mm)))
    return result, log, ex, ex.event_log.events


@pytest.mark.parametrize("moving", [False, True])
def test_pallet_goal_rises_first_then_carries_and_names_the_bin(monkeypatch, moving):
    """파레트 P2-B 목표(먼저 올림 always): 성공, 들어 올린 뒤 놓는 높이까지 곧게 올리는 이동(20점, RISE_FIRST_S)
    → 상자 위로(1점) → 내려감 순서, 도착 기록·placed_bin_id가 P2-B.
    파레트 윗면 0.100 m(#542)에서는 상자 윗면 0.18 m가 들어 올린 높이보다 낮아 auto로는 올리지 않으므로 always로 본다."""
    base = _base()
    NEW = base.NEW
    always = BinLayout(PALLETS.name, "always", PALLETS.bins)
    result, log, ex, events = pallet_pick(monkeypatch, moving=moving, layout=always)
    assert result[0] == "ok", result
    assert ex.placed_bin_id == "P2-B"
    moves = base.arm_moves(log)
    # 상자 위로 가는 이동(1점, 명목 3 s)과 그 바로 앞(먼저 올림), 바로 뒤(내려감)
    carry = next(i for i, e in enumerate(moves[:-1]) if e[1] == 1 and e[2] == pytest.approx(base.arm_s(3.))
                 and moves[i + 1][1] == 20 and moves[i + 1][2] == pytest.approx(base.arm_s(1.5)))
    rise = carry - 1
    assert moves[rise][1] == 20 and moves[rise][2] == pytest.approx(base.arm_s(NEW.RISE_FIRST_S))
    assert moves[rise + 2][1] == 20 and moves[rise + 2][2] == pytest.approx(base.arm_s(1.5))
    release_tool_z = .28 + ex.demo.FINGER_REACH
    assert base.tool_z(ex, moves[rise]) == pytest.approx(release_tool_z, abs=1e-3)
    assert base.tool_z(ex, moves[rise + 1]) == pytest.approx(release_tool_z, abs=1e-3)
    rise_xy = ex.demo.forward(ex.chain, np.asarray(moves[rise][3]))[:2, 3]
    before_xy = ex.demo.forward(ex.chain, np.asarray(moves[rise - 1][3]))[:2, 3]
    assert np.allclose(rise_xy, before_xy, atol=1e-3)                    # 같은 xy에서 곧게 올림
    names = [e for e, _ in events]
    assert names.index("rise_first") < names.index("bin_arrival")
    assert dict(events)["bin_arrival"]["bin_id"] == "P2-B" and dict(events)["pick_plan"]["bin_id"] == "P2-B"


@pytest.mark.parametrize("moving", [False, True])
def test_pallet_goal_at_belt_height_has_no_rise_in_auto(monkeypatch, moving):
    """파레트 표(auto, 바닥 0.10, #542): 상자 윗면 0.18이 들어 올린 높이보다 낮아 먼저 올리지 않고 P2-B에 놓는다."""
    result, _, ex, events = pallet_pick(monkeypatch, moving=moving)
    assert result[0] == "ok", result
    assert ex.placed_bin_id == "P2-B"
    names = [e for e, _ in events]
    assert "rise_first" not in names and "bin_arrival" in names


@pytest.mark.parametrize("moving", [False, True])
def test_fixed_layout_goal_has_no_rise(monkeypatch, moving):
    """고정 상자 판(기본 표, auto): 먼저 올림 기록이 없고, 팔 명령이 먼저 올림을 끈 표(never)와 같으며,
    판정 상자는 sort_bin_bolt_b."""
    base = _base()
    world_kw = {"belt_y_mps": .01} if moving else {}
    runs = []
    for layout in (base.NEW.FIXED_LAYOUT, BinLayout("never", "never", FIXED_LAYOUT.bins)):
        ex, world = base.make(base.NEW, moving=moving, track=True, world_kw=world_kw, monkeypatch=monkeypatch)
        ex.bin_layout = layout
        ex.event_log = EventLog()
        result, log = base.run_pick(ex, world, base.goal(world))
        assert result[0] == "ok", result
        assert ex.placed_bin_id == "sort_bin_bolt_b"
        assert "rise_first" not in [e for e, _ in ex.event_log.events]
        runs.append((result, base.arm_moves(log)))
    assert base.same_path(runs[0][1], runs[1][1], atol=1e-9) and runs[0][0] == runs[1][0]


@pytest.mark.parametrize("place_mm, layout", [
    ((720., 170., 400.), None),               # 고정 표: 0.40은 높이 범위 밖
    ((265., 350., 180.), PALLETS),            # 파레트 표: 0.18은 바닥 0.10 기준 범위(0.20~0.34) 밖
    ((305., 350., 400.), PALLETS),            # 파레트 표: P2-B에서 x 4 cm 벗어남
    ((115., 350., 400.), PALLETS),            # 파레트 표: BOLT_B를 P2의 A 상자 자리에
])
def test_bad_place_is_invalid_target_before_any_motion(monkeypatch, place_mm, layout):
    """맞는 상자가 없는 놓는 점은 팔을 움직이기 전에 INVALID_TARGET, placed_bin_id는 None."""
    base = _base()
    result, log, ex, _ = pallet_pick(monkeypatch, moving=False, place_mm=place_mm,
                                     layout=base.NEW.FIXED_LAYOUT if layout is None else layout)
    assert result == ("SortFailure", "INVALID_TARGET")
    assert base.arm_moves(log) == [] and ex.placed_bin_id is None


def test_receiver_publishes_the_bin_the_executor_judged(tmp_path):
    """수신기: 실행기의 placed_bin_id(P1-B)를 BinCount bin_id로 내고, 다른 상자(P2-B)로 바뀌면 0부터 센다.
    placed_bin_id가 없는 실행기는 예전처럼 지금 상자 이름(sort_bin_bolt_b)."""
    pytest.importorskip("rclpy")
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    import test_bin_count_515 as bc

    class JudgingBackend(bc.FakeBackend):
        """실행기 대역: 정해 둔 상자 이름을 판정 상자로 둔다."""

        def __init__(self, bins):
            super().__init__()
            self.bins, self.placed_bin_id = list(bins), None

        def execute(self, request, publish, cancel_requested, *args, **kwargs):
            self.placed_bin_id = self.bins.pop(0)
            return super().execute(request, publish, cancel_requested, *args, **kwargs)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        for backend, expected in ((JudgingBackend(["P1-B", "P1-B", "P2-B"]), [("P1-B", 1), ("P1-B", 2), ("P2-B", 1)]),
                                  (bc.FakeBackend(), [("sort_bin_bolt_b", 1)] * 1)):
            node = bc.receiver(tmp_path / str(id(backend)), backend)
            try:
                for _ in expected:
                    assert node._execute(bc.FakeHandle(bc.goal("BOLT_B"))).status == "SUCCEEDED"
                assert [(m.bin_id, m.count) for m in node._bin_count_pub.sent] == expected
            finally:
                node.destroy_node()
    finally:
        rclpy.try_shutdown()


def test_wait_for_bin_uses_the_bin_floor(monkeypatch):
    """도착 대기: 파레트 상자(바닥 0.10)는 z 0.13 두 표본이면 도착, 예전 범위의 z 0.03은 끝내 BIN_ARRIVAL_UNCONFIRMED."""
    base = _base()
    import test_cycle_time_463 as cyc
    ex, world = base.make(base.NEW, moving=True, monkeypatch=monkeypatch)
    monkeypatch.setattr(ex.arm, "wait", lambda s: world.advance(s))
    spot = next(s for s in PALLETS.bins if s.bin_id == "P1-B")
    ex._wait_for_bin(cyc.StepTracker([(.085, -.35, .13)]), spot)
    with pytest.raises(base.NEW.SortFailure, match="BIN_ARRIVAL_UNCONFIRMED"):
        ex._wait_for_bin(cyc.StepTracker([(.085, -.35, .03)]), spot)


def test_recover_surface_on_a_pallet_bin():
    """복구 때 내려놓을 면: 파레트 상자 안쪽이면 바닥 0.10 + 0.004, 상자 밖이면 None."""
    assert PALLETS.recover_surface_z((.085, -.35)) == pytest.approx(.104)
    assert PALLETS.recover_surface_z((.16, -.35)) is None   # 두 상자 사이(파레트 가운데 x)
    assert math.isclose(FIXED_LAYOUT.recover_surface_z((.72, .17)), .004)


def test_bin_spot_is_frozen():
    """BinSpot은 바꿀 수 없다(표를 여러 목표가 함께 씀)."""
    spot = BinSpot("x", "BOLT_A", (.1, .2), 0., (.12, .16, .08))
    with pytest.raises(AttributeError):
        spot.floor_z_m = 1.


@pytest.mark.parametrize("args, message", [
    (["--bin-layout", "config/robot/bin_layout_pallets.yaml"], "requires --gazebo-project-root"),
    (["--bin-layout", "config/robot/no_such_layout.yaml", "--gazebo-project-root", str(ROOT)], "FileNotFoundError"),
])
def test_receiver_bin_layout_argument_errors_stop_before_ros(args, message, capsys, monkeypatch):
    """수신기 --bin-layout: 프로젝트 경로 없음·없는 파일은 ROS를 켜기 전에 인자 오류(종료 코드 2)로 멈춘다.
    rclpy.init은 막아 둔다: 인자를 모르는 예전 코드는 남은 인자를 ROS 인자로 넘기고 수신기를 띄워 끝없이 돌았다."""
    pytest.importorskip("rclpy")
    from robot_server_package import sort_manager as SM

    def no_ros(*args, **kwargs):
        raise RuntimeError("rclpy.init reached: the argument was not rejected")
    monkeypatch.setattr(SM.rclpy, "init", no_ros)
    with pytest.raises(SystemExit) as stop:
        SM.main(args)
    assert stop.value.code == 2 and message in capsys.readouterr().err
