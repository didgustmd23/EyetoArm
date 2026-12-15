"""#852: 상자 도착 판정을 Gazebo 파레트 실제 자세로 구한 실제 상자로 한다.

- real_bin_spot(ROS 없음): 실제 상자 위치·회전, 상자 축에서 본 「상자 안」, 표 상자로 돌아가는 안전장치.
- 실행기(가짜 월드, rclpy·xacro 필요): 놓기 직전 확인과 도착 판정이 같은 실제 상자를 쓰고, 파레트 자세는 한 번만 읽는다.
"""
from __future__ import annotations

from dataclasses import dataclass, fields, replace
import math
from pathlib import Path

import numpy as np
import pytest

from robot_server_package.bin_layout import (PALLET_BIN_OFFSETS_M, REAL_BIN_MAX_SHIFT_M, BinLayout, BinSpot,
                                             load_layout, real_bin_spot)

ROOT = Path(__file__).resolve().parents[4]
PALLETS = load_layout(ROOT / "config" / "robot" / "bin_layout_pallets.yaml")
SPOTS = {s.bin_id: s for s in PALLETS.bins}
# 월드 sort_cell_pallets.sdf의 파레트 놓인 자리(표 자리와 0 mm 차)
TABLE_POSES = {"pallet_p1": (.16, -.50, 0.), "pallet_p2": (.16, .50, math.pi)}
# 1단계 조사의 7번째 실패(5b397629, 세대 29)에서 내려진 pallet_p1 실제 자세
P1_DROPPED = {"pallet_p1": (.1696, -.5114, math.radians(2.05)), "pallet_p2": TABLE_POSES["pallet_p2"]}


def _real_center(pose, part_class):
    """파레트 자세와 모델 안 상자 자리로 구한 실제 상자 가운데(시험에서 따로 계산)."""
    x, y, yaw = pose
    ox, oy = PALLET_BIN_OFFSETS_M[part_class]
    return (x + math.cos(yaw) * ox - math.sin(yaw) * oy, y + math.sin(yaw) * ox + math.cos(yaw) * oy)


# ---------------------------------------------------------------- real_bin_spot(ROS 없음)

def test_table_poses_give_the_table_bins():
    """파레트가 표 자리에 있으면 네 상자 모두 표 상자와 같은 가운데, 회전 0."""
    for spot in PALLETS.bins:
        judged, why = real_bin_spot(spot, TABLE_POSES)
        assert why is None
        assert judged.center_xy_m == pytest.approx(spot.center_xy_m, abs=1e-9)
        assert judged.yaw_rad == pytest.approx(0., abs=1e-9)


def test_failure_852_reproduced_table_unconfirmed_real_arrived():
    """5b397629 재현: 실제 상자 벽 안쪽 띠(y −0.425)에 떨어진 부품은 표 상자로는 밖(도착 없음), 실제 상자로는 도착."""
    spot = SPOTS["P1-B"]
    part = (.090, -.425, .13)
    judged, why = real_bin_spot(spot, P1_DROPPED)
    assert why is None
    assert judged.center_xy_m == pytest.approx(_real_center(P1_DROPPED["pallet_p1"], "BOLT_B"))
    assert not spot.arrived(part)
    assert judged.arrived(part)


def test_part_outside_the_real_bin_is_not_arrived():
    """실제 상자 밖(실제 가운데에서 y 7.5 cm, 표 상자로는 안)에 떨어지면 실제 상자로는 도착이 아니다."""
    spot = SPOTS["P1-B"]
    judged, _ = real_bin_spot(spot, P1_DROPPED)
    cx, cy = judged.center_xy_m
    outside = (cx, cy + .075, .13)
    assert spot.arrived(outside) and not judged.arrived(outside)
    assert not judged.held_over((cx + .065, cy, .30))


def test_rotation_of_the_pallet_turns_the_bin():
    """파레트가 4° 돌면 상자도 돈다: 돈 축 기준으로 모서리 안쪽 점은 안, 돌지 않은 상자 모서리 점은 밖."""
    pose = (.16, -.50, math.radians(4.))
    judged, why = real_bin_spot(SPOTS["P1-B"], {"pallet_p1": pose})
    assert why is None and judged.yaw_rad == pytest.approx(math.radians(4.))
    cx, cy = judged.center_xy_m
    c, s = math.cos(judged.yaw_rad), math.sin(judged.yaw_rad)

    def world(u, v):
        """상자 축 (u, v)를 월드 점으로."""
        return (cx + c * u - s * v, cy + s * u + c * v, .13)

    unrotated = replace(judged, yaw_rad=0.)
    inside_turned = world(.049, .069)                  # 돈 상자 축으로 반폭 − 1 cm 바로 안쪽 모서리
    inside_plain = (cx + .049, cy + .069, .13)         # 돌지 않은 축으로 같은 모서리
    assert judged.arrived(inside_turned) and not unrotated.arrived(inside_turned)
    assert unrotated.arrived(inside_plain) and not judged.arrived(inside_plain)


def test_half_turn_pallet_counts_as_no_rotation():
    """P2(yaw π) 근처는 상자가 180° 대칭이라 회전 차이만 쓴다: −179.76°는 +0.24°."""
    pose = (.165, .495, math.radians(-179.76))
    judged, why = real_bin_spot(SPOTS["P2-B"], {"pallet_p2": pose})
    assert why is None
    assert judged.yaw_rad == pytest.approx(math.radians(.24))


@pytest.mark.parametrize("poses, reason", [
    ({}, "no_pallet_pose"),
    ({"pallet_p1": (float("nan"), -.50, 0.)}, "no_pallet_pose"),
    ({"pallet_p1": (.16 + REAL_BIN_MAX_SHIFT_M + .005, -.50, 0.)}, "shift"),
    ({"pallet_p1": (.16, -.50, math.radians(6.))}, "yaw"),
    ({"pallet_p1": (2.5, -3.0, 0.)}, "shift"),           # 파레트가 창고 쪽으로 옮겨짐
])
def test_missing_or_far_pallet_falls_back_to_the_table_bin(poses, reason):
    """자세 없음·비유한 값·3 cm 넘게 벗어남·5° 넘게 돎이면 표 상자를 그대로 쓰고 이유를 돌려준다."""
    spot = SPOTS["P1-B"]
    judged, why = real_bin_spot(spot, poses)
    assert judged is spot
    assert why is not None and why.startswith(reason)


def test_the_nearest_pallet_is_chosen_whichever_name():
    """파레트 이름과 셀을 묶지 않는다: 이름이 바뀌어 있어도 표 자리에 가까운 파레트의 상자를 고른다."""
    swapped = {"pallet_p2": (.165, -.505, math.radians(1.)), "pallet_p1": (.16, .50, math.pi)}
    judged, why = real_bin_spot(SPOTS["P1-B"], swapped)
    assert why is None
    assert judged.center_xy_m == pytest.approx(_real_center(swapped["pallet_p2"], "BOLT_B"))


def test_unrotated_spot_keeps_the_old_decisions():
    """yaw 0인 상자는 예전 식과 같은 판정(경계 바로 안·밖)."""
    spot = SPOTS["P1-B"]
    cx, cy = spot.center_xy_m
    assert spot.yaw_rad == 0.
    assert spot.arrived((cx + .0499, cy + .0699, .13))
    assert not spot.arrived((cx + .0501, cy, .13)) and not spot.arrived((cx, cy + .0701, .13))


# ---------------------------------------------------------------- 실행기(가짜 월드, rclpy·xacro 필요)

CALLS = []


@dataclass(frozen=True)
class RecordingSpot(BinSpot):
    """판정에 쓰인 상자(가운데·회전)를 CALLS에 남기는 상자."""

    def held_over(self, p):
        """놓기 직전 확인에 쓰인 상자를 남긴다."""
        CALLS.append(("held_over", self.center_xy_m, self.yaw_rad))
        return super().held_over(p)

    def arrived(self, p):
        """도착 판정에 쓰인 상자를 남긴다."""
        CALLS.append(("arrived", self.center_xy_m, self.yaw_rad))
        return super().arrived(p)


RECORDING = BinLayout(PALLETS.name, PALLETS.rise_first,
                      tuple(RecordingSpot(**{f.name: getattr(s, f.name) for f in fields(BinSpot)})
                            for s in PALLETS.bins))


class PalletPoses:
    """가짜 월드의 부품 자세에 파레트 자세를 더한 SimPoses 대역. pallets() 호출 수를 센다."""

    def __init__(self, parts, pallets):
        self.parts, self.poses, self.reads = parts, dict(pallets), 0

    def __call__(self):
        """부품 자세(가짜 월드 그대로)."""
        return self.parts()

    def pallets(self):
        """파레트 자세. 읽은 횟수를 센다."""
        self.reads += 1
        return dict(self.poses)


def _run(monkeypatch, pallets):
    """파레트 표로 BOLT_B 한 목표(track, 놓는 점 P2-B (0.265, 0.35))를 실제 파레트 자세와 함께 돌린다."""
    import test_bin_layout_534 as t534
    base = t534._base()
    ex, world = base.make(base.NEW, track=True, monkeypatch=monkeypatch)
    ex.bin_layout = RECORDING
    ex.event_log = t534.EventLog()
    ex.sim_poses = PalletPoses(ex.sim_poses, pallets)

    def release():
        """놓으면 그 xy, z 0.13(상자 바닥 + 0.03)에 떨어진다."""
        if world.attached is not None:
            p = world.part()
            world.attached = None
            world.dropped = np.r_[p[:2], .13]
    world.release = release

    CALLS.clear()
    result, _ = base.run_pick(ex, world, base.goal(world, place_position_mm=[265., 350., 280.]))
    warnings = [m for m in ex.node.logs if "bin judge uses the table bin" in m]      # 가짜 로거는 한 목록에 모은다
    return result, ex, ex.event_log.events, warnings


def test_held_over_and_arrival_use_the_same_real_bin(monkeypatch):
    """놓기 직전 확인과 도착 판정이 모두 실제 파레트 자세로 구한 같은 상자를 쓰고, 파레트 자세는 한 번만 읽는다."""
    pose = (.17, .505, math.pi + math.radians(1.))
    result, ex, events, warnings = _run(monkeypatch, {"pallet_p2": pose})
    assert result[0] == "ok", result
    expected = _real_center(pose, "BOLT_B")
    kinds = [k for k, _, _ in CALLS]
    assert "held_over" in kinds and "arrived" in kinds
    assert all(c == pytest.approx(expected) and y == pytest.approx(math.radians(1.)) for _, c, y in CALLS)
    assert ex.sim_poses.reads == 1 and not warnings
    judge = [f for e, f in events if e == "bin_judge"]
    assert len(judge) == 1 and judge[0]["source"] == "pallet_pose" and judge[0]["bin_id"] == "P2-B"


def test_shifted_pallet_stops_before_release_outside_the_real_bin(monkeypatch):
    """파레트가 x로 2.5 cm 밀려 놓는 점이 실제 상자 밖이면(표 상자로는 안) 놓기 전에 PART_LOST_BEFORE_RELEASE."""
    result, _, _, _ = _run(monkeypatch, {"pallet_p2": (.135, .50, math.pi)})
    assert result[0] != "ok" and "PART_LOST_BEFORE_RELEASE" in str(result)
    assert [k for k, _, _ in CALLS] == ["held_over"]


@pytest.mark.parametrize("pallets", [{}, {"pallet_p2": (.20, .50, math.pi)}])
def test_no_pose_or_far_pallet_uses_the_table_bin_with_one_warning(monkeypatch, pallets):
    """파레트 자세가 없거나 4 cm 벗어났으면 표 상자로 판정해 성공하고, 경고·사건을 목표당 한 번 남긴다."""
    result, ex, events, warnings = _run(monkeypatch, pallets)
    assert result[0] == "ok", result
    table = SPOTS["P2-B"]
    assert all(c == pytest.approx(table.center_xy_m) and y == 0. for _, c, y in CALLS)
    assert len(warnings) == 1 and "P2-B" in warnings[0]
    judge = [f for e, f in events if e == "bin_judge"]
    assert len(judge) == 1 and judge[0]["source"] == "table"


def test_sim_poses_keeps_pallets_apart_from_parts():
    """SimPoses: 파레트 이름은 부품 목록에 섞이지 않고 (x, y, yaw)로 따로 모인다(쿼터니언 yaw 변환 포함)."""
    pytest.importorskip("rclpy")
    from threading import Lock
    from types import SimpleNamespace as NS
    from robot_server_package.gazebo_sort_executor import SimPoses

    poses = SimPoses.__new__(SimPoses)          # gz 구독 없이 받은 메시지 처리만 본다
    poses._lock, poses._poses, poses._pallets = Lock(), {}, {}
    half = math.radians(178.) / 2.
    message = NS(pose=[
        NS(name="part_1", position=NS(x=.1, y=.2, z=.3), orientation=NS(w=1., x=0., y=0., z=0.)),
        NS(name="pallet_p2", position=NS(x=.165, y=.495, z=0.),
           orientation=NS(w=math.cos(half), x=0., y=0., z=math.sin(half))),
        NS(name="amr_1", position=NS(x=1., y=1., z=0.), orientation=NS(w=1., x=0., y=0., z=0.)),
    ])
    poses._on_poses(message)
    assert set(poses()) == {"part_1"}
    assert set(poses.pallets()) == {"pallet_p2"}
    assert poses.pallets()["pallet_p2"] == pytest.approx((.165, .495, math.radians(178.)))
