"""#697: 상자 안에 놓인 부품 높이가 정리 영역에 드는지(고정 상자·파레트 판).

상자에는 두께 4 mm 바닥판이 있어(상자·파레트 모델의 바닥 충돌 모양) 부품 원점은 「상자 자리 바닥 + 4 mm + 부품 놓임 높이」다.
놓임 높이는 누운 볼트가 머리 반폭(M3×20 2.74 mm, M6×40 5 mm), 너트가 0(원점이 밑면)이다. Gazebo 실측(#679 파레트 판
M3 0.1067·M6 0.109)과 같다. 상자 없이 맨바닥에 놓인 M3(2.74 mm)는 아래 끝(바닥 + 3 mm)보다 낮아 지우지 않는다.
Gazebo 전송 모듈(gz.transport13)이 없으면 건너뛴다.
"""
from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

pytest.importorskip("gz.transport13")

from robot_server_package import gazebo_part_feeder as F  # noqa: E402
from robot_server_package.bin_layout import load_layout  # noqa: E402

ROOT = Path(__file__).resolve().parents[4]
# 부품 원점이 상자 바닥판 윗면에서 뜨는 높이(m)
REST = {"bolt_m3x20": 0.00274, "bolt_m6x40": 0.005, "nut_m6": 0.0}


def floor_top(model, collision):
    """모델 SDF에서 바닥판 충돌 상자의 윗면 높이(모델 원점 기준 m)."""
    tree = ET.parse(ROOT / "simulation" / "models" / model / "model.sdf")
    item = next(c for c in tree.iter("collision") if c.get("name") == collision)
    z = float(item.findtext("pose").split()[2])
    return z + float(item.findtext("geometry/box/size").split()[2]) / 2


def region_delay(regions, xyz):
    """tick()과 같은 판정: 이 위치가 드는 정리 영역의 머무는 시간. 없으면 None."""
    x, y, z = xyz
    return next((delay for (cx, cy), (hx, hy), delay, (low, high) in regions
                 if abs(x - cx) <= hx and abs(y - cy) <= hy and low <= z <= high), None)


def layouts():
    """(이름, 정리 영역, 볼트 상자 자리 [(가운데 xy, 자리 바닥 z, 바닥판 윗면까지 높이)]) 목록."""
    fixed = F.clear_regions()
    fixed_top = floor_top("sort_bin_bolt_a", "floor")
    pallets = load_layout(ROOT / "config" / "robot" / "bin_layout_pallets.yaml")
    # 파레트 모델 원점은 다리 바닥, 상자 자리 바닥(floor_z_m)은 윗판 윗면 0.100
    pallet_top = floor_top("pallet_bolt_ab", "bin_a_floor") - 0.100
    return [
        ("fixed", fixed, [(c, 0.0, fixed_top) for c, _h, _d in F.BIN_REGIONS[1:]]),
        ("pallets", F.clear_regions(pallets), [(s.center_xy_m, s.floor_z_m, pallet_top) for s in pallets.bins]),
    ]


def test_bin_floor_plate_is_4_mm_in_both_layouts():
    """고정 상자와 파레트 상자의 바닥판 윗면은 자리 바닥보다 4 mm 위다(놓임 높이 계산의 전제)."""
    assert floor_top("sort_bin_bolt_a", "floor") == pytest.approx(0.004)
    assert floor_top("pallet_bolt_ab", "bin_a_floor") == pytest.approx(0.104)
    assert floor_top("pallet_bolt_ab", "bin_b_floor") == pytest.approx(0.104)


@pytest.mark.parametrize("model", sorted(REST))
def test_part_resting_in_any_bolt_bin_is_cleared(model):
    """고정 상자·파레트 판의 모든 볼트 상자에서 바닥판에 놓인 M3·M6·너트는 정리 영역에 든다."""
    for name, regions, spots in layouts():
        for center, floor_z, top in spots:
            z = floor_z + top + REST[model]
            assert region_delay(regions, (*center, z)) == F.BOLT_CLEAR_DELAY_S, (name, center, model, z)


def test_nut_resting_in_nut_bin_is_cleared():
    """너트 상자 바닥판에 놓인 너트는 1 s 영역에 든다."""
    z = floor_top("sort_bin_nut", "floor") + REST["nut_m6"]
    assert region_delay(F.clear_regions(), (*F.NUT_BIN_REGION[0], z)) == 1.0


def test_below_floor_margin_above_top_and_outside_bins_are_not_cleared():
    """자리 바닥 + 3 mm 아래(맨바닥 M3), 윗면 위(든 부품), 상자 xy 밖은 지우지 않는다."""
    for name, regions, spots in layouts():
        for center, floor_z, _top in spots:
            for z in (floor_z + REST["bolt_m3x20"], floor_z + 0.0029, floor_z + 0.0751, floor_z + 0.20):
                assert region_delay(regions, (*center, z)) is None, (name, center, z)
            assert region_delay(regions, (center[0] + 0.08, center[1], floor_z + 0.0067)) is None, (name, center)
        # 벨트 위(x 0.55, y −0.5~0.5, z 0.1)는 어느 볼트 상자에도 들지 않는다
        for y in (-0.50, -0.35, 0.0, 0.35, 0.50):
            assert region_delay(regions, (0.55, y, 0.10256)) is None, (name, y)
