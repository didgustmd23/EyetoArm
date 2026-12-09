"""내려놓을 바닥 구역 판정 시험(drop_zone.py, A 결정 2026-12-09).

구역은 창고 판 출하장 빨간 바닥(지도 x −6.675~−4.625, y −4.15~−3.15)을 그대로 쓴다. 파레트 0.48 × 0.48 m.
"""
import math

import pytest

from eyetoarm_amr.drop_zone import DropZone, check_drop, pallet_corners, parse_drop_zone

RED = ((-6.675, -4.15), (-4.625, -4.15), (-4.625, -3.15), (-6.675, -3.15))
SHIP_2 = (-5.175, -3.65)
DOWN = -math.pi / 2                      # 칸 안에서 로봇이 보는 방향(−y)


def zone(require='footprint', polygon=RED):
    """출하 칸 둘을 검사하는 빨간 바닥 구역."""
    return DropZone(polygon, ('SHIP_1', 'SHIP_2'), (0.48, 0.48), require)


def test_pallet_at_slot_center_is_inside():
    """칸 중심에 내리면 바닥면 전체가 안이고, 여유는 가장 가까운 변(y 변 0.5 m)까지 0.5 − 0.24 = 0.26 m."""
    result = check_drop(zone(), (*SHIP_2, DOWN))
    assert result.inside
    assert result.margin == pytest.approx(0.26)


def test_pallet_overlapping_the_edge_is_outside_in_footprint_mode():
    """가운데는 안이지만 바닥면이 오른쪽 변(x −4.625)에 걸치면 전체 판정에서는 밖, 나간 길이를 설명에 쓴다."""
    result = check_drop(zone(), (-4.70, -3.65, DOWN))
    assert not result.inside
    assert result.margin == pytest.approx(-0.165)
    assert '밖으로 0.165 m' in result.detail


def test_pallet_completely_outside_is_outside():
    """접근점(칸 밖 y −3.00)에 내리면 밖."""
    result = check_drop(zone(), (-5.175, -3.00, DOWN))
    assert not result.inside
    assert result.margin == pytest.approx(-0.39)


def test_pallet_touching_the_edge_from_inside_is_inside():
    """바닥면 변이 구역 변에 딱 닿으면(경계 위) 안으로 본다."""
    assert check_drop(zone(), (-4.625 - 0.24, -3.65, DOWN)).inside


def test_rotated_pallet_corners_reach_further():
    """10° 돈 파레트는 모서리가 더 나간다: 돌지 않으면 안인 자리가 10° 돌면 밖이 된다."""
    x = -4.625 - 0.25                    # 돌지 않으면 변까지 0.01 m 여유
    assert check_drop(zone(), (x, -3.65, DOWN)).inside

    rotated = check_drop(zone(), (x, -3.65, DOWN + math.radians(10)))
    reach = 0.24 * (math.cos(math.radians(10)) + math.sin(math.radians(10)))   # 돈 정사각형의 x 방향 반폭
    assert not rotated.inside
    assert rotated.margin == pytest.approx(0.25 - reach)


def test_rotated_pallet_at_center_is_still_inside():
    """칸 중심에서는 10° 돌아도 안(여유가 줄어들 뿐)."""
    result = check_drop(zone(), (*SHIP_2, DOWN + math.radians(10)))
    assert result.inside
    assert result.margin == pytest.approx(0.5 - 0.24 * (math.cos(math.radians(10)) + math.sin(math.radians(10))))


def test_center_mode_accepts_overlap_that_footprint_mode_rejects():
    """같은 걸친 자세가 「중심」 판정에서는 안, 「전체」 판정에서는 밖이다."""
    pose = (-4.70, -3.65, DOWN)
    assert not check_drop(zone('footprint'), pose).inside
    center = check_drop(zone('center'), pose)
    assert center.inside
    assert center.margin == pytest.approx(0.075)
    assert '가운데' in center.detail


def test_center_mode_rejects_center_outside():
    """「중심」 판정에서도 가운데가 밖이면 밖."""
    assert not check_drop(zone('center'), (-4.60, -3.65, DOWN)).inside


def test_polygon_order_does_not_matter():
    """꼭짓점을 시계 방향으로 줘도 같은 판정."""
    clockwise = tuple(reversed(RED))
    for pose in ((*SHIP_2, DOWN), (-4.70, -3.65, DOWN)):
        assert check_drop(zone(polygon=clockwise), pose) == check_drop(zone(), pose)


def test_non_finite_pose_is_outside():
    """자세가 유한하지 않으면 안으로 치지 않는다."""
    assert not check_drop(zone(), (math.nan, -3.65, DOWN)).inside


def test_pallet_corners_follow_heading():
    """방향 0이면 x 앞뒤 0.24, y 좌우 0.24 모서리."""
    corners = sorted((round(x, 6), round(y, 6)) for x, y in pallet_corners(1.0, 2.0, 0.0, (0.48, 0.48)))
    assert corners == [(0.76, 1.76), (0.76, 2.24), (1.24, 1.76), (1.24, 2.24)]


# ---------------------------------------------------------------- 설정 읽기

def test_parse_without_zone_is_none():
    """설정에 구역이 없거나 다각형이 비면 None(검사 안 함)."""
    assert parse_drop_zone(None) is None
    assert parse_drop_zone({}) is None
    assert parse_drop_zone({'nodes': ['SHIP_2'], 'polygon': []}) is None


def test_parse_reads_zone_and_defaults_to_footprint():
    """다각형·자리를 읽고, 판정 방식을 주지 않으면 「전체」, 파레트 크기 기본은 0.48 m."""
    z = parse_drop_zone({'nodes': ['SHIP_1', 'SHIP_2'], 'polygon': [list(p) for p in RED]})
    assert z.polygon == RED and z.nodes == ('SHIP_1', 'SHIP_2')
    assert z.require == 'footprint' and z.pallet_size == (0.48, 0.48)


def test_parse_switches_to_center():
    """require: center로 「중심」 판정."""
    z = parse_drop_zone({'nodes': ['SHIP_2'], 'polygon': [list(p) for p in RED], 'require': 'center'})
    assert z.require == 'center'


@pytest.mark.parametrize('section', [
    {'nodes': ['SHIP_2'], 'polygon': [[0, 0], [1, 0]]},                                   # 꼭짓점 둘
    {'nodes': ['SHIP_2'], 'polygon': [[0, 0], [1, 0], [2, 0]]},                           # 넓이 없음
    {'nodes': ['SHIP_2'], 'polygon': [[0, 0], [2, 0], [1, 0.2], [1, 1], [0, 1]][::1] + [[0.5, 0.5]]},   # 볼록 아님
    {'nodes': ['SHIP_2'], 'polygon': [[0, 0], [1, 0], [1, 'a']]},                          # 수 아님
    {'nodes': ['SHIP_2'], 'polygon': [[0, 0], [1, 0], [1, 1]], 'require': 'half'},         # 모르는 방식
    {'nodes': ['SHIP_2'], 'polygon': [[0, 0], [1, 0], [1, 1]], 'pallet_size_m': [0.48, 0]},   # 크기 0
    {'nodes': [], 'polygon': [[0, 0], [1, 0], [1, 1]]},                                   # 자리 없음
    {'nodes': ['SHIP_2'], 'polygon': [[0, 0], [1, 0], [1, math.inf]]},                     # 무한
])
def test_parse_rejects_bad_zone(section):
    """잘못된 구역 설정은 시작할 때 설정 오류(조용히 검사를 끄지 않음)."""
    with pytest.raises(ValueError):
        parse_drop_zone(section)
