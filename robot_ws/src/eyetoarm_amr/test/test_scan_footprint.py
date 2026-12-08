"""다리 지우기 필터 순수 함수 시험(ROS 없음): 다각형 읽기·여유·점 안 판정·스캔 지우기."""
import math

import pytest

from eyetoarm_amr.scan_footprint import Transform, check_polygon, filter_ranges, inside, pad_polygon, parse_polygon

BODY = [(0.20, 0.15), (0.20, -0.15), (-0.20, -0.15), (-0.20, 0.15)]
PALLET = [(0.24, 0.24), (0.24, -0.24), (-0.24, -0.24), (-0.24, 0.24)]
LIDAR = Transform(tx=0.19, tz=0.06)       # base_link → lidar_link(모델 센서 pose)


def yaw_tf(yaw, tx=0.0, ty=0.0):
    """z축 회전만 있는 변환."""
    return Transform(tx=tx, ty=ty, qz=math.sin(yaw / 2), qw=math.cos(yaw / 2))


def flat(points):
    """꼭짓점 목록을 [x0, y0, x1, y1, ...]로(근삿값 비교용)."""
    return [v for p in points for v in p]


def scan_hitting(points_xy, n=181):
    """lidar_link 기준 점들을 각도 칸에 넣은 스캔(나머지 칸 5 m). 반환: 거리 목록, 각 점의 칸 번호."""
    ranges = [5.0] * n
    idx = []
    for x, y in points_xy:
        i = round((math.atan2(y, x) + math.pi / 2) / (math.pi / 180))
        ranges[i] = math.hypot(x, y)
        idx.append(i)
    return ranges, idx


def test_parse_polygon_reads_yaml_list():
    """'[[x, y], ...]' 글을 꼭짓점 목록으로 읽는다."""
    assert parse_polygon('[[0.20, 0.15], [0.20, -0.15], [-0.20, -0.15], [-0.20, 0.15]]') == BODY


@pytest.mark.parametrize('text', ['[[0, 0], [1, 1]]', 'abc', '[[0, 0], [1], [2, 2]]', '[[0, 0], [1, .nan], [2, 2]]',
                                  '[[0, 0], [1, true], [2, 2]]', '{a: 1}', '[[0, 0], [1, 1], [2, "x"]]', '[['])
def test_parse_polygon_rejects_bad_text(text):
    """꼭짓점 3개 미만·모양이 틀림·비유한 수·참거짓·글자·깨진 글은 ValueError."""
    with pytest.raises(ValueError):
        parse_polygon(text)


def test_check_polygon_rejects_infinite():
    """외곽 토픽 값에 무한대가 있으면 거부한다."""
    with pytest.raises(ValueError):
        check_polygon([(0, 0), (1, math.inf), (1, 1)])


def test_pad_polygon_adds_padding_by_sign():
    """여유는 꼭짓점마다 x·y 부호 방향으로 더하고 0인 좌표는 그대로 둔다(polygon_filter.h padPolygon)."""
    assert flat(pad_polygon(PALLET, 0.015)) == pytest.approx([0.255, 0.255, 0.255, -0.255, -0.255, -0.255,
                                                              -0.255, 0.255])
    assert flat(pad_polygon([(0.0, 0.2), (0.1, 0.0), (-0.1, 0.0)], 0.01)) == pytest.approx([0.0, 0.21, 0.11, 0.0,
                                                                                            -0.11, 0.0])


@pytest.mark.parametrize('padding', [-0.01, math.nan, math.inf])
def test_pad_polygon_rejects_bad_padding(padding):
    """음수·비유한 여유는 거부한다."""
    with pytest.raises(ValueError):
        pad_polygon(BODY, padding)


def test_inside_rectangle_and_concave():
    """사각형 안·밖, 오목 다각형의 파인 곳(밖)을 맞게 판정한다."""
    assert inside(BODY, 0.0, 0.0)
    assert inside(BODY, 0.19, -0.14)
    assert not inside(BODY, 0.21, 0.0)
    assert not inside(BODY, 0.0, 0.16)
    concave = [(0, 0), (2, 0), (2, 2), (1, 1), (0, 2)]
    assert inside(concave, 0.5, 1.2)
    assert not inside(concave, 1.0, 1.5)


def test_transform_applies_rotation_then_translation():
    """센서 점을 회전한 뒤 옮긴다(90° 돌린 센서의 앞 1 m는 외곽 프레임 +y 1 m)."""
    assert yaw_tf(math.pi / 2, tx=0.1).apply_xy(1.0, 0.0) == pytest.approx((0.1, 1.0))
    assert LIDAR.apply_xy(0.05, 0.0) == pytest.approx((0.24, 0.0))


def test_filter_removes_carried_pallet_legs_only():
    """든 파레트 외곽(+여유)이면 앞 다리 두 개 점만 NaN, 바깥 장애물은 그대로다."""
    # 앞 다리 안쪽 면(base x 0.21~0.24, y ±0.21~0.24) → lidar 기준 x 0.02~0.05라 range_min 0.05 밖이 많아
    # 다리 옆면(y ±0.21, base x 0.23)처럼 라이다에서 0.05 m 넘는 점을 쓴다
    legs = [(0.04, 0.21), (0.04, -0.21), (0.05, -0.23)]
    wall = [(1.0, 0.0), (0.3, 0.5)]
    ranges, idx = scan_hitting(legs + wall)
    poly = pad_polygon(PALLET, 0.015)
    out, removed = filter_ranges(ranges, -math.pi / 2, math.pi / 180, 0.05, 8.0, LIDAR, poly)
    assert removed == 3
    assert all(math.isnan(out[i]) for i in idx[:3])
    assert [out[i] for i in idx[3:]] == [ranges[i] for i in idx[3:]]
    assert sum(math.isnan(r) for r in out) == 3


def test_filter_with_body_polygon_keeps_legs():
    """몸체 외곽(들지 않음)이면 같은 다리 점을 지우지 않는다."""
    legs = [(0.04, 0.21), (0.04, -0.21)]
    ranges, _ = scan_hitting(legs)
    out, removed = filter_ranges(ranges, -math.pi / 2, math.pi / 180, 0.05, 8.0, LIDAR, pad_polygon(BODY, 0.015))
    assert removed == 0
    assert out == ranges


def test_filter_skips_out_of_range_and_nonfinite():
    """range_min 미만·range_max 이상·inf·NaN 값은 다각형 안이라도 건드리지 않는다(laser_geometry 투영과 같음)."""
    big = [(-10, -10), (10, -10), (10, 10), (-10, 10)]
    ranges = [0.01, 8.0, math.inf, math.nan, 1.0]
    out, removed = filter_ranges(ranges, 0.0, 0.1, 0.05, 8.0, Transform(), big)
    assert removed == 1
    assert out[:3] == ranges[:3] and math.isnan(out[3]) and math.isnan(out[4])


def test_filter_does_not_change_input():
    """입력 거리 목록은 바꾸지 않고 새 목록을 돌려준다."""
    ranges = [0.1] * 5
    keep = list(ranges)
    filter_ranges(ranges, 0.0, 0.1, 0.05, 8.0, Transform(), [(-1, -1), (1, -1), (1, 1), (-1, 1)])
    assert ranges == keep
