"""내려놓을 자리 검사(A 결정 2026-12-09): 파레트가 출하장 바닥 구역(빨간 바닥) 안에 놓이는지.

목표는 칸 중심이고, 구역은 「이보다 벗어나면 성공이 아니다」의 한계다.
- 파레트 바닥면 = 로봇 추정 자세(AMCL) 가운데, 로봇 방향으로 돌린 직사각형(든 동안 파레트 가운데 = 로봇 가운데).
  실물에는 파레트 참값이 없으므로 로봇 위치 추정 기준이다.
- require 'footprint'(기본): 바닥면 네 모서리가 모두 구역 안. 'center': 가운데 한 점만.
- 구역은 볼록 다각형(지도 좌표 m). 경계 위는 안으로 본다.
- 여유 = 판정 점들에서 구역 변까지의 가장 짧은 안쪽 거리(m). 음수면 그만큼 밖으로 나감.

ROS에 의존하지 않는다(단위 시험 대상).
"""
import math
from dataclasses import dataclass

REQUIRE_MODES = ('footprint', 'center')
EDGE_TOLERANCE_M = 1e-9   # 경계 위를 안으로 볼 때 부동소수 반올림 여유


@dataclass(frozen=True)
class DropZone:
    """구역 다각형, 검사할 nodeId, 파레트 크기(로봇 앞뒤 길이, 좌우 폭 m), 판정 방식."""

    polygon: tuple[tuple[float, float], ...]
    nodes: tuple[str, ...]
    pallet_size: tuple[float, float] = (0.48, 0.48)
    require: str = 'footprint'

    def __post_init__(self):
        """꼭짓점 셋 이상·유한한 수·볼록, 크기 양수, 판정 방식 이름 확인."""
        if len(self.polygon) < 3:
            raise ValueError(f'drop_zone.polygon은 꼭짓점 셋 이상: {self.polygon!r}')
        if not all(_finite(v) for point in self.polygon for v in point):
            raise ValueError(f'drop_zone.polygon 좌표는 유한한 수: {self.polygon!r}')
        if _orientation(self.polygon) == 0:
            raise ValueError(f'drop_zone.polygon은 넓이가 있는 볼록 다각형이어야 함: {self.polygon!r}')
        if len(self.pallet_size) != 2 or not all(_finite(v) and v > 0 for v in self.pallet_size):
            raise ValueError(f'drop_zone.pallet_size_m은 양수 두 개: {self.pallet_size!r}')
        if self.require not in REQUIRE_MODES:
            raise ValueError(f'drop_zone.require는 {REQUIRE_MODES} 가운데 하나: {self.require!r}')
        if not self.nodes or not all(isinstance(n, str) and n for n in self.nodes):
            raise ValueError(f'drop_zone.nodes는 비어 있지 않은 nodeId 목록: {self.nodes!r}')


@dataclass(frozen=True)
class ZoneCheck:
    """검사 결과. margin: 판정 점에서 구역 변까지 가장 짧은 안쪽 거리(m, 음수면 밖)."""

    inside: bool
    margin: float
    detail: str


def pallet_corners(x: float, y: float, yaw: float, size: tuple[float, float]) -> list[tuple[float, float]]:
    """가운데 (x, y), 방향 yaw인 직사각형(앞뒤 size[0], 좌우 size[1])의 네 모서리."""
    half_l, half_w = size[0] / 2, size[1] / 2
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + dx * c - dy * s, y + dx * s + dy * c)
            for dx, dy in ((half_l, half_w), (half_l, -half_w), (-half_l, -half_w), (-half_l, half_w))]


def check_drop(zone: DropZone, pose: tuple[float, float, float]) -> ZoneCheck:
    """로봇 자세 (x, y, yaw)에서 내리면 파레트가 구역 안인지."""
    x, y, yaw = pose
    if not all(_finite(v) for v in (x, y, yaw)):
        return ZoneCheck(False, -math.inf, f'로봇 자세가 유한하지 않음: {pose!r}')

    # 1) 판정 점: 바닥면 네 모서리 또는 가운데
    points = pallet_corners(x, y, yaw, zone.pallet_size) if zone.require == 'footprint' else [(x, y)]

    # 2) 점마다 구역 변까지의 안쪽 거리, 가장 작은 값
    margin = min(_inner_distance(zone.polygon, p) for p in points)
    what = '파레트 바닥면 전체' if zone.require == 'footprint' else '파레트 가운데'
    where = f'로봇 추정 ({x:.3f}, {y:.3f}, {math.degrees(yaw):.1f}°)'
    if margin >= -EDGE_TOLERANCE_M:
        return ZoneCheck(True, margin, f'{what}가 구역 안(여유 {margin:.3f} m, {where})')
    return ZoneCheck(False, margin, f'{what}가 구역 밖으로 {-margin:.3f} m 나감({where})')


def _inner_distance(polygon, point) -> float:
    """볼록 다각형 변들까지의 안쪽(+)·바깥쪽(−) 거리 가운데 가장 작은 값."""
    sign = _orientation(polygon)
    px, py = point
    best = math.inf
    for (ax, ay), (bx, by) in zip(polygon, polygon[1:] + polygon[:1]):
        length = math.hypot(bx - ax, by - ay)
        if length == 0:
            continue
        cross = (bx - ax) * (py - ay) - (by - ay) * (px - ax)
        best = min(best, sign * cross / length)
    return best


def _orientation(polygon) -> int:
    """볼록이면 꼭짓점 차례 방향(+1 반시계, −1 시계), 볼록이 아니거나 넓이가 없으면 0."""
    signs = set()
    n = len(polygon)
    for i in range(n):
        (ax, ay), (bx, by), (cx, cy) = polygon[i], polygon[(i + 1) % n], polygon[(i + 2) % n]
        cross = (bx - ax) * (cy - by) - (by - ay) * (cx - bx)
        if abs(cross) > 1e-12:
            signs.add(1 if cross > 0 else -1)
    return signs.pop() if len(signs) == 1 else 0


def _finite(value) -> bool:
    """bool이 아닌 유한한 수."""
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def parse_drop_zone(section: dict | None) -> DropZone | None:
    """`drop_zone: {nodes: [..], polygon: [[x, y], ..], pallet_size_m: [l, w], require: footprint|center}` → DropZone.

    섹션이 없거나 polygon이 비면 None(검사 안 함, 연결부가 시작 로그에 남김). 형이 틀리면 ValueError.
    """
    if not section:
        return None
    if not isinstance(section, dict):
        raise ValueError('drop_zone은 사전')
    polygon = section.get('polygon') or []
    if not polygon:
        return None
    if not isinstance(polygon, list) or not all(isinstance(p, (list, tuple)) and len(p) == 2 for p in polygon):
        raise ValueError(f'drop_zone.polygon은 [[x, y], ...]: {polygon!r}')
    nodes = section.get('nodes') or []
    if not isinstance(nodes, list):
        raise ValueError(f'drop_zone.nodes는 nodeId 목록: {nodes!r}')
    size = section.get('pallet_size_m', [0.48, 0.48])
    if not isinstance(size, (list, tuple)):
        raise ValueError(f'drop_zone.pallet_size_m은 [길이, 폭]: {size!r}')
    return DropZone(tuple(tuple(p) for p in polygon), tuple(nodes), tuple(size), section.get('require', 'footprint'))
