"""다리 지우기 필터의 순수 함수: 외곽 다각형 안에 든 스캔 점을 NaN으로 바꾼다(ROS 없음).

A 로봇 실행 상세설계 §4.1 「운반 상태에 따른 감지」 1번. 파레트를 들면 담당자 B 외곽(`local_costmap/footprint`)이
파레트 윗판 0.48 × 0.48 m가 되고, 그 안에 든 자기 파레트 다리 점을 지운다.

규칙은 `laser_filters` 2.0.10 `LaserScanPolygonFilter`(설치본 `polygon_filter.h`)와 같게 맞췄다.
- 여유: 꼭짓점마다 x·y를 부호 방향으로 padding만큼 더함(`padPolygon` 72~81행, 0인 좌표는 그대로).
- 점 안 판정: 짝홀 광선 교차(`inPolygon`, 같은 식). 경계 위 점은 식대로 정해짐(어느 쪽이든 여유가 덮음).
- 거리 범위 밖(range_min 미만·range_max 이상)과 비유한 값은 점으로 만들지 않으므로 건드리지 않음
  (laser_geometry 투영과 같음).
설치본 필터는 외곽 토픽을 받지 못해(#581 중간 보고) 같은 규칙을 이 모듈로 옮겼다(A 결정 2026-12-04 「가」).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

import yaml

Point = tuple[float, float]


@dataclass(frozen=True)
class Transform:
    """센서 프레임 → 외곽 프레임 변환(이동 x·y·z, 회전 사원수 x·y·z·w)."""

    tx: float = 0.0
    ty: float = 0.0
    tz: float = 0.0
    qx: float = 0.0
    qy: float = 0.0
    qz: float = 0.0
    qw: float = 1.0

    def apply_xy(self, x: float, y: float) -> Point:
        """센서 평면 점(x, y, 0)을 옮긴 뒤 외곽 프레임 x·y만 돌려준다(외곽은 바닥 평면 다각형)."""
        qx, qy, qz, qw = self.qx, self.qy, self.qz, self.qw
        # 회전 행렬 첫 두 줄(z = 0이라 셋째 열은 필요 없음)
        r00 = 1 - 2 * (qy * qy + qz * qz)
        r01 = 2 * (qx * qy - qz * qw)
        r10 = 2 * (qx * qy + qz * qw)
        r11 = 1 - 2 * (qx * qx + qz * qz)
        return (r00 * x + r01 * y + self.tx, r10 * x + r11 * y + self.ty)


def parse_polygon(text: str) -> list[Point]:
    """'[[x, y], [x, y], ...]' 글 → 꼭짓점 목록. 3개 미만·수가 아님·비유한 수면 ValueError."""
    try:
        data = yaml.safe_load(text)
    except yaml.YAMLError as exc:
        raise ValueError(f'polygon 글을 읽을 수 없음: {text!r}') from exc
    if not isinstance(data, list):
        raise ValueError(f'polygon은 [[x, y], ...] 목록이어야 함: {text!r}')
    return check_polygon(data)


def check_polygon(points: Sequence) -> list[Point]:
    """꼭짓점 목록 검사: 3개 이상, 각 꼭짓점은 유한한 수 둘. 아니면 ValueError."""
    out = []
    for p in points:
        if not isinstance(p, (list, tuple)) or len(p) != 2:
            raise ValueError(f'꼭짓점은 [x, y]여야 함: {p!r}')
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in p):
            raise ValueError(f'꼭짓점 값은 수여야 함: {p!r}')
        x, y = float(p[0]), float(p[1])
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError(f'꼭짓점 값이 유한하지 않음: {p!r}')
        out.append((x, y))
    if len(out) < 3:
        raise ValueError(f'다각형은 꼭짓점 3개 이상이어야 함(받은 {len(out)}개)')
    return out


def _sign0(v: float) -> float:
    """부호(0이면 0). polygon_filter.h sign0과 같음."""
    return -1.0 if v < 0.0 else (1.0 if v > 0.0 else 0.0)


def pad_polygon(points: Sequence[Point], padding: float) -> list[Point]:
    """꼭짓점마다 x·y를 부호 방향으로 padding만큼 넓힌다(원점 둘레 다각형 가정, polygon_filter.h와 같음)."""
    if not math.isfinite(padding) or padding < 0:
        raise ValueError(f'polygon_padding은 0 이상 유한한 수여야 함: {padding!r}')
    return [(x + _sign0(x) * padding, y + _sign0(y) * padding) for x, y in points]


def inside(polygon: Sequence[Point], x: float, y: float) -> bool:
    """점이 다각형 안인지(짝홀 광선 교차, polygon_filter.h inPolygon과 같은 식)."""
    c = False
    n = len(polygon)
    j = n - 1
    for i in range(n):
        xi, yi = polygon[i]
        xj, yj = polygon[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            c = not c
        j = i
    return c


def filter_ranges(ranges: Sequence[float], angle_min: float, angle_increment: float, range_min: float,
                  range_max: float, transform: Transform, polygon: Sequence[Point]) -> tuple[list[float], int]:
    """다각형 안에 든 점의 거리를 NaN으로 바꾼 새 목록과 지운 점 수를 돌려준다(입력은 바꾸지 않음)."""
    out = list(ranges)
    removed = 0
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r >= range_max:
            continue
        a = angle_min + i * angle_increment
        px, py = transform.apply_xy(r * math.cos(a), r * math.sin(a))
        if inside(polygon, px, py):
            out[i] = float('nan')
            removed += 1
    return out, removed
