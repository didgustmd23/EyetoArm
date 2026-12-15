"""놓을 상자 자리 표(#534, 로봇 실행 설계 §4.2·§4.2.1).

ROS 없는 순수 로직이다. C 실행기(gazebo_sort_executor.py)는 예전에 종류마다 상자 하나를 코드에 고정했다
(`PARTS`의 (0.72, −0.05)·(0.72, 0.17), 바닥 z 0). 이제는 종류마다 상자 여러 개를 이 표로 받는다.

- 표가 없으면 ``FIXED_LAYOUT``(1~3주차 고정 상자 두 개)을 쓴다. 판정 값이 예전 코드와 같다.
- 파레트 판은 설정 파일(``config/robot/bin_layout_pallets.yaml``)로 고른다. P1·P2 파레트에 A·B 상자씩.

판정 허용값은 상자 크기와 바닥 높이에서 나온다. 고정 상자(월드 x 0.12 · y 0.16 · 높이 0.08, 바닥 0)에서
예전 상수와 같아지도록 여유를 정했다.

- 놓는 xy 허용: 상자 반폭 − 놓는 여유. 여유는 표마다 `place_margin_m`(없으면 0.025 m). 고정 상자에서 (0.035, 0.055).
  파레트 판은 0.010 m라 (0.050, 0.070) = 아래 「상자 안」 경계와 같다(#761·#764: 셀에 내려놓은 파레트가 틀어지면
  상자 가운데가 자리표에서 옆으로 수 cm 움직일 수 있음, D 지도·좌표 상세설계 §6.4).
- 상자 안(도착·놓기 직전 확인): 반폭 − 0.01 m. 고정 상자에서 (0.05, 0.07).
- 놓는 높이: 바닥 + 0.10 ~ 바닥 + 0.24. 고정 상자에서 0.10~0.24이고, 파레트(바닥 0.10, #542)에서 0.20~0.34라
  B 식 놓는 점 0.28(바닥 + 상자 0.08 + 0.10)을 받는다.
- 도착 높이: 바닥 + 0.002 < z < 바닥 + 높이 − 0.01. 고정 상자에서 0.002~0.07.
- 놓기 직전 쥔 부품 높이: 바닥 + 0.08 초과. 고정 상자에서 0.08.
- 복구 때 상자 바닥 위에 내려놓는 자리: 반폭 − 0.035 m 안, 바닥 + 0.004. 고정 상자에서 (0.025, 0.045)·0.004.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
import math
from pathlib import Path

FILE_FORMAT = "eyetoarm.c_bin_layout"
FILE_VERSION = 1
RISE_FIRST_MODES = ("auto", "always", "never")
PART_CLASSES = ("BOLT_A", "BOLT_B")        # C 실행기가 집어 놓는 종류(너트는 상자로 옮기지 않음)

PLACE_MARGIN_M = .025                       # 놓는 여유 기본값(표에 place_margin_m이 없을 때)
INSIDE_MARGIN_M = .01
RECOVER_MARGIN_M = .035
PLACE_Z_ABOVE_FLOOR_M = (.10, .24)
ARRIVAL_FLOOR_MARGIN_M = .002
ARRIVAL_RIM_MARGIN_M = .01
HELD_ABOVE_FLOOR_M = .08
RECOVER_SURFACE_ABOVE_FLOOR_M = .004

# #852: 파레트 모델(pallet_bolt_ab) 안 상자 가운데(모델 좌표, m). scripts/pallet_sdf.py AB_DX·AB_DY와 같다.
# 파레트 실제 자세(gz)에 이 값을 돌려 더하면 실제 상자 가운데가 된다.
PALLET_BIN_OFFSETS_M = {"BOLT_A": (.075, .15), "BOLT_B": (-.075, .15)}
REAL_BIN_MAX_SHIFT_M = .03                  # 실제 상자가 표 자리에서 이보다 멀면 표 상자로 판정
REAL_BIN_MAX_YAW_RAD = math.radians(5.)     # 실제 상자가 이보다 많이 돌았으면 표 상자로 판정


def _limit(value):
    """허용 경계를 1 nm로 반올림한다. 반폭 − 여유(0.06 − 0.025 = 0.034999…)가 예전 상수(0.035)와 같은 경계가 되게."""
    return round(value, 9)


class BinLayoutError(ValueError):
    """상자 자리 표가 잘못됨(파일 형식, 값 범위, 겹치는 자리)."""


@dataclass(frozen=True)
class BinSpot:
    """상자 하나. 좌표는 base_link 기준 m, 크기는 월드 축 기준(yaw를 돌린 뒤의 x 폭, y 폭, 높이).

    place_margin_m은 놓는 xy 허용 여유(반폭 − 여유까지 받음). 표 파일의 `place_margin_m`이 모든 상자에 들어간다(#764).
    yaw_rad는 표 자세에서 더 돈 각도다(#852 실제 파레트 자세로 구한 상자만 0이 아님). 「상자 안」 판정을 상자 축에서 한다.
    """

    bin_id: str
    part_class: str
    center_xy_m: tuple[float, float]
    floor_z_m: float
    size_xyz_m: tuple[float, float, float]
    place_margin_m: float = PLACE_MARGIN_M
    yaw_rad: float = 0.

    @property
    def half_xy_m(self):
        """상자 반폭(x, y)."""
        return self.size_xyz_m[0] / 2., self.size_xyz_m[1] / 2.

    @property
    def top_z_m(self):
        """상자 윗면(벽 위 끝) 높이."""
        return self.floor_z_m + self.size_xyz_m[2]

    def _within(self, xy, margin):
        hx, hy = self.half_xy_m
        dx, dy = xy[0] - self.center_xy_m[0], xy[1] - self.center_xy_m[1]

        # #852: 돈 상자는 부품 위치를 상자 회전만큼 되돌려 상자 축에서 본다(yaw 0이면 예전 식 그대로)
        if self.yaw_rad:
            c, s = math.cos(self.yaw_rad), math.sin(self.yaw_rad)
            dx, dy = c * dx + s * dy, -s * dx + c * dy

        return bool(abs(dx) < _limit(hx - margin) and abs(dy) < _limit(hy - margin))

    def accepts_place_xy(self, xy):
        """놓는 xy가 이 상자 허용(반폭 − 놓는 여유) 안인지. 여유 0.025면 예전 `|place − bin| <= (0.035, 0.055)`와 같은 경계."""
        hx, hy = self.half_xy_m
        return bool(abs(xy[0] - self.center_xy_m[0]) <= _limit(hx - self.place_margin_m)
                and abs(xy[1] - self.center_xy_m[1]) <= _limit(hy - self.place_margin_m))

    def accepts_place_z(self, z):
        """놓는 높이가 바닥 기준 범위 안인지."""
        low, high = PLACE_Z_ABOVE_FLOOR_M
        return bool(_limit(self.floor_z_m + low) <= z <= _limit(self.floor_z_m + high))

    def contains_xy(self, xy):
        """부품 xy가 벽 안쪽(반폭 − 0.01)인지. 도착·놓기 직전 확인에 씀."""
        return self._within(xy, INSIDE_MARGIN_M)

    def arrived(self, xyz):
        """부품이 상자 안, 바닥 위·벽 위 끝 아래에 있는지(도착 판정 한 표본)."""
        return bool(self.contains_xy(xyz[:2])
                    and _limit(self.floor_z_m + ARRIVAL_FLOOR_MARGIN_M) < xyz[2] < _limit(self.top_z_m - ARRIVAL_RIM_MARGIN_M))

    def held_over(self, xyz):
        """놓기 직전: 쥔 부품이 상자 위(xy 안, 바닥 + 0.08 초과)에 있는지."""
        return bool(self.contains_xy(xyz[:2]) and xyz[2] > _limit(self.floor_z_m + HELD_ABOVE_FLOOR_M))

    def recover_surface_z(self, xy):
        """복구 때 이 상자 바닥에 내려놓을 수 있는 xy면 바닥 면 높이, 아니면 None."""
        hx, hy = self.half_xy_m
        if (abs(xy[0] - self.center_xy_m[0]) <= _limit(hx - RECOVER_MARGIN_M)
                and abs(xy[1] - self.center_xy_m[1]) <= _limit(hy - RECOVER_MARGIN_M)):
            return _limit(self.floor_z_m + RECOVER_SURFACE_ABOVE_FLOOR_M)
        return None


def _fold_half_turn(angle):
    """각도를 (−π/2, π/2]로 접는다. 상자는 180° 돌려도 같은 모양이라 이만큼만 판정에 쓴다."""
    folded = math.remainder(angle, math.pi)
    return math.pi / 2 if math.isclose(folded, -math.pi / 2) else folded


def real_bin_spot(spot, pallet_poses):
    """#852: 파레트 실제 자세에서 구한 실제 상자. (판정 상자, 표 상자를 쓴 이유 또는 None)을 돌려준다.

    pallet_poses는 파레트 모델 이름 → (x, y, yaw) 월드 자세다. 셀에 어느 파레트가 있는지는 묻지 않고, 각 파레트의
    이 종류 상자 자리 가운데 표 자리에 가장 가까운 것을 고른다. 자세가 없거나, 가장 가까운 상자가
    REAL_BIN_MAX_SHIFT_M보다 멀거나, REAL_BIN_MAX_YAW_RAD보다 돌았으면 표 상자를 그대로 돌려준다(안전장치).
    """
    offset = PALLET_BIN_OFFSETS_M.get(spot.part_class)
    if offset is None:
        return spot, "no_pallet_bin_for_class"

    # 1) 파레트마다 이 종류 상자의 실제 가운데와 표 자리까지 거리
    best = None
    for name, (px, py, yaw) in sorted(pallet_poses.items()):
        if not all(math.isfinite(v) for v in (px, py, yaw)):
            continue
        c, s = math.cos(yaw), math.sin(yaw)
        center = (px + c * offset[0] - s * offset[1], py + s * offset[0] + c * offset[1])
        shift = math.hypot(center[0] - spot.center_xy_m[0], center[1] - spot.center_xy_m[1])
        if best is None or shift < best[0]:
            best = (shift, name, center, _fold_half_turn(yaw))
    if best is None:
        return spot, "no_pallet_pose"

    # 2) 안전장치: 표 자리에서 많이 벗어났으면 표 상자
    shift, name, center, turn = best
    if shift > REAL_BIN_MAX_SHIFT_M:
        return spot, f"shift {shift * 1000.:.1f} mm > {REAL_BIN_MAX_SHIFT_M * 1000.:.0f} mm ({name})"
    if abs(turn) > REAL_BIN_MAX_YAW_RAD:
        return spot, f"yaw {math.degrees(turn):.1f} deg > {math.degrees(REAL_BIN_MAX_YAW_RAD):.0f} deg ({name})"

    return replace(spot, center_xy_m=center, yaw_rad=turn), None


@dataclass(frozen=True)
class BinLayout:
    """상자 자리 표. ``rise_first``는 놓기 전에 놓는 높이까지 먼저 올릴지다.

    auto: 상자 윗면이 들어 올린 높이(B lift 높이)보다 높을 때만, always: 늘, never: 하지 않음(예전 경로).
    """

    name: str
    rise_first: str
    bins: tuple[BinSpot, ...]

    def __post_init__(self):
        _check_layout(self)

    def for_part(self, part_class):
        """이 종류의 상자들."""
        return tuple(spot for spot in self.bins if spot.part_class == part_class)

    def match_place(self, part_class, place_xyz):
        """놓는 점을 받는 이 종류의 상자. xy와 높이가 모두 맞는 상자가 없으면 None.
        같은 종류 상자의 허용 범위는 겹치지 않으므로(불러올 때 확인) 맞는 상자는 많아야 하나다."""
        for spot in self.for_part(part_class):
            if spot.accepts_place_xy(place_xyz[:2]) and spot.accepts_place_z(place_xyz[2]):
                return spot
        return None

    def needs_rise(self, spot, lift_z_m):
        """놓기 전에 먼저 올릴지. auto면 상자 윗면이 들어 올린 높이 이상일 때."""
        if self.rise_first == "always":
            return True
        if self.rise_first == "never":
            return False
        return spot.top_z_m >= lift_z_m

    def recover_surface_z(self, xy):
        """복구 때 내려놓을 상자 바닥 높이(어느 종류 상자든). 해당 상자가 없으면 None."""
        for spot in self.bins:
            z = spot.recover_surface_z(xy)
            if z is not None:
                return z
        return None

    def summary(self):
        """로그용 한 줄."""
        spots = " ".join(f"{s.bin_id}:{s.part_class}@({s.center_xy_m[0]:.3f},{s.center_xy_m[1]:.3f},"
                         f"{s.floor_z_m:.3f})" for s in self.bins)
        margins = sorted({s.place_margin_m for s in self.bins})
        return (f"name={self.name} rise_first={self.rise_first} "
                f"place_margin_m={','.join(f'{m:.3f}' for m in margins)} bins=[{spots}]")


def _finite(value):
    """bool이 아닌 유한한 실수(정수 포함)인지."""
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _check_layout(layout):
    """표 전체 확인: 이름·방식·상자 값·놓는 여유, 상자 이름 중복, 종류마다 상자 하나 이상, 같은 종류 허용 범위 겹침."""
    if not isinstance(layout.name, str) or not layout.name:
        raise BinLayoutError("layout name must be a non-empty string")
    if layout.rise_first not in RISE_FIRST_MODES:
        raise BinLayoutError(f"rise_first must be one of {RISE_FIRST_MODES}: {layout.rise_first!r}")
    if not isinstance(layout.bins, tuple) or not layout.bins:
        raise BinLayoutError("bins must be a non-empty tuple")
    seen = set()
    for spot in layout.bins:
        if not isinstance(spot, BinSpot):
            raise BinLayoutError(f"not a BinSpot: {spot!r}")
        if not isinstance(spot.bin_id, str) or not spot.bin_id or spot.bin_id in seen:
            raise BinLayoutError(f"bin_id must be a unique non-empty string: {spot.bin_id!r}")
        seen.add(spot.bin_id)
        if spot.part_class not in PART_CLASSES:
            raise BinLayoutError(f"part_class must be one of {PART_CLASSES}: {spot.part_class!r}")
        values = (*spot.center_xy_m, spot.floor_z_m, *spot.size_xyz_m)
        if len(spot.center_xy_m) != 2 or len(spot.size_xyz_m) != 3 or not all(_finite(v) for v in values):
            raise BinLayoutError(f"{spot.bin_id}: center_xy_m (2), floor_z_m, size_xyz_m (3) must be finite numbers")
        if not 0. <= spot.floor_z_m <= .5:
            raise BinLayoutError(f"{spot.bin_id}: floor_z_m must be within 0..0.5 m: {spot.floor_z_m}")
        if min(spot.half_xy_m) <= RECOVER_MARGIN_M or not .03 <= spot.size_xyz_m[2] <= .3:
            raise BinLayoutError(f"{spot.bin_id}: size_xyz_m too small or too tall: {spot.size_xyz_m}")
        if math.hypot(*spot.center_xy_m) > .9:
            raise BinLayoutError(f"{spot.bin_id}: center beyond 0.9 m of the arm base")
        _check_place_margin(spot.place_margin_m, spot)
    for part in PART_CLASSES:
        spots = layout.for_part(part)
        if not spots:
            raise BinLayoutError(f"no bin for {part}")
        for i, a in enumerate(spots):
            for b in spots[i + 1:]:
                reach_x = (a.half_xy_m[0] - a.place_margin_m) + (b.half_xy_m[0] - b.place_margin_m)
                reach_y = (a.half_xy_m[1] - a.place_margin_m) + (b.half_xy_m[1] - b.place_margin_m)
                if (abs(a.center_xy_m[0] - b.center_xy_m[0]) <= reach_x
                        and abs(a.center_xy_m[1] - b.center_xy_m[1]) <= reach_y):
                    raise BinLayoutError(f"place regions of {a.bin_id} and {b.bin_id} overlap")


def _check_place_margin(margin, spot=None):
    """놓는 여유 확인: bool 아닌 유한한 수, 「상자 안」 여유(0.01) 이상, 상자의 짧은 반폭 미만.

    여유가 「상자 안」 여유보다 작으면 놓는 점은 받았는데 놓기 직전·도착 판정(`contains_xy`)이 그 점을 상자 밖으로
    보는 일이 생긴다. 반폭 이상이면 허용 범위가 없어진다.
    """
    where = "place_margin_m" if spot is None else f"{spot.bin_id}: place_margin_m"
    if not _finite(margin):
        raise BinLayoutError(f"{where} must be a finite number: {margin!r}")
    if margin < INSIDE_MARGIN_M:
        raise BinLayoutError(f"{where} must be >= {INSIDE_MARGIN_M} (inside margin): {margin}")
    if spot is not None and margin >= min(spot.half_xy_m):
        raise BinLayoutError(f"{where} must be smaller than the bin half width {min(spot.half_xy_m)}: {margin}")


# 1~3주차 고정 상자(sort_cell.sdf, config/robot/frames.yaml bins). 모델 0.16 × 0.12를 yaw π/2로 둬 월드 x 0.12 · y 0.16.
FIXED_LAYOUT = BinLayout("fixed", "auto", (
    BinSpot("sort_bin_bolt_a", "BOLT_A", (.72, -.05), 0., (.12, .16, .08)),
    BinSpot("sort_bin_bolt_b", "BOLT_B", (.72, .17), 0., (.12, .16, .08)),
))

_FILE_KEYS = {"format", "version", "name", "rise_first", "bins"}
_OPTIONAL_FILE_KEYS = {"place_margin_m"}     # #764: 없으면 PLACE_MARGIN_M(예전 경계)
_BIN_KEYS = {"bin_id", "part_class", "center_xy_m", "floor_z_m", "size_xyz_m"}


def _numbers(value, count, what):
    """길이 count인 숫자 목록을 float 튜플로. 아니면 BinLayoutError."""
    if not isinstance(value, list) or len(value) != count or not all(_finite(v) for v in value):
        raise BinLayoutError(f"{what} must be a list of {count} finite numbers: {value!r}")
    return tuple(float(v) for v in value)


def parse_layout(data):
    """yaml.safe_load 결과(dict)를 BinLayout으로. 모르는 키·빠진 키·값 잘못은 BinLayoutError."""
    if not isinstance(data, dict) or not _FILE_KEYS <= set(data) <= _FILE_KEYS | _OPTIONAL_FILE_KEYS:
        raise BinLayoutError(f"layout file must have the keys {sorted(_FILE_KEYS)} "
                             f"and optionally {sorted(_OPTIONAL_FILE_KEYS)}")
    if data["format"] != FILE_FORMAT or data["version"] != FILE_VERSION:
        raise BinLayoutError(f"not a {FILE_FORMAT} version {FILE_VERSION} file")
    if not isinstance(data["bins"], list):
        raise BinLayoutError("bins must be a list")

    # 놓는 여유: 표 하나에 값 하나, 모든 상자에 같이 넣는다(상자별 반폭 검사는 _check_layout)
    margin = data.get("place_margin_m", PLACE_MARGIN_M)
    _check_place_margin(margin)

    spots = []
    for entry in data["bins"]:
        if not isinstance(entry, dict) or set(entry) != _BIN_KEYS:
            raise BinLayoutError(f"each bin must have exactly the keys {sorted(_BIN_KEYS)}: {entry!r}")
        if not _finite(entry["floor_z_m"]):
            raise BinLayoutError(f"floor_z_m must be a finite number: {entry['floor_z_m']!r}")
        spots.append(BinSpot(entry["bin_id"], entry["part_class"], _numbers(entry["center_xy_m"], 2, "center_xy_m"),
                             float(entry["floor_z_m"]), _numbers(entry["size_xyz_m"], 3, "size_xyz_m"),
                             float(margin)))
    return BinLayout(data["name"], data["rise_first"], tuple(spots))


def load_layout(path):
    """설정 파일을 읽어 BinLayout으로(yaml.safe_load만 씀)."""
    import yaml

    text = Path(path).read_text(encoding="utf-8")
    try:
        data = yaml.safe_load(text)
    except yaml.YAMLError as exc:
        raise BinLayoutError(f"{path}: not YAML: {exc}") from exc
    return parse_layout(data)


__all__ = ["BinLayout", "BinLayoutError", "BinSpot", "FIXED_LAYOUT", "RISE_FIRST_MODES", "load_layout",
           "parse_layout"]
