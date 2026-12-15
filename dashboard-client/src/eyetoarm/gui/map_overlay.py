"""창고 지도 위 파레트·빈 자리·로봇 표시(#847·#848). Qt 없이 시험한다.

- 배치 파일(candidate_layout.yaml)에서 자리 좌표와 map_id를 읽는다. 대시보드 실행 환경(Windows conda)에
  PyYAML이 없으므로, 지도 YAML 읽기(map_view._load_map)처럼 필요한 줄만 읽는 작은 해석기를 쓴다.
- AgentStatus + 자리표 + 로봇 위치로 지도에 그릴 로봇·파레트·빈 자리 목록을 만든다.
- 로봇 고유 색은 대시보드가 켜져 있는 동안 유지한다(RobotColors).
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field
from math import hypot, isfinite
from pathlib import Path

from eyetoarm.gui.logistics import PALLET_STATE_BADGES

# ── 배치 파일 읽기 ─────────────────────────────────────────────────────────
# 파레트가 놓이는 자리 종류. 충전소(CHARGER)·대기 자리(PARK)는 로봇이 서는 곳이라 빈 자리 목록에 넣지 않는다
PALLET_SLOT_KINDS = ("CELL", "STAGE", "STORE", "DRAIN")
PARK_KIND = "PARK"           # 대기 자리: 빈 자리처럼 점선 네모 + 이름으로 따로 그린다
CHARGER_KIND = "CHARGER"     # 충전소: 번개 표시 + 「충전소」 이름
CHARGER_NEAR_M = 0.5         # 충전 중 로봇이 이 거리(m) 안에 있으면 그 충전소를 충전 중으로 강조한다


@dataclass(frozen=True)
class SlotPose:
    """배치 파일의 자리 하나(지도 좌표 m·rad)."""

    slot_id: str
    kind: str
    x: float
    y: float
    theta: float


@dataclass(frozen=True)
class LayoutTable:
    """배치 파일을 읽은 결과. 읽지 못하면 slots가 비고 reason에 사유를 둔다."""

    map_id: str = ""
    slots: dict[str, SlotPose] = field(default_factory=dict)
    reason: str = ""

    @property
    def ok(self) -> bool:
        """자리 좌표를 쓸 수 있는지."""
        return not self.reason


_COMMENT = re.compile(r"\s+#.*$|^\s*#.*$")
_KEY = re.compile(r"^([A-Za-z_][A-Za-z0-9_]*):\s*(.*?)\s*$")


def _unquote(value: str) -> str:
    """앞뒤 따옴표를 뗀다."""
    return value.strip().strip("'\"")


def _number(text: str, what: str) -> float:
    """유한한 실수만 받는다. 비유한(inf·nan·1e400)이나 숫자가 아니면 ValueError."""
    try:
        value = float(text)
    except ValueError:
        raise ValueError(f"{what} 값이 숫자가 아님({text!r})") from None
    if not isfinite(value):
        raise ValueError(f"{what} 값이 유한하지 않음({text!r})")
    return value


def _flow_pose(text: str, slot_id: str) -> tuple[float, float, float]:
    """`{x: 0.16, y: -0.50, theta: 0.0}` 한 줄 형식의 자세를 읽는다."""
    match = re.fullmatch(r"\{(.*)\}", text.strip())
    if match is None:
        raise ValueError(f"{slot_id} pose 형식을 읽지 못함({text!r})")
    values = {}
    for part in match.group(1).split(","):
        key, _, value = part.partition(":")
        values[key.strip()] = value.strip()
    if not {"x", "y"} <= values.keys():
        raise ValueError(f"{slot_id} pose에 x·y가 없음")
    theta = values.get("theta", "0")
    return (_number(values["x"], f"{slot_id} x"), _number(values["y"], f"{slot_id} y"),
            _number(theta, f"{slot_id} theta"))


def parse_layout_text(text: str) -> LayoutTable:
    """배치 파일 글에서 map_id와 slots[].slot_id·kind·pose를 읽는다. 형식이 어긋나면 빈 표 + 사유."""
    try:
        map_id = ""
        raw_slots: list[dict[str, str]] = []
        in_slots = False
        dash_indent = None
        for raw in text.splitlines():
            line = _COMMENT.sub("", raw).rstrip()
            if not line.strip():
                continue
            indent = len(line) - len(line.lstrip())

            # 맨 바깥 키: map_id를 읽고, slots 절 안인지 정한다
            if indent == 0:
                key = _KEY.match(line)
                in_slots = key is not None and key.group(1) == "slots"
                if key is not None and key.group(1) == "map_id":
                    map_id = _unquote(key.group(2))
                continue
            if not in_slots:
                continue

            # slots 목록 항목 시작(첫 항목의 「- 」 들여쓰기를 기준으로 삼는다)
            stripped = line.lstrip()
            if stripped.startswith("- ") and (dash_indent is None or indent == dash_indent):
                dash_indent = indent
                raw_slots.append({})
                stripped = stripped[2:]
                indent += 2
            elif dash_indent is None or indent != dash_indent + 2:
                continue   # 자리 안의 더 깊은 줄(bins 등)은 쓰지 않는다
            key = _KEY.match(stripped)
            if key is not None and raw_slots:
                raw_slots[-1][key.group(1)] = key.group(2)

        if not map_id:
            raise ValueError("map_id가 없음")
        if not raw_slots:
            raise ValueError("slots가 없음")
        slots: dict[str, SlotPose] = {}
        for index, item in enumerate(raw_slots, start=1):
            slot_id = _unquote(item.get("slot_id", ""))
            if not slot_id:
                raise ValueError(f"{index}번째 자리에 slot_id가 없음")
            if slot_id in slots:
                raise ValueError(f"자리 이름 중복({slot_id})")
            if "pose" not in item:
                raise ValueError(f"{slot_id}에 pose가 없음")
            x, y, theta = _flow_pose(item["pose"], slot_id)
            slots[slot_id] = SlotPose(slot_id, _unquote(item.get("kind", "")), x, y, theta)
        return LayoutTable(map_id, slots)
    except ValueError as error:
        return LayoutTable(reason=f"배치 파일 형식 오류 · {error}")


def load_layout(path: Path) -> LayoutTable:
    """배치 파일을 읽는다. 파일이 없거나 읽지 못하면 빈 표 + 사유(예외를 밖으로 던지지 않는다)."""
    try:
        text = path.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError) as error:
        return LayoutTable(reason=f"배치 파일을 읽지 못함 · {path.name}: {error.__class__.__name__}")
    return parse_layout_text(text)


# ── 로봇 고유 색(#848) ───────────────────────────────────────────────────
# 이름 순서로 청록·보라·노랑·분홍, 그 뒤 반복. 상태 색(초록·주황·빨강)과 운반 중 파랑을 피한다.
# 라이트는 흰 카드·흰 지도에서 읽히게 조금 진하게, 다크는 어두운 카드에서 읽히게 밝게 둔다.
ROBOT_COLOR_NAMES = ("청록", "보라", "노랑", "분홍")
ROBOT_COLORS = {
    "light": ("#0E9FAE", "#8B5CF6", "#C99A06", "#DB2777"),
    "dark": ("#22D3EE", "#B98CFF", "#F2D024", "#F472B6"),
}


def robot_color(index: int, theme_name: str) -> str:
    """색 번호를 테마 색으로 바꾼다(번호는 네 가지를 돌아가며 쓴다)."""
    palette = ROBOT_COLORS.get(theme_name, ROBOT_COLORS["dark"])
    return palette[index % len(palette)]


class RobotColors:
    """로봇 이름 → 색 번호. 한 번 붙은 번호는 대시보드가 켜져 있는 동안 바꾸지 않는다.

    새로 보인 로봇들은 이름 순서로 다음 번호를 받는다. GUI 스레드에서만 쓴다.
    """

    def __init__(self) -> None:
        self._indexes: dict[str, int] = {}

    def assign(self, serials) -> dict[str, int]:
        """받은 로봇들의 색 번호. 처음 보는 로봇은 이름 순으로 다음 번호를 붙인다."""
        names = [serial for serial in serials if isinstance(serial, str) and serial]
        for serial in sorted(set(names) - self._indexes.keys()):
            self._indexes[serial] = len(self._indexes)
        return {serial: self._indexes[serial] for serial in names}

    def index(self, serial: str) -> int | None:
        """이미 붙은 색 번호(없으면 None)."""
        return self._indexes.get(serial)


# ── 지도 표시 목록 ────────────────────────────────────────────────────────
@dataclass(frozen=True)
class RobotMarker:
    """지도에 그릴 로봇 하나. carried가 있으면 로봇 점 대신 운반 중 파레트 네모를 그린다."""

    serial: str
    x: float
    y: float
    yaw: float
    color_index: int
    carried: str = ""

    @property
    def label(self) -> str:
        """이름표 글: 「amr_1」 또는 운반 중 「amr_1 · P2」."""
        return f"{self.serial} · {self.carried}" if self.carried else self.serial


@dataclass(frozen=True)
class PalletMarker:
    """자리에 놓인 파레트 하나. level은 #845 적재함 상태 배지 등급, stack은 같은 자리 안 순번."""

    pallet_id: str
    slot_id: str
    x: float
    y: float
    level: str
    state_text: str
    stack: int = 0


@dataclass(frozen=True)
class SlotMarker:
    """파레트가 없는 자리(회색 점선 네모)."""

    slot_id: str
    x: float
    y: float


@dataclass(frozen=True)
class ChargerMarker:
    """충전소 하나. charging은 충전 중 로봇이 그 자리 근처에 있는지."""

    slot_id: str
    x: float
    y: float
    label: str
    charging: bool = False


@dataclass(frozen=True)
class MapOverlay:
    """지도 한 장에 그릴 것 전부와 지도 아래 안내에 붙일 사유."""

    robots: tuple[RobotMarker, ...] = ()
    pallets: tuple[PalletMarker, ...] = ()
    empty_slots: tuple[SlotMarker, ...] = ()
    note: str = ""
    park_slots: tuple[SlotMarker, ...] = ()
    chargers: tuple[ChargerMarker, ...] = ()


def robot_pose(robot: dict, map_id: str) -> tuple[float, float, float] | None:
    """지도에 그려도 되는 로봇 자세(새 상태·ONLINE·위치 확정·같은 지도·유한한 값). 아니면 None."""
    if (robot.get("stale") is not False or robot.get("connection") != "ONLINE"
            or robot.get("localized") is not True or robot.get("map_id") != map_id):
        return None
    values = tuple(robot.get(key) for key in ("x", "y", "theta"))
    if not all(type(value) in (int, float) for value in values):
        return None
    try:
        if all(isfinite(value) for value in values):
            return tuple(float(value) for value in values)
    except OverflowError:
        return None
    return None


def build_overlay(status: dict | None, layout: LayoutTable, map_id: str, colors: RobotColors) -> MapOverlay:
    """상태 + 자리표 + 로봇 위치 → 지도 표시 목록.

    - 운반 중(on_robot_serial 있음) 파레트는 그 로봇 표시에 합친다. 로봇 위치를 모르면 그리지 않는다.
    - 자리 이름이 비었거나 표에 없으면 그리지 않는다. 같은 자리에 둘 이상이면 stack 순번을 매긴다.
    - 배치 파일 map_id가 지도와 다르면 파레트·빈 자리는 그리지 않고 note에 사유를 둔다.
    """
    if status is None:
        return MapOverlay()

    # 로봇: 색 번호는 칩과 같이 상태에 나온 모든 로봇 이름으로 붙인다(위치를 모르는 로봇도 색은 유지)
    robots = [robot for robot in status.get("robots", []) if isinstance(robot, dict)]
    indexes = colors.assign(robot.get("serial") for robot in robots)
    poses = {}
    for robot in robots:
        serial = robot.get("serial")
        pose = robot_pose(robot, map_id)
        if serial in indexes and pose is not None:
            poses[serial] = pose

    # 파레트를 운반 중과 자리에 놓인 것으로 나눈다
    carried: dict[str, list[str]] = {}
    placed: list[dict] = []
    for pallet in status.get("pallets", []):
        if not isinstance(pallet, dict):
            continue
        robot_serial = pallet.get("on_robot_serial")
        if isinstance(robot_serial, str) and robot_serial:
            carried.setdefault(robot_serial, []).append(pallet.get("pallet_id") or "미확인")
        else:
            placed.append(pallet)

    robot_markers = tuple(
        RobotMarker(serial, *poses[serial], indexes[serial], " · ".join(carried.get(serial, ())))
        for serial in sorted(poses))

    # 자리표가 없거나 다른 지도 것이면 파레트·빈 자리는 그리지 않는다
    if not layout.ok:
        return MapOverlay(robot_markers, note=layout.reason)
    if layout.map_id != map_id:
        return MapOverlay(robot_markers, note=f"배치 파일 지도({layout.map_id})가 표시 지도({map_id})와 달라 파레트를 그리지 않음")

    pallet_markers = []
    stacks: dict[str, int] = {}
    unknown = []
    for pallet in placed:
        slot_id = pallet.get("slot_id")
        slot = layout.slots.get(slot_id) if isinstance(slot_id, str) else None
        if slot is None:
            if slot_id:
                unknown.append(str(slot_id))
            continue
        state_text, level = PALLET_STATE_BADGES.get(pallet.get("state"), (pallet.get("state") or "상태 미확인", "idle"))
        stack = stacks.get(slot.slot_id, 0)
        stacks[slot.slot_id] = stack + 1
        pallet_markers.append(PalletMarker(pallet.get("pallet_id") or "미확인", slot.slot_id, slot.x, slot.y,
                                           level, state_text, stack))

    empty = tuple(SlotMarker(slot.slot_id, slot.x, slot.y) for slot in layout.slots.values()
                  if slot.kind in PALLET_SLOT_KINDS and slot.slot_id not in stacks)
    parks = tuple(SlotMarker(slot.slot_id, slot.x, slot.y) for slot in layout.slots.values() if slot.kind == PARK_KIND)
    charging_at = tuple(poses[robot["serial"]][:2] for robot in robots
                        if robot.get("serial") in poses and robot.get("charging") is True)
    chargers = charger_markers(layout, charging_at)
    note = f"배치 파일에 없는 자리 {', '.join(sorted(set(unknown)))}" if unknown else ""
    return MapOverlay(robot_markers, tuple(pallet_markers), empty, note, parks, chargers)


def charger_markers(layout: LayoutTable, charging_at: tuple[tuple[float, float], ...] = (),
                    near_m: float = CHARGER_NEAR_M) -> tuple[ChargerMarker, ...]:
    """배치 파일의 충전소 목록. 하나면 이름 「충전소」, 여럿이면 「충전소 1」처럼 자리 이름 끝 번호를 붙인다.

    charging_at은 충전 중(charging true)이고 위치가 확정된 로봇의 지도 좌표 묶음이다.
    그중 하나가 충전소에서 near_m 안이면 그 충전소를 충전 중으로 표시한다.
    """
    slots = [slot for slot in layout.slots.values() if slot.kind == CHARGER_KIND]
    markers = []
    for slot in slots:
        label = "충전소" if len(slots) == 1 else f"충전소 {slot.slot_id.rsplit('_', 1)[-1]}"
        charging = any(hypot(x - slot.x, y - slot.y) <= near_m for x, y in charging_at)
        markers.append(ChargerMarker(slot.slot_id, slot.x, slot.y, label, charging))
    return tuple(markers)


def circle_hits_square(circle_x: float, circle_y: float, radius: float,
                       square_x: float, square_y: float, half_side: float) -> bool:
    """원(로봇 점)과 축 정렬 네모(파레트)가 겹치는지(화면 px). 맞닿기만 하면 겹치지 않는 것으로 본다."""
    nearest_x = min(max(circle_x, square_x - half_side), square_x + half_side)
    nearest_y = min(max(circle_y, square_y - half_side), square_y + half_side)
    return hypot(circle_x - nearest_x, circle_y - nearest_y) < radius


def split_route_segments(segments_by_serial: dict[str, tuple], colors: RobotColors) -> tuple[tuple, tuple[int, ...]]:
    """로봇별 경로 구간을 한 줄로 펴고, 같은 길이의 색 번호 묶음을 함께 돌려준다(로봇 이름 순)."""
    indexes = colors.assign(segments_by_serial)
    serials = sorted(indexes)
    segments = tuple(segment for serial in serials for segment in segments_by_serial[serial])
    color_indexes = tuple(indexes[serial] for serial in serials for _ in segments_by_serial[serial])
    return segments, color_indexes


# ── 빈 자리 이름 글자 자리(지도 점유 칸과 덜 겹치는 쪽) ────────────────────────
LABEL_SIDES = ("below", "above", "left", "right")   # 점수가 같으면 이 순서(아래가 먼저)
OCCUPIED_MAX = 64                                   # 이 값 이하 회색 픽셀을 점유 칸(검은 칸)으로 본다


def label_candidates(center_x: float, center_y: float, half_side: float, width: float, height: float,
                     gap: float = 2.0) -> tuple[tuple[str, tuple[float, float, float, float]], ...]:
    """네모 둘레 네 곳(아래·위·왼쪽·오른쪽)의 글자 칸 (쪽, (왼쪽, 위, 너비, 높이)) 후보. 화면 px 기준."""
    return (
        ("below", (center_x - width / 2, center_y + half_side + gap, width, height)),
        ("above", (center_x - width / 2, center_y - half_side - gap - height, width, height)),
        ("left", (center_x - half_side - gap - width, center_y - height / 2, width, height)),
        ("right", (center_x + half_side + gap, center_y - height / 2, width, height)),
    )


def occupied_count(pixels: bytes, width: int, height: int, stride: int,
                   rect: tuple[float, float, float, float]) -> int:
    """회색 지도 영상(한 줄 stride 바이트)의 rect(영상 px) 안 점유 칸 수. 영상 밖 칸은 점유로 센다(글자가 지도 밖으로 나가지 않게)."""
    left, top, rect_width, rect_height = rect
    columns = range(int(left // 1), int(-(-(left + rect_width) // 1)))
    rows = range(int(top // 1), int(-(-(top + rect_height) // 1)))

    count = 0
    for row in rows:
        for column in columns:
            if not (0 <= column < width and 0 <= row < height):
                count += 1
            elif pixels[row * stride + column] <= OCCUPIED_MAX:
                count += 1
    return count


def pick_label_side(scores: dict[str, int]) -> str:
    """쪽별 점유 칸 수에서 가장 적은 쪽을 고른다. 같으면 LABEL_SIDES 순서(아래 먼저). 점수가 없으면 아래."""
    known = [side for side in LABEL_SIDES if side in scores]
    if not known:
        return "below"
    return min(known, key=lambda side: (scores[side], LABEL_SIDES.index(side)))
