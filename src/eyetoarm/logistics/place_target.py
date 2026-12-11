"""놓는 목표 계산: 현재 놓을 상자 표 + B 색 상자 관측 → 볼트 놓는 위치 (지도·좌표 기능, 담당자 D).

설계: docs/design/D담당_지도_좌표_상세설계.md §7.1(판정 순서)·§7.2(오래됨 값)·§7.3(B 관측 필드)·§7.4(세대 int64).
순수 함수만 둔다. ROS·Gazebo 불필요, 표준 라이브러리만 쓴다(`layout` 은 이미 읽은 사전).

입력
  table        None 또는 {publish_stamp_ns, entries: [{part_class, active, generation, bin_id, pallet_id, slot_id, color}]}
               (E PlaceTable 을 사전으로 옮긴 것)
  observations B `/b/bin_observations` JSON 의 관측 사전들. 묶음({"stamp_ns", "observations": [...]})도 받아 풀어 씀
  layout       config/logistics/layout.yaml 을 읽은 사전 (slots[].bins[].ref_center_m·ref_yaw_rad, bin_size_m)
  now_ns       D 노드의 SIM_TIME(ns). None 이면 시계가 없어 판정하지 않음

결과 PlaceTargetDecision(target, reason). target 이 있으면 reason 은 PLACE_OK.
  - 놓는 xy 는 언제나 관측 가운데. 관측이 없으면 자리 기준값으로 대신하지 않는다(목표를 만들지 않음).
  - 윗면 z 는 관측 top_z_m 이 유한하면 그 값, 아니면 자리 기준 상자 가운데 z + 상자 높이 반(셀 자리 0.14 + 0.04 = 0.18 m).
  - yaw 는 관측 yaw_rad 이 유한하면 그 값, 아니면 layout 의 ref_yaw_rad.
  - 「놓는 높이 위로 띄우기」(place.height_above_bin)와 m → mm 변환은 부르는 쪽(b_stage)이 한다.

오래됨 경계는 같음을 허용한다: 나이 == T 이면 아직 유효, 나이 > T 이면 오래됨. 미래 시각(나이 < 0)은 거른다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Iterable, Mapping

INT64_MAX = (1 << 63) - 1

T_TABLE_STALE_NS = 3_000_000_000   # §7.2 T_table_stale 3 s (SIM_TIME, 임시안)
T_OBS_TTL_NS = 500_000_000         # §7.2 T_obs_ttl 0.50 s (SIM_TIME, DB-10 D·B 합의)
R_MATCH_M = 0.10                   # §7.2 r_match (평면 거리)

SUPPORTED_CLASSES = ("BOLT_A", "BOLT_B")   # §7.1: 팔이 상자에 놓는 것은 볼트뿐. NUT 는 PASS_THROUGH
SUPPORTED_FRAMES = ("world", "base_link")  # §7.3: world (= base_link)

# 사유 이름 (§7.1). 목표를 보내지 않은 이유를 기록하는 이름이며 A 쪽 실패 사유와 출처 열로 가른다.
PLACE_OK = "PLACE_OK"
PLACE_CLASS_UNSUPPORTED = "PLACE_CLASS_UNSUPPORTED"   # 볼트가 아님(NUT 등)
PLACE_CLOCK_MISSING = "PLACE_CLOCK_MISSING"           # now_ns 없음·잘못됨
PLACE_TABLE_MISSING = "PLACE_TABLE_MISSING"           # 표를 아직 못 받음
PLACE_TABLE_INVALID = "PLACE_TABLE_INVALID"           # 표 모양·publish_stamp_ns 가 잘못됨
PLACE_TABLE_FUTURE = "PLACE_TABLE_FUTURE"             # publish_stamp_ns 가 지금보다 뒤
PLACE_TABLE_STALE = "PLACE_TABLE_STALE"               # 표 나이 > T_table_stale (§7.1 2번)
PLACE_CLASS_MISSING = "PLACE_CLASS_MISSING"           # 표에 그 종류 항목이 없음
PLACE_CLASS_AMBIGUOUS = "PLACE_CLASS_AMBIGUOUS"       # 표에 그 종류 항목이 둘 이상
PLACE_ENTRY_INVALID = "PLACE_ENTRY_INVALID"           # 그 종류 항목이 있으나 필드가 잘못됨
PLACE_GEN_RANGE = "PLACE_GEN_RANGE"                   # 세대가 int64 범위 밖(음수 등) (§7.1 8번)
PLACE_CLASS_HOLD = "PLACE_CLASS_HOLD"                 # entries[c].active 거짓 (§7.1 3번)
PLACE_REF_MISSING = "PLACE_REF_MISSING"               # layout 에 (slot_id, 종류) 기준 상자가 없음·잘못됨
PLACE_LAYOUT_INVALID = "PLACE_LAYOUT_INVALID"         # layout bin_size_m 이 없음·잘못됨
PLACE_OBS_MISSING = "PLACE_OBS_MISSING"               # 맞는 관측 0개 (§7.1 6번)
PLACE_OBS_AMBIGUOUS = "PLACE_OBS_AMBIGUOUS"           # 맞는 관측 2개 이상 (§7.1 6번)


@dataclass(frozen=True)
class PlaceTarget:
    """놓을 상자 (world = base_link, m·rad). generation 은 표 항목의 세대(int64, 0 이상)."""
    center_xy_m: tuple[float, float]
    top_z_m: float
    yaw_rad: float
    generation: int


@dataclass(frozen=True)
class PlaceTargetDecision:
    target: PlaceTarget | None
    reason: str

    @property
    def ok(self) -> bool:
        return self.target is not None


def _fail(reason: str) -> PlaceTargetDecision:
    return PlaceTargetDecision(None, reason)


def _is_int(v: Any) -> bool:
    return isinstance(v, int) and not isinstance(v, bool)


def _int64_nonneg(v: Any) -> bool:
    """시각·세대: bool 이 아닌 int, 0 이상 int64 범위 안."""
    return _is_int(v) and 0 <= v <= INT64_MAX


def _finite(v: Any) -> bool:
    """유한한 수. JSON 의 아주 큰 int(float 로 못 바꿈)는 거짓."""
    if not isinstance(v, (int, float)) or isinstance(v, bool):
        return False
    try:
        return math.isfinite(float(v))
    except OverflowError:
        return False


def _nonempty_str(v: Any) -> bool:
    return isinstance(v, str) and v != ""


def _flatten_observations(observations: Iterable[Any] | None) -> list[Mapping[str, Any]]:
    """관측 사전 목록. B 묶음 메시지는 풀고, 관측에 stamp_ns 가 없으면 묶음 stamp_ns 를 씀. 사전이 아닌 것은 버림.
    묶음이나 관측 사전 하나를 바로 넘겨도 된다."""
    out: list[Mapping[str, Any]] = []
    if isinstance(observations, Mapping):
        items = [observations]
    else:
        try:
            items = list(observations)
        except TypeError:       # None·숫자 등
            return out
    for item in items:
        if not isinstance(item, Mapping):
            continue
        inner = item.get("observations")
        if isinstance(inner, list):
            for o in inner:
                if isinstance(o, Mapping):
                    if "stamp_ns" not in o and "stamp_ns" in item:
                        o = {**o, "stamp_ns": item["stamp_ns"]}
                    out.append(o)
        elif inner is None:
            out.append(item)
    return out


def _entry_problem(e: Mapping[str, Any]) -> str | None:
    """표 항목이 쓸 수 있으면 None, 아니면 사유. 세대·active 만 봄.

    E registry `_apply_state` 는 active 가 거짓이 되면 slot_id·color·bin_id·pallet_id 를 ''로 비우므로
    자리·색은 active 항목에서만 따로 검사한다(_active_problem).
    """
    g = e.get("generation")
    if not _is_int(g):
        return PLACE_ENTRY_INVALID
    if not _int64_nonneg(g):
        return PLACE_GEN_RANGE
    if not isinstance(e.get("active"), bool):
        return PLACE_ENTRY_INVALID
    return None


def _active_problem(e: Mapping[str, Any]) -> str | None:
    """active 항목은 자리·색이 있어야 하고 bin_id·pallet_id 는 문자열(또는 없음)이어야 함."""
    if not _nonempty_str(e.get("slot_id")) or not _nonempty_str(e.get("color")):
        return PLACE_ENTRY_INVALID
    for k in ("bin_id", "pallet_id"):
        if e.get(k) is not None and not isinstance(e[k], str):
            return PLACE_ENTRY_INVALID
    return None


def _find_ref(layout: Any, slot_id: str, part_class: str):
    """layout → ((x, y, z), yaw) 또는 None. 같은 (slot_id, 종류)가 둘 이상이면 None."""
    if not isinstance(layout, Mapping) or not isinstance(layout.get("slots"), list):
        return None
    found = []
    for slot in layout["slots"]:
        if not isinstance(slot, Mapping) or slot.get("slot_id") != slot_id:
            continue
        bins = slot.get("bins")
        for b in bins if isinstance(bins, list) else []:
            if isinstance(b, Mapping) and b.get("part_class") == part_class:
                found.append(b)
    if len(found) != 1:
        return None
    c = found[0].get("ref_center_m")
    yaw = found[0].get("ref_yaw_rad")
    if not isinstance(c, (list, tuple)) or len(c) != 3 or not all(_finite(v) for v in c) or not _finite(yaw):
        return None
    return (float(c[0]), float(c[1]), float(c[2])), float(yaw)


def _bin_half_height(layout: Any) -> float | None:
    size = layout.get("bin_size_m") if isinstance(layout, Mapping) else None
    if not isinstance(size, (list, tuple)) or len(size) != 3 or not all(_finite(v) for v in size):
        return None
    h = float(size[2])
    return h / 2.0 if h > 0 else None


def _obs_matches(o: Mapping[str, Any], part_class: str, entry: Mapping[str, Any],
                 ref_xy: tuple[float, float], now_ns: int) -> tuple[float, float] | None:
    """관측이 후보면 (x, y), 아니면 None (§7.1 4·5번)."""
    if o.get("found") is not True:
        return None
    if o.get("frame_id") not in SUPPORTED_FRAMES:
        return None
    if o.get("part_class") != part_class or o.get("color") != entry["color"] or o.get("slot_id") != entry["slot_id"]:
        return None
    g = o.get("generation")
    if not _int64_nonneg(g) or g != entry["generation"]:
        return None
    stamp = o.get("stamp_ns")
    if not _int64_nonneg(stamp):
        return None
    age = now_ns - stamp
    if age < 0 or age > T_OBS_TTL_NS:
        return None
    ob, eb = o.get("bin_id"), entry.get("bin_id")
    if _nonempty_str(ob) and _nonempty_str(eb) and ob != eb:   # 둘 다 있으면 같아야 함
        return None
    c = o.get("center_m")
    if not isinstance(c, (list, tuple)) or len(c) < 2 or not _finite(c[0]) or not _finite(c[1]):
        return None
    x, y = float(c[0]), float(c[1])
    if math.hypot(x - ref_xy[0], y - ref_xy[1]) > R_MATCH_M:
        return None
    return x, y


def resolve_place_target(part_class: str, *, table: Mapping[str, Any] | None,
                         observations: Iterable[Any] | None, layout: Mapping[str, Any],
                         now_ns: int | None) -> PlaceTargetDecision:
    """볼트 종류 part_class 의 놓는 목표 (§7.1 2~9번). 물류 연동이 꺼진 경우(1번)는 부르는 쪽이 FIXED 로 처리."""
    if part_class not in SUPPORTED_CLASSES:
        return _fail(PLACE_CLASS_UNSUPPORTED)
    if not _int64_nonneg(now_ns):
        return _fail(PLACE_CLOCK_MISSING)
    if table is None:
        return _fail(PLACE_TABLE_MISSING)
    if not isinstance(table, Mapping) or not isinstance(table.get("entries"), (list, tuple)):
        return _fail(PLACE_TABLE_INVALID)
    pub = table.get("publish_stamp_ns")
    if not _int64_nonneg(pub):
        return _fail(PLACE_TABLE_INVALID)
    table_age = now_ns - pub
    if table_age < 0:
        return _fail(PLACE_TABLE_FUTURE)
    if table_age > T_TABLE_STALE_NS:
        return _fail(PLACE_TABLE_STALE)

    # 그 종류 항목은 하나여야 함(종류마다 한 줄). 모양을 보기 전에 세어 둘 이상이면 하나가 잘못되었어도 모호함.
    rows = [e for e in table["entries"] if isinstance(e, Mapping) and e.get("part_class") == part_class]
    if not rows:
        return _fail(PLACE_CLASS_MISSING)
    if len(rows) > 1:
        return _fail(PLACE_CLASS_AMBIGUOUS)
    entry = rows[0]
    problem = _entry_problem(entry)
    if problem is not None:
        return _fail(problem)
    if not entry["active"]:
        return _fail(PLACE_CLASS_HOLD)
    problem = _active_problem(entry)
    if problem is not None:
        return _fail(problem)

    ref = _find_ref(layout, entry["slot_id"], part_class)
    if ref is None:
        return _fail(PLACE_REF_MISSING)
    half_h = _bin_half_height(layout)
    if half_h is None:
        return _fail(PLACE_LAYOUT_INVALID)
    (rx, ry, rz), ref_yaw = ref

    cands = []
    for o in _flatten_observations(observations):
        xy = _obs_matches(o, part_class, entry, (rx, ry), now_ns)
        if xy is not None:
            cands.append((o, xy))
    if not cands:
        return _fail(PLACE_OBS_MISSING)
    if len(cands) > 1:
        return _fail(PLACE_OBS_AMBIGUOUS)
    o, (x, y) = cands[0]

    top = o.get("top_z_m")
    top_z = float(top) if _finite(top) else rz + half_h
    yaw = o.get("yaw_rad")
    yaw_rad = float(yaw) if _finite(yaw) else ref_yaw
    return PlaceTargetDecision(PlaceTarget((x, y), top_z, yaw_rad, int(entry["generation"])), PLACE_OK)
