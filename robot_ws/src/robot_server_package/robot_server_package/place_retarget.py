"""#739: 부품을 쥔 채 놓기 직전에 그 종류의 놓을 상자 표가 바뀌었을 때 옮길 새 상자를 정하는 자료(설계 §5.4 D7).

D7의 목적은 「옛(잘못된) 상자에 넣지 않음」이다. 지금까지는 놓기 직전에 세대가 다르면 실패했고, 부품을 쥔 채
HOME에서 E-STOP처럼 잠겨 분류가 멈췄다(#739 run_162851·run_163724: P1 상자가 차서 E가 P2로 바꾼 순간). 이제는 새
표의 같은 종류 상자에 놓고 계속한다. 새 상자 자리를 정할 수 없을 때만 예전처럼 실패한다.

- 새 상자의 표 항목(bin_id·세대·파레트·자리)은 E의 놓을 상자 표(`PlaceTableView`)에서 읽는다.
- 놓는 xy는 D `config/logistics/layout.yaml` `slots[].bins[].ref_center_m`(그 자리에 놓인 파레트의 종류별 상자 가운데
  기준값)에서 읽는다. B가 놓는 점을 정할 때 쓰는 D 결정의 기준값과 같은 값이다. 관측으로 다듬은 가운데가 아니므로
  실행기의 상자 판정(`BinLayout.accepts_place_xy`)에 맞는지 다시 확인한다.
- 파레트 이름(P1·P2…)이 아니라 자리(CELL_1·CELL_2)로 찾는다. 파레트는 자리를 옮겨 다니고, 상자 위치는 자리가 정한다.
"""
from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
import math
from pathlib import Path

RETARGET_CLASSES = ("BOLT_A", "BOLT_B")   # 상자로 옮기는 종류(너트는 옮기지 않음)
RETARGET_REASON = "표 바뀜 → 새 상자"       # 실행 기록에 남기는 이유

# #787: 새 놓을 곳을 못 정한 이유 중 표·계획이 바뀌면 풀리는 것. 이 이유일 때만 쥔 채 HOME에서 기다린다.
# - no_table: 표에서 그 종류 항목이 빠짐(E가 다시 올리면 풀림)
# - table_stale: 표가 오래됨(E가 다시 보내면 풀림)
# - class_on_hold: 그 종류가 active = false(대기 파레트가 셀에 닿아 올라오면 풀림, #781 10:16 장면)
# 기다려도 안 풀리는 이유(goal_generation_unknown·no_bin_for_slot·unknown_zone_slot)는 넣지 않는다.
WAITABLE_WHYS = frozenset({"no_table", "table_stale", "class_on_hold"})

# #794: 쥔 채 교대 구역을 바꾸다 못 받은 이유 중 기다리면 풀리는 것(이동 로봇이 그 구역 일을 마치면 풀림). #791
# 실행에서 이동 로봇이 새 구역을 쥐고 있어 2 s 만에 든 채 잠겼다. 이 이유도 HOME에서 같은 상한까지 기다린다.
# - zone_lock_held_by_other: 다른 쪽(이동 로봇)이 그 구역을 쥠
# - zone_lock_queued: 넘김 차례를 기다림
# AGENT_OFF·UNKNOWN_ZONE·LEASE_MISMATCH·서비스 없음 등은 zone_lock_refused로, 기다리지 않는다.
ZONE_WAIT_WHYS = frozenset({"zone_lock_held_by_other", "zone_lock_queued"})
ZONE_REFUSED_WHY = "zone_lock_refused"


class SlotBinError(ValueError):
    """D 자리 표의 상자 기준값을 읽을 수 없음."""


@dataclass(frozen=True)
class PlaceRetarget:
    """새 표에서 정한 놓을 곳. ``switch_zone``은 교대 구역을 바꿔야 할 때만 있다.

    실행기는 부품을 쥔 채 HOME(구역 밖)으로 빠진 뒤 ``switch_zone()``을 부른다. 구역을 받지 못하면 그 함수가
    SortFailure(거부 사유)를 낸다(두 구역을 동시에 쥐지 않음, 설계 §5.5·EA-07).
    """
    part_class: str
    generation: int
    bin_id: str
    pallet_id: str
    slot_id: str
    center_xy_m: tuple[float, float]
    switch_zone: Callable[[], None] | None = None


@dataclass(frozen=True)
class PlaceWait:
    """#787: 새 놓을 곳을 지금은 못 정했지만 기다리면 풀릴 수 있음. 실행기는 쥔 채 HOME에서 ``wait_s``(SIM 초)까지
    새 놓을 곳을 다시 묻는다.

    ``begin()``은 기다리기 시작할 때(피더 벨트 멈춤), ``end(result)``는 끝날 때 부른다(result: retargeted·timeout·
    stopped). ``interrupted()``가 참이면(비상 정지·종료) 바로 그만 기다린다. 취소·STOP은 실행기가 따로 본다.
    """
    why: str
    wait_s: float
    begin: Callable[[], None] = lambda: None
    end: Callable[[str], None] = lambda result: None
    interrupted: Callable[[], bool] = lambda: False


def load_slot_bins(path) -> dict[str, dict[str, tuple[float, float]]]:
    """D layout.yaml의 ``slots[].bins[]``에서 {slot_id: {part_class: (x, y)}}를 만든다(볼트 종류만).

    상자가 없는 자리는 빈 사전. 형식이 틀리면 SlotBinError.
    """
    import yaml

    try:
        data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise SlotBinError(f"{path}: {type(exc).__name__}: {exc}") from exc

    slots = data.get("slots") if isinstance(data, dict) else None
    if not isinstance(slots, list) or not slots:
        raise SlotBinError(f"{path}: slots 목록이 없음")

    table = {}
    for row in slots:
        slot_id = row.get("slot_id") if isinstance(row, dict) else None
        if not isinstance(slot_id, str) or not slot_id:
            raise SlotBinError(f"{path}: slot_id가 빈 자리: {row!r}")
        if slot_id in table:
            raise SlotBinError(f"{path}: slot_id 중복: {slot_id}")

        bins = {}
        for item in row.get("bins") or ():
            part_class = item.get("part_class") if isinstance(item, dict) else None
            if part_class not in RETARGET_CLASSES:
                continue
            center = item.get("ref_center_m")
            if (not isinstance(center, (list, tuple)) or len(center) < 2
                    or not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
                               for v in center[:2])):
                raise SlotBinError(f"{path}: {slot_id} {part_class} ref_center_m가 수 두 개 이상이 아님: {center!r}")
            if part_class in bins:
                raise SlotBinError(f"{path}: {slot_id}에 {part_class} 상자가 둘")
            bins[part_class] = (float(center[0]), float(center[1]))

        table[slot_id] = bins
    return table


__all__ = ["PlaceRetarget", "PlaceWait", "RETARGET_CLASSES", "RETARGET_REASON", "SlotBinError", "WAITABLE_WHYS",
           "ZONE_REFUSED_WHY", "ZONE_WAIT_WHYS", "load_slot_bins"]
