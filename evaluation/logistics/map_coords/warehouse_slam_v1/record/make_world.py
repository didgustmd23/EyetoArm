#!/usr/bin/env python3
"""warehouse_slam_v1 기록용 매핑 월드 만들기 (D, 2026-12-08; 2026-12-09 최신 원본에 맞춤).

저장소 최신 simulation/rack_preview/worlds/sort_warehouse_racks.sdf(랙 하부 차단 c_underside_block 3개 포함)를 읽어
아래만 바꿔 world/sort_warehouse_racks_v1rec.sdf 에 씀. 저장소 파일은 읽기만 함.
  ① world 의 Sensors 시스템(라이다가 돌게): 원본에 0개면 ogre2 로 1개 추가, 1개면 그대로 둠, 2개 이상이면 거부
  ② 셀 파레트 include pallet_p1·pallet_p2 제거(D 상세설계 §5.2 「지도에서 빼는 것: 파레트」)
  ③ 미리 놓인 amr1 include 제거(amr_spawn start_world:=false 가 라이다 0.06 사본으로 생성)
벽·랙(차단 상자 포함)·벨트·너트 상자·충전소·출하장·C overview_cam 등 고정 설비와 모든 model 은 글자 그대로 둠.
render 가 원본(world 이름 sort_cell·랙 차단 3개·제거 대상 world include 각 1개·Sensors ≤1)을 확인하고 어기면 거부.
verify 는 사본이 지금 원본으로 render 한 결과와 글자 그대로 같은지만 봄.

    python3 make_world.py            # 쓰고 verify
    python3 make_world.py --verify   # 비교만(wh_rec.py preflight 가 부름, 0 = 통과)
"""
import hashlib
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[4]   # <repo>/evaluation/logistics/map_coords/warehouse_slam_v1/record
SRC = ROOT / "simulation" / "rack_preview" / "worlds" / "sort_warehouse_racks.sdf"
DST = HERE / "world" / "sort_warehouse_racks_v1rec.sdf"
DROP = {"amr1", "pallet_p1", "pallet_p2"}
SENSORS_FILE, SENSORS_NAME = "gz-sim-sensors-system", "gz::sim::systems::Sensors"
ANCHOR = '    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>\n'
SENSORS = ('    <!-- v1 record 매핑 사본: 라이다용 Sensors(ogre2). UR5e 카메라도 함께 그려짐 → RTF 기록 -->\n'
           f'    <plugin filename="{SENSORS_FILE}" name="{SENSORS_NAME}">\n'
           '      <render_engine>ogre2</render_engine>\n    </plugin>\n')
LINES = {
    "amr1": '<include><uri>model://amr_lowdeck</uri><name>amr1</name><pose>-2.975 1.000 0 0 0 0</pose></include>',
    "pallet_p1": '<include><uri>model://pallet_bolt_ab</uri><name>pallet_p1</name><pose>0.16 -0.50 0 0 0 0</pose></include>',
    "pallet_p2": '<include><uri>model://pallet_bolt_ab</uri><name>pallet_p2</name>'
                 '<pose>0.16 0.50 0 0 0 3.141593</pose></include>',
}


class WorldShapeError(ValueError):
    """원본 월드가 생성 규칙이 기대하는 모양이 아님(예: world Sensors 중복)."""


def _world(text: str) -> ET.Element:
    try:
        world = ET.fromstring(text).find("world")
    except ET.ParseError as error:
        raise WorldShapeError(f"XML 해석 실패: {error}") from error
    if world is None:
        raise WorldShapeError("<world> 없음")
    return world


def _names(world: ET.Element) -> list:
    return [i.findtext("name") for i in world.findall("include")]   # world 바로 아래 include 만


def _sensors(world: ET.Element) -> int:
    return sum(1 for p in world.findall("plugin") if p.get("filename") == SENSORS_FILE or p.get("name") == SENSORS_NAME)


def render(src: str) -> str:
    """원본 월드 글자 → 기록용 사본 글자. 원본이 규칙에 맞지 않으면 WorldShapeError."""
    world = _world(src)
    if world.get("name") != "sort_cell":
        raise WorldShapeError(f"world 이름 {world.get('name')!r} ≠ 'sort_cell'")
    blocks = sum(1 for c in world.iter("collision") if c.get("name") == "c_underside_block")
    if blocks != 3:
        raise WorldShapeError(f"랙 하부 차단 c_underside_block {blocks}개 ≠ 3")
    names = _names(world)
    for name in sorted(DROP):
        if names.count(name) != 1:
            raise WorldShapeError(f"world 바로 아래 {name} include 가 {names.count(name)}개(1개여야 함)")
    sensors = _sensors(world)
    if sensors > 1:
        raise WorldShapeError(f"world 에 Sensors 시스템이 {sensors}개(중복). 1개인 원본만 받음")
    out = src
    if sensors == 0:   # 12/8 이전 원본: 라이다용 Sensors 1개 추가
        if out.count(ANCHOR) != 1:
            raise WorldShapeError("SceneBroadcaster 자리가 정확히 1곳이 아님")
        out = out.replace(ANCHOR, ANCHOR + SENSORS, 1)
    for name, line in LINES.items():
        if out.count(line) != 1:
            raise WorldShapeError(f"{name} include 줄이 예상 글자와 정확히 1곳에서 맞지 않음")
        out = out.replace(line, f"<!-- v1 record: {name} 제거 -->", 1)
    # 글자 교체가 실제 include 가 아니라 주석·CDATA 속 같은 글자를 바꿨을 수 있으니 결과를 XML 로 다시 확인한다
    result = _world(out)
    if _names(result) != [n for n in names if n not in DROP]:
        raise WorldShapeError(f"사본 world include ≠ 원본 − {sorted(DROP)}(교체가 실제 include 에 닿지 않음)")
    if _sensors(result) != 1:
        raise WorldShapeError(f"사본 world Sensors {_sensors(result)}개 ≠ 1")
    return out


def build(src_path: Path = SRC, dst_path: Path = DST) -> None:
    text = render(src_path.read_text(encoding="utf-8"))
    if dst_path.exists() and dst_path.read_text(encoding="utf-8") == text:
        return   # 같으면 쓰지 않는다(시각·바이트 그대로)
    dst_path.parent.mkdir(exist_ok=True)
    dst_path.write_text(text, encoding="utf-8")


def verify(src_path: Path = SRC, dst_path: Path = DST) -> int:
    """사본 = render(원본) 이면 0, 아니면 1(wh_rec.py preflight 계약)."""
    try:
        ok, why = render(src_path.read_text(encoding="utf-8")) == dst_path.read_text(encoding="utf-8"), "재생성 결과와 다름"
    except (OSError, ET.ParseError, WorldShapeError) as error:
        ok, why = False, f"{type(error).__name__}: {error}"
    md5 = lambda p: hashlib.md5(p.read_bytes()).hexdigest()[:8] if p.exists() else "없음"  # noqa: E731
    print(f"verify {dst_path.name}: src md5 {md5(src_path)} → dst md5 {md5(dst_path)}; "
          f"render(원본) 과 같음 → {'OK' if ok else 'DIFF (' + why + ')'}")
    return 0 if ok else 1


if __name__ == "__main__":
    if "--verify" not in sys.argv:
        try:
            build()
        except WorldShapeError as error:
            print(f"make_world: 거부 — {error}", file=sys.stderr)
            sys.exit(2)
    sys.exit(verify())
