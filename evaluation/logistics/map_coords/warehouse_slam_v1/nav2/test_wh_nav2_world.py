"""wh_nav2_v1.py world: Sensors 시스템 중복 방지 회귀 시험 (2026-12-09).

원본에 Sensors 가 없으면 하나 넣고, world 바로 아래 하나 있으면 원본 글자 그대로 두고, 그 밖(중복·다른 곳)은 멈춤.
    python3 -m pytest -q evaluation/logistics/map_coords/warehouse_slam_v1/nav2/test_wh_nav2_world.py
"""
import importlib.util
from pathlib import Path

import pytest

spec = importlib.util.spec_from_file_location("wh_nav2_v1", Path(__file__).resolve().parent / "wh_nav2_v1.py")
wh = importlib.util.module_from_spec(spec)
spec.loader.exec_module(wh)

HEAD = '<?xml version="1.0"?>\n<sdf version="1.9">\n<!--\n  머리 주석\n-->\n<world name="sort_cell">\n'
SB = '    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>\n'
ADDED = ('    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">'
         '<render_engine>ogre2</render_engine></plugin>\n')
SOURCE_SENSORS = ("    <plugin filename='gz-sim-sensors-system'  name='gz::sim::systems::Sensors'>\n"
                  "      <render_engine>ogre2</render_engine>\n    </plugin>\n")
BODY = '    <!-- 랙 -->\n    <model name="rack"><pose>1 2 0 0 0 0.5</pose></model>\n'
AMR = '\n    <include><uri>model://amr_lowdeck</uri><name>amr1</name><pose>-2.975 1.000 0 0 0 0</pose></include>'
TAIL = '\n  </world>\n</sdf>\n'
NO_AMR = "\n    <!-- nav2 시험: amr1 은 amr_spawn.launch.py start_world:=false 로 생성 -->"


def world(sensors=""):
    return HEAD + SB + sensors + BODY + AMR + TAIL


def header(note):
    return f"<!-- 시험 사본(wh_nav2_v1.py world): 원본 src. {note}, amr1 제거 -->\n"


def test_no_sensors_adds_one():
    out = wh.make_test_world(world(), "src")
    expected = (HEAD.replace("<!--", header("Sensors 추가") + "<!--", 1) + SB + ADDED + BODY.rstrip("\n") + NO_AMR + TAIL)   # amr 정규식은 앞 공백·줄바꿈까지 지움(기존 동작)
    assert out == expected
    assert wh.sensors_counts(out) == (1, 1)


def test_one_sensors_kept_verbatim():
    out = wh.make_test_world(world(SOURCE_SENSORS), "src")
    expected = (HEAD.replace("<!--", header("Sensors 원본 것 유지") + "<!--", 1) + SB + SOURCE_SENSORS + BODY.rstrip("\n") + NO_AMR + TAIL)   # amr 정규식은 앞 공백·줄바꿈까지 지움(기존 동작)
    assert out == expected
    assert wh.sensors_counts(out) == (1, 1)


@pytest.mark.parametrize("sensors", [
    SOURCE_SENSORS + ADDED,                                              # 중복(R2 모양)
    '    <model name="m"><plugin filename="gz-sim-sensors-system" name="x"/></model>\n',   # world 바로 아래가 아님
])
def test_unexpected_sensors_rejected(sensors):
    with pytest.raises(SystemExit, match="Sensors"):
        wh.make_test_world(world(sensors), "src")


def test_sensors_in_comment_ignored():
    out = wh.make_test_world(world('    <!-- <plugin filename="gz-sim-sensors-system"/> -->\n'), "src")
    assert wh.sensors_counts(out) == (1, 1)


def test_default_source_unchanged(tmp_path):
    before = wh.WORLD.read_bytes()
    out = tmp_path / "w.sdf"
    assert wh.main(["world", "--out", str(out)]) == 0
    assert wh.WORLD.read_bytes() == before
    assert wh.sensors_counts(out.read_text()) == (1, 1)
    assert "model://amr_lowdeck" not in out.read_text()
