"""#849: 대기 자리 PARK_A·PARK_B는 접근점에서 멈추지 않고 바닥 표시 상자 안(자리 자세)까지 들어가 선다.

창고 판 연결부 설정 `route_graph.drive_into_slots: [PARK_A, PARK_B]`로 그 자리의 길 찾기 도착을 자리 자체로 하고,
접근점 PRE_PARK_k → 자리는 방향 맞추기(spin) → 곧은 전진 0.65 m, 다음 주문 때는 자리 → 접근점 곧은 후진(원래 있던 edge)이다.
셀·출하·충전소 길은 그대로여야 한다. 그래프는 통합 실행과 같은 D 후보 layout + 창고 판 연결부 설정으로 만든다. Gazebo 없음.
"""
from __future__ import annotations

import itertools
import math
from pathlib import Path

import pytest

from eyetoarm_amr.battery_check import BatteryCheckConfig, RobotPlace, estimate
from eyetoarm_amr.graph_drive import GraphDriveConfig, GraphDriver
from eyetoarm_amr.route_graph import SPIN_DRIVE, RouteGraphError, load_layout_graph
from eyetoarm_amr.settings import load_settings

import test_graph_drive as base   # 가짜 동작(FakeMotion)

PKG = Path(__file__).resolve().parents[1]
REPO = PKG.parents[2]
WH_LAYOUT = REPO / 'evaluation' / 'logistics' / 'map_coords' / 'warehouse_slam_v1' / 'nav2' / 'candidate_layout.yaml'
WH_CONNECTOR = PKG / 'config' / 'vda_connector_warehouse.yaml'
WH = load_settings(str(WH_CONNECTOR), 'sort_warehouse_racks_v1')
PARKS = ('PARK_A', 'PARK_B')
OTHERS = [n for n in WH.node_table if n not in PARKS]      # 셀·출하·충전소
HALF_PI = math.pi / 2


def wh_graph(drive_into=None):
    """창고 판 길 그래프. drive_into: None이면 설정 값(대기 자리 안까지), 빈 목록이면 #849 전 그래프."""
    into = WH.drive_into_slots if drive_into is None else drive_into
    return load_layout_graph(str(WH_LAYOUT), WH.aisle_edges, WH.straight_lanes, WH.turn_allowed_nodes,
                             WH.extra_layout, into)


def wh_driver(motion, at=None):
    """가짜 동작을 쓰는 창고 판 GraphDriver. at: 지난 도착 node."""
    d = GraphDriver(wh_graph(), motion.ports(), GraphDriveConfig())
    d._set_at(at)
    return d


def slot_pose(g, name):
    """그래프 node 자세 (x, y, θ)."""
    n = g.nodes[name]
    return n.x, n.y, n.theta


# ---------------------------------------------------------------- 설정·그래프

def test_warehouse_config_drives_into_both_park_slots_with_precise_arrival():
    """창고 판 설정은 대기 자리 두 곳을 안까지 들어가는 자리로 두고, 접근점 도착은 정밀 도착 BT를 쓴다."""
    assert WH.drive_into_slots == ['PARK_A', 'PARK_B']
    assert set(PARKS) <= set(WH.precise_nodes)


def test_park_destination_is_the_slot_and_others_stay_at_approach():
    """대기 자리의 길 찾기 도착은 자리 자체이고, 셀·출하·충전소는 예전처럼 접근점이다."""
    g, old = wh_graph(), wh_graph([])

    for park in PARKS:
        assert g.destination_of(park) == park
        assert old.destination_of(park) == g.approach_of_slot[park]
    for name in OTHERS:
        assert g.destination_of(name) == old.destination_of(name), name


def test_park_entry_edge_is_spin_then_straight_forward_from_its_approach():
    """접근점 → 대기 자리 edge는 회전 허용 접근점에서 도는 spin_drive(곧은 줄)이고 길이는 0.65 m다."""
    g = wh_graph()

    for park in PARKS:
        approach = g.approach_of_slot[park]
        edge = next(e for e in g.edges[approach] if e.end == park)
        assert edge.motion == SPIN_DRIVE and edge.straight
        assert approach in g.turn_allowed
        assert g.distance(approach, park) == pytest.approx(0.65)


@pytest.mark.parametrize('start, goal', list(itertools.product(list(WH.node_table) + ['PRE_PARK_A'], OTHERS)))
def test_routes_to_cell_ship_charger_are_unchanged(start, goal):
    """셀·출하·충전소로 가는 단계(동작·목표·떠나는 방향)는 #849 전 그래프와 같다(대기 자리에서 나올 때 포함)."""
    g, old = wh_graph(), wh_graph([])

    new_steps = g.steps(g.shortest(start, g.destination_of(goal)), 0.0)
    old_steps = old.steps(old.shortest(start, old.destination_of(goal)), 0.0)
    assert new_steps == old_steps


@pytest.mark.parametrize('park', PARKS)
def test_route_to_park_ends_with_approach_spin_and_forward_drive(park):
    """셀에서 대기 자리로 가는 길은 접근점 navigate(θ +π/2, 정밀 도착 표시) → 방향 맞추기 → 0.65 m 전진으로 끝난다."""
    g = wh_graph()
    approach = g.approach_of_slot[park]
    steps = g.steps(g.shortest('CELL_2', g.destination_of(park)), 0.0)

    nav, spin, drive = steps[-3:]
    assert (nav.kind, nav.edge.end, nav.arrival) == ('navigate', approach, True)
    assert (nav.x, nav.y) == (g.nodes[approach].x, g.nodes[approach].y)
    assert nav.theta == pytest.approx(HALF_PI, abs=1e-4)
    assert (spin.kind, spin.edge.start, spin.edge.end) == ('spin', approach, park)
    assert spin.heading == pytest.approx(HALF_PI, abs=1e-4)
    assert (drive.kind, drive.edge.end, drive.departure) == ('drive', park, None)
    assert drive.distance == pytest.approx(0.65)


def test_bad_drive_into_slots_are_rejected():
    """안까지 들어가는 자리가 없는 자리·줄 안 자리·회전 금지 접근점이면 그래프를 만들지 않는다."""
    with pytest.raises(RouteGraphError, match='운반 자리가 아님 PRE_PARK_A'):
        wh_graph(['PRE_PARK_A'])
    with pytest.raises(RouteGraphError, match='직선 줄 안'):
        wh_graph(['SHIP_1'])
    with pytest.raises(RouteGraphError, match='회전 허용 node가 아님'):
        load_layout_graph(str(WH_LAYOUT), WH.aisle_edges, WH.straight_lanes, ['PRE_CHARGER_1'], WH.extra_layout,
                          ['PARK_A'])


def test_drive_into_slots_setting_must_be_name_list(tmp_path):
    """설정 route_graph.drive_into_slots가 이름 목록이 아니면 설정을 읽지 않는다."""
    text = WH_CONNECTOR.read_text(encoding='utf-8').replace('drive_into_slots: [PARK_A, PARK_B]',
                                                           'drive_into_slots: PARK_A')
    bad = tmp_path / 'bad.yaml'
    bad.write_text(text, encoding='utf-8')

    with pytest.raises(ValueError, match='drive_into_slots'):
        load_settings(str(bad), 'sort_warehouse_racks_v1')


def test_classroom_config_has_no_drive_into_slots():
    """강의실 판 설정은 안까지 들어가는 자리가 없다(예전 동작 그대로)."""
    assert base.SETTINGS.drive_into_slots == []


# ---------------------------------------------------------------- 주행(가짜 동작)

def test_drive_to_park_a_enters_box_and_remembers_slot():
    """CELL_2에서 PARK_A로: 마지막 navigate는 PRE_PARK_A(θ +π/2, order node PARK_A로 정밀 도착 후보) → 0.65 m 전진이고
    (도착 방향이 맞으면 spin은 재기만 하고 돌지 않음), 로봇은 자리 자세(−0.30, 3.85, +π/2)에 서며 도착 node를 PARK_A로 기억한다."""
    g = wh_graph()
    motion = base.FakeMotion(docked='CELL_2', pose=(slot_pose(g, 'CELL_2')))
    d = wh_driver(motion)

    out = d.navigate('PARK_A', WH.node_table['PARK_A'])

    assert out.ok, out.reason
    assert base.kinds(motion)[-2:] == ['nav', 'drive']
    assert motion.calls[-2] == ('nav', -0.3, 3.2, round(HALF_PI, 4))
    assert motion.calls[-1][:2] == ('drive', 0.65)
    assert [n for n in motion.nav_nodes if n] == ['PARK_A']
    x, y, yaw = motion.pose_value
    assert (x, y) == pytest.approx((-0.30, 3.85), abs=1e-4)
    assert yaw == pytest.approx(HALF_PI, abs=1e-4)
    assert d.at == 'PARK_A'


def test_park_entry_turns_to_slot_heading_before_driving_in():
    """접근점 도착 방향이 6° 틀어지면 들어가기 전에 자리 방향(+π/2)으로 돌린 뒤 곧게 0.65 m 전진한다."""
    g = wh_graph()
    motion = base.FakeMotion(docked='CELL_2', pose=(slot_pose(g, 'CELL_2')), nav_yaw_error=math.radians(6.0))
    d = wh_driver(motion)

    out = d.navigate('PARK_A', WH.node_table['PARK_A'])

    assert out.ok, out.reason
    assert base.kinds(motion)[-3:] == ['nav', 'spin', 'drive']
    assert motion.calls[-2][1] == pytest.approx(-math.radians(6.0), abs=1e-3)
    assert motion.pose_value[2] == pytest.approx(HALF_PI, abs=1e-4)
    assert motion.pose_value[:2] == pytest.approx((-0.30, 3.85), abs=1e-4)


def test_leaving_park_a_backs_out_to_approach_then_aisle():
    """PARK_A에 선 뒤 다음 주문(CELL_1): 첫 동작은 PRE_PARK_A까지 곧은 후진 0.65 m, 그다음 접근점에서 돌아 통로 AISLE_L_E로 간다."""
    g = wh_graph()
    motion = base.FakeMotion(pose=slot_pose(g, 'PARK_A'))
    d = wh_driver(motion, at='PARK_A')

    out = d.navigate('CELL_1', WH.node_table['CELL_1'])

    assert out.ok, out.reason
    assert motion.calls[0][:2] == ('backup', 0.65)
    assert motion.moves[0][2][:2] == pytest.approx((-0.30, 3.20), abs=1e-4)
    aisle = g.nodes['AISLE_L_E']
    assert motion.calls[1][:3] == ('nav', round(aisle.x, 3), round(aisle.y, 3))
    assert d.at == 'PRE_CELL_1'


def test_go_to_park_a_while_inside_does_not_move():
    """이미 PARK_A 안에 서 있으면 같은 자리 주문은 움직이지 않는다."""
    g = wh_graph()
    motion = base.FakeMotion(pose=slot_pose(g, 'PARK_A'))
    d = wh_driver(motion, at='PARK_A')

    assert d.navigate('PARK_A', WH.node_table['PARK_A']).ok
    assert motion.calls == []


def test_battery_estimate_counts_park_entry_and_exit():
    """배터리 예상 거리는 대기 자리로 들어가는 0.65 m와, 충전소로 돌아갈 때 나오는 0.65 m를 센다."""
    g = wh_graph()
    order = {'orderId': 'g', 'nodes': [{'nodeId': 'PARK_A', 'sequenceId': 0, 'released': True, 'actions': []}],
             'edges': []}
    cfg = BatteryCheckConfig(charger_node='CHARGER_1')

    est = estimate(order, g, RobotPlace(node='CELL_2'), cfg)

    to_park = g.route_length('CELL_2', 'PRE_PARK_A') + 0.65
    back = 0.65 + g.route_length('PRE_PARK_A', 'PRE_CHARGER_1') + g.distance('PRE_CHARGER_1', 'CHARGER_1')
    assert est.drive_m == pytest.approx(to_park + back)
