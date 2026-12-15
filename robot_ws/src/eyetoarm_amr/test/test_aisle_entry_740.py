"""#740: 위치를 모를 때 들어갈 통로 node를 목적지 기준으로 고른다.

후보 통로 node마다 「지금 자리 → node 곧은 거리 + node → 목적지 그래프 최단 거리」가 가장 작은 node를 고르고, 같은 값이면
곧은 거리(예전 규칙), 목적지가 없으면 예전처럼 곧은 거리. 회전 지점(TP_*) 제외는 그대로.

창고 판 그래프는 D 후보 `candidate_layout.yaml`과 연결부 `vda_connector_warehouse.yaml` route_graph로 만든다(통합 실행과 같음).
#742 셀 고리 edge(TP_CELL_2 ↔ TP_CELL_1)가 있는 그래프 기준이다. #740 전 코드에는 목적지 인자가 없어서 run_163724 자리에서
SHIP_2로 갈 때도 곧은 거리로 가까운 AISLE_L_F를 고르고, 이 시험들이 실패한다. Gazebo 없음.
"""
from __future__ import annotations

import math
from pathlib import Path

import pytest

from eyetoarm_amr.graph_drive import GraphDriveConfig, GraphDriver
from eyetoarm_amr.route_graph import AISLE, TURN, GraphEdge, GraphNode, RouteGraph, load_layout_graph
from eyetoarm_amr.settings import load_settings

import test_graph_drive as base   # 가짜 동작(FakeMotion)

PKG = Path(__file__).resolve().parents[1]
REPO = PKG.parents[2]
WH_LAYOUT = REPO / 'evaluation' / 'logistics' / 'map_coords' / 'warehouse_slam_v1' / 'nav2' / 'candidate_layout.yaml'
WH_CONNECTOR = PKG / 'config' / 'vda_connector_warehouse.yaml'
WH = load_settings(str(WH_CONNECTOR), 'sort_warehouse_racks_v1')

# run_163724(launch.log 1619~1720행)에서 위치를 모른 채 출발한 자리
LOST = (-2.975, 1.0)


def wh_graph():
    """창고 판 길 그래프(통합 실행과 같은 파일, 대기 자리 PARK_A·PARK_B는 D 후보 layout에 있음 — D-21)."""
    return load_layout_graph(str(WH_LAYOUT), WH.aisle_edges, WH.straight_lanes, WH.turn_allowed_nodes, WH.extra_layout)


def straight(g, name, xy=LOST):
    """xy → node 곧은 거리."""
    node = g.nodes[name]
    return math.hypot(node.x - xy[0], node.y - xy[1])


# ---------------------------------------------------------------- 창고 판(run_163724 자리)

def test_lost_to_cell_1_enters_at_aisle_l_f_via_cell_loop():
    """CELL_1로 갈 때: 고리 edge로 AISLE_L_F → TP_CELL_2 → TP_CELL_1 → PRE_CELL_1이 3.73 m라 두 거리 합이 가장 작은
    AISLE_L_F(2.98 + 3.73 = 6.71 m)로 들어간다. AISLE_R_F(4.48 + 2.73 = 7.21 m), AISLE_B_L(3.72 + 9.35 = 13.07 m)보다 작다."""
    g = wh_graph()
    goal = g.destination_of('CELL_1')
    entry = g.aisle_entry(*LOST, goal)

    assert goal == 'PRE_CELL_1' and entry.node_id == 'AISLE_L_F'
    assert entry.straight_m == pytest.approx(straight(g, 'AISLE_L_F'))
    assert entry.total_m == pytest.approx(entry.straight_m + g.route_length('AISLE_L_F', goal))
    assert entry.total_m == pytest.approx(6.71, abs=0.01)
    totals = {name: d + r for name, d, r in entry.candidates}
    assert totals['AISLE_L_F'] < totals['AISLE_R_F'] < totals['AISLE_B_L']
    assert totals['AISLE_R_F'] == pytest.approx(7.21, abs=0.01) and totals['AISLE_B_L'] == pytest.approx(13.07, abs=0.01)


def test_lost_to_ship_2_enters_where_straight_plus_route_is_smallest():
    """SHIP_2로 갈 때: 곧은 거리로는 AISLE_L_F(2.98 m)가 가깝지만 합은 AISLE_R_F(4.48 + 4.78 = 9.26 m)가 가장 작다.
    AISLE_B_L(3.72 + 6.80 = 10.52 m), AISLE_L_F(2.98 + 10.41 = 13.39 m)보다 작다. 목적지 없이는 예전 규칙 그대로 곧은 거리로
    가장 가까운 통로 node(D-21 갈래 node AISLE_L_P 2.64 m가 AISLE_L_F 2.98 m보다 가까움)."""
    g = wh_graph()
    entry = g.aisle_entry(*LOST, g.destination_of('SHIP_2'))

    assert entry.node_id == 'AISLE_R_F' and entry.total_m == pytest.approx(9.26, abs=0.01)
    totals = {name: d + r for name, d, r in entry.candidates}
    assert totals['AISLE_R_F'] < totals['AISLE_B_L'] < totals['AISLE_L_F']
    assert g.nearest_aisle_node(*LOST) == 'AISLE_L_P'


def test_lost_to_cell_2_enters_at_aisle_l_f():
    """CELL_2로 갈 때: 곧은 거리도 합도 AISLE_L_F가 가장 작다(2.98 + 2.73 m)."""
    g = wh_graph()
    entry = g.aisle_entry(*LOST, g.destination_of('CELL_2'))
    assert entry.node_id == 'AISLE_L_F' and entry.route_m == pytest.approx(g.route_length('AISLE_L_F', 'PRE_CELL_2'))


def test_without_goal_keeps_straight_distance_rule():
    """목적지를 주지 않으면 그래프 거리를 보지 않고 곧은 거리로 가장 가까운 통로 node(route_m 없음).

    D-21(A 반영 2026-12-15) 뒤로는 대기 자리 B 갈래 node AISLE_L_P(2.64 m)가 AISLE_L_F(2.98 m)보다 가깝다.
    """
    g = wh_graph()
    entry = g.aisle_entry(*LOST)
    assert entry.node_id == 'AISLE_L_P' and entry.route_m is None and entry.total_m is None
    assert entry.straight_m == pytest.approx(straight(g, 'AISLE_L_P'))
    assert entry.straight_m < straight(g, 'AISLE_L_F')
    assert all(route is None for _name, _d, route in entry.candidates)


@pytest.mark.parametrize('dest', ['CELL_1', 'CELL_2', 'SHIP_1', 'SHIP_2', 'PARK_A', 'PARK_B', 'CHARGER_1'])
def test_turn_points_stay_excluded_with_goal(dest):
    """목적지 기준이어도 회전 지점(TP_*) 바로 위에서 회전 지점을 고르지 않는다(A 결정 2026-12-11 그대로)."""
    g = wh_graph()
    goal = g.destination_of(dest)
    for tp in (n for n in g.nodes.values() if n.kind == TURN):
        entry = g.aisle_entry(tp.x, tp.y, goal)
        assert entry.node_id.startswith('AISLE_'), (dest, tp.node_id, entry.node_id)
        assert {name for name, _d, _r in entry.candidates} == {n.node_id for n in g.nodes.values() if n.kind == AISLE}


def test_route_length_reuses_shortest():
    """그래프 거리는 shortest의 edge 길이 합. 같은 node면 0, 길이 없으면 None."""
    g = wh_graph()
    route = g.shortest('AISLE_L_F', 'PRE_CELL_1')
    assert g.route_length('AISLE_L_F', 'PRE_CELL_1') == pytest.approx(sum(g.distance(e.start, e.end) for e in route))
    assert g.route_length('AISLE_L_F', 'AISLE_L_F') == 0
    assert g.route_length('AISLE_L_F', 'CELL_1') is None       # 셀 자리는 접근점까지만 그래프 길(도킹)


# ---------------------------------------------------------------- 같은 값·길 없음(작은 그래프)

def tiny(edges):
    """통로 node 셋(A (0, 2), B (0, −2), C (3, 0))과 목적지 G (5, 0)를 edges(양방향)로 이은 그래프."""
    g = RouteGraph()
    for name, x, y, kind in (('AISLE_A', 0., 2., AISLE), ('AISLE_B', 0., -2., AISLE), ('AISLE_C', 3., 0., AISLE),
                             ('G', 5., 0., TURN)):
        g.add_node(GraphNode(name, x, y, kind))
    for a, b in edges:
        g.add_edge(GraphEdge(a, b, 'navigate'))
        g.add_edge(GraphEdge(b, a, 'navigate'))
    return g


def test_equal_sum_and_equal_straight_uses_name_order():
    """대칭 자리 (0, 0)에서 A·B는 곧은 거리(2 m)도 그래프 거리(√29 m)도 같다 → 이름 순으로 AISLE_A."""
    g = tiny([('AISLE_A', 'G'), ('AISLE_B', 'G')])
    entry = g.aisle_entry(0., 0., 'G')
    assert entry.node_id == 'AISLE_A'                                    # 합·곧은 거리 모두 같음 → 이름 순
    totals = {name: d + r for name, d, r in entry.candidates if r is not None}
    assert totals['AISLE_A'] == pytest.approx(totals['AISLE_B'])


def test_equal_sum_prefers_shorter_straight_distance():
    """합이 같고 곧은 거리가 다르면 곧은 거리가 짧은 쪽(지금 규칙). C는 G로 가는 길이 없어 후보에서 빠짐."""
    g = tiny([('AISLE_A', 'AISLE_B'), ('AISLE_B', 'G')])
    # 자리 (0, 3): A 1 + (4 + √29), B 5 + √29 → 합이 같음. 곧은 거리가 짧은 A
    entry = g.aisle_entry(0., 3., 'G')
    totals = {name: d + r for name, d, r in entry.candidates if r is not None}
    assert totals['AISLE_A'] == pytest.approx(totals['AISLE_B'])
    assert entry.node_id == 'AISLE_A'
    assert dict((n, r) for n, _d, r in entry.candidates)['AISLE_C'] is None


def test_goal_unreachable_from_all_candidates_uses_straight_rule():
    """어느 통로 node에서도 목적지로 가는 길이 없으면 곧은 거리로 가장 가까운 node(그 뒤 길 찾기가 「길 없음」으로 거부)."""
    g = tiny([('AISLE_A', 'AISLE_B')])
    entry = g.aisle_entry(2.5, 0., 'G')
    assert entry.node_id == 'AISLE_C' and entry.route_m is None


# ---------------------------------------------------------------- 주행 함수(가짜 동작)

@pytest.mark.parametrize('dest, entry_node', [('CELL_1', 'AISLE_L_F'), ('CELL_2', 'AISLE_L_F'), ('SHIP_2', 'AISLE_R_F')])
def test_driver_passes_destination_and_logs_reason(dest, entry_node):
    """주행 함수가 이번 도착 node를 넘겨, 첫 navigate가 목적지 기준 통로 node로 간다. 로그에 두 거리 합과 다른 후보를 남긴다."""
    g = wh_graph()
    logs = []
    motion = base.FakeMotion(pose=LOST + (0.0,))
    driver = GraphDriver(g, motion.ports(), GraphDriveConfig(), log=logs.append)

    driver.navigate(dest, WH.node_table[dest])

    first = motion.calls[0]
    node = g.nodes[entry_node]
    assert first[:3] == ('nav', round(node.x, 3), round(node.y, 3))
    line = next(text for text in logs if text.startswith('그래프 위치 모름'))
    assert f'통로 node {entry_node}' in line and f'목적지 {g.destination_of(dest)}' in line
    assert ' = ' in line and '다른 후보' in line
