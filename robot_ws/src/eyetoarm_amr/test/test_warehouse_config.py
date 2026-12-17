"""창고 판 설정 사본 시험(#623, A 결정 2026-12-09): config/vda_connector_warehouse.yaml·amr_nodes_warehouse.yaml이
읽히고 검사를 통과하는지, 값이 담당자 D 창고 후보 파일과 같은지(후보 파일을 직접 읽음), 인자 없는 launch는 강의실 판 그대로인지."""
import glob
import importlib.util
import math
from pathlib import Path

import pytest
import yaml

from eyetoarm_amr import vda_messages as vm
from eyetoarm_amr.battery_model import ENERGY_FIELDS
from eyetoarm_amr.order_runner import OrderRunner, Outcome, Ports
from eyetoarm_amr.settings import load_settings

PKG = Path(__file__).resolve().parents[1]
REPO = PKG.parents[2]
CFG = PKG / 'config'
WH_CONNECTOR = CFG / 'vda_connector_warehouse.yaml'
WH_NODES = CFG / 'amr_nodes_warehouse.yaml'
CLASS_CONNECTOR = CFG / 'vda_connector.yaml'
CLASS_NODES = CFG / 'amr_nodes.yaml'

# 담당자 D 창고 후보(status CANDIDATE). 시험은 이 파일들을 직접 읽어 비교한다
D_DIR = REPO / 'evaluation' / 'logistics' / 'map_coords' / 'warehouse_slam_v1'
D_LAYOUT = D_DIR / 'nav2' / 'candidate_layout.yaml'
D_DOCKS = D_DIR / 'nav2' / 'candidate_docks.yaml'
D_GRAPH = D_DIR / 'nav2' / 'candidate_graph.yaml'
# 창고 월드(담당자 D)와 E 자리 표: 파레트 이름 비교에 읽기만 함
WH_WORLD = REPO / 'simulation' / 'rack_preview' / 'worlds' / 'sort_warehouse_racks.sdf'
# 출하장 빨간 매트 모델(바닥 구역 drop_zone 비교에 읽기만 함)
SHIP_MAT = REPO / 'simulation' / 'rack_preview' / 'models' / 'shipping_stage_preview' / 'model.sdf'
# B Nav2 도킹 목록(amr_nav2.launch.py 기본값)
B_DOCKS = REPO / 'config' / 'nav2' / 'docks.yaml'
B_NAV2 = REPO / 'config' / 'nav2' / 'amr_nav2_params.yaml'
E_SLOTS = PKG.parent / 'central_agent' / 'config' / 'slots.yaml'

# 강의실 판과 값이 달라도 되는 노드 매개변수(지도·자리에 묶인 값, 월드의 파레트 이름,
# 창고 판 Nav2 도킹 — B 요청 BA-13, A 결정 2026-12-11)
# 충전 반경(#807): 창고 판은 충전소까지 도킹(dock_mode nav2)해 0.3 m, 강의실 판은 접근점에서 충전(dock_mode none)해 0.8 m
WH_DIFF = {('/**/vda_connector', 'map_id'), ('/**/battery', 'charger_x'), ('/**/battery', 'charger_y'),
           ('/**/lift', 'pallets'), ('/**', 'dock_mode'), ('/**/lift', 'dock_check'), ('/**/battery', 'charger_radius')}
# 창고 판에만 있는 노드 매개변수(#640 길 그래프 주행. 강의실 판은 적지 않아 기본 direct)
WH_ONLY = {('/**/vda_connector', 'drive_mode'), ('/**/vda_connector', 'route_layout_file')}
# 창고 판에만 켜는 배터리 검사(#809, 강의실 판은 적지 않아 노드 기본 끔)
WH_ONLY |= {('/**/vda_connector', f'battery_check_{k}') for k in
            ('enabled', 'margin_percent', *ENERGY_FIELDS, 'speed_mps', 'action_s', 'charger_node')}
# 창고 판에만 적는 들기·내리기 전 멈춤 기다림(BA-20, 길 그래프 주행일 때만 씀. 강의실 판은 direct라 쓰지 않음)
WH_ONLY |= {('/**/vda_connector', 'lift_settle_s')}


def _yaml(path: Path) -> dict:
    """YAML 파일 하나를 읽는다."""
    return yaml.safe_load(path.read_text(encoding='utf-8'))


def _wh_map_id() -> str:
    """창고 판 노드 매개변수의 연결부 map_id."""
    return _yaml(WH_NODES)['/**/vda_connector']['ros__parameters']['map_id']


def _d_layout() -> dict:
    """D 후보 layout."""
    return _yaml(D_LAYOUT)


# 도킹 없이 서기만 하는 대기 자리(dock_robot을 부르지 않음). D-21(A 결정 2026-12-13, A 반영 2026-12-15)로
# D 후보 layout에 들어가 옛 PARK(충전소와 같은 점)와 #807의 A 추가 자리 표(route_graph.extra_layout)는 없어짐
PARK_NODES = {'PARK_A', 'PARK_B'}


def _d_transport_slots() -> dict:
    """D 후보에서 로봇이 운반·도킹·대기하는 자리(transport true)를 vda_node_id → 자리 항목으로."""
    return {s['vda_node_id']: s for s in _d_layout()['slots'] if s.get('transport', True)}


def _d_approach() -> dict:
    """D 후보 접근점을 자리 vda_node_id → (x, y, θ)로."""
    by_slot = {s['slot_id']: s['vda_node_id'] for s in _d_layout()['slots']}
    return {by_slot[a['slot_id']]: (a['pose']['x'], a['pose']['y'], a['pose']['theta'])
            for a in _d_layout()['approach_points']}


def test_warehouse_connector_config_loads():
    """창고 판 연결부 설정이 load_settings 검사를 통과하고, 정밀 도착·교대 구역·내려놓기 대상이 모두 node 표에 있다."""
    s = load_settings(str(WH_CONNECTOR), _wh_map_id())

    assert s.node_table
    assert set(s.precise_nodes) <= set(s.node_table)
    assert set(s.zone_of_node) <= set(s.node_table)
    assert set(s.place_docks) <= set(s.node_table)
    assert all(t.map_id == 'sort_warehouse_racks_v1' for t in s.node_table.values())


def test_warehouse_map_id_matches_d_candidate_and_map_file():
    """창고 판 map_id는 D 후보 layout·graph의 map_id와 같고, 그 이름의 지도 파일이 있다."""
    map_id = _wh_map_id()

    assert map_id == _d_layout()['map_id'] == _yaml(D_GRAPH)['map_id']
    assert (D_DIR / 'map' / f'{map_id}.yaml').is_file()


def test_warehouse_nodes_equal_d_approach_points():
    """node 표 = D 후보 접근점(PRE_*) 값이고, 이름은 운반 자리 vda_node_id(CELL_NUT·STORE 없음)와 같다(대기 자리 PARK_A·PARK_B 포함, D-21)."""
    table = load_settings(str(WH_CONNECTOR), _wh_map_id()).node_table
    approach = _d_approach()

    assert PARK_NODES <= set(_d_transport_slots())
    assert set(table) == set(_d_transport_slots()) == set(approach)
    assert 'CELL_NUT' not in table and not any(n.startswith('STORE') for n in table)
    for node_id, (x, y, theta) in approach.items():
        t = table[node_id]
        assert (t.x, t.y, t.theta) == (x, y, theta), node_id


def test_park_slots_come_from_d_layout_only():
    """대기 자리는 D 후보 layout의 kind PARK 자리 PARK_A·PARK_B 순서이고(E는 첫 자리를 고름), 옛 PARK·A 추가 자리 표가 없다(D-21)."""
    parks = [r['vda_node_id'] for r in _d_layout()['slots'] if r.get('kind') == 'PARK']
    route = _route()

    assert parks == ['PARK_A', 'PARK_B']
    assert 'extra_layout' not in route
    assert 'PARK' not in load_settings(str(WH_CONNECTOR), _wh_map_id()).node_table
    assert not {n for e in route['aisle_edges'] for n in e} & {'PARK', 'PRE_PARK'}


def test_warehouse_graph_nodes_equal_d_approach_points():
    """D 후보 graph의 PRE_* node 값도 layout 접근점과 같다(후보 파일끼리 어긋나지 않음)."""
    graph = {n['node_id']: (n['x'], n['y'], n['theta']) for n in _yaml(D_GRAPH)['nodes'] if 'theta' in n}

    for a in _d_layout()['approach_points']:
        p = a['pose']
        assert graph[a['node_id']] == (p['x'], p['y'], p['theta']), a['node_id']


def test_warehouse_nodes_are_staging_poses():
    """node마다 자리 pose(D 후보, 대기 자리 PARK_A·PARK_B 포함)에서 0.65 m 떨어진 준비 자세이고 θ는 자리 θ와 같다."""
    table = load_settings(str(WH_CONNECTOR), _wh_map_id()).node_table
    slots = {r['vda_node_id']: r for r in _d_layout()['slots'] if r.get('transport', True)}

    assert set(slots) == set(table)
    for node_id, slot in slots.items():
        t, p = table[node_id], slot['pose']
        assert math.isclose(math.hypot(t.x - p['x'], t.y - p['y']), 0.65, abs_tol=1e-9), node_id
        assert t.theta == p['theta'], node_id


def test_warehouse_place_dock_equals_d_docks():
    """내려놓기 도킹 자세는 셀 두 자리뿐이고 D 후보 docks(=layout 자리 pose)와 같다."""
    s = load_settings(str(WH_CONNECTOR), _wh_map_id())
    docks = _yaml(D_DOCKS)['docks']

    assert s.place_dock_type == 'place_dock'
    assert set(s.place_docks) == {'CELL_1', 'CELL_2'}
    for node_id, pose in s.place_docks.items():
        assert [pose.x, pose.y, pose.theta] == docks[node_id]['pose'], node_id
        assert pose.frame == docks[node_id]['frame'] == 'map'


def test_warehouse_zones_equal_d_slot_zones():
    """교대 구역은 D 후보 자리 zone_id와 같다(zone_id가 있는 자리만, 구역 이름도 D zones에 있음)."""
    s = load_settings(str(WH_CONNECTOR), _wh_map_id())
    d_zones = {z['zone_id'] for z in _d_layout()['zones']}
    expected = {n: slot['zone_id'] for n, slot in _d_transport_slots().items() if slot.get('zone_id')}

    assert s.zone_of_node == expected
    assert set(expected.values()) <= d_zones


def test_warehouse_charger_equals_d_charger_dock():
    """배터리 충전소 xy는 D 후보 CHARGER_1 도킹 자세와 같고, 대기 자리·CHARGER_1 준비 자세는 주행 허용만큼 다가와도 충전 반경 밖이다.

    #807: 반경 0.8 m에서는 접근점(0.65 m)에 서기만 해도 충전소에 있는 것으로 셌다. 이제 도킹(dock_robot)해야만 충전된다.
    """
    battery = _yaml(WH_NODES)['/**/battery']['ros__parameters']
    dock = _yaml(D_DOCKS)['docks']['CHARGER_1']['pose']
    table = load_settings(str(WH_CONNECTOR), _wh_map_id()).node_table
    goal_xy = _yaml(B_NAV2)['controller_server']['ros__parameters']['general_goal_checker']['xy_goal_tolerance']

    assert [battery['charger_x'], battery['charger_y']] == dock[:2]

    for node_id in ('CHARGER_1', *sorted(PARK_NODES)):
        t = table[node_id]
        away = math.hypot(t.x - battery['charger_x'], t.y - battery['charger_y'])
        assert away - goal_xy > battery['charger_radius']


def test_warehouse_lift_pallets_match_world_and_agent():
    """창고 판 들기 노드 파레트 이름(A 결정 2026-12-09)은 창고 월드의 파레트 include 이름과 같고, 모두 E 자리 표 load_id에 있다."""
    import re

    pallets = _yaml(WH_NODES)['/**/lift']['ros__parameters']['pallets']
    world = WH_WORLD.read_text(encoding='utf-8')
    in_world = re.findall(r'<uri>model://pallet_[^<]*</uri>\s*<name>([^<]+)</name>', world)
    load_ids = {p['load_id'] for p in _yaml(E_SLOTS)['initial_pallets']}

    assert pallets == ['pallet_p1', 'pallet_p2']
    assert sorted(pallets) == sorted(in_world)
    assert set(pallets) <= load_ids


def test_battery_check_energy_values_equal_battery_node():
    """창고 판 배터리 검사 소모 매개변수 여덟 개(battery_check_*)가 /**/battery의 같은 이름 값과 같다(A 결정 2026-12-16)."""
    nodes = _yaml(WH_NODES)
    battery = nodes['/**/battery']['ros__parameters']
    connector = nodes['/**/vda_connector']['ros__parameters']

    for name in ENERGY_FIELDS:
        assert connector[f'battery_check_{name}'] == battery[name], name


def test_old_battery_rate_names_removed():
    """옛 소모율 이름(idle_drain_per_sec·drain_per_meter·charge_per_sec)이 두 판 노드 설정에 남아 있지 않다."""
    old = ('idle_drain_per_sec', 'drain_per_meter', 'charge_per_sec')
    for path in (WH_NODES, CLASS_NODES):
        text = path.read_text(encoding='utf-8')
        assert not [name for name in old if name in text], path


def test_warehouse_node_params_differ_only_in_map_bound_values():
    """창고 판 노드 매개변수는 강의실 판과 map_id·충전소 xy·파레트 이름·도킹 방식만 다르고, 길 그래프 주행 두 값만 더 있다(나머지 매개변수·노드는 같음)."""
    wh, cls = _yaml(WH_NODES), _yaml(CLASS_NODES)

    assert set(wh) == set(cls)
    for node in cls:
        a, b = cls[node]['ros__parameters'], wh[node]['ros__parameters']
        assert set(b) - set(a) == {k for n, k in WH_ONLY if n == node}, node
        assert set(a) <= set(b), node
        diff = {(node, k) for k in a if a[k] != b[k]}
        assert diff <= WH_DIFF, diff
    assert {(n, k) for n, k in WH_DIFF if cls[n]['ros__parameters'][k] != wh[n]['ros__parameters'][k]} == WH_DIFF


def test_warehouse_connector_differs_from_classroom_only_in_nodes():
    """창고 판 연결부 설정은 강의실 판과 node 표·길 그래프 표·바닥 구역·내려놓기 자리만 다르다(action_map·dock_ids·구역 같음).
    정밀 도착은 강의실 판 목록 + 창고 판에만 있는 대기 자리 PARK_A·PARK_B다(#849)."""
    wh, cls = _yaml(WH_CONNECTOR), _yaml(CLASS_CONNECTOR)
    # #728 A D-20: 창고 판 셀은 +x 진입(θ 0)이라 place_dock θ가 강의실 판(±π/2)과 다름. 값은 위 D docks 대조 시험이 지킴
    map_bound = {'nodes', 'route_graph', 'drop_zone', 'place_dock', 'precise_arrival'}

    assert set(wh) - map_bound == set(cls) - map_bound
    for key in set(cls) - map_bound:
        assert wh[key] == cls[key], key
    assert wh['precise_arrival']['nodes'] == cls['precise_arrival']['nodes'] + ['PARK_A', 'PARK_B']


# ── Nav2 도킹·바닥 구역(B 요청 BA-13, A 결정 2026-12-11) ──────────────────────

def test_warehouse_uses_nav2_docking_with_topic_check():
    """창고 판은 dock_mode nav2·dock_check topic이고, 들기 노드 시작 검사(check_lift_dock_mode)를 통과한다."""
    from eyetoarm_amr.docking import check_lift_dock_mode

    nodes = _yaml(WH_NODES)
    mode = nodes['/**']['ros__parameters']['dock_mode']
    check = nodes['/**/lift']['ros__parameters']['dock_check']

    assert (mode, check) == ('nav2', 'topic')
    check_lift_dock_mode(mode, check)


def test_warehouse_dock_ids_exist_in_both_dock_databases():
    """nav2 도킹이 부를 dock_id(node 이름, dock_ids 덮어쓰기 없음)는 B docks.yaml과 D 후보 docks에 모두 있고 두 목록 값이 같다."""
    s = load_settings(str(WH_CONNECTOR), _wh_map_id())
    b_docks, d_docks = _yaml(B_DOCKS)['docks'], _yaml(D_DOCKS)['docks']

    # dock_robot을 부르는 자리: pick 자리(셀·출하장), 충전소. PARK_A·PARK_B는 도킹 없이 대기
    dock_nodes = set(s.node_table) - PARK_NODES
    assert s.dock_ids == {}
    assert dock_nodes <= set(b_docks), sorted(dock_nodes - set(b_docks))
    assert b_docks == d_docks


def _mat_bounds() -> tuple[float, float, float, float]:
    """창고 월드의 출하장 빨간 매트(ship_mat_red) 범위를 지도 좌표 (x 최소, x 최대, y 최소, y 최대)로."""
    import re

    world = WH_WORLD.read_text(encoding='utf-8')
    pose = re.search(r'<name>ship_mat_red</name><pose>([^<]+)</pose>', world).group(1).split()
    cx, cy, yaw = float(pose[0]), float(pose[1]), float(pose[5])
    mat = SHIP_MAT.read_text(encoding='utf-8')
    sx, sy = map(float, re.search(r'<visual name="mat">.*?<size>([^<]+)</size>', mat, re.S).group(1).split()[:2])

    # 매트는 직사각형이고 yaw가 ±π/2이면 가로·세로가 바뀐다
    assert math.isclose(abs(yaw), math.pi / 2, abs_tol=1e-6)
    return cx - sy / 2, cx + sy / 2, cy - sx / 2, cy + sx / 2


def test_warehouse_drop_zone_equals_ship_mat():
    """창고 판 바닥 구역은 출하 칸 두 자리를 검사하고, 다각형은 창고 월드 빨간 매트 범위와 같다."""
    zone = load_settings(str(WH_CONNECTOR), _wh_map_id()).drop_zone
    x0, x1, y0, y1 = _mat_bounds()

    assert zone is not None
    assert zone.nodes == ('SHIP_1', 'SHIP_2')
    assert zone.require == 'footprint' and zone.pallet_size == (0.48, 0.48)
    xs, ys = [p[0] for p in zone.polygon], [p[1] for p in zone.polygon]
    assert len(zone.polygon) == 4
    assert (min(xs), max(xs), min(ys), max(ys)) == pytest.approx((x0, x1, y0, y1))


def test_warehouse_ship_slots_fit_inside_drop_zone():
    """D 후보 SHIP_1·SHIP_2 자리 pose(=도킹 목록)에 파레트를 내리면 바닥면 전체가 구역 안이다."""
    from eyetoarm_amr.drop_zone import check_drop

    zone = load_settings(str(WH_CONNECTOR), _wh_map_id()).drop_zone
    docks = _yaml(D_DOCKS)['docks']

    for node_id in zone.nodes:
        x, y, theta = docks[node_id]['pose']
        assert _d_transport_slots()[node_id]['pose'] == {'x': x, 'y': y, 'theta': theta}, node_id
        result = check_drop(zone, (x, y, theta))
        assert result.inside and result.margin > 0.2, (node_id, result)


def _order(order_id: str, node_id: str) -> dict:
    """nodePosition 없는 node 하나짜리 order(E 방식)."""
    return {'headerId': 1, 'timestamp': '2026-12-09T00:00:00.000Z', 'version': '3.0.0',
            'manufacturer': 'eyetoarm', 'serialNumber': 'amr_1', 'orderId': order_id, 'orderUpdateId': 0,
            'nodes': [{'nodeId': node_id, 'sequenceId': 0, 'released': True, 'actions': []}], 'edges': []}


def test_warehouse_store_order_rejected_no_route():
    """창고 판에 없는 STORE_1로 가는 order는 주행 없이 NO_ROUTE_TO_TARGET으로 거부하고, SHIP_2 order는 표 좌표로 주행한다."""
    s = load_settings(str(WH_CONNECTOR), _wh_map_id())
    calls = []

    def navigate(node_id, target):
        """주행 기록(가짜)."""
        calls.append((node_id, target))
        return Outcome(True, 'nav')

    runner = OrderRunner(Ports(navigate, lambda *_: Outcome(True)), s.action_map, s.node_table)

    assert not runner.receive(_order('wh-store', 'STORE_1'))
    assert runner.snapshot()['errors'][-1]['errorType'] == vm.NO_ROUTE_TO_TARGET
    assert calls == []

    # 표에 있는 출하장은 받아 D 접근점 좌표로 주행한다
    assert runner.receive(_order('wh-ship', 'SHIP_2')), runner.snapshot()['errors']
    assert runner.run() == 'SUCCEEDED'
    assert calls == [('SHIP_2', s.node_table['SHIP_2'])]


def test_setup_installs_warehouse_config():
    """setup.py가 설치하는 config/*.yaml에 창고 판 두 파일이 들어간다."""
    text = (PKG / 'setup.py').read_text(encoding='utf-8')
    installed = {Path(p).name for p in glob.glob(str(CFG / '*.yaml'))}

    assert "glob('config/*.yaml')" in text
    assert {WH_CONNECTOR.name, WH_NODES.name} <= installed


def test_launch_defaults_are_classroom(monkeypatch, tmp_path):
    """인자 없이 띄우면 params_file·connector_config 기본값은 강의실 판 파일이고 연결부 config_file도 그 값이다."""
    pytest.importorskip('launch_ros')
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch_ros.actions import Node

    spec = importlib.util.spec_from_file_location('amr_launch_wh', PKG / 'launch' / 'eyetoarm_amr.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _name: str(tmp_path))
    ld = module.generate_launch_description()

    context = LaunchContext()
    for entity in ld.entities:
        if isinstance(entity, DeclareLaunchArgument):
            context.launch_configurations[entity.name] = (entity.default_value[0].perform(context)
                                                          if entity.default_value else '')
    assert context.launch_configurations['params_file'] == str(tmp_path / 'config' / 'amr_nodes.yaml')
    assert context.launch_configurations['connector_config'] == str(tmp_path / 'config' / 'vda_connector.yaml')

    # 연결부 덮어쓰기 매개변수 config_file이 connector_config 값을 그대로 받는다
    node = next(e for e in ld.entities if isinstance(e, Node) and e.node_executable == 'vda_connector')
    _, overrides = node._Node__parameters
    values = {k[0].perform(context): v for k, v in overrides.items()}
    config_file = values['config_file']
    assert ''.join(s.perform(context) for s in config_file) == str(tmp_path / 'config' / 'vda_connector.yaml')


# ── 길 그래프 주행 표(#640) ──────────────────────────────────────────────

# 직선 줄 안 node가 회전 지점~바깥 node 선에서 벗어나도 되는 거리(m). 코드 LANE_TOLERANCE_M보다 엄격하게 둠
LANE_GAP_M = 0.01


def _route() -> dict:
    """창고 판 설정의 route_graph 표."""
    return _yaml(WH_CONNECTOR)['route_graph']


def _d_graph_nodes() -> dict:
    """D 후보 graph node를 node_id → 항목으로."""
    return {n['node_id']: n for n in _yaml(D_GRAPH)['nodes']}


def _cell_lanes() -> list[list[str]]:
    """코드가 layout에서 만드는 셀 줄과 같은 규칙: 셀 자리마다 [접근점에서 가장 가까운 TP_, 접근점, 자리]."""
    layout = _d_layout()
    turns = {a['node_id']: (a['x'], a['y']) for a in layout['aisle_nodes'] if a['node_id'].startswith('TP_')}
    approach = {a['slot_id']: a for a in layout['approach_points']}
    lanes = []
    for slot in layout['slots']:
        if slot.get('kind') != 'CELL' or not slot.get('transport', True):
            continue
        a = approach[slot['slot_id']]
        ax, ay = a['pose']['x'], a['pose']['y']
        turn = min(turns, key=lambda n: math.hypot(turns[n][0] - ax, turns[n][1] - ay))
        lanes.append([turn, a['node_id'], slot['vda_node_id']])
    return lanes


def _undirected(pairs) -> set:
    """(a, b) 쌍들 → 방향 없는 쌍 집합."""
    return {frozenset(p) for p in pairs}


def test_route_graph_names_exist_in_d_graph():
    """route_graph 표의 모든 이름(통로 edge·직선 줄·회전 허용)이 D 후보 graph node에 있다."""
    route, nodes = _route(), set(_d_graph_nodes())
    names = {n for e in route['aisle_edges'] for n in e} | {n for lane in route['straight_lanes'] for n in lane}
    names |= set(route['turn_allowed_nodes'])

    assert names <= nodes, sorted(names - nodes)


def test_d_graph_node_coords_equal_layout():
    """D 후보 graph의 좌표 node(접근점·회전 지점·통로)는 layout과 같다(연결부는 layout 좌표를 읽음)."""
    layout = _d_layout()
    coords = {a['node_id']: (a['pose']['x'], a['pose']['y']) for a in layout['approach_points']}
    coords.update({a['node_id']: (a['x'], a['y']) for a in layout['aisle_nodes']})
    graph = {k: (v['x'], v['y']) for k, v in _d_graph_nodes().items() if 'x' in v}

    assert graph == coords


# A가 더한 통로 edge(D 후보 graph에 없음). #742: 셀 회전 지점끼리 이어 U자 통로를 고리로(D에 알림, D 파일은 고치지 않음)
# #807의 대기 자리 A·B 갈래는 D-21(A 반영 2026-12-15)로 D 후보 graph에 들어가 여기서 뺌
A_ONLY_EDGES = {frozenset(('TP_CELL_2', 'TP_CELL_1'))}


def test_route_graph_edges_equal_d_graph_edges():
    """통로 edge + 직선 줄(출하 줄·셀 줄)의 이웃 쌍 + 줄 밖 자리-접근점 쌍 = D 후보 graph edge + A_ONLY_EDGES(방향 없이)이고,
    D edge는 모두 양방향이다. A 추가 edge는 D에 없어야 한다(D가 넣으면 이 표에서 뺌)."""
    d_edges = [(e['start'], e['end']) for e in _yaml(D_GRAPH)['edges']]
    route = _route()
    lanes = route['straight_lanes'] + _cell_lanes()
    ours = list(map(tuple, route['aisle_edges']))
    ours += [(lane[i], lane[i + 1]) for lane in lanes for i in range(len(lane) - 1)]
    in_lane = {n for lane in lanes for n in lane}
    # 줄에 없는 자리(충전소·대기 자리)는 코드가 자리-접근점 후진 edge를 따로 만든다
    ours += [(a['node_id'], a['slot_id']) for a in _d_layout()['approach_points'] if a['slot_id'] not in in_lane]

    assert set(d_edges) == {(b, a) for a, b in d_edges}
    assert not A_ONLY_EDGES & _undirected(d_edges)
    assert _undirected(ours) == _undirected(d_edges) | A_ONLY_EDGES
    assert len(_undirected(ours)) == len(ours)       # 같은 연결을 두 번 적지 않음


def _wh_route_graph():
    """창고 판 연결부 설정 + D 후보 layout으로 만든 길 그래프."""
    from eyetoarm_amr.route_graph import load_layout_graph
    s = load_settings(str(WH_CONNECTOR), _wh_map_id())
    return load_layout_graph(str(D_LAYOUT), s.aisle_edges, s.straight_lanes, s.turn_allowed_nodes, s.extra_layout)


def _route_m(g, start, order_node):
    """도킹한 자리 start → order_node 접근점 길(node 이름 목록, 길이 m)."""
    route = g.shortest(start, g.destination_of(order_node))
    return [route[0].start] + [e.end for e in route], sum(g.distance(e.start, e.end) for e in route)


@pytest.mark.parametrize('start, order_node, via, length', [
    ('CELL_1', 'CELL_2', ['CELL_1', 'TP_CELL_1', 'TP_CELL_2', 'PRE_CELL_2'], 2.47),     # 고리 전 22.909
    ('CELL_2', 'CELL_1', ['CELL_2', 'TP_CELL_2', 'TP_CELL_1', 'PRE_CELL_1'], 2.47),     # 고리 전 22.909
    ('PARK_A', 'CELL_1', ['PARK_A', 'PRE_PARK_A', 'AISLE_L_E', 'AISLE_L_F', 'TP_CELL_2', 'TP_CELL_1', 'PRE_CELL_1'],
     5.079),   # D-21 전 옛 PARK 10.154
    ('SHIP_1', 'CELL_2', ['SHIP_1', 'TP_SHIP_1', 'TP_SHIP_2', 'AISLE_R_F', 'TP_CELL_1', 'TP_CELL_2', 'PRE_CELL_2'], 10.154),  # 전 14.805
    ('PARK_A', 'CELL_2', ['PARK_A', 'PRE_PARK_A', 'AISLE_L_E', 'AISLE_L_F', 'TP_CELL_2', 'PRE_CELL_2'],
     4.079),   # 고리 안 탐. D-21 전 옛 PARK 9.154
    ('SHIP_1', 'CELL_1', ['SHIP_1', 'TP_SHIP_1', 'TP_SHIP_2', 'AISLE_R_F', 'TP_CELL_1', 'PRE_CELL_1'], 9.154),  # 고리 안 탐(같음)
])
def test_cell_loop_takes_shorter_way(start, order_node, via, length):
    """#742 고리에서 길 찾기가 짧은 쪽을 고른다. 셀끼리는 고리 edge 1.0 m로 바로, 먼 셀은 반대쪽으로 돌아 들어간다."""
    g = _wh_route_graph()
    names, metres = _route_m(g, start, order_node)

    assert names == via
    assert metres == pytest.approx(length, abs=1e-3)


def test_cell_loop_edge_is_navigate_between_turn_points():
    """고리 edge는 양방향 navigate이고 양 끝이 회전 지점(제자리 회전 허용, 셀 줄 입구)이다. 교대 구역 node가 아니다."""
    from eyetoarm_amr.route_graph import NAVIGATE, TURN
    g = _wh_route_graph()
    zone_nodes = set(load_settings(str(WH_CONNECTOR), _wh_map_id()).zone_of_node)

    for a, b in (('TP_CELL_1', 'TP_CELL_2'), ('TP_CELL_2', 'TP_CELL_1')):
        edge = next(e for e in g.edges[a] if e.end == b)
        assert edge.motion == NAVIGATE and not edge.straight
        assert g.nodes[a].kind == TURN and a not in zone_nodes
    assert g.distance('TP_CELL_1', 'TP_CELL_2') == pytest.approx(1.0)


# D-21(A 반영 2026-12-15): 대기 자리로 가는 길. 북 통로 끝 AISLE_L_F에서 갈래 통로 node AISLE_L_E·AISLE_L_P를 거친다.
#   AISLE_B_L 쪽(충전소)에서 PARK_B로 갈 때는 AISLE_L_F까지 갔다가 0.45 m 되돌아온다(북 통로를 나누지 않음).
@pytest.mark.parametrize('start, order_node, via, length', [
    ('CELL_1', 'PARK_A', ['CELL_1', 'TP_CELL_1', 'TP_CELL_2', 'AISLE_L_F', 'AISLE_L_E', 'PRE_PARK_A'], 5.079),
    ('CELL_2', 'PARK_B', ['CELL_2', 'TP_CELL_2', 'AISLE_L_F', 'AISLE_L_P', 'PRE_PARK_B'], 4.229),
    ('SHIP_1', 'PARK_A', ['SHIP_1', 'TP_SHIP_1', 'TP_SHIP_2', 'AISLE_R_F', 'TP_CELL_1', 'TP_CELL_2', 'AISLE_L_F',
                          'AISLE_L_E', 'PRE_PARK_A'], 12.764),
    ('SHIP_2', 'PARK_B', ['SHIP_2', 'TP_SHIP_2', 'AISLE_R_F', 'TP_CELL_1', 'TP_CELL_2', 'AISLE_L_F', 'AISLE_L_P',
                          'PRE_PARK_B'], 11.914),
    ('CHARGER_1', 'PARK_A', ['CHARGER_1', 'PRE_CHARGER_1', 'AISLE_B_L', 'AISLE_L_F', 'AISLE_L_E', 'PRE_PARK_A'], 7.125),
    ('CHARGER_1', 'PARK_B', ['CHARGER_1', 'PRE_CHARGER_1', 'AISLE_B_L', 'AISLE_L_F', 'AISLE_L_P', 'PRE_PARK_B'], 7.275),
])
def test_routes_to_park_slots_d21(start, order_node, via, length):
    """셀·출하·충전소에서 대기 자리 PARK_A·PARK_B로 가는 길이 갈래 통로 node를 거쳐 그 접근점에서 끝난다(D-21)."""
    g = _wh_route_graph()
    names, metres = _route_m(g, start, order_node)

    assert names == via
    assert metres == pytest.approx(length, abs=1e-3)


@pytest.mark.parametrize('park, aisle', [('PARK_A', 'AISLE_L_E'), ('PARK_B', 'AISLE_L_P')])
@pytest.mark.parametrize('goal', ['CELL_1', 'CELL_2', 'SHIP_1', 'SHIP_2', 'CHARGER_1'])
def test_leaving_park_turns_only_at_its_approach_d21(park, aisle, goal):
    """대기 자리에서 나올 때 자리에서는 돌지 않고 접근점까지 곧게 후진하고, 처음 방향을 바꾸는 곳은 그 접근점 PRE_PARK_k다(D-21)."""
    from eyetoarm_amr.route_graph import TURN_KINDS
    g = _wh_route_graph()
    approach = g.approach_of_slot[park]
    steps = g.steps(g.shortest(park, g.destination_of(goal)), 0.0)

    first, second = steps[0], steps[1]
    assert (first.kind, first.edge.start, first.edge.end) == ('backup', park, approach)
    assert first.departure == pytest.approx(g.nodes[park].theta, abs=1e-4)   # 자리 방향 그대로 뒤로
    assert (second.kind, second.edge.start, second.edge.end) == ('navigate', approach, aisle)
    assert second.departure is None and approach in g.turn_allowed       # 접근점에서 돌아 나감
    assert g.nodes[aisle].kind in TURN_KINDS
    for step in steps[2:]:
        # 그 뒤에 도는 곳은 회전 지점·통로 node뿐(직선 줄 안의 접근점은 방향을 정해 둔 채 지남)
        assert step.edge.start in g.turn_allowed or step.departure is not None, step


def test_route_graph_reverse_exits_match_d_reverse_edges():
    """D에서 후진으로 나오는 edge(reverse true)는 직선 줄 안이거나 충전소·대기소 갈래(회전 허용 node)뿐이다."""
    route = _route()
    lanes = route['straight_lanes'] + _cell_lanes()
    in_lane = _undirected((lane[i], lane[i + 1]) for lane in lanes for i in range(len(lane) - 1))
    slot_pairs = _undirected((a['slot_id'], a['node_id']) for a in _d_layout()['approach_points'])
    turn_ok = set(route['turn_allowed_nodes'])

    for e in _yaml(D_GRAPH)['edges']:
        if not e['reverse']:
            continue
        pair = frozenset((e['start'], e['end']))
        assert pair in in_lane or pair in slot_pairs or e['start'] in turn_ok, e['edge_id']


def test_route_graph_lanes_start_at_turn_points_and_are_straight():
    """직선 줄은 회전 지점(TP_*)에서 시작하고 줄 안 node가 한 직선 위에 있다(D layout 좌표)."""
    layout = _d_layout()
    xy = {a['node_id']: (a['pose']['x'], a['pose']['y']) for a in layout['approach_points']}
    xy.update({a['node_id']: (a['x'], a['y']) for a in layout['aisle_nodes']})
    xy.update({s['vda_node_id']: (s['pose']['x'], s['pose']['y']) for s in layout['slots']})

    for lane in _route()['straight_lanes'] + _cell_lanes():
        assert lane[0].startswith('TP_'), lane
        (ax, ay), (bx, by) = xy[lane[0]], xy[lane[-1]]
        length = math.hypot(bx - ax, by - ay)
        for name in lane[1:-1]:
            x, y = xy[name]
            assert abs((x - ax) * (by - ay) - (y - ay) * (bx - ax)) / length <= LANE_GAP_M, (lane, name)


def test_route_graph_turn_allowed_only_empty_robot_approaches():
    """회전 허용 node는 충전소·대기 자리 A·B 접근점뿐이다(D 규칙: 제자리 회전은 TP_*·AISLE_*에서만, 빈 로봇 자리만 예외)."""
    by_node = {a['node_id']: a['slot_id'] for a in _d_layout()['approach_points']}

    assert {by_node[n] for n in _route()['turn_allowed_nodes']} == {'CHARGER_1'} | PARK_NODES


def test_all_drive_targets_reachable_in_route_graph():
    """연결부 node 표의 모든 주행 대상이 그래프의 자리이고, 그 접근점끼리 모두 서로 이어져 있다(D 후보 기준)."""
    table = load_settings(str(WH_CONNECTOR), _wh_map_id()).node_table
    approach = {a['slot_id']: a['node_id'] for a in _d_layout()['approach_points']}
    nodes = _d_graph_nodes()
    route = _route()
    lanes = route['straight_lanes'] + _cell_lanes()
    adj: dict[str, set] = {}
    for a, b in list(map(tuple, route['aisle_edges'])) + [(l[i], l[i + 1]) for l in lanes for i in range(len(l) - 1)]:
        adj.setdefault(a, set()).add(b)
        adj.setdefault(b, set()).add(a)

    for node_id in table:
        assert nodes.get(node_id, {}).get('slot') is True, node_id
        assert node_id in approach, node_id
    start = approach['CELL_1']
    seen, todo = {start}, [start]
    while todo:
        for nxt in adj.get(todo.pop(), ()):
            if nxt not in seen:
                seen.add(nxt)
                todo.append(nxt)
    assert {approach[n] for n in table} <= seen


def test_route_graph_loads_with_graph_drive_code():
    """길 그래프 주행 코드(#366)가 있으면: 이 설정 + D 후보 layout으로 그래프를 만들고, 모든 주행 대상 사이에 길이 있다.
    STORE_1·CELL_NUT처럼 그래프에 없는 node는 갈 곳이 없다(None). 코드가 없는 가지에서는 건너뜀."""
    route_graph = pytest.importorskip('eyetoarm_amr.route_graph')
    s = load_settings(str(WH_CONNECTOR), _wh_map_id())
    graph = route_graph.load_layout_graph(str(D_LAYOUT), s.aisle_edges, s.straight_lanes, s.turn_allowed_nodes,
                                          s.extra_layout)

    goals = {n: graph.destination_of(n) for n in s.node_table}
    assert all(goals.values()), goals
    for a in goals.values():
        for b in goals.values():
            assert graph.shortest(a, b) is not None, (a, b)
    for missing in ('STORE_1', 'STORE_2', 'CELL_NUT', 'STAGE_1'):
        assert graph.destination_of(missing) is None, missing


def test_warehouse_node_params_select_graph_drive_with_repo_relative_layout():
    """창고 판은 길 그래프 주행을 켜고, route_layout_file은 저장소 최상위 기준 상대 경로로 D 후보 layout을 가리킨다."""
    p = _yaml(WH_NODES)['/**/vda_connector']['ros__parameters']

    assert p['drive_mode'] == 'graph'
    assert not Path(p['route_layout_file']).is_absolute()
    assert (REPO / p['route_layout_file']).resolve() == D_LAYOUT.resolve()


def test_warehouse_lift_settle_on_and_valid():
    """창고 판은 들기·내리기 전 멈춤 기다림(BA-20)을 켠다: lift_settle_s가 0보다 큰 유한한 수(노드가 받아들이는 값)."""
    from eyetoarm_amr.docking import make_lift_settle

    value = _yaml(WH_NODES)['/**/vda_connector']['ros__parameters']['lift_settle_s']

    assert isinstance(value, float) and 0.0 < value < math.inf
    assert make_lift_settle(value, lambda sim_s, wall_s: '', 10.0, lambda _t: None) is not None
