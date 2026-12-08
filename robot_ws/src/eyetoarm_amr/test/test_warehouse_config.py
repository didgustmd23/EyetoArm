"""창고 판 설정 사본 시험(#623, A 결정 2026-12-09): config/vda_connector_warehouse.yaml·amr_nodes_warehouse.yaml이
읽히고 검사를 통과하는지, 값이 담당자 D 창고 후보 파일과 같은지(후보 파일을 직접 읽음), 인자 없는 launch는 강의실 판 그대로인지."""
import glob
import importlib.util
import math
from pathlib import Path

import pytest
import yaml

from eyetoarm_amr import vda_messages as vm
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

# 강의실 판과 값이 달라도 되는 노드 매개변수(지도·자리에 묶인 값)
WH_DIFF = {('/**/vda_connector', 'map_id'), ('/**/battery', 'charger_x'), ('/**/battery', 'charger_y')}


def _yaml(path: Path) -> dict:
    """YAML 파일 하나를 읽는다."""
    return yaml.safe_load(path.read_text(encoding='utf-8'))


def _wh_map_id() -> str:
    """창고 판 노드 매개변수의 연결부 map_id."""
    return _yaml(WH_NODES)['/**/vda_connector']['ros__parameters']['map_id']


def _d_layout() -> dict:
    """D 후보 layout."""
    return _yaml(D_LAYOUT)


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
    """node 표 = D 후보 접근점(PRE_*) 값이고, 이름은 D 운반 자리 vda_node_id(CELL_NUT·STORE 없음)와 같다."""
    table = load_settings(str(WH_CONNECTOR), _wh_map_id()).node_table
    approach = _d_approach()

    assert set(table) == set(_d_transport_slots()) == set(approach)
    assert 'CELL_NUT' not in table and not any(n.startswith('STORE') for n in table)
    for node_id, (x, y, theta) in approach.items():
        t = table[node_id]
        assert (t.x, t.y, t.theta) == (x, y, theta), node_id


def test_warehouse_graph_nodes_equal_d_approach_points():
    """D 후보 graph의 PRE_* node 값도 layout 접근점과 같다(후보 파일끼리 어긋나지 않음)."""
    graph = {n['node_id']: (n['x'], n['y'], n['theta']) for n in _yaml(D_GRAPH)['nodes'] if 'theta' in n}

    for a in _d_layout()['approach_points']:
        p = a['pose']
        assert graph[a['node_id']] == (p['x'], p['y'], p['theta']), a['node_id']


def test_warehouse_nodes_are_staging_poses():
    """node마다 D 후보 자리 pose에서 0.65 m 떨어진 준비 자세이고 θ는 자리 θ와 같다."""
    table = load_settings(str(WH_CONNECTOR), _wh_map_id()).node_table

    for node_id, slot in _d_transport_slots().items():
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
    """배터리 충전소 xy는 D 후보 CHARGER_1 도킹 자세와 같고, PARK·CHARGER_1 준비 자세는 충전 반경 안이다."""
    battery = _yaml(WH_NODES)['/**/battery']['ros__parameters']
    dock = _yaml(D_DOCKS)['docks']['CHARGER_1']['pose']
    table = load_settings(str(WH_CONNECTOR), _wh_map_id()).node_table

    assert [battery['charger_x'], battery['charger_y']] == dock[:2]
    for node_id in ('CHARGER_1', 'PARK'):
        t = table[node_id]
        assert math.hypot(t.x - battery['charger_x'], t.y - battery['charger_y']) < battery['charger_radius']


def test_warehouse_node_params_differ_only_in_map_bound_values():
    """창고 판 노드 매개변수는 강의실 판과 map_id·충전소 xy만 다르다(나머지 매개변수·노드는 같음)."""
    wh, cls = _yaml(WH_NODES), _yaml(CLASS_NODES)

    assert set(wh) == set(cls)
    for node in cls:
        a, b = cls[node]['ros__parameters'], wh[node]['ros__parameters']
        assert set(a) == set(b), node
        diff = {(node, k) for k in a if a[k] != b[k]}
        assert diff <= WH_DIFF, diff
    assert {(n, k) for n, k in WH_DIFF if cls[n]['ros__parameters'][k] != wh[n]['ros__parameters'][k]} == WH_DIFF


def test_warehouse_connector_differs_from_classroom_only_in_nodes():
    """창고 판 연결부 설정은 강의실 판과 node 표만 다르다(action_map·dock_ids·내려놓기·정밀 도착·구역 같음)."""
    wh, cls = _yaml(WH_CONNECTOR), _yaml(CLASS_CONNECTOR)

    assert set(wh) == set(cls)
    for key in cls:
        if key != 'nodes':
            assert wh[key] == cls[key], key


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
