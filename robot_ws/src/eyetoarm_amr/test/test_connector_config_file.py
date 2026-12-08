"""패키지 설정 파일 config/vda_connector.yaml 시험: 도킹 자리·대기소 node 좌표가 준비 자세인지(A 결정 2026-12-03 「가」, #562·#564),
E 임시 보관 자리 STORE_1·STORE_2가 E 설정과 같고 그 자리로 가는 order가 거부되지 않는지(A 결정 2026-12-08, #611)."""
import math
from pathlib import Path

import yaml

from eyetoarm_amr import vda_messages as vm
from eyetoarm_amr.order_runner import OrderRunner, Outcome, Ports
from eyetoarm_amr.settings import load_settings

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'vda_connector.yaml'
# E 중앙 에이전트 자리 설정(temporary_slots에 STORE_1·STORE_2 임시 xy)
E_SLOTS = Path(__file__).resolve().parents[2] / 'central_agent' / 'config' / 'slots.yaml'

# D config/logistics/layout.yaml v0 approach_points(준비 자세, 셀 x 0.16 — BD-05·#588). CHARGER_1 θ는 BA-07(앞으로 들어가기) +π/2
PRE = {
    'CELL_1': (0.16, -1.15, 1.5708),
    'CELL_2': (0.16, 1.15, -1.5708),
    'SHIP_1': (-7.425, 1.45, -1.5708),
    'SHIP_2': (-7.425, 0.30, -1.5708),
    'CHARGER_1': (-7.425, 4.85, 1.5708),
    'PARK': (-7.425, 4.85, 1.5708),          # PRE_PARK = PRE_CHARGER_1, 도킹 없이 대기(#564)
}
# 같은 파일의 자리 pose(도킹 목표 = 파레트·충전소 가운데). node 표에 이 값이 들어가면 일반 주행이 자리 안까지 들어감
SLOT_POSE = {
    'CELL_1': (0.16, -0.50),
    'CELL_2': (0.16, 0.50),
    'SHIP_1': (-7.425, 0.80),
    'SHIP_2': (-7.425, -0.35),
    'CHARGER_1': (-7.425, 5.50),
    'PARK': (-7.425, 5.50),                  # 충전소와 같은 자리(D BD-03)
}
# E 임시 보관 자리(#611). D layout에 없어 준비 자세가 아니라 E xy 그대로, θ는 출하 줄과 같은 −π/2 임시값
STORE = ('STORE_1', 'STORE_2')
STORE_THETA = -1.5708


def test_dock_nodes_are_staging_poses_not_slot_poses():
    """여섯 node(도킹 자리 다섯 + 대기소)가 준비 자세 값이고, 자리 pose에서 0.65 m 떨어져 있다(자리 pose 자체가 아님).
    표에 그 밖의 node는 E 임시 보관 자리 둘뿐이다."""
    table = load_settings(str(CONFIG), 'map').node_table

    assert set(table) == set(PRE) | set(STORE)
    for node_id, (x, y, theta) in PRE.items():
        target = table[node_id]
        assert (target.x, target.y, target.theta) == (x, y, theta), node_id
        sx, sy = SLOT_POSE[node_id]
        assert math.isclose(math.hypot(target.x - sx, target.y - sy), 0.65, abs_tol=1e-9), node_id


def test_park_is_charger_staging_pose():
    """PARK는 CHARGER_1과 같은 좌표(충전소 앞 준비 자세)이고 충전 반경 0.8 m 안에 있다."""
    table = load_settings(str(CONFIG), 'map').node_table
    park, charger = table['PARK'], table['CHARGER_1']

    assert (park.x, park.y, park.theta) == (charger.x, charger.y, charger.theta)
    assert math.hypot(park.x - (-7.425), park.y - 5.50) < 0.8


def test_place_dock_poses_are_cell_slot_poses():
    """내려놓기 도킹 표(BA-08)는 셀 두 자리뿐이고 값은 D layout.yaml v0 자리 자세(map), 종류는 place_dock."""
    s = load_settings(str(CONFIG), 'map')

    assert s.place_dock_type == 'place_dock'
    assert set(s.place_docks) == {'CELL_1', 'CELL_2'}
    for node_id, theta in (('CELL_1', 1.5708), ('CELL_2', -1.5708)):
        pose = s.place_docks[node_id]
        assert (pose.x, pose.y, pose.theta, pose.frame) == (*SLOT_POSE[node_id], theta, 'map'), node_id


def _e_temporary_slots() -> dict:
    """E slots.yaml temporary_slots를 slot_id → 항목으로 읽는다."""
    data = yaml.safe_load(E_SLOTS.read_text(encoding='utf-8'))
    return {s['slot_id']: s for s in data['temporary_slots']}


def test_store_nodes_match_e_temporary_slots():
    """STORE_1·STORE_2 node는 E 임시 자리와 이름(vda_node_id)·xy가 같고 θ는 임시값 −π/2다."""
    table = load_settings(str(CONFIG), 'map').node_table
    slots = _e_temporary_slots()

    assert set(slots) == set(STORE)
    for node_id in STORE:
        slot, target = slots[node_id], table[node_id]
        assert slot['kind'] == 'STORE' and slot['vda_node_id'] == node_id
        assert (target.x, target.y) == tuple(slot['xy']), node_id
        assert target.theta == STORE_THETA and target.map_id == 'map', node_id


def test_store_nodes_not_in_precise_zone_or_place_dock():
    """보관 자리는 정밀 도착·교대 구역·내려놓기 도킹 대상이 아니다(근거 문서·도킹 자리 없음)."""
    s = load_settings(str(CONFIG), 'map')

    for node_id in STORE:
        assert node_id not in s.precise_nodes
        assert node_id not in s.zone_of_node
        assert node_id not in s.place_docks
        assert node_id not in s.dock_ids


def _e_style_order(order_id: str, nodes: list[tuple[str, str | None, str]]) -> dict:
    """E처럼 nodePosition 없는 order. nodes = [(nodeId, actionType 또는 None, loadId)]."""
    msg_nodes, edges = [], []
    for i, (node_id, action, load_id) in enumerate(nodes):
        actions = [] if action is None else [{
            'actionId': f'{order_id}/{i}', 'actionType': action, 'blockingType': 'HARD',
            'actionParameters': [{'key': 'loadId', 'value': load_id}]}]
        msg_nodes.append({'nodeId': node_id, 'sequenceId': 2 * i, 'released': True, 'actions': actions})
        if i:
            edges.append({'edgeId': f'e{i}', 'sequenceId': 2 * i - 1, 'released': True, 'actions': []})
    return {'headerId': 1, 'timestamp': '2026-12-08T00:00:00.000Z', 'version': '3.0.0',
            'manufacturer': 'eyetoarm', 'serialNumber': 'amr_1', 'orderId': order_id, 'orderUpdateId': 0,
            'nodes': msg_nodes, 'edges': edges}


def test_orders_to_store_nodes_accepted_and_driven_to_table_pose():
    """보관 자리에서 집어 셀에 놓는 order와 보관 자리로 가는 order를 받고, 설정 표 좌표로 주행한다.
    표에 없는 자리(STAGE_1)는 지금처럼 NO_ROUTE_TO_TARGET으로 거부한다."""
    s = load_settings(str(CONFIG), 'map')
    calls = []

    def navigate(node_id, target):
        """주행 기록(가짜)."""
        calls.append(('nav', node_id, target))
        return Outcome(True, 'nav')

    def run_action(service, action_type, params):
        """동작 기록(가짜)."""
        calls.append(('act', service, params))
        return Outcome(True, action_type)

    runner = OrderRunner(Ports(navigate, run_action), s.action_map, s.node_table)

    fill = _e_style_order('fill', [('STORE_1', 'pick', 'pallet_p3'), ('CELL_1', 'drop', 'pallet_p3')])
    assert runner.receive(fill), runner.snapshot()['errors']
    assert runner.run() == 'SUCCEEDED'
    assert [(c[0], c[1]) for c in calls] == [('nav', 'STORE_1'), ('act', 'lift/pallet_p3/pick'),
                                             ('nav', 'CELL_1'), ('act', 'lift/pallet_p3/drop')]
    assert calls[0][2] == s.node_table['STORE_1']

    calls.clear()
    back = _e_style_order('back', [('CELL_2', 'pick', 'pallet_p2'), ('STORE_2', 'drop', 'pallet_p2')])
    assert runner.receive(back), runner.snapshot()['errors']
    assert runner.run() == 'SUCCEEDED'
    assert [c[1] for c in calls if c[0] == 'nav'] == ['CELL_2', 'STORE_2']
    assert calls[2][2] == s.node_table['STORE_2']

    unknown = _e_style_order('stage', [('STAGE_1', None, '')])
    assert not runner.receive(unknown)
    assert runner.snapshot()['errors'][-1]['errorType'] == vm.NO_ROUTE_TO_TARGET
