"""연결부 설정 파일(YAML) 읽기: node 좌표 표(가안)와 actionType → 동작 대응(EX-02). ROS에 의존하지 않는다."""
from __future__ import annotations

import math
import os
from dataclasses import dataclass, field

import yaml

from eyetoarm_amr.docking import DEFAULT_PLACE_DOCK_TYPE, PlacePose
from eyetoarm_amr.drop_zone import DropZone, parse_drop_zone
from eyetoarm_amr.order_runner import NavTarget

# EX-02 회신: pick = 붙이기 + 올림, drop = 내림 + 떼기, startCharging/stopCharging.
# 값은 그 동작을 맡은 서비스 이름(로봇 이름공간 기준 상대 이름). {loadId}는 VDA pick·drop 매개변수 loadId
# (3.0.0 미리 정한 동작 표의 선택 매개변수)로 채워 파레트별 들기 서비스(lift/<파레트>/pick)를 고른다(#506).
DEFAULT_ACTION_MAP = {
    'pick': 'lift/{loadId}/pick',
    'drop': 'lift/{loadId}/drop',
    'startCharging': 'battery/start_charging',
    'stopCharging': 'battery/stop_charging',
}


@dataclass(frozen=True)
class ConnectorSettings:
    """파일에서 읽은 값."""

    node_table: dict[str, NavTarget]
    action_map: dict[str, str]
    dock_ids: dict[str, str] = field(default_factory=dict)   # nodeId → Nav2 dock_id 덮어쓰기(BA-04, 없으면 nodeId 그대로)
    zone_of_node: dict[str, str] = field(default_factory=dict)   # nodeId → 교대 구역 zone_id(§6.3, 가안)
    place_docks: dict[str, PlacePose] = field(default_factory=dict)   # nodeId → 내려놓기 도킹 자리 자세(BA-08)
    place_dock_type: str = DEFAULT_PLACE_DOCK_TYPE
    precise_nodes: tuple[str, ...] = ()   # 정밀 도착 BT로 갈 node(도킹 준비 자세, B-16). BT 경로는 노드 매개변수
    aisle_edges: list[tuple[str, str]] = field(default_factory=list)   # 길 그래프 통로 edge(#582, D graph.yaml 오면 지움)
    straight_lanes: list[list[str]] = field(default_factory=list)      # 직선 줄 [회전 지점, node...](#582 r1)
    turn_allowed_nodes: list[str] = field(default_factory=list)        # 회전해도 되는 접근점(#582 r1)
    # A가 D layout에 더하는 자리·접근점·통로 node(#807, D 후보에 없는 것만. D가 넣으면 이 표에서 뺌)
    extra_layout: dict[str, list] = field(default_factory=dict)
    # 길 그래프 주행에서 접근점이 아니라 자리 안까지 들어가 서는 자리(#849 대기 자리). 없으면 빈 목록(예전 동작)
    drive_into_slots: list[str] = field(default_factory=list)
    drop_zone: DropZone | None = None   # 칸까지 들어가 내릴 때 파레트가 있어야 할 바닥 구역(없으면 검사 안 함)


@dataclass(frozen=True)
class PreciseArrival:
    """준비 자세 정밀 도착(A 협업 요청 B-16 B 회신): 고른 node로 가는 navigate_to_pose에만 behavior_tree를 넣는다.

    behavior_tree가 빈 값이면 꺼짐이다. 이때 모든 목표의 behavior_tree는 빈 값(= Nav2 기본 BT)이라 지금 동작 그대로다.
    """

    nodes: frozenset[str] = frozenset()
    behavior_tree: str = ''

    @property
    def enabled(self) -> bool:
        """정밀 BT를 실제로 넣는지."""
        return bool(self.behavior_tree) and bool(self.nodes)

    def behavior_tree_for(self, node_id: str) -> str:
        """이 node로 가는 navigate_to_pose 목표의 behavior_tree 값(정밀 대상이 아니면 '' = 기본 BT)."""
        return self.behavior_tree if self.enabled and node_id in self.nodes else ''


def make_precise_arrival(nodes: tuple[str, ...], behavior_tree: str) -> PreciseArrival:
    """설정 파일의 node 목록과 노드 매개변수의 BT 경로 → PreciseArrival. 틀리면 ValueError(조용히 기본 BT로 가지 않음).

    BT 경로가 빈 값이면 꺼짐(node 목록은 무시). 경로를 주면 절대 경로이고 파일이 있어야 하며(Nav2 bt_navigator는
    상대 경로를 자기 작업 폴더 기준으로 읽음, B 회신은 절대 경로), node 목록이 비면 안 된다(켰는데 아무 node에도 안 씀).
    """
    if not isinstance(behavior_tree, str):
        raise ValueError(f'precise_arrival_bt는 문자열: {behavior_tree!r}')
    if not behavior_tree:
        return PreciseArrival(frozenset(nodes), '')
    if not os.path.isabs(behavior_tree):
        raise ValueError(f'precise_arrival_bt는 절대 경로여야 함: {behavior_tree!r}')
    if not os.path.isfile(behavior_tree):
        raise ValueError(f'precise_arrival_bt 파일이 없음: {behavior_tree}')
    if not nodes:
        raise ValueError('precise_arrival_bt를 줬는데 설정 파일 precise_arrival.nodes가 비었음')
    return PreciseArrival(frozenset(nodes), behavior_tree)


def parse_settings(data: dict | None, default_map_id: str) -> ConnectorSettings:
    """YAML 내용 → 설정. 형이 틀리면 ValueError(조용히 넘어가지 않음)."""
    data = data or {}

    # 1) node 좌표 표
    table = {}
    nodes = data.get('nodes', {}) or {}
    if not isinstance(nodes, dict):
        raise ValueError('nodes는 nodeId → {x, y, theta, mapId} 사전')
    for node_id, pos in nodes.items():
        if not isinstance(pos, dict) or 'x' not in pos or 'y' not in pos:
            raise ValueError(f'node {node_id}: x·y 필요')
        values = [float(pos['x']), float(pos['y']), float(pos.get('theta', 0.0))]
        if not all(math.isfinite(v) for v in values):
            raise ValueError(f'node {node_id}: 유한한 수가 아님')
        table[str(node_id)] = NavTarget(*values, str(pos.get('mapId', default_map_id)))

    # 2) actionType → 서비스
    action_map = dict(DEFAULT_ACTION_MAP)
    extra = data.get('action_map', {}) or {}
    if not isinstance(extra, dict) or not all(isinstance(k, str) and isinstance(v, str) for k, v in extra.items()):
        raise ValueError('action_map은 actionType → 서비스 이름(문자열) 사전')
    action_map.update(extra)

    # 3) nodeId → dock_id 덮어쓰기(dock_mode nav2에서 씀, 값 확인은 docking.DockConfig)
    dock_ids = data.get('dock_ids', {}) or {}
    if not isinstance(dock_ids, dict) or not all(isinstance(k, str) and isinstance(v, str) for k, v in dock_ids.items()):
        raise ValueError('dock_ids는 nodeId → dock_id(문자열) 사전')

    # 4) 교대 구역 표: zone_id → [nodeId, ...]
    zone_of_node = parse_zone_table(data.get('zone_lock', {}) or {})

    # 5) 내려놓기 도킹 자리 표(BA-08)
    place_docks, place_dock_type = parse_place_dock(data.get('place_dock', {}) or {})

    # 6) 정밀 도착 node 목록(B-16). node 좌표 표에 있어야 함(E order는 nodePosition을 주지 않음)
    precise_nodes = parse_precise_nodes(data.get('precise_arrival', {}) or {}, table)

    # 7) 길 그래프 통로 edge(#582)
    route = data.get('route_graph', {}) or {}
    aisle_edges = parse_aisle_edges(route)
    straight_lanes = _names_lists(route.get('straight_lanes', []), 'route_graph.straight_lanes', min_len=2)
    turn_allowed = _names_lists([route.get('turn_allowed_nodes', []) or []], 'route_graph.turn_allowed_nodes',
                                min_len=0)[0]
    extra_layout = parse_extra_layout(route.get('extra_layout'))
    drive_into = _names_lists([route.get('drive_into_slots', []) or []], 'route_graph.drive_into_slots',
                              min_len=0)[0]

    # 8) 내려놓을 바닥 구역(칸까지 들어가 내릴 때 검사, 없으면 검사 안 함)
    drop_zone = parse_drop_zone(data.get('drop_zone'))

    return ConnectorSettings(table, action_map, dock_ids=dict(dock_ids), zone_of_node=zone_of_node,
                             place_docks=place_docks, place_dock_type=place_dock_type, precise_nodes=precise_nodes,
                             aisle_edges=aisle_edges, straight_lanes=straight_lanes, turn_allowed_nodes=turn_allowed,
                             extra_layout=extra_layout, drop_zone=drop_zone, drive_into_slots=drive_into)


def parse_precise_nodes(section: dict, node_table: dict[str, NavTarget]) -> tuple[str, ...]:
    """`precise_arrival: {nodes: [nodeId, ...]}` → nodeId 목록. 비었거나 겹치거나 node 표에 없으면 ValueError."""
    if not isinstance(section, dict):
        raise ValueError('precise_arrival은 사전')
    unknown = set(section) - {'nodes'}
    if unknown:
        raise ValueError(f'precise_arrival에 모르는 키 {sorted(unknown)} (BT 경로는 노드 매개변수 precise_arrival_bt)')
    nodes = section.get('nodes', []) or []
    if not isinstance(nodes, list):
        raise ValueError('precise_arrival.nodes는 nodeId 목록')

    out: list[str] = []
    for node_id in nodes:
        if not isinstance(node_id, str) or not node_id:
            raise ValueError(f'precise_arrival.nodes nodeId가 비었거나 문자열이 아님: {node_id!r}')
        if node_id in out:
            raise ValueError(f'precise_arrival.nodes에 {node_id}가 두 번 있음')
        if node_id not in node_table:
            raise ValueError(f'precise_arrival.nodes {node_id}가 nodes 좌표 표에 없음')
        out.append(node_id)
    return tuple(out)


def _names_lists(value, what: str, min_len: int) -> list[list[str]]:
    """이름 목록의 목록. 이름이 비었거나 길이가 모자라면 ValueError."""
    if not isinstance(value, list):
        raise ValueError(f'{what}는 목록')
    out = []
    for names in value:
        if (not isinstance(names, list) or len(names) < min_len
                or not all(isinstance(v, str) and v and v == v.strip() for v in names)):
            raise ValueError(f'{what} 항목이 잘못됨: {names!r}')
        out.append(list(names))
    return out


def parse_aisle_edges(section: dict) -> list[tuple[str, str]]:
    """`route_graph: {aisle_edges: [[a, b], ...]}` → [(a, b), ...]. 이름이 비거나 모양이 틀리면 ValueError."""
    if not isinstance(section, dict):
        raise ValueError('route_graph는 사전')
    edges = section.get('aisle_edges', []) or []
    if not isinstance(edges, list):
        raise ValueError('route_graph.aisle_edges는 [a, b] 목록')

    out = []
    for pair in edges:
        if (not isinstance(pair, list) or len(pair) != 2
                or not all(isinstance(v, str) and v and v == v.strip() for v in pair) or pair[0] == pair[1]):
            raise ValueError(f'route_graph.aisle_edges 항목이 잘못됨: {pair!r}')
        out.append((pair[0], pair[1]))
    return out


EXTRA_LAYOUT_KEYS = ('slots', 'approach_points', 'aisle_nodes')


def parse_extra_layout(section) -> dict[str, list]:
    """`route_graph.extra_layout: {slots: [...], approach_points: [...], aisle_nodes: [...]}` → 같은 모양의 사전(#807).

    항목 모양은 D layout.yaml의 같은 이름 목록과 같고, 값 확인(좌표·이름 중복)은 그래프를 만들 때 한다.
    없으면 빈 사전. 모르는 키나 목록이 아닌 값이면 ValueError.
    """
    if section is None:
        return {}
    if not isinstance(section, dict):
        raise ValueError('route_graph.extra_layout은 사전')

    unknown = set(section) - set(EXTRA_LAYOUT_KEYS)
    if unknown:
        raise ValueError(f'route_graph.extra_layout에 모르는 키 {sorted(unknown)} (쓸 수 있는 키 {list(EXTRA_LAYOUT_KEYS)})')

    out: dict[str, list] = {}
    for key in EXTRA_LAYOUT_KEYS:
        rows = section.get(key) or []
        if not isinstance(rows, list) or not all(isinstance(r, dict) for r in rows):
            raise ValueError(f'route_graph.extra_layout.{key}는 사전 목록')
        if rows:
            out[key] = [dict(r) for r in rows]
    return out


def parse_place_dock(section: dict) -> tuple[dict[str, PlacePose], str]:
    """`place_dock: {dock_type: 이름, poses: {nodeId: {x, y, theta, frame}}}` → (nodeId → 자세, dock_type).

    x·y·theta는 반드시 있어야 하고(자리 자세를 짐작하지 않음) frame 기본은 map. 형이 틀리면 ValueError.
    """
    if not isinstance(section, dict):
        raise ValueError('place_dock은 사전')
    dock_type = section.get('dock_type', DEFAULT_PLACE_DOCK_TYPE)
    if not isinstance(dock_type, str) or not dock_type or dock_type != dock_type.strip():
        raise ValueError(f'place_dock.dock_type이 잘못됨: {dock_type!r}')
    poses = section.get('poses', {}) or {}
    if not isinstance(poses, dict):
        raise ValueError('place_dock.poses는 nodeId → {x, y, theta, frame} 사전')

    out: dict[str, PlacePose] = {}
    for node_id, pos in poses.items():
        if not isinstance(node_id, str) or not node_id:
            raise ValueError(f'place_dock.poses nodeId가 잘못됨: {node_id!r}')
        if not isinstance(pos, dict) or not all(k in pos for k in ('x', 'y', 'theta')):
            raise ValueError(f'place_dock.poses {node_id}: x·y·theta 필요')
        values = [pos[k] for k in ('x', 'y', 'theta')]
        if not all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in values):
            raise ValueError(f'place_dock.poses {node_id}: x·y·theta는 수')
        out[node_id] = PlacePose(*(float(v) for v in values), frame=pos.get('frame', 'map'))
    return out, dock_type


def parse_zone_table(section: dict) -> dict[str, str]:
    """`zone_lock: {zones: {zone_id: [nodeId, ...]}}` → nodeId → zone_id.

    교대 구역 하나에 node 여럿(구역 node 목록)과 자리마다 구역 하나(12/2 안건 23)를 같은 형식으로 담는다.
    node 하나가 두 구역에 들거나 이름이 비면 ValueError.
    """
    if not isinstance(section, dict):
        raise ValueError('zone_lock은 사전')
    zones = section.get('zones', {}) or {}
    if not isinstance(zones, dict):
        raise ValueError('zone_lock.zones는 zone_id → nodeId 목록 사전')

    zone_of_node: dict[str, str] = {}
    for zone_id, nodes in zones.items():
        if not isinstance(zone_id, str) or not zone_id:
            raise ValueError(f'zone_id가 비었거나 문자열이 아님: {zone_id!r}')
        if not isinstance(nodes, list) or not nodes:
            raise ValueError(f'구역 {zone_id}: nodeId 목록이 필요')
        for node_id in nodes:
            if not isinstance(node_id, str) or not node_id:
                raise ValueError(f'구역 {zone_id}: nodeId가 비었거나 문자열이 아님: {node_id!r}')
            if node_id in zone_of_node:
                raise ValueError(f'node {node_id}가 두 구역({zone_of_node[node_id]}, {zone_id})에 있음')
            zone_of_node[node_id] = zone_id
    return zone_of_node


def load_settings(path: str, default_map_id: str) -> ConnectorSettings:
    """파일 경로에서 읽는다. 빈 경로면 기본값(node 표 없음)."""
    if not path:
        return parse_settings({}, default_map_id)
    with open(path, encoding='utf-8') as f:
        return parse_settings(yaml.safe_load(f), default_map_id)
