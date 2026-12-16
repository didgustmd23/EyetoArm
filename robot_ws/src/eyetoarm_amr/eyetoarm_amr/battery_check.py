"""order를 받을 때 배터리로 그 order를 마칠 수 있는지 보는 검사(#809). ROS에 의존하지 않는다(단위시험 대상).

A 결정(2026-12-13): 충전 중 작업 배정의 1차 검사는 E(협업 요청 E-29)가 하고, 연결부는 E 검사가 빠지거나
틀렸을 때를 막는 이중 안전장치다.

예상 소모(%) = battery_model.EnergyModel 3항 식(A 결정 2026-12-16, 모의 배터리와 같은 매개변수)
  = 100 × (idle_power_w × 예상 초 + move_power_w × 주행 초
           + drive_energy_j_per_m × (적재 구간이면 loaded_factor) × (주행 m + 회전 바퀴 m)) ÷ (3600 × capacity_wh) × time_scale
- 주행 m: 출발 node에서 released order node마다 길 그래프 최단 길이를 더한다. 도킹 동작(pick·drop·startCharging)이
  붙은 자리는 접근점 → 자리 거리도 더하고, 다음 길은 그 자리에서 출발한다(GraphDriver가 도킹한 자리에서 출발하는 것과 같음).
- 충전소 돌아가기 몫: order 마지막 자리 → 충전소 자리 길(접근점 → 충전소 포함). order가 충전소에서 끝나면 0.
- 예상 초 = 주행 m ÷ speed_mps + 도킹 동작 수 × action_s(E 어림값 est_speed_mps·est_handling_s와 같은 방식).
  대기 항은 예상 초 전체, 주행 시간 항은 주행 초(주행 m ÷ speed_mps)에만 붙는다.
- 적재 구간: order 안에서 pick 동작 뒤부터 drop 동작 전까지. 출발 때 이미 들고 있으면(들기 노드 붙음 상태) 처음부터.
  붙음 여부를 모르면 들고 있다고 본다(소모를 적게 보지 않는 쪽).
- 회전: 길 그래프 경로가 꺾이는 각(앞 구간 진행 방향 → 다음 구간 진행 방향, 후진 edge는 로봇 앞이 반대)을 더한다.
  첫 구간 앞의 방향(출발 자세)과 도착 자리에서 order node 방향으로 맞추는 회전은 모르거나 길 밖이라 세지 않는다.
필요(%) = 예상 소모 × (1 + margin_percent / 100). 잔량 < 필요면 거절(딱 같으면 받음).

거절하지 않는 경우(기록 줄만 남김):
- 충전 order(startCharging이 있거나 충전소에서 끝남): 배터리가 모자란 로봇을 충전소로 보내지 못하면 더 나빠진다.
  모의 배터리는 0 %여도 로봇을 멈추지 않는다(A 결정 2026-12-13 「가」).
- 잔량 모름(battery_state를 아직 못 받음): 검사할 근거가 없다. 거절하면 배터리 노드가 늦게 뜬 것만으로 order가 막힌다.
- 출발 위치 모름(그래프 위치·AMCL 자세 모두 없음): 첫 구간을 빼고 센다(주행 함수도 그 order를 출발 위치 모름으로 실패시킴).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable

from eyetoarm_amr.battery_model import ENERGY_FIELDS, EnergyModel, wrap_angle
from eyetoarm_amr.route_graph import BACKUP, RouteGraph

PICK_ACTION_TYPE = 'pick'      # 이 동작 뒤부터 들고 있음
DROP_ACTION_TYPE = 'drop'      # 이 동작 뒤부터 빈 로봇
DOCK_ACTION_TYPES = ('pick', 'drop', 'startCharging')   # 자리 안까지 들어가고 시간이 드는 동작(E est_handling_s 대상)
CHARGE_ACTION_TYPE = 'startCharging'


@dataclass(frozen=True)
class BatteryCheckConfig:
    """배터리 검사 설정. 소모 매개변수는 배터리 노드 설정(battery 절)과 같아야 한다(창고 판은 시험으로 묶음)."""

    enabled: bool = False
    margin_percent: float = 50.0           # 가안(A 결정 2026-12-13 「가」): 예상 소모에 더하는 여유
    capacity_wh: float = EnergyModel.capacity_wh                    # 아래 여덟 값은 battery 절과 같은 값
    idle_power_w: float = EnergyModel.idle_power_w
    move_power_w: float = EnergyModel.move_power_w
    drive_energy_j_per_m: float = EnergyModel.drive_energy_j_per_m
    loaded_factor: float = EnergyModel.loaded_factor
    wheel_separation_m: float = EnergyModel.wheel_separation_m
    charge_c_rate: float = EnergyModel.charge_c_rate                # 예측에는 쓰지 않지만 같은 묶음으로 둔다
    time_scale: float = EnergyModel.time_scale
    speed_mps: float = 0.3                 # E est_speed_mps와 같은 어림 평균 속도
    action_s: float = 30.0                 # E est_handling_s와 같은 도킹 동작 한 번 어림 시간
    charger_node: str = 'CHARGER_1'        # 돌아갈 충전소 order node

    def __post_init__(self):
        """음수·0 속도·비유한 값을 막는다(소모 매개변수 검사는 EnergyModel)."""
        _ = self.energy                    # 만들면서 소모 매개변수를 검사
        for name in ('margin_percent', 'action_s'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value >= 0.0):
                raise ValueError(f'{name}은 0 이상 유한한 수: {value}')
        if not (math.isfinite(self.speed_mps) and self.speed_mps > 0.0):
            raise ValueError(f'speed_mps는 0보다 큰 유한한 수: {self.speed_mps}')
        if not self.charger_node:
            raise ValueError('charger_node가 비어 있음')

    @property
    def energy(self) -> EnergyModel:
        """소모 식(같은 이름의 값으로 만든다)."""
        return EnergyModel(**{name: getattr(self, name) for name in ENERGY_FIELDS})


@dataclass(frozen=True)
class RobotPlace:
    """order를 받을 때 로봇 자리: 그래프 node(도킹한 자리·지난 도착 node) 또는 AMCL xy. 둘 다 없으면 모름."""

    node: str | None = None
    xy: tuple[float, float] | None = None


@dataclass(frozen=True)
class Estimate:
    """order 하나의 예상 소모."""

    drive_m: float                 # 돌아가기 몫 포함 주행 거리
    return_m: float                # 그 가운데 충전소 돌아가기 몫
    seconds: float
    loaded_m: float                # 주행 거리 가운데 파레트를 든 구간
    turn_rad: float                # 경로가 꺾이는 각 합(rad)
    percent: float                 # 예상 소모(여유 없이)
    need: float                    # 예상 소모 × (1 + 여유)
    dock_actions: int
    start_known: bool              # 출발 위치를 알아 첫 구간을 셌는지

    def describe(self, margin_percent: float) -> str:
        """errorDescription·기록 줄에 쓰는 숫자 설명."""
        start = '' if self.start_known else ', 출발 위치 모름: 첫 구간 뺌'
        return (f'필요 {self.need:.1f} %(예상 {self.percent:.1f} % + 여유 {margin_percent:g} %, '
                f'주행 {self.drive_m:.1f} m(충전소 돌아가기 {self.return_m:.1f} m, 적재 {self.loaded_m:.1f} m 포함), '
                f'회전 {math.degrees(self.turn_rad):.0f}°, {self.seconds:.0f} s, 도킹 동작 {self.dock_actions}번{start})')


def is_charge_order(order: dict, charger_node: str) -> bool:
    """충전 order: startCharging이 붙어 있거나 released 마지막 node가 충전소."""
    nodes = released_nodes(order)
    has_charge = any(a['actionType'] == CHARGE_ACTION_TYPE for n in nodes for a in n['actions'])
    return has_charge or (bool(nodes) and nodes[-1]['nodeId'] == charger_node)


def released_nodes(order: dict) -> list[dict]:
    """실행할 node(sequenceId 순, released가 끊기면 거기까지 — OrderRunner 실행 계획과 같음)."""
    items = sorted([n for n in order['nodes']] + [e for e in order['edges']], key=lambda it: it['sequenceId'])
    nodes = []
    for item in items:
        if not item['released']:
            break
        if 'nodeId' in item:
            nodes.append(item)
    return nodes


class _Tally:
    """예측 중 쌓는 주행 거리·회전각(빈 로봇·적재 따로)과 지금 진행 방향."""

    def __init__(self, loaded: bool):
        """loaded: 출발 때 들고 있는지."""
        self.loaded = loaded
        self.empty_m = self.loaded_m = 0.0
        self.empty_rad = self.loaded_rad = 0.0
        self.facing: float | None = None       # 지난 구간에서 로봇 앞이 본 지도 방향(모르면 None)

    @property
    def drive_m(self) -> float:
        """쌓은 주행 거리 합."""
        return self.empty_m + self.loaded_m

    def segment(self, length: float, heading: float) -> None:
        """곧은 구간 하나(length m, 로봇 앞 방향 heading rad). 앞 구간과의 꺾임 각을 회전으로 더한다."""
        if length <= 0.0:
            return                         # 길이 0 구간은 방향이 없음
        turn = 0.0 if self.facing is None else abs(wrap_angle(heading - self.facing))
        if self.loaded:
            self.loaded_m += length
            self.loaded_rad += turn
        else:
            self.empty_m += length
            self.empty_rad += turn
        self.facing = heading

    def act(self, action_type: str) -> None:
        """동작 하나: pick 뒤 적재, drop 뒤 빈 로봇."""
        if action_type == PICK_ACTION_TYPE:
            self.loaded = True
        elif action_type == DROP_ACTION_TYPE:
            self.loaded = False


def estimate(order: dict, graph: RouteGraph, place: RobotPlace, cfg: BatteryCheckConfig,
             drive_to_first_node: bool = True, loaded: bool = False) -> Estimate:
    """order의 예상 소모. 길이 없거나 그래프에 없는 node면 ValueError(설명, RouteGraphError도 ValueError).

    drive_to_first_node: OrderRunner와 같은 설정. False면 첫 node를 지금 자리로 보고 첫 구간을 세지 않는다.
    loaded: 출발 때 파레트를 들고 있는지.
    """
    tally = _Tally(loaded)
    docks = 0
    at = place.node
    start_known = at is not None or place.xy is not None

    # 1) order node마다: 지금 자리 → 그 자리 접근점, 도킹 동작이 있으면 접근점 → 자리, 그다음 동작(적재 바뀜)
    for index, node in enumerate(released_nodes(order)):
        node_id = node['nodeId']
        goal = graph.destination_of(node_id)
        if goal is None:
            raise ValueError(f'node {node_id}가 길 그래프에 없음')
        docking = sum(1 for a in node['actions'] if a['actionType'] in DOCK_ACTION_TYPES)
        docks += docking

        if at != node_id:                  # 이미 그 자리에 도킹해 있으면 GraphDriver도 움직이지 않음
            if index == 0 and not drive_to_first_node:
                start_known = True         # 첫 node가 지금 자리(주행하지 않음)
            else:
                _leg(graph, at, place.xy if at is None else None, goal, tally)
            at = goal

            if docking and node_id in graph.nodes and node_id != goal:
                tally.segment(graph.distance(goal, node_id), graph.heading(goal, node_id))
                at = node_id

        for action in node['actions']:
            tally.act(action['actionType'])

    # 2) 충전소 돌아가기 몫(order가 충전소에서 끝나면 0)
    before_return = tally.drive_m
    charger_goal = graph.destination_of(cfg.charger_node)
    if charger_goal is None:
        raise ValueError(f'충전소 node {cfg.charger_node}가 길 그래프에 없음')
    if at not in (cfg.charger_node, charger_goal):
        _leg(graph, at, place.xy if at is None else None, charger_goal, tally)
        if cfg.charger_node in graph.nodes:
            tally.segment(graph.distance(charger_goal, cfg.charger_node), graph.heading(charger_goal, cfg.charger_node))
    return_m = tally.drive_m - before_return

    # 3) 시간과 소모(3항 식: 빈 구간과 적재 구간을 따로 센 뒤 더함)
    model = cfg.energy
    drive_m = tally.drive_m
    moving_s = drive_m / cfg.speed_mps
    seconds = moving_s + docks * cfg.action_s
    percent = (model.drain_percent(seconds, moving_s, tally.empty_m, tally.empty_rad, False)
               + model.drain_percent(0.0, 0.0, tally.loaded_m, tally.loaded_rad, True))
    need = percent * (1.0 + cfg.margin_percent / 100.0)
    return Estimate(drive_m, return_m, seconds, tally.loaded_m, tally.empty_rad + tally.loaded_rad, percent, need,
                    docks, start_known)


def _leg(graph: RouteGraph, at: str | None, xy: tuple[float, float] | None, goal: str, tally: _Tally) -> None:
    """지금 자리 → goal 구간들을 tally에 더한다. 그래프 node면 최단 길, AMCL xy면 통로 들어가기 + 길, 둘 다 없으면 없음(모름)."""
    if at is None and xy is None:
        return
    if at is None:
        entry = graph.aisle_entry(xy[0], xy[1], goal)
        if entry is None or entry.total_m is None:
            raise ValueError(f'AMCL ({xy[0]:.2f}, {xy[1]:.2f})에서 {goal}로 들어갈 통로 node 없음')
        node = graph.nodes[entry.node_id]
        tally.segment(entry.straight_m, math.atan2(node.y - xy[1], node.x - xy[0]))
        at = entry.node_id

    route = graph.shortest(at, goal)
    if route is None:
        raise ValueError(f'길 없음 {at} → {goal}')
    for edge in route:
        heading = graph.heading(edge.start, edge.end)
        if edge.motion == BACKUP:
            heading += math.pi             # 후진: 로봇 앞은 진행 방향의 반대
        tally.segment(graph.distance(edge.start, edge.end), heading)


class BatteryCheck:
    """OrderRunner Ports.battery_check: 거절 설명('' = 받음). 거절하지 않는 경우도 기록 줄을 남긴다."""

    def __init__(self, graph: RouteGraph, cfg: BatteryCheckConfig, place: Callable[[], RobotPlace],
                 remaining: Callable[[], float | None], info: Callable[[str], None] = lambda _t: None,
                 warn: Callable[[str], None] = lambda _t: None, drive_to_first_node: bool = True,
                 loaded: Callable[[], bool | None] = lambda: False):
        """place: 지금 로봇 자리. remaining: 잔량 %(모르면 None). drive_to_first_node: OrderRunner와 같은 설정.

        loaded: 지금 파레트를 들고 있는지(들기 노드 붙음 상태, 모르면 None → 들고 있다고 봄).
        """
        if graph.destination_of(cfg.charger_node) is None:
            raise ValueError(f'배터리 검사: 충전소 node {cfg.charger_node}가 길 그래프에 없음')
        self._graph = graph
        self._cfg = cfg
        self._place = place
        self._remaining = remaining
        self._info = info
        self._warn = warn
        self._drive_to_first_node = drive_to_first_node
        self._loaded = loaded

    def __call__(self, order: dict) -> str:
        """order 하나 검사. 끔이면 바로 ''."""
        cfg = self._cfg
        if not cfg.enabled:
            return ''
        oid = order['orderId']

        # 1) 잔량 모름: 받음(근거 없이 막지 않음)
        remaining = self._remaining()
        if remaining is None:
            self._warn(f'배터리 검사 {oid}: 잔량 모름(battery_state 못 받음), 검사 없이 받음')
            return ''

        # 2) 예상(계산할 수 없으면 받음: 길·node 문제는 주행이 그 이유로 실패시킨다)
        try:
            loaded = self._loaded()
            est = estimate(order, self._graph, self._place(), cfg, self._drive_to_first_node,
                           loaded=True if loaded is None else loaded)
        except ValueError as exc:
            self._warn(f'배터리 검사 {oid}: 예상 계산 못 함({exc}), 검사 없이 받음')
            return ''
        text = f'{est.describe(cfg.margin_percent)}, 잔량 {remaining:.1f} %'

        # 3) 충전 order는 모자라도 받음
        if remaining < est.need and is_charge_order(order, cfg.charger_node):
            self._warn(f'배터리 검사 {oid}: 충전 order라 모자라도 받음: {text}')
            return ''
        if remaining < est.need:
            return f'배터리 부족: {text}'
        self._info(f'배터리 검사 {oid}: 받음: {text}')
        return ''
