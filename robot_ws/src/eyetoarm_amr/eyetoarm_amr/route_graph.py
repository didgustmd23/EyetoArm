"""길 그래프: node·edge 표, 최단 길 찾기, edge를 Nav2 동작 단계로 바꾸기. ROS에 의존하지 않는다.

A 로봇 실행 상세설계 §6.2 「길 그래프 따라 달리기」(A 결정 2026-12-04, A 작업 기록 #582).
- 그래프 출처(임시): D `config/logistics/layout.yaml` v0의 `slots`·`approach_points`·`aisle_nodes`와, layout 109~110행
  주석에만 있던 통로 연결을 옮긴 A 설정 표(`vda_connector.yaml` `route_graph.aisle_edges`). D `graph.yaml`이 오면
  `graph_from_layout`만 바꾸면 된다(나머지는 RouteGraph만 본다).
- edge 동작:
  | edge | 동작 |
  |---|---|
  | 직선 줄의 자리·접근점 → 그 줄의 회전 지점(pick·drop 뒤) | 직선 후진 `backup` 한 번(그 node ~ 회전 지점 거리) |
  | 회전 지점 → 줄의 첫 접근점 | 제자리 회전 `spin`(AMCL 방향 기준 상대 각) → 직선 전진 `drive_on_heading` |
  | 줄의 접근점 → 더 안쪽 접근점(예: PRE_SHIP_1 → PRE_SHIP_2) | 직선 전진 `drive_on_heading`(회전 없음) |
  | 줄 밖 자리 → 접근점(충전소) | 직선 후진 `backup`(자리 → 접근점은 뒤로 직진, §6.2) |
  | 그 밖(통로 node 사이, 회전 허용 접근점) | `navigate_to_pose`(목표 방향 = 다음 edge 방향, 마지막이면 order node 방향) |
  접근점 → 자리(도킹)는 그래프로 달리지 않는다(지금처럼 action의 도킹이 한다).
  안까지 들어가 서는 자리(설정 `drive_into_slots`, 대기 자리 PARK_A·PARK_B, #849): 도킹 없이 길 찾기 도착이 그 자리이고,
  접근점 → 자리는 제자리 회전 `spin`(방향 맞추기) → 직선 전진 `drive_on_heading`, 나올 때는 줄 밖 자리처럼 자리 → 접근점
  직선 후진이다(D 후보 graph: 들어갈 때 앞으로, 나올 때 reverse).
  칸까지 들어가 내려놓는 자리(설정 직선 줄에서 접근점 바로 다음 자리, 출하 칸): 길 찾기 도착은 그대로 접근점이고,
  `drop` 차례에 연결부가 접근점 → 자리 직선 전진, 내린 뒤 자리 → 접근점 직선 후진을 부른다(`drive_in_slots`).
  펼친 단계 가운데 마지막 `navigate_to_pose`에는 `arrival` 표시를 한다(#608, 연결부가 정밀 도착 BT 대상인지 고름).
- 직선 줄: 회전 지점에서 시작해 한 직선 위에 놓인 node 사슬. 셀 줄([TP_CELL_n, PRE_CELL_n, CELL_n])은 layout에서 만들고,
  출하 줄([TP_SHIP, PRE_SHIP_1, SHIP_1, PRE_SHIP_2, SHIP_2])처럼 그 밖의 줄은 A 설정(`route_graph.straight_lanes`)으로 준다.
  줄 edge(`straight`)는 실패해도 다시 시도하지 않는다(셀은 파레트가 벨트 옆 약 0.02 m).
- 회전은 회전 지점·통로 node와 설정 `turn_allowed_nodes`(빈 로봇만 오는 충전소·대기소 접근점, layout 110행)에서만
  한다(D §6.1). 그 밖의 node에서 떠나는 단계는 지금 방향으로 전진하거나(앞) 뒤로 후진만 한다(`departure`, #582 r1 결함 1).
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field, replace

# node 종류
SLOT = 'slot'            # 파레트·충전 자리(layout slots)
APPROACH = 'approach'    # 접근점(도킹 준비 자세)
TURN = 'turn'            # 회전 지점(TP_*)
AISLE = 'aisle'          # 통로 node(AISLE_*)
TURN_KINDS = (TURN, AISLE)    # 제자리 회전을 해도 되는 node(D §6.1 「회전은 통로 node에서만」)

# edge 동작
NAVIGATE = 'navigate'        # navigate_to_pose
BACKUP = 'backup'            # 직선 후진
SPIN_DRIVE = 'spin_drive'    # 제자리 회전 → 직선 전진
DRIVE = 'drive'              # 직선 전진(회전 없음, 줄 안쪽으로 이어 감)
LANE_TOLERANCE_M = 0.05      # 직선 줄 node가 한 직선에서 벗어나도 되는 거리
# 위치 모를 때 가장 바깥 node(자리) 너머로도 「직선 줄 위」로 보는 거리(#733).
# 근거: 도킹한 로봇은 자리 node보다 몇 mm 더 들어가 설 수 있다(Gazebo #729 T4: CELL_1 node 너머 8 mm). 그때 줄 밖으로 보면
# 가까운 통로 node로 navigate해 파레트를 든 채 줄 안에서 돈다. 0.30 m는 파레트 윗판 깊이 0.48 m(layout pallet.deck_size_m)
# 보다 작아 자리 너머 파레트 몸체 안쪽까지만 덮고, 창고 판에서 마주 보는 셀 자리(CELL_1 y −0.5 ↔ CELL_2 y 0.5, 1.0 m)의
# 절반 0.50 m보다 작아 두 줄의 연장이 겹치지 않는다.
LANE_BEYOND_SLOT_M = 0.30
# 줄 옆 한도 안이면서 자리 너머 LANE_BEYOND_SLOT_M보다 멀고 이 거리 이하인 곳은 「줄 끝 너머」로 보고 움직이지 않는다(#733).
# 셀·출하 자리 안쪽(파레트 밑·벽 쪽)이라 navigate로 돌면 안 되고, 곧게 후진 거리도 믿을 수 없는 곳이다. 1.0 m는 파레트 윗판 깊이
# 0.48 m의 두 배 남짓으로, 로봇이 도킹으로 밀려 들어갈 수 있는 깊이보다 넉넉하다. 그보다 먼 곳은 줄과 상관없는 곳으로 본다.
LANE_END_REFUSE_M = 1.0
# #740: 들어갈 통로 node를 고를 때 「곧은 거리 + 그래프 거리」 합을 같은 값으로 보는 차(m). 좌표 반올림 차만 덮음
ROUTE_TIE_M = 1e-6

CELL_KIND = 'CELL'           # layout slots[].kind: 셀 자리(직선 줄)


class RouteGraphError(ValueError):
    """그래프 표가 틀림(이름 중복·없는 node를 잇는 edge 등)."""


@dataclass(frozen=True)
class GraphNode:
    """그래프 node(지도 좌표 m·rad). theta는 자리·접근점의 자세 방향(회전 지점·통로는 0)."""

    node_id: str
    x: float
    y: float
    kind: str
    theta: float = 0.0
    slot_id: str = ''         # 접근점이면 그 자리, 자리면 자기 자신


@dataclass(frozen=True)
class GraphEdge:
    """방향이 있는 edge. straight: 셀 줄 직선 구간(다시 시도 안 함). zones: 교대 구역(지금은 쓰지 않음, node 기준 잠금)."""

    start: str
    end: str
    motion: str
    straight: bool = False
    zones: tuple[str, ...] = ()


@dataclass(frozen=True)
class Step:
    """실제로 부를 동작 하나.

    navigate: (x, y, theta) 로 가기. backup·drive: distance(m, 늘 양수). spin: heading = 맞출 지도 방향(rad, 상대 각은
    실행 때 AMCL 방향으로 셈).
    """

    kind: str                  # 'navigate' | 'backup' | 'spin' | 'drive'
    edge: GraphEdge
    departure: float | None = None   # 회전 금지 node에서 떠날 때 로봇이 봐야 하는 지도 방향(앞으로 가는 방향), 아니면 None
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0
    distance: float = 0.0
    heading: float = 0.0
    arrival: bool = False      # order node로 가는 길의 마지막 navigate(정밀 도착 BT 후보, #608). 그 밖은 False


@dataclass(frozen=True)
class AisleEntry:
    """위치를 모를 때 들어갈 통로 node와 고른 까닭(#740).

    straight_m: 지금 자리 → node 곧은 거리. route_m: node → 목적지 그래프 최단 거리(목적지 기준이 아니면 None).
    candidates: 견준 후보 (node, 곧은 거리, 그래프 거리 또는 None), 로그용.
    """

    node_id: str
    straight_m: float
    route_m: float | None = None
    candidates: tuple[tuple[str, float, float | None], ...] = ()

    @property
    def total_m(self) -> float | None:
        """두 거리 합(목적지 기준이 아니면 None)."""
        return None if self.route_m is None else self.straight_m + self.route_m


@dataclass
class RouteGraph:
    """node·edge 표와 길 찾기."""

    nodes: dict[str, GraphNode] = field(default_factory=dict)
    edges: dict[str, list[GraphEdge]] = field(default_factory=dict)     # 시작 node → 나가는 edge
    approach_of_slot: dict[str, str] = field(default_factory=dict)      # 자리(VDA nodeId) → 접근점 node
    lanes: list[list[str]] = field(default_factory=list)                # 직선 줄: [회전 지점, 바깥쪽으로 node...]
    turn_allowed: set[str] = field(default_factory=set)                 # 회전해도 되는 node(회전 지점·통로 + 설정)
    # 칸까지 들어가 내려놓는 자리 → 그 앞 접근점(설정 직선 줄에서 접근점 바로 다음 자리). 셀 줄은 넣지 않음(도킹)
    drive_in_slots: dict[str, str] = field(default_factory=dict)
    # 주행 도착이 접근점이 아니라 자리 안인 자리(도킹 없음, #849 대기 자리). 접근점 → 자리 회전·전진 edge가 있음
    drive_into: set[str] = field(default_factory=set)

    # ── 만들기 ───────────────────────────────────────────────────────
    def add_node(self, node: GraphNode) -> None:
        """node 하나. 이름이 겹치면 RouteGraphError."""
        if node.node_id in self.nodes:
            raise RouteGraphError(f'node 이름 중복: {node.node_id}')
        if not all(math.isfinite(v) for v in (node.x, node.y, node.theta)):
            raise RouteGraphError(f'node {node.node_id}: 유한한 수가 아님')
        self.nodes[node.node_id] = node

    def add_edge(self, edge: GraphEdge) -> None:
        """edge 하나. 없는 node를 이으면 RouteGraphError."""
        for name in (edge.start, edge.end):
            if name not in self.nodes:
                raise RouteGraphError(f'edge {edge.start}→{edge.end}: 없는 node {name}')
        self.edges.setdefault(edge.start, []).append(edge)

    # ── 조회 ─────────────────────────────────────────────────────────
    def distance(self, a: str, b: str) -> float:
        """두 node 사이 곧은 거리(m)."""
        na, nb = self.nodes[a], self.nodes[b]
        return math.hypot(nb.x - na.x, nb.y - na.y)

    def heading(self, a: str, b: str) -> float:
        """a에서 b를 보는 지도 방향(rad)."""
        na, nb = self.nodes[a], self.nodes[b]
        return math.atan2(nb.y - na.y, nb.x - na.x)

    def destination_of(self, order_node_id: str) -> str | None:
        """order node(VDA nodeId) → 그래프에서 달려 갈 node(자리면 그 접근점, 그래프 node면 그대로). 모르면 None.

        안까지 들어가 서는 자리(drive_into, #849)는 그 자리 자체다.
        """
        if order_node_id in self.drive_into:
            return order_node_id
        if order_node_id in self.approach_of_slot:
            return self.approach_of_slot[order_node_id]
        node = self.nodes.get(order_node_id)
        if node is None or node.kind == SLOT:
            return None
        return order_node_id

    def nearest_aisle_node(self, x: float, y: float, goal: str | None = None) -> str | None:
        """위치를 모를 때 들어갈 통로 node 이름(aisle_entry 참고). 없으면 None."""
        entry = self.aisle_entry(x, y, goal)
        return entry.node_id if entry else None

    def aisle_entry(self, x: float, y: float, goal: str | None = None) -> AisleEntry | None:
        """위치를 모를 때 들어갈 node: 통로 node(AISLE_*) 가운데 하나. 통로 node가 없으면 None.

        회전 지점(TP_*)은 후보에서 뺀다(A 결정 2026-12-11). 회전 지점은 직선 줄 입구라, 어디서 오는지 모르는 navigate가
        줄 쪽(벨트·자리 옆)으로 들어가 닿게 하지 않는다. 로봇이 회전 지점 바로 옆이어도 통로 node까지 갔다가 돌아온다.

        goal(#740)을 주면 「지금 자리 → node 곧은 거리 + node → goal 그래프 최단 거리」가 가장 작은 node를 고른다.
        합이 같으면(ROUTE_TIE_M 안) 곧은 거리가 짧은 쪽, 그것도 같으면 이름 순. goal이 없거나 어느 후보에서도 goal로
        가는 길이 없으면 예전처럼 곧은 거리로 가장 가까운 node.
        """
        # 1) 후보: 통로 node와 곧은 거리
        near = sorted((math.hypot(n.x - x, n.y - y), n.node_id) for n in self.nodes.values() if n.kind == AISLE)
        if not near:
            return None

        # 2) 목적지 기준이 아니면 곧은 거리만
        routes = {name: self.route_length(name, goal) for _d, name in near} if goal is not None else {}
        candidates = tuple((name, d, routes.get(name)) for d, name in near)
        reachable = [(d + routes[name], d, name) for d, name in near if routes.get(name) is not None]
        if not reachable:
            d, name = near[0]
            return AisleEntry(name, d, None, candidates)

        # 3) 두 거리 합이 가장 작은 것. 같은 값이면 곧은 거리(지금 규칙), 그다음 이름
        best_total = min(total for total, _d, _name in reachable)
        tied = [(d, name) for total, d, name in reachable if total <= best_total + ROUTE_TIE_M]
        d, name = min(tied)
        return AisleEntry(name, d, routes[name], candidates)

    def on_lane(self, x: float, y: float, tolerance_m: float, beyond_slot_m: float = LANE_BEYOND_SLOT_M) -> str:
        """(x, y)가 직선 줄(가장 바깥 node ~ 회전 지점 선분에서 tolerance_m 안) 위면 그 바깥 node 이름, 아니면 ''.

        회전 지점 둘레는 줄 밖으로 본다(거기서는 돌 수 있음). 둘레 반지름 = tolerance_m와 회전 지점 ~ 줄 첫 node 거리의
        절반 가운데 작은 값(출하 줄은 TP_SHIP ~ PRE_SHIP_1이 0.20 m라 0.10 m, 접근점을 회전 지점으로 잘못 보지 않게).
        가장 바깥 node(자리) 쪽 끝은 그 node 너머 beyond_slot_m까지 줄 위로 본다(#733, 도킹해 자리 node보다 더 들어간 로봇).
        """
        for lane in self.lanes:
            slot, turn = lane[-1], lane[0]
            near_turn = min(tolerance_m, self.distance(turn, lane[1]) / 2)
            a, b = self.nodes[slot], self.nodes[turn]
            dx, dy = b.x - a.x, b.y - a.y
            length = math.hypot(dx, dy)
            t = ((x - a.x) * dx + (y - a.y) * dy) / (length * length)

            # 자리 쪽은 자리 node 너머 beyond_slot_m까지(t < 0), 회전 지점 쪽(t ≥ 1)은 줄 밖 그대로
            if not -beyond_slot_m / length <= t < 1.0:
                continue
            gap = abs((x - a.x) * dy - (y - a.y) * dx) / length
            along_turn = (1.0 - t) * length
            if gap <= tolerance_m and along_turn > near_turn:
                return slot
        return ''

    def beyond_lane_end(self, x: float, y: float, tolerance_m: float,
                        beyond_slot_m: float = LANE_BEYOND_SLOT_M, refuse_m: float = LANE_END_REFUSE_M) -> str:
        """(x, y)가 줄 옆 tolerance_m 안이면서 가장 바깥 node(자리) 너머 beyond_slot_m 초과 refuse_m 이하면 그 node 이름, 아니면 ''.

        on_lane이 ''일 때만 쓴다(다른 줄 위인 곳은 on_lane이 먼저 잡음). 이런 곳에서는 navigate도 후진도 하지 않는다(#733).
        """
        for lane in self.lanes:
            slot, turn = lane[-1], lane[0]
            a, b = self.nodes[slot], self.nodes[turn]
            dx, dy = b.x - a.x, b.y - a.y
            length = math.hypot(dx, dy)
            beyond = -((x - a.x) * dx + (y - a.y) * dy) / length     # 자리 node 너머로 잰 거리(줄 방향 반대쪽 +)
            gap = abs((x - a.x) * dy - (y - a.y) * dx) / length
            if gap <= tolerance_m and beyond_slot_m < beyond <= refuse_m:
                return slot
        return ''

    # ── 길 찾기 ──────────────────────────────────────────────────────
    def shortest(self, start: str, goal: str) -> list[GraphEdge] | None:
        """start → goal 거리 합이 가장 짧은 edge 목록(Dijkstra). 같으면 빈 목록, 길이 없으면 None."""
        if start == goal:
            return []
        best = {start: 0.0}
        came: dict[str, GraphEdge] = {}
        queue = [(0.0, start)]
        while queue:
            cost, name = heapq.heappop(queue)
            if name == goal:
                break
            if cost > best.get(name, math.inf):
                continue
            for edge in self.edges.get(name, []):
                new = cost + self.distance(edge.start, edge.end)
                if new < best.get(edge.end, math.inf):
                    best[edge.end] = new
                    came[edge.end] = edge
                    heapq.heappush(queue, (new, edge.end))
        if goal not in came:
            return None

        route = []
        name = goal
        while name != start:
            edge = came[name]
            route.append(edge)
            name = edge.start
        return list(reversed(route))

    def route_length(self, start: str, goal: str) -> float | None:
        """start → goal 그래프 최단 거리(m, shortest의 edge 길이 합). 같으면 0, 길이 없으면 None."""
        route = self.shortest(start, goal)
        if route is None:
            return None
        return sum(self.distance(edge.start, edge.end) for edge in route)

    def steps(self, route: list[GraphEdge], final_theta: float, final_xy: tuple[float, float] | None = None) -> list[Step]:
        """edge 목록 → 동작 단계. final_theta: 마지막 node에서의 방향(order node 방향).

        final_xy: 마지막 navigate 목표 좌표(order node 표 값, 없으면 그래프 node 좌표). 직선 동작 거리는 그래프 좌표로 셈.
        """
        out: list[Step] = []
        for i, edge in enumerate(route):
            last = i == len(route) - 1
            end = self.nodes[edge.end]
            forward = self.heading(edge.start, edge.end)
            fixed = edge.start not in self.turn_allowed       # 여기서는 돌지 않음: 떠나는 방향을 정해 둠

            if edge.motion == BACKUP:
                depart = wrap_angle(forward + math.pi) if fixed else None   # 뒤로 가므로 앞은 반대쪽
                out.append(Step('backup', edge, distance=self.distance(edge.start, edge.end), departure=depart))
            elif edge.motion == DRIVE:
                out.append(Step('drive', edge, distance=self.distance(edge.start, edge.end),
                                departure=forward if fixed else None))
            elif edge.motion == SPIN_DRIVE:
                if fixed:
                    raise RouteGraphError(f'edge {edge.start}→{edge.end}: 회전 금지 node에서 spin')
                out.append(Step('spin', edge, heading=forward))
                out.append(Step('drive', edge, distance=self.distance(edge.start, edge.end)))
            else:
                # 목표 방향: 다음 edge 방향(직선 진입이면 그 줄 방향), 마지막이면 order node 방향
                if last:
                    theta = final_theta
                    x, y = final_xy if final_xy is not None else (end.x, end.y)
                else:
                    nxt = route[i + 1]
                    theta = self.heading(nxt.start, nxt.end)
                    x, y = end.x, end.y
                out.append(Step('navigate', edge, x=x, y=y, theta=theta, departure=forward if fixed else None))

        # 마지막 navigate 단계 표시(#608): 셀은 TP_CELL_n, 출하장은 TP_SHIP, 충전소는 PRE_CHARGER_1. 없으면 표시 없음
        for i in range(len(out) - 1, -1, -1):
            if out[i].kind == 'navigate':
                out[i] = replace(out[i], arrival=True)
                break
        return out


def _xy(raw, what: str) -> tuple[float, float, float]:
    """layout 자세 사전 → (x, y, theta). 틀리면 RouteGraphError."""
    try:
        values = (float(raw['x']), float(raw['y']), float(raw.get('theta', 0.0)))
    except (TypeError, KeyError, ValueError) as exc:
        raise RouteGraphError(f'{what}: 자세 x·y(·theta)가 필요: {raw!r}') from exc
    return values


def graph_from_layout(layout: dict, aisle_edges: list, straight_lanes: list = (), turn_allowed: list = (),
                      drive_into: list = ()) -> RouteGraph:
    """D layout.yaml v0 내용과 A 설정 표 → 그래프(임시, D graph.yaml이 오면 이 함수만 바꿈).

    - 자리: `slots[]` 가운데 `transport: true`(로봇이 가는 자리). node 이름 = `vda_node_id`.
    - 접근점: `approach_points[]`.
    - 회전 지점·통로: `aisle_nodes[]`(`TP_`로 시작하면 회전 지점, 나머지 통로).
    - 셀 줄: 셀 자리마다 [그 접근점에서 가장 가까운 `TP_`, 접근점, 자리].
    - straight_lanes: 그 밖의 직선 줄 [[회전 지점, node, ...], ...](바깥쪽 순서, A 설정). 이 줄에서 접근점 바로 다음
      자리는 칸까지 들어가 내려놓는 자리(drive_in_slots)가 된다.
    - 줄에 들지 않은 자리: 자리 → 접근점 직선 후진.
    - aisle_edges: [[a, b], ...] 양방향 navigate_to_pose edge(layout 109~110행 주석을 옮긴 표).
    - turn_allowed: 회전 지점·통로 말고도 회전해도 되는 node(A 설정).
    - drive_into: 안까지 들어가 서는 자리(A 설정, #849). 줄 밖 자리이고 그 접근점이 회전 허용 node여야 한다.
      접근점 → 자리 회전·전진 edge를 더하고, 길 찾기 도착을 그 자리로 한다(나올 때는 6)의 후진 edge).
    """
    graph = RouteGraph()
    slots = layout.get('slots') or []
    approaches = layout.get('approach_points') or []
    aisles = layout.get('aisle_nodes') or []

    # 1) 자리(운반 대상만)
    cell_slots = []
    for row in slots:
        if not isinstance(row, dict) or not row.get('transport', False):
            continue
        name = str(row.get('vda_node_id') or row.get('slot_id') or '')
        if not name:
            raise RouteGraphError(f'자리 이름 없음: {row!r}')
        x, y, theta = _xy(row.get('pose'), f'자리 {name}')
        graph.add_node(GraphNode(name, x, y, SLOT, theta, slot_id=str(row.get('slot_id', name))))
        if row.get('kind') == CELL_KIND:
            cell_slots.append(name)

    # 2) 회전 지점·통로
    for row in aisles:
        name = str(row.get('node_id', '')) if isinstance(row, dict) else ''
        if not name:
            raise RouteGraphError(f'통로 node 이름 없음: {row!r}')
        x, y, _ = _xy(row, f'통로 node {name}')
        graph.add_node(GraphNode(name, x, y, TURN if name.startswith('TP_') else AISLE))

    # 3) 접근점
    slot_by_id = {n.slot_id: n.node_id for n in graph.nodes.values() if n.kind == SLOT}
    for row in approaches:
        name = str(row.get('node_id', '')) if isinstance(row, dict) else ''
        slot = slot_by_id.get(str(row.get('slot_id', ''))) if name else None
        if not name or slot is None:
            raise RouteGraphError(f'접근점이 없는 자리를 가리킴: {row!r}')
        x, y, theta = _xy(row.get('pose'), f'접근점 {name}')
        graph.add_node(GraphNode(name, x, y, APPROACH, theta, slot_id=slot))
        graph.approach_of_slot[slot] = name

    # 4) 회전해도 되는 node
    graph.turn_allowed = {n.node_id for n in graph.nodes.values() if n.kind in TURN_KINDS}
    for name in turn_allowed or []:
        if name not in graph.nodes:
            raise RouteGraphError(f'turn_allowed_nodes: 없는 node {name}')
        graph.turn_allowed.add(name)

    # 5) 직선 줄: 셀 줄(layout) + 설정 줄
    turns = [n for n in graph.nodes.values() if n.kind == TURN]
    lanes = []
    for slot in cell_slots:
        approach = graph.approach_of_slot.get(slot)
        if approach is None or not turns:
            raise RouteGraphError(f'셀 {slot}: 접근점 또는 회전 지점(TP_*)이 없음')
        a = graph.nodes[approach]
        turn = min(turns, key=lambda n: math.hypot(n.x - a.x, n.y - a.y)).node_id
        lanes.append([turn, approach, slot])
    lanes = [(lane, False) for lane in lanes]
    lanes += [(list(map(str, lane)), True) for lane in straight_lanes or []]
    in_lane = set()
    for lane, drive_in in lanes:
        _add_lane(graph, lane, drive_in)
        in_lane.update(lane[1:])

    # 6) 줄 밖 자리 → 접근점
    for slot, approach in graph.approach_of_slot.items():
        if slot not in in_lane:
            graph.add_edge(GraphEdge(slot, approach, BACKUP))

    # 6-1) 안까지 들어가 서는 자리: 접근점에서 방향을 맞춘 뒤 곧게 전진(#849)
    for name in drive_into or []:
        _add_drive_into(graph, str(name), in_lane)

    # 7) 통로 edge(양방향)
    for pair in aisle_edges or []:
        if not isinstance(pair, (list, tuple)) or len(pair) != 2:
            raise RouteGraphError(f'aisle_edges 항목은 [a, b]: {pair!r}')
        a, b = str(pair[0]), str(pair[1])
        graph.add_edge(GraphEdge(a, b, NAVIGATE))
        graph.add_edge(GraphEdge(b, a, NAVIGATE))
    return graph


def _add_drive_into(graph: RouteGraph, slot: str, in_lane: set[str]) -> None:
    """안까지 들어가 서는 자리 하나(#849): 접근점 → 자리 회전·전진 edge를 더하고 drive_into에 적는다.

    줄 밖 자리여야 하고(줄 안 자리는 줄 규칙을 따름), 접근점이 회전 허용 node여야 한다(spin을 그 접근점에서 함).
    """
    node = graph.nodes.get(slot)
    if node is None or node.kind != SLOT:
        raise RouteGraphError(f'drive_into_slots: 운반 자리가 아님 {slot}')
    approach = graph.approach_of_slot.get(slot)
    if approach is None:
        raise RouteGraphError(f'drive_into_slots: 자리 {slot}의 접근점이 없음')
    if slot in in_lane:
        raise RouteGraphError(f'drive_into_slots: 자리 {slot}가 직선 줄 안에 있음')
    if approach not in graph.turn_allowed:
        raise RouteGraphError(f'drive_into_slots: 자리 {slot}의 접근점 {approach}가 회전 허용 node가 아님')

    graph.add_edge(GraphEdge(approach, slot, SPIN_DRIVE, straight=True))
    graph.drive_into.add(slot)


def _add_lane(graph: RouteGraph, lane: list[str], drive_in: bool = False) -> None:
    """직선 줄 하나의 edge: 나가기(각 node → 회전 지점 후진), 들어가기(회전 지점 → 첫 접근점 회전·전진, 접근점 → 다음
    접근점 전진). 첫 node는 회전 지점, 모두 한 직선 위(LANE_TOLERANCE_M)여야 한다.

    drive_in이면 접근점 바로 다음 자리를 칸까지 들어가 내려놓는 자리로 적는다(drive_in_slots, 길 찾기 edge는 아님).
    """
    if len(lane) < 2 or any(name not in graph.nodes for name in lane):
        raise RouteGraphError(f'직선 줄에 없는 node 또는 node가 둘 미만: {lane}')
    turn = lane[0]
    if graph.nodes[turn].kind != TURN:
        raise RouteGraphError(f'직선 줄 {lane}: 첫 node는 회전 지점(TP_*)')

    # 한 직선 위인지(회전 지점 → 가장 바깥 node 선에서 옆 거리)
    a, b = graph.nodes[turn], graph.nodes[lane[-1]]
    length = math.hypot(b.x - a.x, b.y - a.y)
    for name in lane[1:-1]:
        n = graph.nodes[name]
        gap = abs((n.x - a.x) * (b.y - a.y) - (n.y - a.y) * (b.x - a.x)) / length
        if gap > LANE_TOLERANCE_M:
            raise RouteGraphError(f'직선 줄 {lane}: {name}이 직선에서 {gap:.3f} m 벗어남')

    # 나가기: 줄의 모든 node에서 회전 지점까지 한 번에 후진
    for name in lane[1:]:
        graph.add_edge(GraphEdge(name, turn, BACKUP, straight=True))

    # 들어가기: 회전 지점 → 첫 접근점(회전 → 전진), 접근점 → 다음 접근점(전진)
    approaches = [name for name in lane[1:] if graph.nodes[name].kind == APPROACH]
    if approaches:
        graph.add_edge(GraphEdge(turn, approaches[0], SPIN_DRIVE, straight=True))
        for near, far in zip(approaches, approaches[1:]):
            graph.add_edge(GraphEdge(near, far, DRIVE, straight=True))

    # 칸까지 들어가 내려놓는 자리: 접근점 바로 다음 자리
    if drive_in:
        for near, far in zip(lane[1:], lane[2:]):
            if graph.nodes[near].kind == APPROACH and graph.nodes[far].kind == SLOT:
                graph.drive_in_slots[far] = near
    graph.lanes.append(list(lane))


def merge_layout(layout: dict, extra: dict | None) -> dict:
    """D layout 내용에 A 추가 표(#807, 연결부 설정 route_graph.extra_layout)의 자리·접근점·통로 node를 덧붙인 새 사전.

    D layout은 고치지 않는다. 이름이 겹치면 그래프를 만들 때 RouteGraphError(node 이름 중복)가 난다.
    """
    if not extra:
        return layout

    merged = dict(layout)
    for key in ('slots', 'approach_points', 'aisle_nodes'):
        rows = extra.get(key) or []
        if rows:
            merged[key] = list(layout.get(key) or []) + list(rows)
    return merged


def load_layout_graph(layout_path: str, aisle_edges: list, straight_lanes: list = (),
                      turn_allowed: list = (), extra_layout: dict | None = None,
                      drive_into: list = ()) -> RouteGraph:
    """layout 파일 경로에서 읽는다. extra_layout이 있으면 D layout에 덧붙인다(#807). drive_into는 #849."""
    import yaml

    with open(layout_path, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict):
        raise RouteGraphError(f'{layout_path}: 사전이 아님')
    return graph_from_layout(merge_layout(data, extra_layout), aisle_edges, straight_lanes, turn_allowed, drive_into)


def wrap_angle(angle: float) -> float:
    """(−π, π]로 접는다."""
    wrapped = math.atan2(math.sin(angle), math.cos(angle))
    return math.pi if wrapped == -math.pi else wrapped
