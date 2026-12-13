"""길 그래프 주행: OrderRunner `Ports.navigate` 자리에 끼워 order node 하나로 가는 길을 펼쳐 edge마다 달린다. ROS 없음.

A 로봇 실행 상세설계 §6.2 「길 그래프 따라 달리기」(A 결정 2026-12-04, A 작업 기록 #582).
- 출발: 로봇이 도킹해 자리에 있으면(pick 뒤 파레트 밑, DockedSlot) 그 자리, 아니면 지난 주행이 닿은 그래프 node(접근점).
  둘 다 모르면(처음, 지난 주행 실패·취소 뒤) AMCL 자세에서 가장 가까운 통로 node로 `navigate_to_pose` 하고
  거기서 출발한다(회전 지점 TP_*는 진입 후보가 아님, A 결정 2026-12-11). 직선 줄 위면 아래 「줄에서 곧게
  빠져나오기」를 해 보고, 안 되면 움직이지 않고 실패(파레트·로봇이 벨트 옆이라 사람 확인).
- 줄에서 곧게 빠져나오기(#715, A 결정 2026-12-11): 위치를 모르는데 직선 줄 위면, 멈춘 뒤 새 위치 추정을 받아
  줄 가운데 선에서 옆으로 벗어난 거리(lane_exit_lateral_tolerance_m)와 줄에 들어가는 방향과의 차(heading_tolerance_rad,
  BA-11과 같은 한도)가 모두 한도 안일 때만 돌지 않고 회전 지점까지 곧게 후진하고(거리 상한 줄 길이) 거기서 출발한다.
  하나라도 안 맞거나 후진이 실패하면 지금처럼 움직이지 않고 실패(사유에 안 맞은 조건).
- 도킹 자리 기억(B 요청 BA-12, A 결정 2026-12-11): 도킹 자리에서 출발하면 첫 단계 직전에 연결부의 도킹 자리 기억을
  지운다(MotionPorts.leave_docked). 첫 단계가 실패해도 지운 채로 둔다(로봇이 이미 움직였을 수 있어 다음 주행은 위치 추정
  에서 출발). 지우지 않으면 다음 주행도 그 자리에서 출발한다고 보고 엉뚱한 곳에서 자리 → 회전 지점 후진을 한다.
  이미 그 자리에 도킹해 있는 order node로 가라는 주행은 움직이지 않고 성공으로 끝낸다(자리 → 접근점 길이 없어
  회전 지점까지 후진했다가 다시 들어가지 않게).
- 도착: order node의 접근점(자리면 접근점, 접근점 → 자리 도킹은 action이 함).
- 달리는 동안 OrderRunner가 `driving`을 켜 두고, `lastNodeId`·`nodeStates`는 order node 도착 때만 바뀐다(그래프 중간 node는
  보고하지 않음).
- 취소: 단계 사이마다 취소를 보고, 도는 동작은 연결부가 취소한다(cancel_navigation). 실패·취소 뒤 위치는 모름으로 둔다.
- 회전 금지(#582 r1 결함 1): 회전 지점·통로·회전 허용 node가 아닌 곳에서 떠나는 단계는 로봇이 이미 그 방향(앞)으로 서
  있을 때만 한다(전진은 같은 방향, 후진은 반대 방향). 출발 전에 AMCL 방향에서 단계마다 방향을 따라가 보고, 어긋나면
  움직이지 않고 실패한다(Nav2가 그 node에서 제자리 회전하지 않게).
- spin 각(#612, A 결정 2026-12-08): 회전 지점 navigate는 로봇이 아직 돌고 있을 때 성공으로 끝나고, 그때 AMCL 방향은
  실제보다 늦다(#608 Gazebo). 그래서 spin 각은 ① odom으로 로봇이 멈춘 것을 확인하고 ② AMCL에 새 추정을 요청해 그 뒤에
  받은 위치로 센다(PoseSettler). 시간 상한 안에 못 받으면 옛 값으로 돌지 않고 그 edge를 실패로 올린다.
- 직진 전 방향 검사(B 요청 BA-11, A 결정 2026-12-11): drive_on_heading은 방향을 고치지 않아 틀어진 만큼 옆으로 밀린다
  (D 통합시험 §9.4: 10.2° 틀어진 채 0.917 m에 벨트 쪽 0.165 m). 그래서 spin 뒤 다시 멈춘 위치 추정으로 줄 방향과의 차를
  재고, 한도(heading_tolerance_rad)를 넘으면 그 차만큼 다시 돈다(heading_retry_max번까지). 그래도 넘거나 위치 추정을
  못 받으면 줄에 들어가지 않고 그 edge를 실패로 올린다(회전 지점에 선 채로 끝나 줄 위에 서지 않음).
- 실패: 그 edge에서 멈추고 실패 설명에 edge·동작·Nav2 오류를 담는다(OrderRunner가 NODE_UNREACHABLE로 보고). 다시 시도하지
  않는다(셀 직선 구간은 벨트 옆이라 특히).
- 칸까지 들어가 내려놓기(A 결정 2026-12-09): 출하 칸처럼 설정 직선 줄 끝의 자리(drive_in_slots)에서는 `drop` 차례에
  연결부가 enter_slot(접근점 → 칸 중심 직선 전진) → 들기 drop → leave_slot(칸 → 접근점 직선 후진)을 부른다.
  길 찾기 도착은 그대로 접근점이다(같은 자리의 pick은 지금처럼 접근점에서 도킹). 들어가기가 실패하면 내리지 않는다.
- 주문 길 알림(#721, A 제안): on_route를 넣으면 길을 펼친 때·단계가 바뀔 때·끝날 때 RouteUpdate를 넘긴다(연결부가 MQTT로
  내보냄, route_export.py). 칸 들어가기·나오기도 한 단계짜리 길로 알린다. 알림 함수의 예외는 경고 로그만 남기고 주행은
  그대로 이어 간다(주행 동작·결과는 알림과 관계없음). 길을 펼치기 전 움직임(가까운 통로 node로 가기, 줄에서 곧게
  빠져나오기)은 길에 넣지 않는다.
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Callable

from eyetoarm_amr.order_runner import NavTarget, Outcome
from eyetoarm_amr.route_graph import BACKUP, DRIVE, LANE_BEYOND_SLOT_M, GraphEdge, GraphNode, RouteGraph, Step, wrap_angle
from eyetoarm_amr.sim_wait import STALLED, WaitClock, stall_text

DRIVE_MODES = ('direct', 'graph')

# 직선 줄 방향과의 차 한도 기본값. 이 안이면 spin을 부르지 않고(생략), spin 뒤에도 이 안이어야 직진한다(BA-11).
# 생략 근거: Nav2 spin은 아주 작은 각을 줘도 최소 각속도(0.4 rad/s)와 속도 다듬기 감속 때문에 더 돈다
# (Gazebo 창고 판에서 상대 각 0°로 부른 spin이 실제로 4.6° 돌았다). 작은 각을 돌리면 오히려 어긋남이 커진다.
# 2°는 B 정밀 도착 판정 방향 허용(precise_goal_checker yaw 0.05 rad ≈ 2.9°)보다 작아,
# 생략해도 남는 방향 차이가 B가 도착으로 받아 주는 범위 안이다.
# 직진 근거(B 제안 BA-11): 2°로 셀 직선 0.917 m를 가면 옆 밀림은 0.917·sin 2° ≈ 0.032 m다.
HEADING_TOLERANCE_RAD = math.radians(2.0)

# 방향 차가 한도를 넘을 때 다시 도는 횟수 기본값(첫 spin은 세지 않음).
# 근거: B가 고친 spin 넘침은 모의 계산 0.2~0.4°라 한 번이면 들어오고, 한 번 더는 AMCL 흔들림 몫이다.
# 그 뒤에도 넘으면 spin이 맞지 않는 것이라(고치기 전 넘침 9~10°) 더 돌지 않고 실패로 끝낸다.
HEADING_RETRY_MAX = 2

# 위치 모를 때 줄 위에서 곧게 빠져나오기(#715) 옆 거리 한도 기본값: 줄 선분(가운데 선)에서 옆으로 벗어난 거리.
# 근거: 셀 줄 x 0.16에서 든 파레트 ↔ 벨트 판 틈이 0.05 m(layout 계산값)라, 그보다 옆으로 벗어나 있으면 파레트를 든 채
# 이미 벨트 쪽에 닿았거나 닿기 직전이다. 줄에 들어갈 때의 정밀 도착 위치 허용(precise_goal_checker xy 0.05 m)과도 같아,
# 그보다 크게 벗어난 것은 들어간 뒤에 무언가(부딪힘·미끄러짐) 있었다는 뜻이라 사람 확인으로 남긴다.
# 들기 상태를 주행부가 모르므로(연결부가 넘기지 않음) 든 경우에 맞춘 작은 값 하나를 쓴다.
LANE_EXIT_LATERAL_TOLERANCE_M = 0.05

# 주문 길 알림 상태(#721). 끝난 상태 셋 가운데 하나로 한 번의 주행(navigate·enter_slot·leave_slot 한 번)이 끝난다
ROUTE_RUNNING = 'running'
ROUTE_DONE = 'done'
ROUTE_FAILED = 'failed'
ROUTE_CANCELLED = 'cancelled'
ROUTE_STATUSES = (ROUTE_RUNNING, ROUTE_DONE, ROUTE_FAILED, ROUTE_CANCELLED)


@dataclass(frozen=True)
class GraphDriveConfig:
    """직선 동작 속도·시간 여유(모두 가안, 근거 값 없음)."""

    straight_speed_mps: float = 0.10        # backup·drive_on_heading 속도
    straight_time_factor: float = 2.0       # 시간 여유 = 거리 / 속도 × 이 값
    spin_time_allowance_s: float = 20.0     # spin 시간 여유
    cell_lane_tolerance_m: float = 0.30     # 위치 모를 때 「직선 줄 위」로 보는 옆 거리
    departure_tolerance_rad: float = 0.35   # 회전 금지 node에서 떠날 때 허용하는 방향 차이(약 20°)
    settle_timeout_s: float = 10.0          # spin 전 「멈춤 + 새 위치 추정」 기다림 상한(#612). 시뮬이면 시뮬 초(#710)
    heading_tolerance_rad: float = HEADING_TOLERANCE_RAD   # 직진 전 줄 방향과의 차 한도(BA-11, B 제안 2°)
    heading_retry_max: int = HEADING_RETRY_MAX             # 한도를 넘을 때 다시 도는 횟수(0이면 다시 돌지 않고 실패)
    # 위치 모를 때 줄 위에서 곧게 빠져나오는 옆 거리 한도(#715). 방향 한도는 heading_tolerance_rad를 같이 쓴다
    lane_exit_lateral_tolerance_m: float = LANE_EXIT_LATERAL_TOLERANCE_M

    def __post_init__(self):
        """0 이하·유한하지 않은 값 거부. 다시 도는 횟수는 0 이상 정수."""
        for name in ('straight_speed_mps', 'straight_time_factor', 'spin_time_allowance_s', 'cell_lane_tolerance_m',
                     'departure_tolerance_rad', 'settle_timeout_s', 'heading_tolerance_rad',
                     'lane_exit_lateral_tolerance_m'):
            value = getattr(self, name)
            if not (isinstance(value, (int, float)) and not isinstance(value, bool) and 0.0 < value < math.inf):
                raise ValueError(f'{name}는 0보다 큰 유한한 수: {value!r}')

        retry = self.heading_retry_max
        if not (isinstance(retry, int) and not isinstance(retry, bool) and retry >= 0):
            raise ValueError(f'heading_retry_max는 0 이상 정수: {retry!r}')

    def straight_time(self, distance: float) -> float:
        """직선 동작 시간 여유(s)."""
        return distance / self.straight_speed_mps * self.straight_time_factor


@dataclass(frozen=True)
class RouteUpdate:
    """주문 길 알림 하나(#721). ROS·MQTT 없음, 연결부가 JSON으로 바꿈(route_export.py).

    route_seq: 주행 한 번(navigate·enter_slot·leave_slot 한 번)마다 1씩 느는 번호(1부터). 같은 번호 = 같은 길.
    order_node_id: 이번 주행의 order node(칸 들어가기·나오기면 그 칸). nodes: 길의 그래프 node(출발 node부터 차례로).
    steps: 부를 동작 단계(순서대로). current_step: 지금(또는 멈춘) 단계 번호(0부터, 다 마치면 len(steps)).
    detail: 끝난 설명(실패·취소 사유, 성공 설명). 길을 펼치기 전에 끝나면 nodes·steps가 비어 있다.
    """

    route_seq: int
    order_node_id: str
    status: str
    nodes: tuple[GraphNode, ...] = ()
    steps: tuple[Step, ...] = ()
    current_step: int = 0
    detail: str = ''


@dataclass
class _RouteProgress:
    """주행 한 번의 길 진행(그 주행을 부른 스레드만 씀)."""

    route_seq: int
    order_node_id: str
    nodes: tuple[GraphNode, ...] = ()
    steps: tuple[Step, ...] = ()
    current_step: int = 0


@dataclass
class MotionPorts:
    """Nav2 동작(연결부가 넣음, 시험에서 가짜). 모두 끝까지 기다리고 Outcome을 돌려준다."""

    # navigate_to_pose. 둘째 값: order node로 가는 마지막 navigate면 그 order nodeId, 아니면 ''(#608).
    # 연결부는 이 이름으로 정밀 도착 BT를 고른다(BT 결정은 연결부 한 곳)
    navigate: Callable[[NavTarget, str], Outcome]
    backup: Callable[[float, float, float], Outcome]          # (거리 m 양수, 속도 m/s 양수, 시간 여유 s)
    drive_on_heading: Callable[[float, float, float], Outcome]  # (거리, 속도, 시간 여유)
    spin: Callable[[float, float], Outcome]                   # (상대 각 rad, 시간 여유 s)
    pose: Callable[[], tuple[float, float, float] | None]     # AMCL (x, y, yaw), 모르면 None
    # spin 각을 셀 자세(#612): (시간 상한 s) → (멈춘 뒤 새로 받은 AMCL (x, y, yaw), '') 또는 (None, 실패 설명).
    # 연결부는 PoseSettler.wait를 넣는다. 옛 AMCL 값으로 대신하지 않는다
    settled_pose: Callable[[float], tuple[tuple[float, float, float] | None, str]]
    docked_slot: Callable[[], str] = lambda: ''               # 도킹해 있는 자리 nodeId('' = 아님)
    # 도킹 자리에서 그래프로 떠남: 도킹 자리 기억을 지운다(BA-12). 연결부는 DockedSlot.clear를 넣는다
    leave_docked: Callable[[], None] = lambda: None
    cancelled: Callable[[], bool] = lambda: False             # 지금 order가 취소됐는지
    # 줄 위 직선 동작(backup·drive_on_heading) 바로 앞 준비(#727): ('backup' | 'drive') → Outcome.
    # 연결부는 LaneCostmapGuard.before_straight(장애물 지도 지우기·새 지도·든 외곽 확인)를 넣는다.
    # 실패면 그 동작을 보내지 않는다(실패는 든 채 후진의 외곽 확인 실패뿐, 지우기 실패는 경고 뒤 성공으로 옴).
    # 기본은 아무것도 안 함(예전 동작)
    before_straight: Callable[[str], Outcome] = lambda _kind: Outcome(True, '')


def _entry_reason(entry, goal: str | None) -> str:
    """들어갈 통로 node를 고른 까닭(로그용, #740). 목적지 기준이면 두 거리 합과 다른 후보의 합을 적는다."""
    if entry.route_m is None:
        why = '목적지 없음' if goal is None else f'어느 후보에서도 {goal}로 가는 길 없음'
        return f'곧은 거리 {entry.straight_m:.2f} m로 가장 가까움, {why}'

    others = ', '.join(f'{name} {straight:.2f}+{route:.2f}' if route is not None else f'{name} 길 없음'
                       for name, straight, route in entry.candidates if name != entry.node_id)
    return (f'목적지 {goal}: 곧은 거리 {entry.straight_m:.2f} m + 그래프 {entry.route_m:.2f} m = {entry.total_m:.2f} m'
            + (f', 다른 후보 {others}' if others else ''))


class GraphDriver:
    """그래프로 길을 펼쳐 달리는 주행 함수(`navigate(node_id, target)`)."""

    def __init__(self, graph: RouteGraph, ports: MotionPorts, config: GraphDriveConfig | None = None,
                 map_id: str = 'map', log: Callable[[str], None] = lambda _t: None,
                 on_route: Callable[[RouteUpdate], None] | None = None, warn: Callable[[str], None] | None = None):
        """graph: 길 그래프. map_id: 통로 node로 갈 때 쓰는 지도 이름.

        on_route: 주문 길 알림 함수(#721, None이면 알리지 않음). warn: 경고 로그(없으면 log).
        """
        self._graph = graph
        self._ports = ports
        self._config = config or GraphDriveConfig()
        self._map_id = map_id
        self._log = log
        self._on_route = on_route
        self._warn = warn if warn is not None else log
        self._lock = threading.Lock()
        self._at: str | None = None            # 지난 주행이 닿은 그래프 node(모르면 None)
        self._route_seq = 0                    # 주문 길 알림 번호(주행 한 번마다 +1, #721)

    @property
    def graph(self) -> RouteGraph:
        """주행에 쓰는 길 그래프(배터리 검사가 같은 그래프로 길이를 셈, #809). 읽기만 한다."""
        return self._graph

    @property
    def drive_in_slots(self) -> dict[str, str]:
        """칸까지 들어가 내려놓는 자리 → 그 접근점(사본)."""
        return dict(self._graph.drive_in_slots)

    @property
    def at(self) -> str | None:
        """지난 주행이 닿은 그래프 node."""
        with self._lock:
            return self._at

    def _set_at(self, node: str | None) -> None:
        with self._lock:
            self._at = node

    def _new_route(self, node_id: str, nodes: tuple[GraphNode, ...] = (),
                   steps: tuple[Step, ...] = ()) -> _RouteProgress:
        """주행 한 번의 길 진행을 새 번호로 만든다."""
        with self._lock:
            self._route_seq += 1
            return _RouteProgress(self._route_seq, node_id, nodes, steps)

    # ── 출발 ─────────────────────────────────────────────────────────
    def _start_node(self, slot: str, goal: str | None = None) -> tuple[str | None, str]:
        """(출발 node, 실패 설명). slot: 도킹해 있는 자리('' = 아님). goal: 이번 주행의 도착 node(#740).

        도킹한 자리 > 지난 도착 node > 모름(AMCL에서 통로 node로 가기, goal 기준으로 고름).
        """
        if slot and slot in self._graph.nodes:
            return slot, ''
        at = self.at
        if at is not None:
            return at, ''
        return self._go_to_nearest_aisle_node(goal)

    def _go_to_nearest_aisle_node(self, goal: str | None = None) -> tuple[str | None, str]:
        """위치를 모름: AMCL 자세에서 통로 node로 navigate_to_pose(회전 지점은 후보 아님).

        goal(#740)이 있으면 「지금 자리 → node 곧은 거리 + node → goal 그래프 거리」가 가장 작은 통로 node, 없으면 곧은
        거리로 가장 가까운 통로 node(RouteGraph.aisle_entry).

        직선 줄 위면 곧게 빠져나오기(_back_out_of_lane)를 해 보고, 조건이 안 맞거나 후진이 실패하면 거부.
        """
        pose = self._ports.pose()
        if pose is None:
            return None, '출발 위치 모름(그래프 위치 없음, AMCL 자세 없음)'
        x, y, yaw = pose

        lane = self._graph.on_lane(x, y, self._config.cell_lane_tolerance_m)
        if lane:
            turn, why = self._back_out_of_lane(lane)
            if turn is not None:
                return turn, ''
            return None, (f'출발 위치 모름, AMCL ({x:.2f}, {y:.2f})이 {lane} 직선 줄 위라 움직이지 않음'
                          f'(돌 수 없는 줄, 곧게 빠져나오기 안 함: {why}, 사람 확인)')
        end = self._graph.beyond_lane_end(x, y, self._config.cell_lane_tolerance_m)
        if end:
            return None, (f'출발 위치 모름, AMCL ({x:.2f}, {y:.2f})이 {end} 직선 줄 끝 너머(자리 node 너머 '
                          f'{LANE_BEYOND_SLOT_M:.2f} m 넘음)라 움직이지 않음(navigate·후진 안 함, 사람 확인)')
        entry = self._graph.aisle_entry(x, y, goal)
        if entry is None:
            return None, '그래프에 통로 node가 없음(위치 모를 때 들어갈 곳 없음)'
        node = entry.node_id

        # 그 node에서의 방향은 지금 방향 그대로(그 node에서 다음 edge로 돌 수 있음)
        target = self._graph.nodes[node]
        self._log(f'그래프 위치 모름: AMCL ({x:.2f}, {y:.2f}) → 통로 node {node} ({_entry_reason(entry, goal)})')
        outcome = self._ports.navigate(NavTarget(target.x, target.y, yaw, self._map_id), '')
        if not outcome.ok:
            return None, f'가까운 통로 node {node}로 navigate_to_pose 실패: {outcome.detail}'
        return node, ''

    def _back_out_of_lane(self, slot: str) -> tuple[str | None, str]:
        """줄 위에서 돌지 않고 통로 쪽 끝(회전 지점)까지 곧게 후진한다(#715, A 결정 2026-12-11).

        slot: on_lane이 돌려준 줄의 가장 바깥 node. 성공하면 (회전 지점, ''), 아니면 (None, 안 맞은 조건·실패 설명).
        조건(모두 멈춘 뒤 새로 받은 위치 추정으로 잼):
        - 위치 추정을 새로 받음(PoseSettler, 옛 AMCL 값으로 대신하지 않음)
        - 줄 가운데 선에서 옆으로 벗어난 거리 ≤ lane_exit_lateral_tolerance_m
        - 방향이 줄에 들어가는 방향(회전 지점 → 첫 node)과 heading_tolerance_rad 안(BA-11 직진 한도와 같음).
          반대로 서 있으면 후진이 줄 안쪽으로 가므로 거부
        - 회전 지점에서 줄 방향으로 잰 거리가 0보다 크고 줄 길이 + LANE_BEYOND_SLOT_M 이하(on_lane과 같은 범위)
        후진 거리 = 회전 지점에서 줄 방향으로 잰 거리 그대로(#733). 줄 길이로 줄이면 자리 node 너머에 선 로봇이 회전 지점에
        못 미쳐 서는데 그 자리를 회전 지점으로 기록해, 다음 단계가 줄 안에서 돌게 된다.
        """
        cfg = self._config
        lane = next(nodes for nodes in self._graph.lanes if nodes[-1] == slot)
        turn = lane[0]

        # 1) 멈춘 뒤 새 위치 추정
        pose, why = self._ports.settled_pose(cfg.settle_timeout_s)
        if pose is None:
            return None, f'멈춘 뒤 새 위치 추정을 못 받음: {why}'
        if self._ports.cancelled():
            return None, 'cancelOrder: 줄에서 빠져나오는 후진 앞에서 멈춤'
        x, y, yaw = pose

        # 2) 줄 방향(들어가는 방향) 단위 벡터 기준으로 앞뒤 거리·옆 거리
        heading = self._graph.heading(turn, lane[1])
        a = self._graph.nodes[turn]
        ux, uy = math.cos(heading), math.sin(heading)
        along = (x - a.x) * ux + (y - a.y) * uy
        lateral = abs(-(x - a.x) * uy + (y - a.y) * ux)
        relative = wrap_angle(yaw - heading)
        length = self._graph.distance(turn, slot)
        self._log(f'줄 {slot} 위 위치 모름: 멈춘 뒤 AMCL ({x:.3f}, {y:.3f}, {math.degrees(yaw):.1f}°), '
                  f'회전 지점 {turn}에서 {along:.3f} m, 옆 {lateral:.3f} m, 줄 방향 차 {math.degrees(relative):+.1f}°')

        # 3) 조건
        if lateral > cfg.lane_exit_lateral_tolerance_m:
            return None, (f'줄 가운데 선에서 옆으로 {lateral:.3f} m 벗어나 한도 '
                          f'{cfg.lane_exit_lateral_tolerance_m:.3f} m를 넘음')
        if abs(relative) > cfg.heading_tolerance_rad:
            return None, (f'줄 방향 차 {math.degrees(relative):+.1f}°가 한도 '
                          f'{math.degrees(cfg.heading_tolerance_rad):.1f}°를 넘음(줄에 들어가는 방향으로 서 있지 않음)')
        if along <= 0.0:
            return None, f'회전 지점 {turn}보다 바깥({along:.3f} m)이라 줄 안으로 볼 수 없음'
        if along > length + LANE_BEYOND_SLOT_M:
            return None, (f'회전 지점 {turn}에서 {along:.3f} m라 줄 길이 {length:.3f} m + 자리 너머 '
                          f'{LANE_BEYOND_SLOT_M:.2f} m를 넘음(줄 위로 볼 수 없음)')

        # 4) 후진(잰 거리 그대로, 자리 node 너머면 줄 길이보다 김)
        distance = along
        if distance > length:
            self._log(f'자리 {slot} node 너머 {distance - length:.3f} m: 줄 길이 {length:.3f} m보다 긴 {distance:.3f} m 후진')
        self._log(f'줄 {slot}에서 회전 지점 {turn}까지 돌지 않고 {distance:.3f} m 곧게 후진')
        outcome = self._send_straight('backup', distance)
        if not outcome.ok:
            return None, f'회전 지점 {turn}까지 {distance:.3f} m 후진 실패: {outcome.detail}'

        self._set_at(turn)
        return turn, ''

    # ── 주행 ─────────────────────────────────────────────────────────
    def navigate(self, node_id: str, target: NavTarget) -> Outcome:
        """order node 하나로 간다(OrderRunner Ports.navigate). 실패하면 위치를 모름으로 둔다."""
        progress = self._new_route(node_id)
        try:
            outcome = self._navigate(node_id, target, progress)
        except Exception as exc:               # 동작 함수 예외도 실패로 보고(위치 모름으로 두고 내용을 남김)
            outcome = Outcome(False, f'그래프 주행 예외 {type(exc).__name__}: {exc}')
        if not outcome.ok:
            self._set_at(None)
        self._route_end(progress, outcome)
        return outcome

    def _navigate(self, node_id: str, target: NavTarget, progress: _RouteProgress) -> Outcome:
        """길 펼치기 → 단계 실행. progress: 길 알림용 진행(펼친 길·지금 단계를 여기에 적음)."""
        # 1) 도착 node
        goal = self._graph.destination_of(node_id)
        if goal is None:
            return Outcome(False, f'node {node_id}가 길 그래프에 없음')

        # 2) 이미 그 자리에 도킹해 있으면 움직이지 않음(BA-12: 자리 → 접근점 길이 없어 회전 지점까지 후진했다 다시 들어감).
        # 그래프 위치는 그대로 둔다(도킹 자리 기억이 남아 다음 주행도 이 자리에서 출발한다)
        if self._ports.cancelled():
            return Outcome(False, 'cancelOrder: 주행 시작 안 함')
        slot = self._ports.docked_slot()
        if slot and slot == node_id:
            self._log(f'그래프 주행 {node_id}: 이미 그 자리에 도킹해 있어 움직이지 않음')
            progress.nodes = (self._graph.nodes[slot],) if slot in self._graph.nodes else ()
            return Outcome(True, f'{node_id} 도착(이미 그 자리에 도킹해 있음, 움직이지 않음)')

        # 3) 출발 node
        start, why = self._start_node(slot, goal)
        if start is None:
            return Outcome(False, why)
        leaving_dock = bool(slot) and start == slot

        # 4) 길
        route = self._graph.shortest(start, goal)
        if route is None:
            return Outcome(False, f'길 없음 {start} → {goal}')
        steps = self._graph.steps(route, target.theta, (target.x, target.y))
        self._log(f'그래프 길 {node_id}: ' + ' → '.join([start] + [e.end for e in route]))
        progress.nodes = tuple(self._graph.nodes[name] for name in [start] + [e.end for e in route])
        progress.steps = tuple(steps)
        self._route_send(progress, ROUTE_RUNNING)

        # 5) 회전 금지 node에서 방향이 맞는지(움직이기 전에)
        why = self._check_departures(steps)
        if why:
            return Outcome(False, why)

        # 6) 단계마다(사이마다 취소 확인). 단계가 바뀌면 알림(첫 단계는 길 펼친 알림이 대신함)
        for index, step in enumerate(steps):
            if self._ports.cancelled():
                return Outcome(False, f'cancelOrder: {step.edge.start}→{step.edge.end} 앞에서 멈춤')
            if index > 0:
                progress.current_step = index
                self._route_send(progress, ROUTE_RUNNING)

            # 도킹 자리에서 떠나는 첫 단계 직전에 도킹 자리 기억을 지운다(BA-12). 실패해도 다시 채우지 않는다
            if leaving_dock:
                self._ports.leave_docked()
                self._log(f'도킹 자리 {slot}에서 떠남: 도킹 자리 기억 지움')
                leaving_dock = False

            outcome = self._run_step(step, target.map_id, node_id)
            if not outcome.ok:
                straight = ', 셀 직선 구간: 다시 시도 안 함' if step.edge.straight else ''
                return Outcome(False, f'edge {step.edge.start}→{step.edge.end} {step.kind} 실패{straight}: '
                                      f'{outcome.detail}')

        progress.current_step = len(steps)
        self._set_at(goal)
        return Outcome(True, f'{node_id} 도착(그래프 {goal}, edge {len(route)}개)')

    # ── 칸까지 들어가 내려놓기 ───────────────────────────────────────
    def enter_slot(self, node_id: str) -> Outcome | None:
        """drop 앞: 접근점에서 칸(자리) 중심까지 곧게 전진한다(제자리 회전 없음).

        칸까지 들어가는 자리(drive_in_slots)가 아니면 None(연결부가 하던 대로 그 자리에서 내림).
        그래프 위치가 그 접근점이 아니거나, 방향이 줄 방향에서 어긋나 있거나, 전진이 실패하면 실패를 돌려준다
        (그 자리에 내리지 않게). 실패하면 위치를 모름으로 둔다.
        """
        approach = self._graph.drive_in_slots.get(node_id)
        if approach is None:
            return None

        # 접근점 → 칸 한 단계짜리 길(알림용, 실행은 아래 _enter_slot)
        edge = GraphEdge(approach, node_id, DRIVE, straight=True)
        step = Step('drive', edge, distance=self._graph.distance(approach, node_id),
                    departure=self._graph.heading(approach, node_id))
        progress = self._new_route(node_id, (self._graph.nodes[approach], self._graph.nodes[node_id]), (step,))
        self._route_send(progress, ROUTE_RUNNING)
        outcome = self._enter_slot(node_id, approach, step)
        if outcome.ok:
            progress.current_step = 1
        self._route_end(progress, outcome)
        return outcome

    def _enter_slot(self, node_id: str, approach: str, step: Step) -> Outcome:
        """enter_slot의 실행(위치 확인 → 방향 확인 → 곧게 전진)."""
        # 1) 지난 주행이 그 접근점에 닿았어야 함(어디서 얼마나 갈지 모르면 움직이지 않음)
        at = self.at
        if at != approach:
            return Outcome(False, f'칸 {node_id}로 들어가려면 접근점 {approach}에 있어야 하는데 그래프 위치 {at}, '
                                  f'움직이지 않음')

        # 2) 접근점에서는 돌 수 없음: 로봇이 이미 줄 방향을 보고 있어야 함
        why = self._check_departures([step])
        if why:
            return Outcome(False, why)

        # 3) 곧게 전진
        outcome = self._straight(step, 'drive_on_heading', f'칸 {node_id} 들어가기')
        self._set_at(node_id if outcome.ok else None)
        return outcome

    def leave_slot(self, node_id: str) -> Outcome | None:
        """drop 뒤: 칸(자리)에서 그 접근점까지 곧게 후진한다(빈 로봇이 파레트 밑에서 돌지 않게).

        칸까지 들어가는 자리가 아니면 None. 그래프 위치가 그 칸이 아니거나 후진이 실패하면 실패(위치는 모름으로 둠).
        """
        approach = self._graph.drive_in_slots.get(node_id)
        if approach is None:
            return None

        # 칸 → 접근점 한 단계짜리 길(알림용)
        step = Step('backup', GraphEdge(node_id, approach, BACKUP, straight=True),
                    distance=self._graph.distance(node_id, approach))
        progress = self._new_route(node_id, (self._graph.nodes[node_id], self._graph.nodes[approach]), (step,))
        self._route_send(progress, ROUTE_RUNNING)

        at = self.at
        if at != node_id:
            outcome = Outcome(False, f'칸 {node_id}에서 나오려는데 그래프 위치 {at}, 움직이지 않음')
        else:
            outcome = self._straight(step, 'backup', f'칸 {node_id}에서 나오기')
            self._set_at(approach if outcome.ok else None)
        if outcome.ok:
            progress.current_step = 1
        self._route_end(progress, outcome)
        return outcome

    # ── 주문 길 알림(#721) ───────────────────────────────────────────
    def _route_send(self, progress: _RouteProgress, status: str, detail: str = '') -> None:
        """알림 하나를 넘긴다. 알림 함수가 예외를 내도 주행은 그대로 이어 간다(경고 로그만)."""
        if self._on_route is None:
            return
        update = RouteUpdate(progress.route_seq, progress.order_node_id, status, progress.nodes, progress.steps,
                             progress.current_step, detail)
        try:
            self._on_route(update)
        except Exception as exc:               # 알림 실패가 주행을 멈추지 않게: 내용을 남기고 이어 감
            self._warn(f'주문 길 알림 실패(주행은 계속) {progress.order_node_id} {status}: '
                       f'{type(exc).__name__}: {exc}')

    def _route_end(self, progress: _RouteProgress, outcome: Outcome) -> None:
        """주행 한 번이 끝남: 성공이면 done, 취소면 cancelled, 그 밖의 실패는 failed."""
        if self._on_route is None:
            return
        if outcome.ok:
            status = ROUTE_DONE
        else:
            try:
                cancelled = self._ports.cancelled()
            except Exception as exc:           # 취소 여부를 못 읽어도 끝 알림은 보냄(실패로)
                self._warn(f'주문 길 알림: 취소 여부 읽기 예외 {type(exc).__name__}: {exc}, failed로 알림')
                cancelled = False
            status = ROUTE_CANCELLED if cancelled else ROUTE_FAILED
        self._route_send(progress, status, outcome.detail)

    def _straight(self, step: Step, action: str, what: str) -> Outcome:
        """직선 동작 하나(drive·backup)를 부르고 설명을 붙인다. 취소됐거나 예외면 실패."""
        if self._ports.cancelled():
            return Outcome(False, f'cancelOrder: {what} 앞에서 멈춤')
        try:
            outcome = self._run_step(step, self._map_id, '')
        except Exception as exc:               # 동작 함수 예외도 실패로 보고(그 자리에 내리지 않게)
            outcome = Outcome(False, f'예외 {type(exc).__name__}: {exc}')
        if not outcome.ok:
            return Outcome(False, f'{what} 실패({step.edge.start}→{step.edge.end} {action} {step.distance:.2f} m): '
                                  f'{outcome.detail}')
        return Outcome(True, f'{what} {step.edge.start}→{step.edge.end} {step.distance:.2f} m')

    def _check_departures(self, steps: list[Step]) -> str:
        """AMCL 방향에서 시작해 단계마다 로봇 방향을 따라가며, 회전 금지 node에서 떠나는 단계의 방향을 본다.

        navigate 뒤 방향 = 목표 방향, spin 뒤 = 맞춘 방향, backup·drive는 그대로. 어긋나면 설명, 맞으면 ''.
        """
        if not any(step.departure is not None for step in steps):
            return ''
        pose = self._ports.pose()
        if pose is None:
            return '회전 금지 node에서 출발하는데 AMCL 방향 없음'

        heading = pose[2]
        for step in steps:
            if step.departure is not None:
                diff = abs(wrap_angle(step.departure - heading))
                if diff > self._config.departure_tolerance_rad:
                    return (f'edge {step.edge.start}→{step.edge.end} {step.kind}: {step.edge.start}에서는 돌 수 없는데 '
                            f'방향이 {math.degrees(diff):.0f}° 어긋남(필요 {math.degrees(step.departure):.0f}°, '
                            f'지금 {math.degrees(heading):.0f}°), 움직이지 않음')
            if step.kind == 'navigate':
                heading = step.theta
            elif step.kind == 'spin':
                heading = step.heading
        return ''

    def _run_step(self, step: Step, map_id: str, node_id: str) -> Outcome:
        """단계 하나를 Nav2 동작으로. node_id: 이번 order node(마지막 navigate에만 넘김)."""
        if step.kind == 'navigate':
            return self._ports.navigate(NavTarget(step.x, step.y, step.theta, map_id), node_id if step.arrival else '')
        if step.kind in ('backup', 'drive'):
            return self._send_straight(step.kind, step.distance)
        if step.kind == 'spin':
            return self._spin(step)
        return Outcome(False, f'모르는 단계 {step.kind}')

    def _send_straight(self, kind: str, distance: float) -> Outcome:
        """줄 위 직선 동작 하나: 바로 앞 준비(before_straight, #727) → backup 또는 drive_on_heading.

        그래프의 backup·drive edge는 모두 직선 줄(셀 줄·출하 줄) 위라 직선 동작은 모두 여기를 지난다.
        준비가 실패하면(든 채 후진의 외곽 확인 실패) 동작을 보내지 않고 실패로 돌려준다.
        """
        cfg = self._config
        ready = self._ports.before_straight(kind)
        if not ready.ok:
            return Outcome(False, ready.detail)

        if kind == 'backup':
            return self._ports.backup(distance, cfg.straight_speed_mps, cfg.straight_time(distance))
        return self._ports.drive_on_heading(distance, cfg.straight_speed_mps, cfg.straight_time(distance))

    def _spin(self, step: Step) -> Outcome:
        """멈춘 뒤 새로 받은 위치 추정으로 spin 각을 세어 돌고(#612), 직진 전에 다시 재서 줄 방향을 확인한다(BA-11).

        재기 → (한도 안이면 끝) → 돌기를 되풀이한다. 처음 재서 한도 안이면 돌지 않는다(작은 spin은 더 돌아 어긋남이
        커짐). 돈 뒤 한도를 넘으면 heading_retry_max번까지 다시 돈다. 위치 추정을 못 받거나, 다 돌고도 넘거나, 취소되면
        직진하지 않고 실패한다(drive_on_heading은 방향을 고치지 않아 틀어진 채 줄을 따라가면 옆으로 밀림).
        """
        cfg = self._config
        tolerance_deg = math.degrees(cfg.heading_tolerance_rad)
        spins = 0                                # 이번 edge에서 부른 spin 수(첫 spin 포함)

        while True:
            # 1) 멈춤 확인 → 새 위치 추정(상한 넘기면 실패, 옛 값으로 돌거나 직진하지 않음)
            pose, why = self._ports.settled_pose(cfg.settle_timeout_s)
            if pose is None:
                if spins == 0:
                    return Outcome(False, f'spin 전 멈춤·새 위치 추정 기다림 실패, 돌지 않음: {why}')
                return Outcome(False, f'spin {spins}회 뒤 방향 검사용 멈춤·새 위치 추정 기다림 실패, '
                                      f'직진하지 않음: {why}')

            # 2) 기다리는 동안 취소됐으면 돌지도 직진하지도 않음
            if self._ports.cancelled():
                return Outcome(False, 'cancelOrder: spin 앞에서 멈춤' if spins == 0
                               else 'cancelOrder: 방향 검사 뒤 직진 앞에서 멈춤')

            # 3) 상대 각 = 줄 방향 − 멈춘 뒤 방향
            relative = wrap_angle(step.heading - pose[2])
            self._log(f'{"spin 각" if spins == 0 else f"spin {spins}회 뒤 방향 검사"}: 멈춘 뒤 AMCL 방향 '
                      f'{math.degrees(pose[2]):.1f}° → 줄 방향 {math.degrees(step.heading):.1f}°, '
                      f'상대 {math.degrees(relative):+.1f}°')

            # 4) 한도 안이면 직진해도 됨(처음부터 안이면 spin 생략)
            if abs(relative) <= cfg.heading_tolerance_rad:
                if spins == 0:
                    self._log(f'spin 생략: 상대 각 {math.degrees(relative):+.1f}°가 한도 {tolerance_deg:.1f}° 안')
                    return Outcome(True, 'spin 생략(이미 줄 방향)')
                return Outcome(True, f'spin {spins}회, 줄 방향 차 {math.degrees(relative):+.1f}°')

            # 5) 다시 돌 횟수를 다 썼으면 줄에 들어가지 않음
            if spins > cfg.heading_retry_max:
                return Outcome(False, f'spin {spins}회(다시 돌기 {cfg.heading_retry_max}회) 뒤에도 줄 방향 차 '
                                      f'{math.degrees(relative):+.1f}°가 한도 {tolerance_deg:.1f}°를 넘음'
                                      f'(멈춘 뒤 AMCL 방향 {math.degrees(pose[2]):.1f}°, 줄 방향 '
                                      f'{math.degrees(step.heading):.1f}°), 직진하지 않음')

            # 6) 돈다(실패면 그대로 올림)
            outcome = self._ports.spin(relative, cfg.spin_time_allowance_s)
            if not outcome.ok:
                if spins == 0:
                    return outcome
                return Outcome(False, f'다시 돌기({spins}회째) 실패: {outcome.detail}')
            spins += 1


@dataclass(frozen=True)
class SettleConfig:
    """「멈춤」 판정 기준(가안, 근거 값 없음). 시각은 메시지 stamp(시뮬 시각) 기준."""

    linear_tolerance_mps: float = 0.01      # odom 선속도 절댓값이 이 아래면 멈춤 쪽
    angular_tolerance_radps: float = 0.02   # odom 각속도 절댓값이 이 아래면 멈춤 쪽(약 1.1°/s)
    hold_s: float = 0.5                     # 위 두 조건이 이만큼 이어져야 멈춤

    def __post_init__(self):
        """0 이하·유한하지 않은 값 거부."""
        for name in ('linear_tolerance_mps', 'angular_tolerance_radps', 'hold_s'):
            value = getattr(self, name)
            if not (isinstance(value, (int, float)) and not isinstance(value, bool) and 0.0 < value < math.inf):
                raise ValueError(f'{name}는 0보다 큰 유한한 수: {value!r}')


class PoseSettler:
    """spin 각을 세기 전에 로봇이 멈췄는지 odom으로 확인하고, 그 뒤 AMCL에 새 추정을 요청해 새로 온 위치를 돌려준다(#612).

    ROS 없음: 연결부가 odom·amcl_pose 콜백에서 on_odom·on_pose를 부르고, request_update로 AMCL nomotion 갱신을 요청한다.
    AMCL은 움직임이 문턱(update_min_a 0.2 rad·update_min_d 0.25 m)을 넘을 때만 새 위치를 내므로, 멈춘 뒤에는 요청해야 온다.
    """

    def __init__(self, request_update: Callable[[], str], config: SettleConfig | None = None,
                 monotonic: Callable[[], float] = time.monotonic, clock: WaitClock | None = None):
        """request_update: AMCL 갱신 요청(성공이면 '', 실패면 설명).
        clock: 상한 시계(#710, 시뮬이면 노드 시계 + 멈춤 검사). 없으면 monotonic(벽시계, 시험에서 바꿈)으로 전과 같게."""
        self._request_update = request_update
        self._config = config or SettleConfig()
        self._clock = clock if clock is not None else WaitClock(monotonic)
        self._monotonic = monotonic            # wait_stopped의 벽시계 상한용(#710이 없앴으나 #732가 씀)
        self._cond = threading.Condition()
        self._odom_seq = 0                     # 받은 odom 수(기다림 시작 뒤 새 odom이 왔는지 보려고)
        self._odom_stamp: float | None = None  # 마지막 odom stamp
        self._odom_speed = (0.0, 0.0)          # 마지막 (선속도, 각속도)
        self._still_since: float | None = None  # 멈춤 조건이 이어지기 시작한 stamp(움직이면 None)
        self._pose_stamp: float | None = None
        self._pose: tuple[float, float, float] | None = None

    def on_odom(self, stamp: float, linear: float, angular: float) -> None:
        """odom 한 개(stamp 초, 선속도 m/s, 각속도 rad/s)."""
        cfg = self._config
        still = abs(linear) <= cfg.linear_tolerance_mps and abs(angular) <= cfg.angular_tolerance_radps
        with self._cond:
            self._odom_seq += 1
            self._odom_stamp = stamp
            self._odom_speed = (linear, angular)
            if not still:
                self._still_since = None
            elif self._still_since is None:
                self._still_since = stamp
            self._cond.notify_all()

    def on_pose(self, stamp: float, pose: tuple[float, float, float]) -> None:
        """AMCL 위치 한 개(stamp 초 = 그 추정에 쓴 스캔 시각)."""
        with self._cond:
            self._pose_stamp = stamp
            self._pose = pose
            self._cond.notify_all()

    def _stopped(self, start_seq: int) -> bool:
        """기다림 시작 뒤 새 odom이 왔고, 멈춤 조건이 hold_s 넘게 이어졌는지(잠금 쥔 채)."""
        return (self._odom_seq > start_seq and self._still_since is not None
                and self._odom_stamp - self._still_since >= self._config.hold_s)

    def wait_stopped(self, sim_limit_s: float, wall_limit_s: float) -> str:
        """odom으로 멈춤(hold_s 이어짐)만 기다린다(AMCL 갱신은 요청하지 않음, #732). 멈췄으면 '', 아니면 설명.

        상한은 시뮬 시각: 기다림 시작 때의 마지막 odom stamp(없으면 처음 온 odom stamp)부터 sim_limit_s.
        시뮬 시계가 멈추거나 odom이 끊기면 시뮬 상한에 닿지 않으므로 벽시계 wall_limit_s로 끊는다.
        """
        wall_deadline = self._monotonic() + wall_limit_s
        with self._cond:
            start_seq = self._odom_seq
            start_stamp = self._odom_stamp
            while not self._stopped(start_seq):
                if start_stamp is None:
                    start_stamp = self._odom_stamp
                if self._odom_seq > start_seq and start_stamp is not None \
                        and self._odom_stamp - start_stamp >= sim_limit_s:
                    linear, angular = self._odom_speed
                    return (f'시뮬 {sim_limit_s:.1f} s 안에 멈추지 않음(마지막 odom 선속도 {linear:.3f} m/s, '
                            f'각속도 {angular:.3f} rad/s)')
                remaining = wall_deadline - self._monotonic()
                if remaining <= 0:
                    if self._odom_seq == start_seq:
                        return f'벽시계 {wall_limit_s:.1f} s 동안 새 odom 없음(멈춤 확인 못 함)'
                    return f'벽시계 {wall_limit_s:.1f} s 안에 멈춤 확인 못 함(시뮬 시계가 느리거나 멈춤)'
                self._cond.wait(remaining)
            return ''

    def wait(self, timeout_s: float) -> tuple[tuple[float, float, float] | None, str]:
        """멈춤 확인 → 갱신 요청 → 멈춤 시작 뒤 stamp의 AMCL 위치. 상한 안에 못 받으면 (None, 설명)."""
        deadline = self._clock.deadline(timeout_s)

        # 1) 멈출 때까지(새 odom으로 판정)
        with self._cond:
            start_seq = self._odom_seq
            while not self._stopped(start_seq):
                why = deadline.status()
                if why == STALLED:
                    return None, f'{timeout_s:.1f} s 기다리는 중 {stall_text(self._clock)}(멈춤 확인 못 함)'
                if why:
                    if self._odom_seq == start_seq:
                        return None, f'{timeout_s:.1f} s 동안 새 odom 없음(멈춤 확인 못 함)'
                    linear, angular = self._odom_speed
                    return None, (f'{timeout_s:.1f} s 안에 멈추지 않음(마지막 odom 선속도 {linear:.3f} m/s, '
                                  f'각속도 {angular:.3f} rad/s)')
                self._cond.wait(deadline.slice())
            # 받아들이는 위치 = 멈춤 조건이 이어지기 시작한 뒤의 스캔(#612 r1 결함 1). 그때부터 로봇이 움직이지 않았으므로
            # 그 방향은 지금 방향과 같다. 마지막 odom 시각을 기준으로 하면 그보다 조금 앞선 스캔(스캔은 odom보다 드물고
            # 늦게 옴)의 위치를 버리고, nomotion 갱신은 한 번뿐이라 상한까지 기다리다 실패한다
            still_since = self._still_since

        # 2) AMCL에 새 추정 요청(잠금 밖에서)
        why = self._request_update()
        if why:
            return None, f'AMCL 갱신 요청 실패: {why}'

        # 3) 멈춘 뒤(멈춤 시작 stamp 이후) 스캔으로 낸 위치가 올 때까지. 도는 중의 위치는 받지 않음
        with self._cond:
            while self._pose_stamp is None or self._pose_stamp < still_since:
                why = deadline.status()
                if why == STALLED:
                    return None, f'{timeout_s:.1f} s 기다리는 중 {stall_text(self._clock)}(멈춘 뒤 AMCL 위치 못 받음)'
                if why:
                    return None, (f'{timeout_s:.1f} s 안에 멈춘 뒤 AMCL 위치가 안 옴(멈춤 시작 {still_since:.2f} s, '
                                  f'마지막 위치 stamp {self._pose_stamp})')
                self._cond.wait(deadline.slice())
            return self._pose, ''
