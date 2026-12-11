"""길 그래프 주행: OrderRunner `Ports.navigate` 자리에 끼워 order node 하나로 가는 길을 펼쳐 edge마다 달린다. ROS 없음.

A 로봇 실행 상세설계 §6.2 「길 그래프 따라 달리기」(A 결정 2026-12-04, A 작업 기록 #582).
- 출발: 로봇이 도킹해 자리에 있으면(pick 뒤 파레트 밑, DockedSlot) 그 자리, 아니면 지난 주행이 닿은 그래프 node(접근점).
  둘 다 모르면(처음, 지난 주행 실패·취소 뒤) AMCL 자세에서 가장 가까운 회전 지점·통로 node로 `navigate_to_pose` 하고
  거기서 출발한다. 셀 직선 줄 위면 움직이지 않고 실패(파레트·로봇이 벨트 옆이라 사람 확인).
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
- 실패: 그 edge에서 멈추고 실패 설명에 edge·동작·Nav2 오류를 담는다(OrderRunner가 NODE_UNREACHABLE로 보고). 다시 시도하지
  않는다(셀 직선 구간은 벨트 옆이라 특히).
- 칸까지 들어가 내려놓기(A 결정 2026-12-09): 출하 칸처럼 설정 직선 줄 끝의 자리(drive_in_slots)에서는 `drop` 차례에
  연결부가 enter_slot(접근점 → 칸 중심 직선 전진) → 들기 drop → leave_slot(칸 → 접근점 직선 후진)을 부른다.
  길 찾기 도착은 그대로 접근점이다(같은 자리의 pick은 지금처럼 접근점에서 도킹). 들어가기가 실패하면 내리지 않는다.
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Callable

from eyetoarm_amr.order_runner import NavTarget, Outcome
from eyetoarm_amr.route_graph import BACKUP, DRIVE, GraphEdge, RouteGraph, Step, wrap_angle
from eyetoarm_amr.sim_wait import STALLED, WaitClock, stall_text

DRIVE_MODES = ('direct', 'graph')

# 이 각보다 작게 어긋나 있으면 spin을 부르지 않는다.
# 근거: Nav2 spin은 아주 작은 각을 줘도 최소 각속도(0.4 rad/s)와 속도 다듬기 감속 때문에 더 돈다
# (Gazebo 창고 판에서 상대 각 0°로 부른 spin이 실제로 4.6° 돌았다). 작은 각을 돌리면 오히려 어긋남이 커진다.
# 2°는 B 정밀 도착 판정 방향 허용(precise_goal_checker yaw 0.05 rad ≈ 2.9°)보다 작아,
# 생략해도 남는 방향 차이가 B가 도착으로 받아 주는 범위 안이다.
SPIN_SKIP_RAD = math.radians(2.0)


@dataclass(frozen=True)
class GraphDriveConfig:
    """직선 동작 속도·시간 여유(모두 가안, 근거 값 없음)."""

    straight_speed_mps: float = 0.10        # backup·drive_on_heading 속도
    straight_time_factor: float = 2.0       # 시간 여유 = 거리 / 속도 × 이 값
    spin_time_allowance_s: float = 20.0     # spin 시간 여유
    cell_lane_tolerance_m: float = 0.30     # 위치 모를 때 「직선 줄 위」로 보는 옆 거리
    departure_tolerance_rad: float = 0.35   # 회전 금지 node에서 떠날 때 허용하는 방향 차이(약 20°)
    settle_timeout_s: float = 10.0          # spin 전 「멈춤 + 새 위치 추정」 기다림 상한(#612). 시뮬이면 시뮬 초(#710)

    def __post_init__(self):
        """0 이하·유한하지 않은 값 거부."""
        for name in ('straight_speed_mps', 'straight_time_factor', 'spin_time_allowance_s', 'cell_lane_tolerance_m',
                     'departure_tolerance_rad', 'settle_timeout_s'):
            value = getattr(self, name)
            if not (isinstance(value, (int, float)) and not isinstance(value, bool) and 0.0 < value < math.inf):
                raise ValueError(f'{name}는 0보다 큰 유한한 수: {value!r}')

    def straight_time(self, distance: float) -> float:
        """직선 동작 시간 여유(s)."""
        return distance / self.straight_speed_mps * self.straight_time_factor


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
    cancelled: Callable[[], bool] = lambda: False             # 지금 order가 취소됐는지


class GraphDriver:
    """그래프로 길을 펼쳐 달리는 주행 함수(`navigate(node_id, target)`)."""

    def __init__(self, graph: RouteGraph, ports: MotionPorts, config: GraphDriveConfig | None = None,
                 map_id: str = 'map', log: Callable[[str], None] = lambda _t: None):
        """graph: 길 그래프. map_id: 통로 node로 갈 때 쓰는 지도 이름."""
        self._graph = graph
        self._ports = ports
        self._config = config or GraphDriveConfig()
        self._map_id = map_id
        self._log = log
        self._lock = threading.Lock()
        self._at: str | None = None            # 지난 주행이 닿은 그래프 node(모르면 None)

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

    # ── 출발 ─────────────────────────────────────────────────────────
    def _start_node(self) -> tuple[str | None, str]:
        """(출발 node, 실패 설명). 도킹한 자리 > 지난 도착 node > 모름(AMCL 가까운 통로 node로 가기)."""
        slot = self._ports.docked_slot()
        if slot and slot in self._graph.nodes:
            return slot, ''
        at = self.at
        if at is not None:
            return at, ''
        return self._go_to_nearest_turn_node()

    def _go_to_nearest_turn_node(self) -> tuple[str | None, str]:
        """위치를 모름: AMCL 자세에서 가장 가까운 회전 지점·통로 node로 navigate_to_pose. 셀 줄 위면 거부."""
        pose = self._ports.pose()
        if pose is None:
            return None, '출발 위치 모름(그래프 위치 없음, AMCL 자세 없음)'
        x, y, yaw = pose

        lane = self._graph.on_lane(x, y, self._config.cell_lane_tolerance_m)
        if lane:
            return None, (f'출발 위치 모름, AMCL ({x:.2f}, {y:.2f})이 {lane} 직선 줄 위라 움직이지 않음'
                          f'(돌 수 없는 줄, 사람 확인)')
        node = self._graph.nearest_turn_node(x, y)
        if node is None:
            return None, '그래프에 회전 지점·통로 node가 없음'

        # 그 node에서의 방향은 지금 방향 그대로(그 node에서 다음 edge로 돌 수 있음)
        target = self._graph.nodes[node]
        self._log(f'그래프 위치 모름: AMCL ({x:.2f}, {y:.2f}) → 가까운 통로 node {node}')
        outcome = self._ports.navigate(NavTarget(target.x, target.y, yaw, self._map_id), '')
        if not outcome.ok:
            return None, f'가까운 통로 node {node}로 navigate_to_pose 실패: {outcome.detail}'
        return node, ''

    # ── 주행 ─────────────────────────────────────────────────────────
    def navigate(self, node_id: str, target: NavTarget) -> Outcome:
        """order node 하나로 간다(OrderRunner Ports.navigate). 실패하면 위치를 모름으로 둔다."""
        try:
            outcome = self._navigate(node_id, target)
        except Exception as exc:               # 동작 함수 예외도 실패로 보고(위치 모름으로 두고 내용을 남김)
            outcome = Outcome(False, f'그래프 주행 예외 {type(exc).__name__}: {exc}')
        if not outcome.ok:
            self._set_at(None)
        return outcome

    def _navigate(self, node_id: str, target: NavTarget) -> Outcome:
        """길 펼치기 → 단계 실행."""
        # 1) 도착 node
        goal = self._graph.destination_of(node_id)
        if goal is None:
            return Outcome(False, f'node {node_id}가 길 그래프에 없음')

        # 2) 출발 node
        if self._ports.cancelled():
            return Outcome(False, 'cancelOrder: 주행 시작 안 함')
        start, why = self._start_node()
        if start is None:
            return Outcome(False, why)

        # 3) 길
        route = self._graph.shortest(start, goal)
        if route is None:
            return Outcome(False, f'길 없음 {start} → {goal}')
        steps = self._graph.steps(route, target.theta, (target.x, target.y))
        self._log(f'그래프 길 {node_id}: ' + ' → '.join([start] + [e.end for e in route]))

        # 4) 회전 금지 node에서 방향이 맞는지(움직이기 전에)
        why = self._check_departures(steps)
        if why:
            return Outcome(False, why)

        # 5) 단계마다(사이마다 취소 확인)
        for step in steps:
            if self._ports.cancelled():
                return Outcome(False, f'cancelOrder: {step.edge.start}→{step.edge.end} 앞에서 멈춤')
            outcome = self._run_step(step, target.map_id, node_id)
            if not outcome.ok:
                straight = ', 셀 직선 구간: 다시 시도 안 함' if step.edge.straight else ''
                return Outcome(False, f'edge {step.edge.start}→{step.edge.end} {step.kind} 실패{straight}: '
                                      f'{outcome.detail}')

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

        # 1) 지난 주행이 그 접근점에 닿았어야 함(어디서 얼마나 갈지 모르면 움직이지 않음)
        at = self.at
        if at != approach:
            return Outcome(False, f'칸 {node_id}로 들어가려면 접근점 {approach}에 있어야 하는데 그래프 위치 {at}, '
                                  f'움직이지 않음')

        # 2) 접근점에서는 돌 수 없음: 로봇이 이미 줄 방향을 보고 있어야 함
        edge = GraphEdge(approach, node_id, DRIVE, straight=True)
        step = Step('drive', edge, distance=self._graph.distance(approach, node_id),
                    departure=self._graph.heading(approach, node_id))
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
        at = self.at
        if at != node_id:
            return Outcome(False, f'칸 {node_id}에서 나오려는데 그래프 위치 {at}, 움직이지 않음')

        step = Step('backup', GraphEdge(node_id, approach, BACKUP, straight=True),
                    distance=self._graph.distance(node_id, approach))
        outcome = self._straight(step, 'backup', f'칸 {node_id}에서 나오기')
        self._set_at(approach if outcome.ok else None)
        return outcome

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
        cfg = self._config
        if step.kind == 'navigate':
            return self._ports.navigate(NavTarget(step.x, step.y, step.theta, map_id), node_id if step.arrival else '')
        if step.kind == 'backup':
            return self._ports.backup(step.distance, cfg.straight_speed_mps, cfg.straight_time(step.distance))
        if step.kind == 'drive':
            return self._ports.drive_on_heading(step.distance, cfg.straight_speed_mps,
                                                cfg.straight_time(step.distance))
        if step.kind == 'spin':
            return self._spin(step)
        return Outcome(False, f'모르는 단계 {step.kind}')

    def _spin(self, step: Step) -> Outcome:
        """멈춘 뒤 새로 받은 위치 추정으로 spin 각을 세어 돈다(#612). 못 받으면 돌지 않고 실패."""
        cfg = self._config

        # 1) 멈춤 확인 → 새 위치 추정(상한 넘기면 실패, 옛 값으로 계속하지 않음)
        pose, why = self._ports.settled_pose(cfg.settle_timeout_s)
        if pose is None:
            return Outcome(False, f'spin 전 멈춤·새 위치 추정 기다림 실패, 돌지 않음: {why}')

        # 2) 기다리는 동안 취소됐으면 돌지 않음
        if self._ports.cancelled():
            return Outcome(False, 'cancelOrder: spin 앞에서 멈춤')

        # 3) 상대 각 = 줄 방향 − 멈춘 뒤 방향
        relative = wrap_angle(step.heading - pose[2])
        self._log(f'spin 각: 멈춘 뒤 AMCL 방향 {math.degrees(pose[2]):.1f}° → 줄 방향 '
                  f'{math.degrees(step.heading):.1f}°, 상대 {math.degrees(relative):+.1f}°')

        # 4) 거의 맞으면 돌지 않음(작은 spin은 더 돌아 어긋남이 커짐)
        if abs(relative) < SPIN_SKIP_RAD:
            self._log(f'spin 생략: 상대 각 {math.degrees(relative):+.1f}°가 {math.degrees(SPIN_SKIP_RAD):.1f}° 미만')
            return Outcome(True, 'spin 생략(이미 줄 방향)')
        return self._ports.spin(relative, cfg.spin_time_allowance_s)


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
