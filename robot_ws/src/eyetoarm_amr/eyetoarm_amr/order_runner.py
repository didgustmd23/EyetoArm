"""VDA `order`를 받아 node·edge·action 순서로 실행한다. ROS·MQTT에 의존하지 않는다(단위시험 대상).

주행(Nav2)·동작(들기·충전)·교대 구역 잠금은 밖에서 넣어 주는 함수로만 부른다(시험에서 가짜로 바꿈).

받는 규칙(A 로봇 실행 상세설계 §6.2·§9.4, E 협업 요청 EA-04 회신):
- 재시도는 새 `orderId`. `orderUpdateId` 갱신은 이번 범위에서 쓰지 않으므로 같은 orderId에 더 큰 값이 오면 거부.
- `released: true`인 node·edge만 실행. 모든 action은 차례대로 하나씩 실행(blockingType과 관계없이 HARD처럼).
- 성공 = 마지막 released node 도달 + 모든 실행 action FINISHED. 실패 = action FAILED 또는 주행 실패.
  주행 실패 때도 E가 실패로 판정할 수 있게, 실행하지 못한 action을 모두 FAILED로 바꾼다.
- 취소(instant action `cancelOrder`, VDA5050_EN.md 6.1.3·6.6.7): 달리는 주행은 바로 취소하고, 시작 안 한 action은
  FAILED, 이미 돌고 있는 동작(들기·충전 서비스 호출)은 중간에 멈출 수 없어 끝까지 기다려 그 결과(FINISHED·FAILED)를
  보고한다. nodeStates·edgeStates는 비우고 orderId·orderUpdateId·lastNodeId·lastNodeSequenceId는 그대로 둔다.
  교대 구역 잠금은 주행 실패 때와 같이 쥔 채 둔다(취소 시점 위치를 모름, #523).
- 잠금 반납(#590): 취소·실패 직후에는 쥔 채 두고, 그 뒤 로봇이 다른 node에 주행해 도착하면 앞 node의 잠금과 함께
  얻었지만 도착하지 못한 node의 잠금도 반납을 요청한다(그 node와 같은 구역이면 잠금 클라이언트가 쥔 채 둠).
- 잠금 호출의 예상 밖 예외(#595): 얻기 예외는 그 node로 가지 않고 order 실패(NODE_UNREACHABLE). 반납 예외는 order를
  멈추지 않고 경고 오류(ZONE_LOCK_RELEASE_FAILED)를 남긴 뒤 그 node를 반납 대기 목록에 다시 넣어 다음 주행 도착 때 또
  반납한다. 실행 스레드가 예외로 끝나 order가 「실행 중」으로 남지 않게 한다.
"""
from __future__ import annotations

import copy
import threading
from dataclasses import dataclass, field
from typing import Callable, Protocol

from eyetoarm_amr import vda_messages as vm

MAX_KEPT_ERRORS = 20
CANCELLED_RESULT = '취소됨: cancelOrder'     # 취소로 실행하지 않은 action의 actionResult
KEEP_ON_NEW_ORDER = (vm.INVALID_INSTANT_ACTION,)   # 새 order를 받아도 남기는 오류(「새 instant action을 받을 때까지」)
LOAD_ID_SLOT = '{loadId}'      # action_map 값 안의 이 자리를 VDA 매개변수 loadId로 채움(파레트별 서비스)


def valid_load_id(value) -> bool:
    """서비스 이름 한 단계로 쓸 수 있는 loadId인지(영문·숫자·_ 만)."""
    return isinstance(value, str) and bool(value) and all(c.isascii() and (c.isalnum() or c == '_') for c in value)


def resolve_service(template: str, params: dict) -> str:
    """action_map 값의 {loadId}를 채운 서비스 이름. 채울 값이 없거나 잘못되면 ValueError."""
    if LOAD_ID_SLOT not in template:
        return template
    load_id = params.get('loadId')
    if not valid_load_id(load_id):
        raise ValueError(f'actionParameters loadId가 없거나 잘못됨: {load_id!r}')
    return template.replace(LOAD_ID_SLOT, load_id)


@dataclass(frozen=True)
class NavTarget:
    """주행 목표(지도 좌표, m·rad)."""

    x: float
    y: float
    theta: float
    map_id: str


@dataclass(frozen=True)
class Outcome:
    """주행·동작 결과."""

    ok: bool
    detail: str = ''


class ZoneLock(Protocol):
    """교대 구역 잠금(§6.3). 실제 클라이언트는 zone_lock_client.ZoneLockClient(E ZoneLock 서비스)."""

    def acquire(self, node_id: str) -> bool:
        """node로 가기 전에 잠금을 얻는다(필요하면 기다림). 못 얻으면 False."""

    def release(self, node_id: str) -> None:
        """node를 떠나 다음 node에 도착한 뒤 부른다. 다음 node가 같은 구역이면 쥔 채 둔다."""


class NoZoneLock:
    """잠금 기능 꺼짐(기본값): 언제나 들어갈 수 있다."""

    def acquire(self, node_id: str) -> bool:
        """늘 허락한다."""
        return True

    def release(self, node_id: str) -> None:
        """할 일 없음."""


@dataclass
class Ports:
    """밖과 닿는 함수들."""

    navigate: Callable[[str, NavTarget], Outcome]
    run_action: Callable[[str, str, dict], Outcome]     # (서비스 이름, VDA actionType, 매개변수) → 결과
    zone_lock: ZoneLock = field(default_factory=NoZoneLock)
    cancel_navigation: Callable[[], None] = lambda: None   # 달리는 주행 목표 취소(기다리지 않음, cancelOrder)
    order_block: Callable[[], str] = lambda: ''            # 새 order를 막는 이유(''이면 받음, 파레트 밑 BA-05)
    # node로 주행하기 전에 할 일(충전소에서 빠져나오기, #558). 실패면 VDA 오류 사전 → order 실패, 아니면 None
    before_drive: Callable[[str], dict | None] = lambda _node_id: None
    # order를 배터리로 마칠 수 없는 이유(''이면 받음, #809 battery_check.BatteryCheck). 받기 검사 맨 끝에 부른다
    battery_check: Callable[[dict], str] = lambda _order: ''


class OrderRunner:
    """order 하나씩 받아 실행하고, `state`에 들어갈 order 관련 값을 들고 있는다."""

    def __init__(self, ports: Ports, action_map: dict[str, str], node_table: dict[str, NavTarget],
                 on_change: Callable[[], None] = lambda: None, drive_to_first_node: bool = True):
        """action_map: VDA actionType → 동작 이름(설정, EX-02). node_table: nodeId → 좌표(nodePosition이 없을 때)."""
        self._ports = ports
        self._action_map = dict(action_map)
        self._node_table = dict(node_table)
        self._on_change = on_change
        self._drive_to_first_node = drive_to_first_node
        self._lock = threading.Lock()
        self._held_node: str | None = None         # 마지막으로 도착한 node(order가 바뀌어도 이어짐, 잠금 반납용)
        # 반납을 아직 마치지 못한 node: 잠금을 얻었지만 도착하지 못한 node(취소·실패로 멈추면 남음, #590)와
        # 반납 호출이 예상 밖 예외로 끝난 node(#595). order가 바뀌어도 이어지고, 다음 주행 도착 때 반납한다.
        # _held_node와 함께 실행 스레드(run)에서만 읽고 쓴다.
        self._pending_release_nodes: list[str] = []

        # state에 실리는 값(VDA 필드 이름 그대로)
        self._order_id = ''
        self._order_update_id = 0
        self._last_node_id = ''
        self._last_node_seq = 0
        self._node_states: list[dict] = []
        self._edge_states: list[dict] = []
        self._action_states: list[dict] = []
        self._errors: list[dict] = []
        self._driving = False
        self._action_node = ''                     # 지금 실행하는 action이 붙은 nodeId(edge action·쉬는 중 '')

        # 실행 계획(받은 order의 released 부분)
        self._active = False
        self._plan: list[tuple[str, dict]] = []
        self._result: str = ''                     # '' | 'SUCCEEDED' | 'FAILED' | 'CANCELLED'
        self._cancel_requested = False             # 지금 order에 cancelOrder를 받음
        self._order_cancelled = False              # 지금 orderId가 취소된 order(갱신 거부용, 6.1.3.1)
        self._cancel_done: list[Callable[[], None]] = []   # order가 끝나면 부를 함수(cancelOrder 상태 FINISHED)

    # ── 조회 ─────────────────────────────────────────────────────────
    @property
    def active(self) -> bool:
        """실행 중인 order가 있는지."""
        with self._lock:
            return self._active

    @property
    def result(self) -> str:
        """마지막 order 결과('' 실행 전·중, 'SUCCEEDED', 'FAILED', 'CANCELLED')."""
        with self._lock:
            return self._result

    @property
    def cancel_requested(self) -> bool:
        """지금 order에 취소 요청이 왔는지(주행 함수가 목표를 보내기 전·받아들여진 뒤 확인)."""
        with self._lock:
            return self._cancel_requested

    @property
    def action_node_id(self) -> str:
        """지금 실행하는 action이 붙은 nodeId. edge action이거나 action을 실행하지 않으면 ''(도킹 자리 이름, BA-04)."""
        with self._lock:
            return self._action_node

    def snapshot(self) -> dict:
        """state 만들기에 쓰는 사본."""
        with self._lock:
            return copy.deepcopy({
                'orderId': self._order_id, 'orderUpdateId': self._order_update_id,
                'lastNodeId': self._last_node_id, 'lastNodeSequenceId': self._last_node_seq,
                'nodeStates': self._node_states, 'edgeStates': self._edge_states,
                'actionStates': self._action_states, 'errors': self._errors, 'driving': self._driving,
            })

    # ── 받기 ─────────────────────────────────────────────────────────
    def receive(self, msg) -> bool:
        """order를 받아 들이면 True(실행은 run()), 거부하면 errors에 남기고 False."""
        try:
            vm.validate_order(msg)
            with self._lock:
                self._check_acceptable(msg)
                self._accept(msg)
        except vm.OrderValidationError as exc:
            self._reject(exc)
            return False

        self._on_change()
        return True

    def _check_acceptable(self, msg: dict) -> None:
        """지금 상태로 이 order를 받을 수 있는지(잠금 쥔 채)."""
        oid, upd = msg['orderId'], msg['orderUpdateId']
        refs = [('orderId', oid), ('orderUpdateId', str(upd))]

        # 0) 로봇이 새 order를 받을 수 없는 상태(파레트 밑, BA-05): 갱신·새 order 모두 거부.
        #    VDA 6.1.4.9의 MOBILE_ROBOT_NOT_AVAILABLE(WARNING, 참조 orderId)을 쓴다(#540 보고 참고)
        blocked = self._ports.order_block()
        if blocked:
            raise vm.OrderValidationError(vm.MOBILE_ROBOT_NOT_AVAILABLE, blocked, [('orderId', oid)])

        # 1) 같은 orderId: 중복·오래됨·취소한 order의 갱신·갱신(이번 범위 밖)
        if oid == self._order_id:
            if upd == self._order_update_id:
                raise vm.OrderValidationError(vm.SAME_ORDER_UPDATE_ID, '같은 orderId·orderUpdateId', refs)
            if upd < self._order_update_id:
                raise vm.OrderValidationError(vm.OUTDATED_ORDER_UPDATE, '오래된 orderUpdateId', refs)
            if self._order_cancelled:
                raise vm.OrderValidationError(vm.ORDER_UPDATE_FOLLOWING_CANCEL, '취소한 order의 갱신', refs)
            raise vm.OrderValidationError(vm.VALIDATION_FAILURE,
                                          'orderUpdateId 갱신은 지원하지 않음(재시도는 새 orderId, EA-04)', refs)

        # 2) 다른 order 실행 중
        if self._active:
            raise vm.OrderValidationError(vm.OTHER_ORDER_ACTIVE, f'실행 중 order {self._order_id}', [('orderId', oid)])

        # 3) 모르는 actionType, 파레트별 동작인데 loadId가 없거나 잘못됨
        for item in msg['nodes'] + msg['edges']:
            for act in item['actions']:
                if act['actionType'] not in self._action_map:
                    raise vm.OrderValidationError(vm.INVALID_ORDER_ACTION,
                                                  f'모르는 actionType {act["actionType"]!r}', refs)
                params = {p['key']: p['value'] for p in act.get('actionParameters', [])}
                try:
                    resolve_service(self._action_map[act['actionType']], params)
                except ValueError as exc:
                    raise vm.OrderValidationError(vm.INVALID_ORDER_ACTION,
                                                  f'{act["actionType"]} {act["actionId"]}: {exc}', refs) from exc

        # 4) 좌표를 모르는 released node
        for node in msg['nodes']:
            if node['released'] and 'nodePosition' not in node and node['nodeId'] not in self._node_table:
                raise vm.OrderValidationError(vm.NO_ROUTE_TO_TARGET,
                                              f'node {node["nodeId"]} 좌표 없음(nodePosition·설정 표 모두)',
                                              [('orderId', oid), ('nodeId', node['nodeId'])])

        # 5) 배터리로 마칠 수 없음(#809): 다른 검사를 모두 통과한 order만 길을 펼쳐 계산한다
        short = self._ports.battery_check(msg)
        if short:
            raise vm.OrderValidationError(vm.INSUFFICIENT_BATTERY, short, [('orderId', oid)])

    def _accept(self, msg: dict) -> None:
        """order를 받아 상태를 새로 채운다(잠금 쥔 채)."""
        self._order_id = msg['orderId']
        self._order_update_id = msg['orderUpdateId']
        # VDA: 거부 오류는 「새 order를 받을 때까지」. INVALID_INSTANT_ACTION만 「새 instant action을 받을 때까지」
        self._errors = [e for e in self._errors if e['errorType'] in KEEP_ON_NEW_ORDER]
        self._result = ''
        self._cancel_requested = False
        self._order_cancelled = False
        self._cancel_done = []

        # node·edge 상태: 아직 지나지 않은 것 전부(released 아닌 것 포함)
        items = sorted([('node', n) for n in msg['nodes']] + [('edge', e) for e in msg['edges']],
                       key=lambda kv: kv[1]['sequenceId'])
        self._node_states = [self._node_state(n) for k, n in items if k == 'node']
        self._edge_states = [{'edgeId': e['edgeId'], 'sequenceId': e['sequenceId'], 'released': e['released']}
                             for k, e in items if k == 'edge']

        # action 상태: 모든 node·edge의 action, 처음엔 WAITING
        self._action_states = [{'actionId': a['actionId'], 'actionType': a['actionType'], 'actionStatus': 'WAITING'}
                               for _, it in items for a in it['actions']]

        # 실행 계획: released만, 순서대로(released가 끊기면 거기까지)
        self._plan = []
        for kind, it in items:
            if not it['released']:
                break
            self._plan.append((kind, it))
        self._active = True

    @staticmethod
    def _node_state(node: dict) -> dict:
        """order node → VDA nodeState(필수 nodeId·sequenceId·released, 아는 nodePosition)."""
        st = {'nodeId': node['nodeId'], 'sequenceId': node['sequenceId'], 'released': node['released']}
        pos = node.get('nodePosition')
        if pos is not None:
            st['nodePosition'] = {k: pos[k] for k in ('x', 'y', 'theta', 'mapId') if k in pos}
        return st

    def _reject(self, exc: vm.OrderValidationError) -> None:
        """거부 오류를 errors에 더한다(실행 중인 order는 그대로)."""
        err = vm.make_error(exc.error_type, 'WARNING', exc.description, exc.references)
        with self._lock:
            self._errors = (self._errors + [err])[-MAX_KEPT_ERRORS:]
        self._on_change()

    def add_error(self, err: dict) -> None:
        """instant action 처리에서 생긴 오류를 errors에 더한다(state는 부른 쪽이 보냄)."""
        with self._lock:
            self._errors = (self._errors + [err])[-MAX_KEPT_ERRORS:]

    def drop_errors(self, error_type: str) -> None:
        """이 종류의 오류를 errors에서 뺀다(보고 기간이 끝난 것)."""
        with self._lock:
            self._errors = [e for e in self._errors if e['errorType'] != error_type]

    # ── 취소(instant action cancelOrder) ──────────────────────────────
    def cancel(self, order_id: str | None, on_done: Callable[[str], None]) -> str:
        """지금 order 취소를 시작한다. 받아들이면 '', 못 받으면 이유(NO_ORDER_TO_CANCEL 설명).

        order_id: cancelOrder 매개변수 orderId(없으면 None = 지금 order). on_done은 실행 스레드가 order를 끝낸 뒤
        (움직임·돌던 동작이 멈춘 뒤) 한 번 부른다 → cancelOrder를 FINISHED로. on_done에는 취소를 받아들인 순간의
        orderId를 넘긴다(그새 새 order를 받아도 취소한 order 이름, #551).
        """
        with self._lock:
            # 1) 취소할 order가 있는지(6.1.3.2: 쉬는 중, orderId 다름, 이미 취소함 → FAILED)
            if not self._active:
                return '실행 중 order 없음'
            if order_id is not None and order_id != self._order_id:
                return f'orderId {order_id!r}가 실행 중 order {self._order_id!r}와 다름'
            if self._cancel_requested:
                return f'order {self._order_id!r}는 이미 취소 중'

            # 2) 시작 안 한 action은 FAILED, node·edge 상태는 비움(돌고 있는 action은 끝까지 기다림, 6.6.7)
            self._cancel_requested = True
            self._order_cancelled = True
            cancelled_id = self._order_id
            self._cancel_done.append(lambda: on_done(cancelled_id))
            for st in self._action_states:
                if st['actionStatus'] in ('WAITING', 'INITIALIZING'):
                    st['actionStatus'] = 'FAILED'
                    st['actionResult'] = CANCELLED_RESULT
            self._node_states = []
            self._edge_states = []

        # 3) 달리는 주행 목표 취소(잠금 밖에서, 기다리지 않음)
        try:
            self._ports.cancel_navigation()
        except Exception as exc:                  # 취소 요청 실패도 남긴다: 주행은 끝나거나 시간 초과로 끝남
            self.add_error(vm.make_error(vm.ACTION_FAILED, 'WARNING',
                                         f'주행 취소 요청 실패 {type(exc).__name__}: {exc}'))
        self._on_change()
        return ''

    # ── 실행 ─────────────────────────────────────────────────────────
    def run(self) -> str:
        """받은 order를 끝까지 실행하고 결과('SUCCEEDED'·'FAILED')를 돌려준다. 실행 스레드에서 부른다."""
        with self._lock:
            if not self._active:
                return self._result
            plan = list(self._plan)

        failure = None
        first_node = True

        for kind, item in plan:
            if self.cancel_requested:
                break

            # 1) edge: 그 edge의 action을 먼저 실행(지나가며 하는 동작)
            if kind == 'edge':
                failure = self._run_actions(item['actions'], '')
                if failure:
                    break
                continue

            # 2) node: 교대 구역 잠금 → 주행 → 도착 기록 → node action
            #    잠금 반납은 다음 node에 도착한 뒤(구역을 실제로 벗어난 뒤). 주행 실패 때는 쥔 채 둔다
            #    (로봇이 구역 안에 있을 수 있음, E가 임대 끝·위치로 판단 — E 상세설계 §4.6).
            node_id = item['nodeId']
            driven = not (first_node and not self._drive_to_first_node)
            if not driven:
                self._arrive(item)
            else:
                # 움직이기 전 준비(충전소에서 빠져나오기, #558). 잠금보다 먼저: 실패하면 구역 잠금을 쥐지 않고 끝냄
                failure = self._before_drive(node_id)
                if failure:
                    break
                why = self._acquire_lock(node_id)
                if why:
                    failure = vm.make_error(vm.NODE_UNREACHABLE, 'CRITICAL',
                                            f'교대 구역 잠금을 얻지 못함 {node_id}: {why}', [('nodeId', node_id)])
                    break
                if node_id not in self._pending_release_nodes:
                    self._pending_release_nodes.append(node_id)
                if self.cancel_requested:          # 잠금을 기다리는 동안 취소됨: 출발하지 않음(잠금은 쥔 채)
                    break

                outcome = self._drive(node_id, self._target_of(item))
                if not outcome.ok:
                    if self.cancel_requested:      # 취소로 멈춘 주행은 실패 오류가 아님
                        break
                    failure = vm.make_error(vm.NODE_UNREACHABLE, 'CRITICAL', f'주행 실패: {outcome.detail}',
                                            [('nodeId', node_id)])
                    break
                self._arrive(item)
            self._left_previous_node(node_id, driven)
            if self.cancel_requested:              # 도착은 기록하고 node action은 하지 않음
                break

            first_node = False
            failure = self._run_actions(item['actions'], node_id)
            if failure:
                break

        return self._finish(failure)

    def _before_drive(self, node_id: str) -> dict | None:
        """Ports.before_drive를 부른다. 예외도 실패 오류로 바꾼다(삼키지 않고 내용을 남김)."""
        try:
            return self._ports.before_drive(node_id)
        except Exception as exc:
            return vm.make_error(vm.NODE_UNREACHABLE, 'CRITICAL',
                                 f'주행 전 준비 예외 {type(exc).__name__}: {exc}', [('nodeId', node_id)])

    def _acquire_lock(self, node_id: str) -> str:
        """node 잠금을 얻는다. 얻으면 '', 못 얻으면 이유. 예상 밖 예외도 못 얻음으로 본다(들어가지 않는 쪽, #595)."""
        try:
            if self._ports.zone_lock.acquire(node_id):
                return ''
        except Exception as exc:                  # 잠금 호출만 감쌈: 실행 스레드가 끊기면 order가 실행 중으로 남음
            return f'잠금 호출 예외 {type(exc).__name__}: {exc}'
        return getattr(self._ports.zone_lock, 'last_failure', '') or '거절'

    def _left_previous_node(self, node_id: str, driven: bool = True) -> None:
        """node에 도착함: 앞 node의 잠금을 반납하게 알리고 지금 node를 기억한다.

        driven이면(이 node로 주행해 도착, 잠금 클라이언트가 이 node 구역을 지금 구역으로 앎) 얻었지만 도착하지 못한
        node의 잠금도 반납을 요청한다(#590). 주행 없이 도착으로 친 첫 node에서는 그 목록을 다음 주행 도착까지 남긴다
        (잠금 클라이언트의 지금 구역이 옛 목표 그대로라 반납을 건너뛸 수 있음).
        반납 호출이 예상 밖 예외를 내면 그 node를 목록에 다시 넣고 경고 오류를 남긴다(#595, order는 계속).
        """
        previous, self._held_node = self._held_node, node_id
        to_release = [previous] if previous is not None and previous != node_id else []
        if driven:
            to_release += [n for n in self._pending_release_nodes if n != node_id and n not in to_release]
            self._pending_release_nodes = []

        failed = False
        for n in to_release:
            try:
                self._ports.zone_lock.release(n)
            except Exception as exc:              # 잠금 호출만 감쌈: 남은 반납도 이어서 하고 다음 도착 때 다시
                if n not in self._pending_release_nodes:
                    self._pending_release_nodes.append(n)
                self.add_error(vm.make_error(vm.ZONE_LOCK_RELEASE_FAILED, 'WARNING',
                                             f'교대 구역 잠금 반납 예외 {type(exc).__name__}: {exc} (node {n}), '
                                             '쥔 채 두고 다음 도착 때 다시 반납', [('nodeId', n)]))
                failed = True
        if failed:
            self._on_change()

    def _target_of(self, node: dict) -> NavTarget:
        """node 좌표: nodePosition이 있으면 그것, 없으면 설정 표."""
        pos = node.get('nodePosition')
        if pos is not None:
            return NavTarget(float(pos['x']), float(pos['y']), float(pos.get('theta', 0.0)), pos['mapId'])
        return self._node_table[node['nodeId']]

    def _drive(self, node_id: str, target: NavTarget) -> Outcome:
        """driving을 켜고 주행, 끝나면 끈다."""
        with self._lock:
            self._driving = True
        self._on_change()

        try:
            outcome = self._ports.navigate(node_id, target)
        except Exception as exc:                  # 주행 함수 예외도 실패로 보고(삼키지 않고 내용을 남김)
            outcome = Outcome(False, f'{type(exc).__name__}: {exc}')

        with self._lock:
            self._driving = False
        self._on_change()
        return outcome

    def _arrive(self, node: dict) -> None:
        """node 도착: lastNode 갱신, 지나온 node·edge를 상태 목록에서 뺀다."""
        seq = node['sequenceId']
        with self._lock:
            self._last_node_id = node['nodeId']
            self._last_node_seq = seq
            self._node_states = [s for s in self._node_states if s['sequenceId'] > seq]
            self._edge_states = [s for s in self._edge_states if s['sequenceId'] > seq]
        self._on_change()

    def _set_action(self, action_id: str, status: str, result: str | None = None) -> None:
        """actionState 하나를 바꾸고 알린다."""
        with self._lock:
            for st in self._action_states:
                if st['actionId'] == action_id:
                    st['actionStatus'] = status
                    if result is not None:
                        st['actionResult'] = result
        self._on_change()

    def _start_action(self, action_id: str) -> bool:
        """취소되지 않았으면 action을 RUNNING으로 바꾸고 True, 취소됐으면 False."""
        with self._lock:
            if self._cancel_requested:
                return False
            for st in self._action_states:
                if st['actionId'] == action_id:
                    st['actionStatus'] = 'RUNNING'
        self._on_change()
        return True

    def _run_actions(self, actions: list[dict], node_id: str) -> dict | None:
        """action을 차례대로 실행. 실패하면 error 사전, 모두 성공하면 None. node_id는 node action일 때 그 node('' = edge)."""
        with self._lock:
            self._action_node = node_id
        try:
            return self._run_action_list(actions)
        finally:
            with self._lock:
                self._action_node = ''

    def _run_action_list(self, actions: list[dict]) -> dict | None:
        """_run_actions의 본체."""
        for act in actions:
            # 1) 시작(취소 확인과 RUNNING 표시를 한 잠금 안에서: 취소가 FAILED로 바꾼 action을 되살리지 않게)
            if not self._start_action(act['actionId']):
                return None
            params = {p['key']: p['value'] for p in act.get('actionParameters', [])}

            # 2) 실행(예외도 실패로)
            try:
                service = resolve_service(self._action_map[act['actionType']], params)
                outcome = self._ports.run_action(service, act['actionType'], params)
            except Exception as exc:
                outcome = Outcome(False, f'{type(exc).__name__}: {exc}')

            # 3) 결과
            if outcome.ok:
                self._set_action(act['actionId'], 'FINISHED', outcome.detail or None)
                continue
            self._set_action(act['actionId'], 'FAILED', outcome.detail)
            return vm.make_error(vm.ACTION_FAILED, 'CRITICAL', f'{act["actionType"]} 실패: {outcome.detail}',
                                 [('actionId', act['actionId'])])
        return None

    def _finish(self, failure: dict | None) -> str:
        """order 끝: 실패면 남은 action을 FAILED로, 오류를 더하고 결과를 정한다. 취소면 'CANCELLED'."""
        with self._lock:
            cancelled = self._cancel_requested
            if failure is not None or cancelled:
                why = CANCELLED_RESULT if cancelled else '실행 안 함: order 실패로 중단'
                for st in self._action_states:
                    if st['actionStatus'] in ('WAITING', 'INITIALIZING', 'RUNNING'):
                        st['actionStatus'] = 'FAILED'
                        st['actionResult'] = why
            if failure is not None:                # 취소 중에 끝난 동작이 실패한 것도 그대로 보고
                self._errors = (self._errors + [failure])[-MAX_KEPT_ERRORS:]
            if cancelled:
                self._node_states = []
                self._edge_states = []
                self._result = 'CANCELLED'
            else:
                self._result = 'FAILED' if failure is not None else 'SUCCEEDED'
            self._active = False
            self._driving = False
            result = self._result
            done, self._cancel_done = self._cancel_done, []
        self._on_change()

        # 취소 완료 알림(움직임·동작이 모두 멈춘 뒤, 6.1.3)
        for fn in done:
            fn()
        return result
