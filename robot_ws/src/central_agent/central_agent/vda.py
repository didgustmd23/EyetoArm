"""VDA 5050 3.0.0 매핑 (E 상세설계 §5.4). ROS·MQTT 없이 순수 함수(단위 시험 대상).

보내기: 작업(Task) → `order`, 충전 멈춤 → `instantActions`, 토픽마다 `headerId`.
받기:   `state`·`connection` → 이동 로봇 사본(AmrView), 사본 → 작업 판정(update_tasks).
노드는 콜백에서 apply_state·apply_connection만 하고, tick에서 update_tasks → planner 순서로 부른다.

order 만들기:
- `MOVE_PALLET`: 출발 node(`pick`) → edge → 도착 node(`drop`), blockingType HARD(EA-04 A 회신).
  `pick`·`drop`의 actionParameters에 `loadId` = 파레트의 Gazebo 모델 이름(EA-04 A 보탬).
  로봇 쪽은 loadId가 없거나 영문·숫자·_ 밖의 글자가 있으면 order를 INVALID_ORDER_ACTION으로 거부한다.
- `CHARGE`: 충전 자리 node 하나에 `startCharging`. `GO_TO`: 도착 node 하나, action 없음.
- nodeId는 자리의 `vda_node_id`(D 답: slot_id 그대로로 바꿀 예정). 좌표(nodePosition)는 넣지 않고
  로봇 쪽 node 표를 쓴다(E 자리 좌표는 아직 임시).
"""
from __future__ import annotations

import datetime as dt
import math
from dataclasses import dataclass, field

from central_agent import tasks
from central_agent.config import is_valid_load_id
from central_agent.model import AmrView, Task, TaskKind, TaskState as T, World

VDA_VERSION = '3.0.0'

# EX-02 결론: VDA 3.0.0 사전 정의 이름. 다르게 정해지면 설정으로 바꿈.
DEFAULT_ACTION_TYPES = {'pick': 'pick', 'drop': 'drop', 'charge': 'startCharging'}


class OrderBuildError(ValueError):
    """order를 만들 수 없음(설정·작업 내용이 틀림). 보내지 않고 기록한다."""


@dataclass(frozen=True)
class OrderHeader:
    """모든 order 머리에 들어가는 값. serial_number는 작업을 맡은 로봇."""
    manufacturer: str
    serial_number: str
    action_types: dict[str, str] = field(default_factory=lambda: dict(DEFAULT_ACTION_TYPES))


def iso_timestamp(wall_s: float) -> str:
    """벽시계 초 → VDA `timestamp`(ISO8601 UTC, 밀리초, 끝 Z). 로봇 쪽과 같은 형식."""
    t = dt.datetime.fromtimestamp(wall_s, tz=dt.timezone.utc)
    return t.strftime('%Y-%m-%dT%H:%M:%S.') + f'{t.microsecond // 1000:03d}Z'


def _action(order_id: str, name: str, action_type: str, params: dict[str, str] | None = None) -> dict:
    act = {'actionId': f'{order_id}/{name}', 'actionType': action_type, 'blockingType': 'HARD'}
    if params:
        act['actionParameters'] = [{'key': k, 'value': v} for k, v in params.items()]
    return act


def _node(world: World, slot_id: str, seq: int, actions: list[dict]) -> dict:
    slot = world.slots.get(slot_id)
    if slot is None:
        raise OrderBuildError(f'없는 자리 {slot_id!r}')
    return {'nodeId': slot.vda_node_id, 'sequenceId': seq, 'released': True, 'actions': actions}


def load_id_of(world: World, pallet_id: str) -> str:
    """파레트의 VDA loadId. 설정에 없으면 pallet_id. 로봇 쪽 규칙에 맞지 않으면 OrderBuildError."""
    pallet = world.pallets.get(pallet_id)
    if pallet is None:
        raise OrderBuildError(f'없는 파레트 {pallet_id!r}')
    load_id = pallet.load_id or pallet.pallet_id
    if not is_valid_load_id(load_id):
        raise OrderBuildError(f'{pallet_id}: loadId {load_id!r}는 영문·숫자·_만')
    return load_id


def build_order(world: World, task: Task, header: OrderHeader, header_id: int, timestamp: str) -> dict:
    """작업 하나의 `order`. task.order_id·robot은 tasks.dispatch가 채운 뒤에 부른다."""
    if not task.order_id:
        raise OrderBuildError(f'{task.task_id}: order_id 없음(dispatch 전)')
    at = header.action_types
    oid = task.order_id

    if task.kind == TaskKind.MOVE_PALLET:
        load = {'loadId': load_id_of(world, task.pallet_id)}
        # 든 채 기다리는 작업(keep_load, BA-24 안 2): 도착 자리(출하장)에는 동작 없이 가서 선다
        arrive = [] if task.keep_load else [_action(oid, 'drop', at['drop'], load)]
        if task.attached:       # 든 채 실패한 뒤 재시도: 파레트는 로봇 위 → 도착 자리 drop만(2026-12-11)
            nodes = [_node(world, task.to_slot, 0, arrive)]
            edges = []
        else:
            start = _node(world, task.from_slot, 0, [_action(oid, 'pick', at['pick'], load)])
            end = _node(world, task.to_slot, 2, arrive)
            nodes = [start, end]
            edges = [{'edgeId': f'{start["nodeId"]}-{end["nodeId"]}', 'sequenceId': 1,
                      'released': True, 'startNodeId': start['nodeId'], 'endNodeId': end['nodeId'],
                      'actions': []}]
    elif task.kind == TaskKind.CHARGE:
        nodes = [_node(world, task.to_slot, 0, [_action(oid, 'charge', at['charge'])])]
        edges = []
    elif task.kind == TaskKind.GO_TO:
        nodes = [_node(world, task.to_slot, 0, [])]
        edges = []
    else:
        raise OrderBuildError(f'{task.task_id}: 모르는 작업 종류 {task.kind!r}')

    return {
        'headerId': header_id,
        'timestamp': timestamp,
        'version': VDA_VERSION,
        'manufacturer': header.manufacturer,
        'serialNumber': header.serial_number,
        'orderId': oid,
        'orderUpdateId': 0,          # 갱신 안 씀(EA-04). 재시도는 새 orderId
        'nodes': nodes,
        'edges': edges,
    }


# ---- headerId ----

UINT32_MAX = 2**32 - 1


class HeaderIds:
    """토픽마다 `headerId`를 0부터 1씩 늘린다(VDA: 토픽별, uint32를 넘으면 0). 로봇 쪽과 같은 규칙."""

    def __init__(self) -> None:
        self._next: dict[str, int] = {}

    def next(self, topic: str) -> int:
        value = self._next.get(topic, 0)
        self._next[topic] = 0 if value >= UINT32_MAX else value + 1
        return value


def build_stop_charging(header: OrderHeader, header_id: int, timestamp: str,
                        action_id: str) -> dict:
    """`instantActions` 메시지: 충전 멈춤(EC-02 C 회신, 상세설계 §6.3). action_id는 매번 새로."""
    return {
        'headerId': header_id,
        'timestamp': timestamp,
        'version': VDA_VERSION,
        'manufacturer': header.manufacturer,
        'serialNumber': header.serial_number,
        'actions': [{'actionId': action_id, 'actionType': 'stopCharging', 'blockingType': 'NONE'}],
    }


def build_cancel_order(header: OrderHeader, header_id: int, timestamp: str, action_id: str,
                       order_id: str) -> dict:
    """`instantActions` 메시지: 실행 중인 order 취소(EA-08). 로봇은 `orderId`가 다르면
    `NO_ORDER_TO_CANCEL`로 거부한다. 끝났는지는 `instantActionStates`의 이 actionId가 FINISHED인지로 본다."""
    return {
        'headerId': header_id,
        'timestamp': timestamp,
        'version': VDA_VERSION,
        'manufacturer': header.manufacturer,
        'serialNumber': header.serial_number,
        'actions': [{'actionId': action_id, 'actionType': 'cancelOrder', 'blockingType': 'NONE',
                     'actionParameters': [{'key': 'orderId', 'value': order_id}]}],
    }


# ---- 받기: state·connection → 사본 ----

class StateError(ValueError):
    """받은 메시지를 쓸 수 없음(필수 필드 빠짐·형이 틀림). 사본을 바꾸지 않고 기록한다."""


STATE_REQUIRED = ('headerId', 'timestamp', 'version', 'manufacturer', 'serialNumber', 'orderId',
                  'orderUpdateId', 'lastNodeId', 'lastNodeSequenceId', 'nodeStates', 'edgeStates',
                  'driving', 'actionStates', 'powerSupply', 'operatingMode', 'errors',
                  'safetyState')
CONNECTION_REQUIRED = ('headerId', 'timestamp', 'version', 'manufacturer', 'serialNumber',
                       'connectionState')
CONNECTION_STATES = ('ONLINE', 'OFFLINE', 'HIBERNATING', 'CONNECTION_BROKEN')


def _need(msg, fields: tuple[str, ...], what: str) -> None:
    if not isinstance(msg, dict):
        raise StateError(f'{what}: JSON 객체가 아님')
    missing = [f for f in fields if f not in msg]
    if missing:
        raise StateError(f'{what}: 필수 필드 없음 {missing}')


def _str(value, what: str) -> str:
    if not isinstance(value, str):
        raise TypeError(f'{what}는 문자열이어야 함({type(value).__name__})')
    return value


def _int(value, what: str) -> int:
    """정수 필드. bool·실수(1e400 = 무한대 포함)는 받지 않는다(#351)."""
    if isinstance(value, bool) or not isinstance(value, int):
        raise TypeError(f'{what}는 정수여야 함({type(value).__name__})')
    return value


def _finite(value, what: str) -> float:
    """실수 필드. 무한대·NaN은 받지 않는다(#352): status JSON에 Infinity가 실리지 않게."""
    if isinstance(value, bool):
        raise TypeError(f'{what}는 수여야 함(bool)')
    x = float(value)
    if not math.isfinite(x):
        raise ValueError(f'{what}가 유한한 수가 아님({value!r})')
    return x


def _view(world: World, msg: dict, what: str) -> AmrView:
    serial = _str(msg['serialNumber'], 'serialNumber')
    view = world.amrs.get(serial)
    if view is None:
        raise StateError(f'{what}: 모르는 로봇 {serial!r}')
    return view


# 형식이 틀린 메시지에서 날 수 있는 예외(#262). 모두 StateError로 바꿔 노드가 죽지 않게 한다.
# OverflowError: int(무한대)(#351)
_BAD = (KeyError, TypeError, ValueError, AttributeError, OverflowError)


def apply_state(world: World, msg: dict, now_ns: int) -> AmrView:
    """VDA `state` → 사본. 메시지가 틀리면 StateError(사본은 그대로).

    모든 값을 먼저 읽고 검사한 뒤에만 사본을 바꾼다(중간에 틀려도 사본 일부가 바뀌지 않게, #262).
    """
    _need(msg, STATE_REQUIRED, 'state')
    try:
        view = _view(world, msg, 'state')
        power, safety = msg['powerSupply'], msg['safetyState']
        actions = {_str(a['actionId'], 'actionId'): _str(a['actionStatus'], 'actionStatus')
                   for a in msg['actionStates']}
        errors = [(_str(e['errorType'], 'errorType'), _str(e['errorLevel'], 'errorLevel'))
                  for e in msg['errors']]
        rejected = {}
        for e in msg['errors']:
            if e['errorLevel'] != 'WARNING':
                continue
            for ref in e.get('errorReferences', []):
                if ref.get('referenceKey') == 'orderId':
                    rejected[_str(ref['referenceValue'], 'referenceValue')] = e['errorType']
        instant = {_str(a['actionId'], 'actionId'): _str(a['actionStatus'], 'actionStatus')
                   for a in msg.get('instantActionStates', [])}
        loads = [_str(ld['loadId'], 'loadId') for ld in msg.get('loads', []) if ld.get('loadId')]
        new = {
            'order_id': _str(msg['orderId'], 'orderId'),
            'order_update_id': _int(msg['orderUpdateId'], 'orderUpdateId'),
            'last_node_id': _str(msg['lastNodeId'], 'lastNodeId'),
            'driving': bool(msg['driving']),
            'action_states': actions, 'instant_states': instant, 'errors': errors, 'rejected_orders': rejected,
            'loads': loads,
            'soc': _finite(power['stateOfCharge'], 'stateOfCharge'), 'charging': bool(power['charging']),
            'estop': safety['activeEmergencyStop'] != 'NONE',
        }
        pos = msg.get('mobileRobotPosition')
        if pos is not None:
            new.update(x=_finite(pos['x'], 'x'), y=_finite(pos['y'], 'y'),
                       theta=_finite(pos.get('theta', 0.0), 'theta'),
                       map_id=_str(pos.get('mapId', ''), 'mapId'),
                       localized=bool(pos['localized']))
        else:
            new.update(localized=False, map_id='')
    except _BAD as e:
        raise StateError(f'state: 형식이 틀림 ({type(e).__name__}: {e})') from e

    for name, value in new.items():
        setattr(view, name, value)
    view.connection = 'ONLINE'          # state가 왔다 = 붙어 있음
    view.last_seen_ns = now_ns
    return view


def apply_connection(world: World, msg: dict, now_ns: int) -> AmrView:
    """VDA `connection`(last will 포함) → 사본. last_seen은 state로만 갱신한다."""
    _need(msg, CONNECTION_REQUIRED, 'connection')
    try:
        view = _view(world, msg, 'connection')
        state = msg['connectionState']
        if not isinstance(state, str) or state not in CONNECTION_STATES:
            raise ValueError(f'모르는 connectionState {state!r}')
    except _BAD as e:
        raise StateError(f'connection: 형식이 틀림 ({type(e).__name__}: {e})') from e
    view.connection = state
    return view


# ---- 사본 → 작업 판정 (§5.4) ----

def _last_node(world: World, task: Task) -> str:
    return world.slots[task.to_slot].vda_node_id


def _my_actions(view: AmrView, task: Task) -> dict[str, str]:
    prefix = f'{task.order_id}/'
    return {k: v for k, v in view.action_states.items() if k.startswith(prefix)}


def _failure(view: AmrView, task: Task) -> str:
    """이 order가 실패했으면 그 이유(errorType), 아니면 ''."""
    if task.order_id in view.rejected_orders:          # 로봇이 받지 않음(WARNING)
        return view.rejected_orders[task.order_id]
    if view.order_id != task.order_id:
        return ''
    serious = [t for t, lvl in view.errors if lvl in ('CRITICAL', 'FATAL')]
    if any(s == 'FAILED' for s in _my_actions(view, task).values()):
        return serious[0] if serious else 'ACTION_FAILED'
    if serious:                    # action 없는 order(GO_TO)의 주행 실패, FATAL
        return serious[0]
    return ''


def _succeeded(world: World, view: AmrView, task: Task) -> bool:
    if view.order_id != task.order_id or view.last_node_id != _last_node(world, task):
        return False
    return all(s == 'FINISHED' for s in _my_actions(view, task).values())


def _dropped(world: World, view: AmrView, task: Task) -> bool:
    """내린 순간: 붙인 작업이고, 로봇이 도착 자리 node에 닿았고, 이 order의 `drop` action이 시작됐고, loads에 이 파레트가 없다.

    action 이름 `drop`은 build_order가 도착 자리 node에 붙이는 action(`{orderId}/drop`)이다. 로봇 쪽 drop action은
    내림·뗌 뒤 칸에서 나오기까지 포함해 끝날 때 FINISHED가 되므로(eyetoarm_amr docking.py), FINISHED만 기다리면
    다 나온 뒤가 된다. 그래서 RUNNING·FINISHED·FAILED를 모두 받고, loads에서 빠진 것(뗌 확인)으로 내림을 안다.
    운반 중에는 drop이 WAITING이고 lastNodeId가 도착 node가 아니므로 이동 중 짐이 빠진 경우와 섞이지 않는다.
    """
    if task.kind != TaskKind.MOVE_PALLET or not task.attached or task.dropped:
        return False
    if view.order_id != task.order_id or view.last_node_id != _last_node(world, task):
        return False
    if view.action_states.get(f'{task.order_id}/drop') not in ('RUNNING', 'FINISHED', 'FAILED'):
        return False
    try:
        return load_id_of(world, task.pallet_id) not in view.loads
    except OrderBuildError:
        return False


def _attached(world: World, view: AmrView, task: Task) -> bool:
    if task.kind != TaskKind.MOVE_PALLET or task.attached:
        return False
    try:
        return load_id_of(world, task.pallet_id) in view.loads
    except OrderBuildError:
        return False


@dataclass(frozen=True)
class TaskEvent:
    """update_tasks가 바꾼 것 하나(기록·화면용)."""
    task_id: str
    kind: str          # RUNNING | ATTACHED | DETACHED | SUCCEEDED | FAILED
    reason: str = ''


def update_tasks(world: World, now_ns: int, accept_timeout_ns: int,
                 offline_grace_ns: int, skip_robots: frozenset[str] = frozenset()
                 ) -> list[TaskEvent]:
    """로봇에 보낸 작업(DISPATCHED·RUNNING)을 사본으로 판정해 상태를 바꾼다(§5.4).

    - 받음: state.orderId가 이 order → RUNNING
    - 붙음: loads에 이 파레트의 loadId → attached(파레트는 로봇 위)
    - 내림: 붙인 뒤 lastNodeId = 도착 node + drop action 시작(RUNNING·FINISHED·FAILED) + loads에서 빠짐
      → 위치만 도착 자리로(DETACHED, 상태는 성공·실패로 끝날 때)
    - 성공: lastNodeId = 마지막 node, 이 order의 action 모두 FINISHED
    - 실패: 거부(WARNING이 이 orderId를 참조), action FAILED, CRITICAL·FATAL 오류,
      수락 시간 초과(ACCEPT_TIMEOUT), RUNNING 중 state가 끊긴 지 오래(CONNECTION_LOST)
    """
    out: list[TaskEvent] = []
    for task in sorted(world.tasks.values(), key=lambda t: int(t.task_id[1:])):
        if task.state not in (T.DISPATCHED, T.RUNNING) or task.robot in skip_robots:
            continue                     # skip_robots: 재시작 뒤 아직 맞춰 보지 않은 로봇
        view = world.amrs.get(task.robot)
        if view is None:
            continue
        mine = view.order_id == task.order_id
        if task.state == T.DISPATCHED and mine:
            tasks.mark_running(task, now_ns)
            out.append(TaskEvent(task.task_id, 'RUNNING'))
        if (mine or task.state == T.RUNNING) and _attached(world, view, task):
            tasks.mark_attached(world, task)
            out.append(TaskEvent(task.task_id, 'ATTACHED'))
        # 내림: 같은 state로 바로 성공하면 예전처럼 succeed가 한 번에 내린다(사건 순서도 예전과 같게)
        done = task.state == T.RUNNING and not _failure(view, task) and _succeeded(world, view, task)
        if not done and task.state == T.RUNNING and _dropped(world, view, task) \
                and tasks.mark_dropped(world, task):
            out.append(TaskEvent(task.task_id, 'DETACHED'))

        reason = _failure(view, task)
        if not reason:
            if task.state == T.RUNNING and _succeeded(world, view, task):
                tasks.succeed(world, task, now_ns)
                out.append(TaskEvent(task.task_id, 'SUCCEEDED'))
                continue
            if task.state == T.DISPATCHED and now_ns - task.dispatched_ns > accept_timeout_ns:
                reason = 'ACCEPT_TIMEOUT'
            elif task.state == T.RUNNING and (view.last_seen_ns is None
                                              or now_ns - view.last_seen_ns > offline_grace_ns):
                reason = 'CONNECTION_LOST'
        if reason:
            tasks.fail(world, task, now_ns, reason)
            out.append(TaskEvent(task.task_id, 'FAILED', reason))
    return out


def finish_cancel(world: World, serial: str, order_id: str, now_ns: int,
                  reason: str = 'CANCELED_BY_STOP') -> list[TaskEvent]:
    """`cancelOrder`가 FINISHED가 된 뒤: 그 order의 작업을 최종 `state`로 한 번 판정한다(EA-08).

    취소하는 동안에는 남은 action이 먼저 FAILED로 보이고 돌던 동작은 끝까지 하므로, 그 사이에는
    판정하지 않고(update_tasks에서 뺌) 여기서 `loads`가 확정된 뒤 한 번에 본다.
    - 취소 직전에 이미 끝났으면 성공으로 둔다.
    - 파레트가 붙어 있으면 attached로 표시한다(이어서 STOPPING 규칙이 사용자 결정 대기로 보냄).
    - 이미 내렸으면(도착 node에서 drop 시작 뒤 loads에 없음) 위치를 도착 자리로 옮긴다. 이어 실패해도 다시 내리러 가지 않는다.
    - 그 밖에는 FAILED(`reason`)로 바꾼다. 이어서 STOPPING 규칙이 CANCELED로 정리한다.
    """
    out: list[TaskEvent] = []
    view = world.amrs.get(serial)
    if view is None:
        return out
    for task in sorted(world.tasks.values(), key=lambda t: int(t.task_id[1:])):
        if (task.robot != serial or task.order_id != order_id
                or task.state not in (T.DISPATCHED, T.RUNNING)):
            continue
        if _attached(world, view, task):
            tasks.mark_attached(world, task)
            out.append(TaskEvent(task.task_id, 'ATTACHED'))
        done = task.state == T.RUNNING and _succeeded(world, view, task)
        if not done and task.state == T.RUNNING and _dropped(world, view, task) \
                and tasks.mark_dropped(world, task):
            out.append(TaskEvent(task.task_id, 'DETACHED'))
        if done:
            tasks.succeed(world, task, now_ns)
            out.append(TaskEvent(task.task_id, 'SUCCEEDED'))
            continue
        tasks.fail(world, task, now_ns, reason)
        out.append(TaskEvent(task.task_id, 'FAILED', reason))
    return out
