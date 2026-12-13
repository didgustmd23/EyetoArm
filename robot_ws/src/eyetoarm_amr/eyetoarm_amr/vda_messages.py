"""VDA 5050 3.0.0 메시지 검사·생성. ROS·MQTT에 의존하지 않는 순수 함수만 둔다(단위시험 대상).

필드 이름·필수 필드·열거값은 VDA5050 GitHub `main`(커밋 f480c40, 2026-11-11)의
`json_schemas/order.schema`·`state.schema`·`connection.schema`·`instantActions.schema`와 `VDA5050_EN.md`에서
확인한 것만 쓴다(사본: `_workspace/507_k/vda5050_f480c40/`, instantActions는 `_workspace/532_k/vda5050_f480c40/`). VDA 누리집 PDF와는 대조하지 않았다(계획서 §2.8.1 「확인 못 함」).
"""
from __future__ import annotations

import datetime as dt
import math
import threading
from dataclasses import dataclass

# ── 열거값(스키마에서 확인) ─────────────────────────────────────────────
BLOCKING_TYPES = ('NONE', 'SOFT', 'SINGLE', 'HARD')
ACTION_STATUSES = ('WAITING', 'INITIALIZING', 'RUNNING', 'PAUSED', 'RETRIABLE', 'FINISHED', 'FAILED')
ERROR_LEVELS = ('WARNING', 'URGENT', 'CRITICAL', 'FATAL')
OPERATING_MODES = ('STARTUP', 'AUTOMATIC', 'SEMIAUTOMATIC', 'INTERVENED', 'MANUAL', 'SERVICE', 'TEACH_IN')
EMERGENCY_STOPS = ('MANUAL', 'REMOTE', 'NONE')
CONNECTION_STATES = ('ONLINE', 'OFFLINE', 'HIBERNATING', 'CONNECTION_BROKEN')

# ── 필수 필드(스키마 `required`) ───────────────────────────────────────
ORDER_REQUIRED = ('headerId', 'timestamp', 'version', 'manufacturer', 'serialNumber',
                  'orderId', 'orderUpdateId', 'nodes', 'edges')
NODE_REQUIRED = ('nodeId', 'sequenceId', 'released', 'actions')
EDGE_REQUIRED = ('edgeId', 'sequenceId', 'released', 'actions')
ACTION_REQUIRED = ('actionId', 'actionType', 'blockingType')
NODE_POSITION_REQUIRED = ('x', 'y', 'mapId')
INSTANT_ACTIONS_REQUIRED = ('headerId', 'timestamp', 'version', 'manufacturer', 'serialNumber', 'actions')
INSTANT_BLOCKING_TYPE = 'NONE'     # instantActions.schema: blockingType 열거값은 NONE 하나(VDA5050_EN.md 6.2.1)

# ── 미리 정한 오류 종류(VDA5050_EN.md 6.6.5.4 표 9) ─────────────────────
VALIDATION_FAILURE = 'VALIDATION_FAILURE'          # WARNING
INVALID_ORDER_ACTION = 'INVALID_ORDER_ACTION'      # WARNING
OUTDATED_ORDER_UPDATE = 'OUTDATED_ORDER_UPDATE'    # WARNING
SAME_ORDER_UPDATE_ID = 'SAME_ORDER_UPDATE_ID'      # WARNING
OTHER_ORDER_ACTIVE = 'OTHER_ORDER_ACTIVE'          # WARNING
NO_ROUTE_TO_TARGET = 'NO_ROUTE_TO_TARGET'          # WARNING
NODE_UNREACHABLE = 'NODE_UNREACHABLE'              # CRITICAL
NO_ORDER_TO_CANCEL = 'NO_ORDER_TO_CANCEL'          # WARNING, 참조 cancelOrder의 actionId(6.1.3.2)
INVALID_INSTANT_ACTION = 'INVALID_INSTANT_ACTION'  # WARNING, 참조 instantAction의 actionId(6.2.1)
ORDER_UPDATE_FOLLOWING_CANCEL = 'ORDER_UPDATE_FOLLOWING_CANCEL'   # WARNING, 취소한 order의 갱신(6.1.3.1)
MOBILE_ROBOT_NOT_AVAILABLE = 'MOBILE_ROBOT_NOT_AVAILABLE'   # WARNING, 참조 orderId, 새 order를 받을 수 없는 동안(6.1.4.9)
# 동작 실패는 표 9에 해당 항목이 없어 이 프로젝트가 정한 이름이다(VDA 미리 정한 이름 아님).
ACTION_FAILED = 'ACTION_FAILED'
# 교대 구역 잠금 반납 호출이 예상 밖 예외로 끝남(WARNING, 참조 nodeId). 표 9에 해당 항목이 없어 이 프로젝트 이름(#595).
ZONE_LOCK_RELEASE_FAILED = 'ZONE_LOCK_RELEASE_FAILED'
# 교대 구역 임대 갱신 실패(예상 밖 예외·거절·LEASE_MISMATCH로 임대를 잃음). WARNING, 참조 zoneId·nodeId·reason.
# 표 9에 해당 항목이 없어 이 프로젝트 이름(이름·등급 가안: A 확정 필요).
ZONE_LOCK_RENEW_FAILED = 'ZONE_LOCK_RENEW_FAILED'
# 배터리로 그 order를 마칠 수 없어 거부(#809, A 결정 2026-12-13). WARNING, 참조 orderId.
# errorDescription에 필요·예상·여유·주행 m·초·잔량 숫자. 표 9에 해당 항목이 없어 이 프로젝트 이름.
INSUFFICIENT_BATTERY = 'INSUFFICIENT_BATTERY'

UINT32_MAX = 2**32 - 1


class OrderValidationError(ValueError):
    """`order`를 받을 수 없는 이유. error_type은 VDA 오류 종류."""

    def __init__(self, error_type: str, description: str, references: list[tuple[str, str]] | None = None):
        super().__init__(description)
        self.error_type = error_type
        self.description = description
        self.references = references or []


@dataclass(frozen=True)
class BaseInfo:
    """모든 메시지 머리에 들어가는 값(설정에서 옴)."""

    version: str
    manufacturer: str
    serial_number: str


def iso_timestamp(wall_s: float) -> str:
    """벽시계 초 → VDA `timestamp`(ISO8601, UTC, 밀리초, 끝 Z)."""
    t = dt.datetime.fromtimestamp(wall_s, tz=dt.timezone.utc)
    return t.strftime('%Y-%m-%dT%H:%M:%S.') + f'{t.microsecond // 1000:03d}Z'


class HeaderCounter:
    """토픽마다 `headerId`를 1씩 늘린다(VDA: 토픽별, 보낼 때마다 +1, uint32)."""

    def __init__(self):
        self._next: dict[str, int] = {}
        self._lock = threading.Lock()

    def next(self, topic: str) -> int:
        """이 토픽의 다음 headerId를 돌려준다(0부터, uint32를 넘으면 0으로)."""
        with self._lock:
            value = self._next.get(topic, 0)
            self._next[topic] = 0 if value >= UINT32_MAX else value + 1
            return value


def topic_prefix(interface_name: str, major_version: str, manufacturer: str, serial_number: str) -> str:
    """MQTT 토픽 앞부분 `interfaceName/majorVersion/manufacturer/serialNumber`."""
    return '/'.join((interface_name, major_version, manufacturer, serial_number))


# ── 형 검사 도우미 ───────────────────────────────────────────────────────
def _is_int(v) -> bool:
    """bool이 아닌 정수인지(JSON true가 정수로 통과하지 않게)."""
    return isinstance(v, int) and not isinstance(v, bool)


def _is_number(v) -> bool:
    """유한한 실수·정수인지."""
    return (isinstance(v, (int, float)) and not isinstance(v, bool)) and math.isfinite(v)


def _need(obj: dict, fields: tuple, where: str) -> None:
    """필수 필드가 모두 있는지 확인한다."""
    missing = [f for f in fields if f not in obj]
    if missing:
        raise OrderValidationError(VALIDATION_FAILURE, f'{where}: 필수 필드 없음 {missing}')


def _check_actions(actions, where: str) -> None:
    """action 목록의 필수 필드·형·blockingType을 확인한다."""
    if not isinstance(actions, list):
        raise OrderValidationError(VALIDATION_FAILURE, f'{where}.actions는 목록이어야 함')

    for i, act in enumerate(actions):
        here = f'{where}.actions[{i}]'
        if not isinstance(act, dict):
            raise OrderValidationError(VALIDATION_FAILURE, f'{here}는 객체여야 함')
        _need(act, ACTION_REQUIRED, here)

        if not isinstance(act['actionId'], str) or not isinstance(act['actionType'], str):
            raise OrderValidationError(VALIDATION_FAILURE, f'{here}: actionId·actionType은 문자열')
        if act['blockingType'] not in BLOCKING_TYPES:
            raise OrderValidationError(VALIDATION_FAILURE, f'{here}: blockingType {act["blockingType"]!r}')

        params = act.get('actionParameters', [])
        if not isinstance(params, list) or any(not isinstance(p, dict) or 'key' not in p or 'value' not in p
                                               for p in params):
            raise OrderValidationError(VALIDATION_FAILURE, f'{here}: actionParameters는 key·value 목록')


def validate_order(msg) -> None:
    """`order` 하나를 검사한다. 받을 수 없으면 OrderValidationError.

    검사: 필수 필드·형(스키마), node·edge·action 필수 필드, blockingType 열거값, nodePosition 필수 필드,
    sequenceId 중복, node → edge → node 차례(node로 시작·끝).
    """
    # 1) 최상위
    if not isinstance(msg, dict):
        raise OrderValidationError(VALIDATION_FAILURE, 'order는 JSON 객체여야 함')
    _need(msg, ORDER_REQUIRED, 'order')

    refs = [('orderId', str(msg.get('orderId'))), ('orderUpdateId', str(msg.get('orderUpdateId')))]
    try:
        if not _is_int(msg['headerId']) or not _is_int(msg['orderUpdateId']) or msg['orderUpdateId'] < 0:
            raise OrderValidationError(VALIDATION_FAILURE, 'headerId·orderUpdateId는 0 이상 정수')
        for key in ('timestamp', 'version', 'manufacturer', 'serialNumber', 'orderId'):
            if not isinstance(msg[key], str):
                raise OrderValidationError(VALIDATION_FAILURE, f'{key}는 문자열')
        if not isinstance(msg['nodes'], list) or not isinstance(msg['edges'], list):
            raise OrderValidationError(VALIDATION_FAILURE, 'nodes·edges는 목록')
        if not msg['nodes']:
            raise OrderValidationError(VALIDATION_FAILURE, 'nodes가 비어 있음')

        # 2) node
        seqs = []
        for i, node in enumerate(msg['nodes']):
            here = f'nodes[{i}]'
            if not isinstance(node, dict):
                raise OrderValidationError(VALIDATION_FAILURE, f'{here}는 객체')
            _need(node, NODE_REQUIRED, here)
            if not isinstance(node['nodeId'], str) or not _is_int(node['sequenceId']) \
                    or not isinstance(node['released'], bool):
                raise OrderValidationError(VALIDATION_FAILURE, f'{here}: nodeId·sequenceId·released 형')

            pos = node.get('nodePosition')
            if pos is not None:
                if not isinstance(pos, dict):
                    raise OrderValidationError(VALIDATION_FAILURE, f'{here}.nodePosition은 객체')
                _need(pos, NODE_POSITION_REQUIRED, f'{here}.nodePosition')
                if not _is_number(pos['x']) or not _is_number(pos['y']) or not isinstance(pos['mapId'], str) \
                        or ('theta' in pos and not _is_number(pos['theta'])):
                    raise OrderValidationError(VALIDATION_FAILURE, f'{here}.nodePosition 형')

            _check_actions(node['actions'], here)
            seqs.append((node['sequenceId'], 'node'))

        # 3) edge
        for i, edge in enumerate(msg['edges']):
            here = f'edges[{i}]'
            if not isinstance(edge, dict):
                raise OrderValidationError(VALIDATION_FAILURE, f'{here}는 객체')
            _need(edge, EDGE_REQUIRED, here)
            if not isinstance(edge['edgeId'], str) or not _is_int(edge['sequenceId']) \
                    or not isinstance(edge['released'], bool):
                raise OrderValidationError(VALIDATION_FAILURE, f'{here}: edgeId·sequenceId·released 형')
            _check_actions(edge['actions'], here)
            seqs.append((edge['sequenceId'], 'edge'))

        # 4) sequenceId 중복과 node → edge → node 차례
        numbers = [s for s, _ in seqs]
        if len(set(numbers)) != len(numbers):
            raise OrderValidationError(VALIDATION_FAILURE, 'sequenceId 중복')
        kinds = [k for _, k in sorted(seqs)]
        if kinds[0] != 'node' or kinds[-1] != 'node' or any(a == b for a, b in zip(kinds, kinds[1:])):
            raise OrderValidationError(VALIDATION_FAILURE, 'node와 edge가 번갈아 오지 않음(node로 시작·끝)')

    except OrderValidationError as exc:
        exc.references = exc.references or refs
        raise


class InstantActionError(ValueError):
    """`instantActions` 메시지 전체를 받을 수 없는 이유(머리·actions 목록이 틀림). 개별 action 문제는 아님."""


def check_instant_actions_message(msg) -> list:
    """`instantActions` 머리를 검사하고 actions 목록을 돌려준다. 머리가 틀리면 InstantActionError.

    검사: 필수 6필드(스키마 `required`)와 형. 개별 action은 check_instant_action으로 하나씩 본다
    (한 action이 틀려도 다른 action은 처리할 수 있게).
    """
    if not isinstance(msg, dict):
        raise InstantActionError('instantActions는 JSON 객체여야 함')
    missing = [f for f in INSTANT_ACTIONS_REQUIRED if f not in msg]
    if missing:
        raise InstantActionError(f'instantActions: 필수 필드 없음 {missing}')
    if not _is_int(msg['headerId']) or msg['headerId'] < 0:
        raise InstantActionError('headerId는 0 이상 정수')
    for key in ('timestamp', 'version', 'manufacturer', 'serialNumber'):
        if not isinstance(msg[key], str):
            raise InstantActionError(f'{key}는 문자열')
    if not isinstance(msg['actions'], list):
        raise InstantActionError('actions는 목록')
    return msg['actions']


def check_instant_action(act) -> str:
    """instant action 하나의 형을 검사한다. 맞으면 '', 틀리면 이유(설명 문자열).

    스키마: 필수 actionId·actionType·blockingType(문자열), blockingType은 NONE만, actionParameters는 key(문자열)·value 목록.
    """
    if not isinstance(act, dict):
        return 'action은 객체여야 함'
    missing = [f for f in ACTION_REQUIRED if f not in act]
    if missing:
        return f'필수 필드 없음 {missing}'
    if not isinstance(act['actionId'], str) or not act['actionId'] or not isinstance(act['actionType'], str):
        return 'actionId(비지 않은 문자열)·actionType은 문자열'
    if act['blockingType'] != INSTANT_BLOCKING_TYPE:
        return f'instant action의 blockingType은 NONE만(받은 값 {act["blockingType"]!r})'
    if 'actionDescriptor' in act and not isinstance(act['actionDescriptor'], str):
        return 'actionDescriptor는 문자열'
    params = act.get('actionParameters', [])
    if not isinstance(params, list) or any(not isinstance(p, dict) or not isinstance(p.get('key'), str)
                                           or 'value' not in p for p in params):
        return 'actionParameters는 key(문자열)·value 목록'
    return ''


def make_error(error_type: str, level: str, description: str,
               references: list[tuple[str, str]] | None = None) -> dict:
    """VDA `error` 하나(필수 errorType·errorLevel, 선택 errorReferences·errorDescription)."""
    if level not in ERROR_LEVELS:
        raise ValueError(f'errorLevel {level!r}')

    err = {'errorType': error_type, 'errorLevel': level, 'errorDescription': description}
    if references:
        err['errorReferences'] = [{'referenceKey': k, 'referenceValue': v} for k, v in references]
    return err


def build_state(header_id: int, timestamp: str, base: BaseInfo, order: dict, *,
                loads: list[dict], power: dict, position: dict | None,
                operating_mode: str = 'AUTOMATIC', emergency_stop: str = 'NONE',
                field_violation: bool = False, paused: bool | None = None,
                instant_action_states: list[dict] | None = None) -> dict:
    """VDA `state`를 만든다. order는 OrderRunner.snapshot()의 사전.

    필수 필드 18개를 모두 채우고, 선택 필드는 아는 값만 넣는다(mobileRobotPosition·loads·paused).
    """
    if operating_mode not in OPERATING_MODES or emergency_stop not in EMERGENCY_STOPS:
        raise ValueError('operatingMode·activeEmergencyStop 열거값')

    state = {
        'headerId': header_id,
        'timestamp': timestamp,
        'version': base.version,
        'manufacturer': base.manufacturer,
        'serialNumber': base.serial_number,
        'orderId': order['orderId'],
        'orderUpdateId': order['orderUpdateId'],
        'lastNodeId': order['lastNodeId'],
        'lastNodeSequenceId': order['lastNodeSequenceId'],
        'nodeStates': order['nodeStates'],
        'edgeStates': order['edgeStates'],
        'driving': order['driving'],
        'actionStates': order['actionStates'],
        'instantActionStates': instant_action_states or [],   # 받은 instant action 전부(재시작 전까지, 6.6.9)
        'powerSupply': power,
        'operatingMode': operating_mode,
        'errors': order['errors'],
        'safetyState': {'activeEmergencyStop': emergency_stop, 'fieldViolation': field_violation},
        'loads': loads,
    }

    if position is not None:
        state['mobileRobotPosition'] = position
    if paused is not None:
        state['paused'] = paused
    return state


def build_connection(header_id: int, timestamp: str, base: BaseInfo, connection_state: str) -> dict:
    """VDA `connection`(필수 6필드)."""
    if connection_state not in CONNECTION_STATES:
        raise ValueError(f'connectionState {connection_state!r}')

    return {'headerId': header_id, 'timestamp': timestamp, 'version': base.version,
            'manufacturer': base.manufacturer, 'serialNumber': base.serial_number,
            'connectionState': connection_state}


def power_supply(percentage_0_1: float, charging: bool) -> dict:
    """BatteryState.percentage(0~1) → VDA `powerSupply`(stateOfCharge 0~100 %, charging)."""
    soc = percentage_0_1 * 100.0 if _is_number(percentage_0_1) else 0.0
    return {'stateOfCharge': max(0.0, min(100.0, soc)), 'charging': bool(charging)}


def mobile_robot_position(x: float, y: float, theta: float, map_id: str, localized: bool) -> dict:
    """VDA `mobileRobotPosition`(필수 x·y·theta·mapId·localized, theta는 −π~π로 맞춤)."""
    wrapped = math.atan2(math.sin(theta), math.cos(theta))
    return {'x': x, 'y': y, 'theta': wrapped, 'mapId': map_id, 'localized': bool(localized)}
