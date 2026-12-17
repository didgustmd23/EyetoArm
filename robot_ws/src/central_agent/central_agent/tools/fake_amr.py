"""가짜 이동 로봇 (작업계획 12/5): VDA 5050 3.0.0 `order`를 받아 정해진 시간 뒤 결과를 `state`로 낸다.

담당자 A의 진짜 연결부(eyetoarm_amr) 없이 E를 단독으로 시험하려고 만든 것이다. 로봇 쪽 규칙
(상세설계 §5.4, EA-04 A 회신)을 흉내 낸다:
- 실행 중 다른 order → 거부(OTHER_ORDER_ACTIVE, WARNING, errorReferences에 orderId). state.orderId는 그대로.
- node마다 주행(drive_s) → 도착(lastNodeId) → 그 node의 action을 차례로(action_s).
  `pick` 성공 → loads에 loadId, `drop` 성공 → loads에서 뺌, `startCharging` → 충전 시작.
- `instantActions`의 `stopCharging` → 충전 멈춤.
- `instantActions`의 `cancelOrder`(EA-08) → A 연결부처럼: 남은 action은 FAILED, 돌던 동작은 끝까지 하고
  멈춘 뒤 `instantActionStates`가 FINISHED. 실행 중 order가 없거나 orderId가 다르면 FAILED + `NO_ORDER_TO_CANCEL`.
- 실패 시나리오(--fail): reject(받지 않음) · pick(붙이기 실패, 안 듦) · drive(든 뒤 주행 실패).
  실패하면 남은 action을 모두 FAILED로 하고 CRITICAL 오류(ACTION_FAILED·NODE_UNREACHABLE)를 낸다.
- 배터리: 주행·정지 중 줄고 충전 중 오른다. state는 1 s마다, connection은 retained + last will.

실행:  ros2 run central_agent fake_amr                 # 성공만
       ros2 run central_agent fake_amr --fail pick --fail-count 1
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import queue
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

VDA_VERSION = '3.0.0'
KNOWN_ACTIONS = ('pick', 'drop', 'startCharging', 'stopCharging')
FAIL_MODES = ('none', 'reject', 'pick', 'drive')


def iso_timestamp(wall_s: float) -> str:
    t = dt.datetime.fromtimestamp(wall_s, tz=dt.timezone.utc)
    return t.strftime('%Y-%m-%dT%H:%M:%S.') + f'{t.microsecond // 1000:03d}Z'


@dataclass
class Settings:
    manufacturer: str = 'eyetoarm'
    serial: str = 'amr_1'
    drive_s: float = 3.0
    action_s: float = 2.0
    soc: float = 90.0                 # %
    drive_pct_per_s: float = 0.05
    idle_pct_per_s: float = 0.005
    charge_pct_per_s: float = 1.0
    fail: str = 'none'
    fail_count: int = 0               # 실패시킬 order 수(0 = 실패 없음, -1 = 매번)
    start_node: str = 'n_park'
    nodes: dict[str, tuple[float, float]] = field(default_factory=dict)   # nodeId -> (x, y)


class FakeAmr:
    """MQTT 없는 가짜 로봇. step(dt)로 시간을 흘리고 state()로 VDA state를 얻는다."""

    def __init__(self, s: Settings) -> None:
        self.s = s
        self.order_id, self.last_node, self.last_seq = '', s.start_node, 0
        self.x, self.y = s.nodes.get(s.start_node, (0.0, 0.0))
        self.soc, self.charging, self.driving = s.soc, False, False
        self.loads: list[str] = []
        self.actions: list[dict] = []          # actionStates
        self.errors: list[dict] = []
        self.instant: list[dict] = []          # instantActionStates
        self._cancel_id = ''                   # 멈추는 중인 cancelOrder의 actionId
        self.node_states: list[dict] = []
        self._plan: list[tuple[str, dict, float]] = []   # (kind, item, 남은 초)
        self._failing = False
        self._fails_left = s.fail_count
        self.headers: dict[str, int] = {}
        self.log: list[str] = []

    # ---- 받기 ----

    def on_order(self, msg: dict) -> None:
        oid = msg.get('orderId', '')
        ref = [{'referenceKey': 'orderId', 'referenceValue': oid}]
        if self._plan:
            return self._reject('OTHER_ORDER_ACTIVE', f'실행 중 {self.order_id}', ref)
        for n in msg.get('nodes', []):
            for a in n.get('actions', []):
                if a.get('actionType') not in KNOWN_ACTIONS:
                    return self._reject('INVALID_ORDER_ACTION', a.get('actionType'), ref)
            if n.get('nodeId') not in self.s.nodes:
                return self._reject('NO_ROUTE_TO_TARGET', n.get('nodeId'), ref)
        fail_now = self._use_failure()
        if fail_now and self.s.fail == 'reject':
            return self._reject('INVALID_ORDER_ACTION', '시나리오: 받지 않음', ref)
        self._failing = fail_now
        self.order_id, self.errors = oid, []
        nodes = sorted(msg['nodes'], key=lambda n: n['sequenceId'])
        self.node_states = [{'nodeId': n['nodeId'], 'sequenceId': n['sequenceId'],
                             'released': n['released']} for n in nodes]
        self.actions = [{'actionId': a['actionId'], 'actionType': a['actionType'],
                         'actionStatus': 'WAITING'} for n in nodes for a in n['actions']]
        self._plan = []
        for n in nodes:
            if n['nodeId'] != self.last_node or self._plan:
                self._plan.append(('drive', n, self.s.drive_s))
            self._plan.append(('arrive', n, 0.0))
            for a in n['actions']:
                self._plan.append(('action', a, self.s.action_s))
        self.log.append(f'order {oid} 받음 ({len(nodes)} node, 실패 {self._failing})')

    def on_instant_actions(self, msg: dict) -> None:
        for a in msg.get('actions', []):
            if a.get('actionType') == 'stopCharging':
                self.charging = False
                self.log.append('충전 멈춤(stopCharging)')
            elif a.get('actionType') == 'cancelOrder':
                self._cancel_order(a)

    def _cancel_order(self, a: dict) -> None:
        aid = a['actionId']
        oid = next((p['value'] for p in a.get('actionParameters', []) if p['key'] == 'orderId'), '')
        if not self._plan or (oid and oid != self.order_id) or self._cancel_id:
            self.instant.append({'actionId': aid, 'actionType': 'cancelOrder',
                                 'actionStatus': 'FAILED'})
            self.errors = (self.errors + [{'errorType': 'NO_ORDER_TO_CANCEL',
                                           'errorLevel': 'WARNING', 'errorDescription': '취소할 order 없음',
                                           'errorReferences': [{'referenceKey': 'actionId',
                                                                'referenceValue': aid}]}])[-5:]
            self.log.append(f'cancelOrder {aid} 거절(NO_ORDER_TO_CANCEL)')
            return
        kind, item, _ = self._plan[0]
        running = kind == 'action' and any(
            st['actionId'] == item['actionId'] and st['actionStatus'] == 'RUNNING'
            for st in self.actions)
        for st in self.actions:                    # 시작 안 한 action은 FAILED(VDA 6.1.3)
            if st['actionStatus'] in ('WAITING', 'INITIALIZING'):
                st['actionStatus'] = 'FAILED'
        self._plan = self._plan[:1] if running else []     # 돌던 동작은 끝까지
        self.driving = False
        self.node_states = []
        self._cancel_id = aid
        self.instant.append({'actionId': aid, 'actionType': 'cancelOrder',
                             'actionStatus': 'RUNNING'})
        self.log.append(f'cancelOrder {aid}: {self.order_id} 멈추는 중')

    def _use_failure(self) -> bool:
        if self.s.fail == 'none' or self._fails_left == 0:
            return False
        if self._fails_left > 0:
            self._fails_left -= 1
        return True

    def _reject(self, error_type: str, what, refs: list[dict]) -> None:
        self.errors = (self.errors + [{'errorType': error_type, 'errorLevel': 'WARNING',
                                       'errorDescription': str(what),
                                       'errorReferences': refs}])[-5:]
        self.log.append(f'order 거부 {error_type}: {what}')

    # ---- 시간 흐름 ----

    def step(self, dt_s: float) -> None:
        self._step(dt_s)
        if self._cancel_id and not self._plan:     # 움직임·동작이 모두 멈춤 → cancelOrder FINISHED
            for st in self.instant:
                if st['actionId'] == self._cancel_id:
                    st['actionStatus'] = 'FINISHED'
            self.log.append(f'cancelOrder {self._cancel_id} 끝')
            self._cancel_id = ''

    def _step(self, dt_s: float) -> None:
        self._battery(dt_s)
        left = dt_s
        while self._plan and left >= 0:
            kind, item, remain = self._plan[0]
            if kind == 'drive':
                self.driving = True
                if self._failing and self.s.fail == 'drive' and self.loads:
                    return self._fail('NODE_UNREACHABLE', f'{item["nodeId"]}로 못 감')
            if remain > left:
                self._plan[0] = (kind, item, remain - left)
                if kind == 'action':
                    self._set(item['actionId'], 'RUNNING')
                return
            left -= remain
            self._plan.pop(0)
            if kind == 'drive':
                self.driving = False
            elif kind == 'arrive':
                self.last_node, self.last_seq = item['nodeId'], item['sequenceId']
                self.x, self.y = self.s.nodes[item['nodeId']]
                self.node_states = [n for n in self.node_states
                                    if n['sequenceId'] > item['sequenceId']]
            elif not self._do_action(item):
                return

    def _do_action(self, a: dict) -> bool:
        at = a['actionType']
        if self._failing and self.s.fail == 'pick' and at == 'pick':
            self._fail('ACTION_FAILED', 'pick 실패(시나리오)', a['actionId'])
            return False
        load = next((p['value'] for p in a.get('actionParameters', [])
                     if p['key'] == 'loadId'), '')
        if at == 'pick' and load:
            self.loads.append(load)
        elif at == 'drop' and load in self.loads:
            self.loads.remove(load)
        elif at == 'startCharging':
            self.charging = True
        self._set(a['actionId'], 'FINISHED')
        if not self._plan:
            self.log.append(f'order {self.order_id} 끝(성공)')
        return True

    def _fail(self, error_type: str, why: str, action_id: str = '') -> None:
        for st in self.actions:
            if st['actionStatus'] in ('WAITING', 'INITIALIZING', 'RUNNING'):
                st['actionStatus'] = 'FAILED'
        refs = [{'referenceKey': 'actionId', 'referenceValue': action_id}] if action_id else []
        self.errors = (self.errors + [{'errorType': error_type, 'errorLevel': 'CRITICAL',
                                       'errorDescription': why, 'errorReferences': refs}])[-5:]
        self._plan, self.driving = [], False
        self.log.append(f'order {self.order_id} 실패 {error_type}')

    def _set(self, action_id: str, status: str) -> None:
        for st in self.actions:
            if st['actionId'] == action_id:
                st['actionStatus'] = status

    def _battery(self, dt_s: float) -> None:
        if self.charging:
            self.soc = min(100.0, self.soc + self.s.charge_pct_per_s * dt_s)
        else:
            rate = self.s.drive_pct_per_s if self.driving else self.s.idle_pct_per_s
            self.soc = max(0.0, self.soc - rate * dt_s)

    # ---- 내기 ----

    def _header(self, topic: str, wall_s: float) -> dict:
        n = self.headers.get(topic, 0)
        self.headers[topic] = n + 1
        return {'headerId': n, 'timestamp': iso_timestamp(wall_s), 'version': VDA_VERSION,
                'manufacturer': self.s.manufacturer, 'serialNumber': self.s.serial}

    def state(self, wall_s: float) -> dict:
        return {**self._header('state', wall_s),
                'orderId': self.order_id, 'orderUpdateId': 0, 'lastNodeId': self.last_node,
                'lastNodeSequenceId': self.last_seq, 'nodeStates': list(self.node_states),
                'edgeStates': [], 'driving': self.driving,
                'actionStates': [dict(a) for a in self.actions],
                'instantActionStates': [dict(a) for a in self.instant],
                'powerSupply': {'stateOfCharge': round(self.soc, 2), 'charging': self.charging},
                'operatingMode': 'AUTOMATIC', 'errors': list(self.errors),
                'safetyState': {'activeEmergencyStop': 'NONE', 'fieldViolation': False},
                'loads': [{'loadId': x} for x in self.loads],
                'mobileRobotPosition': {'x': self.x, 'y': self.y, 'theta': 0.0, 'mapId': 'map',
                                        'localized': True}}

    def connection(self, wall_s: float, state: str) -> dict:
        return {**self._header('connection', wall_s), 'connectionState': state}


class Runner:
    """MQTT와 가짜 로봇 사이(#268). paho 스레드는 inbox에 넣기만 하고, 가짜 로봇은 cycle()을
    부르는 한 스레드(주 루프)만 바꾼다. 그래서 step()이 _plan을 읽는 사이 on_order가 목록을
    바꾸거나, 로그를 찍고 지우는 사이 줄이 사라지는 일이 없다.
    """

    def __init__(self, amr: FakeAmr) -> None:
        self.amr = amr
        self.inbox: queue.Queue[tuple[str, dict | None]] = queue.Queue()

    def on_message(self, topic: str, payload: bytes) -> None:
        """paho 스레드에서 부름: 큐에 넣기만."""
        try:
            body = json.loads(payload)
        except ValueError:
            return
        if isinstance(body, dict):
            self.inbox.put((topic, body))

    def on_connected(self) -> None:
        """paho 스레드에서 부름: ONLINE 알림도 주 루프가 만든다(headerId 카운터를 한 스레드만)."""
        self.inbox.put(('__connected__', None))

    def cycle(self, dt_s: float, wall_s: float) -> tuple[list[tuple[str, dict, int, bool]],
                                                         list[str]]:
        """주 루프에서 부름: 받은 메시지 처리 → 시간 흐름 → 보낼 것(이름, 내용, qos, retain)과 로그."""
        out = []
        while True:
            try:
                topic, body = self.inbox.get_nowait()
            except queue.Empty:
                break
            if topic == '__connected__':
                out.append(('connection', self.amr.connection(wall_s, 'ONLINE'), 1, True))
            elif topic.endswith('/order'):
                self.amr.on_order(body)
            elif topic.endswith('/instantActions'):
                self.amr.on_instant_actions(body)
        self.amr.step(dt_s)
        out.append(('state', self.amr.state(wall_s), 0, False))
        lines, self.amr.log = self.amr.log, []
        return out, lines


def nodes_from_config(config_dir: str) -> dict[str, tuple[float, float]]:
    """E 자리 표(slots.yaml)의 vda_node_id → 좌표. 진짜 로봇은 D 지도에서 읽는다."""
    from central_agent.config import load_config
    return {s.vda_node_id: (s.x, s.y) for s in load_config(config_dir).slots.values()}


def park_node(config_dir: str) -> str:
    """설정의 대기 자리 node(planner가 로봇을 보내는 자리와 같은 규칙: 운반 대상인 첫 PARK 자리).

    대기 자리가 없으면 예전 기본값 n_park를 돌려준다. 지도에 없는 node에서 시작하면 E가 첫 order로
    로봇을 대기 자리에 보내므로(E-18), 가짜 로봇도 진짜 대기 자리에서 시작해야 첫 order가 일감이 된다.
    """
    from central_agent.config import load_config
    for s in load_config(config_dir).slots.values():
        if s.kind == 'PARK' and s.transport:
            return s.vda_node_id
    return 'n_park'


def _default_config_dir() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return str(Path(get_package_share_directory('central_agent')) / 'config')
    except Exception:
        return str(Path(__file__).resolve().parents[2] / 'config')


def main(argv: list[str] | None = None) -> None:
    import paho.mqtt.client as mqtt

    ap = argparse.ArgumentParser(description='가짜 이동 로봇(VDA 5050 over MQTT)')
    ap.add_argument('--host', default='localhost')
    ap.add_argument('--port', type=int, default=1883)
    ap.add_argument('--manufacturer', default='eyetoarm')
    ap.add_argument('--serial', default='amr_1')
    ap.add_argument('--config-dir', default=_default_config_dir())
    ap.add_argument('--drive-s', type=float, default=3.0)
    ap.add_argument('--action-s', type=float, default=2.0)
    ap.add_argument('--soc', type=float, default=90.0)
    ap.add_argument('--charge-pct-per-s', type=float, default=1.0)
    ap.add_argument('--fail', choices=FAIL_MODES, default='none')
    ap.add_argument('--fail-count', type=int, default=1, help='실패시킬 order 수(-1 = 매번)')
    ap.add_argument('--state-period-s', type=float, default=1.0)
    ap.add_argument('--start-node', default='', help='시작 node(비우면 설정의 대기 자리)')
    argv = sys.argv[1:] if argv is None else argv
    if '--ros-args' in argv:                       # launch가 붙이는 ROS 인자는 쓰지 않음
        argv = argv[:argv.index('--ros-args')]
    a = ap.parse_args(argv)
    s = Settings(a.manufacturer, a.serial, a.drive_s, a.action_s, a.soc,
                 charge_pct_per_s=a.charge_pct_per_s, fail=a.fail,
                 fail_count=a.fail_count if a.fail != 'none' else 0,
                 nodes=nodes_from_config(a.config_dir),
                 start_node=a.start_node or park_node(a.config_dir))
    amr = FakeAmr(s)
    runner = Runner(amr)
    prefix = f'vda5050/v3/{s.manufacturer}/{s.serial}'
    client = mqtt.Client(client_id=f'fake_amr_{s.serial}', clean_session=True)
    client.will_set(f'{prefix}/connection', json.dumps(amr.connection(time.time(),
                                                                      'CONNECTION_BROKEN')),
                    qos=1, retain=True)

    def on_message(_c, _u, msg):                   # paho 스레드: 큐에 넣기만(#268)
        runner.on_message(msg.topic, msg.payload)

    def on_connect(c, _u, _f, rc):                 # paho 스레드: 구독하고 알림만 넣음
        c.subscribe([(f'{prefix}/order', 0), (f'{prefix}/instantActions', 0)])
        runner.on_connected()

    client.on_message, client.on_connect = on_message, on_connect
    client.connect(a.host, a.port, keepalive=30)
    client.loop_start()
    print(f'fake_amr {prefix}: node {len(s.nodes)}개, 실패 시나리오 {s.fail}({s.fail_count})',
          flush=True)
    last = time.monotonic()
    try:
        while True:
            time.sleep(a.state_period_s)
            now = time.monotonic()
            out, lines = runner.cycle(now - last, time.time())
            last = now
            for name, body, qos, retain in out:
                client.publish(f'{prefix}/{name}', json.dumps(body), qos=qos, retain=retain)
            for line in lines:
                print(f'fake_amr: {line}', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        client.publish(f'{prefix}/connection', json.dumps(amr.connection(time.time(),
                                                                         'OFFLINE')),
                       qos=1, retain=True)
        client.loop_stop()
        client.disconnect()


if __name__ == '__main__':
    main()
