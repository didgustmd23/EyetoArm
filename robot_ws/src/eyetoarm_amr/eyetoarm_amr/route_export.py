"""주문 길 내보내기(#721, A 제안): 길 그래프 주행이 펼친 길을 MQTT JSON으로 낸다. ROS 없음(단위시험 대상).

C 대시보드가 바탕에 길을 그리고, 통로 구간(navigate)에서는 Nav2 계획(/amr1/plan)을 겹쳐 그리게 하려는 것이다.
- 토픽: 기본 `eyetoarm/amr/<serialNumber>/order_route`(프로젝트 토픽 `eyetoarm/agent/…`와 같은 앞머리, VDA 토픽과 따로).
  설정 `order_route_topic`으로 바꾼다(`{serial}` 자리에 serialNumber).
- QoS 0, retained: 메시지마다 길 전체를 담은 스냅샷이라 하나 놓쳐도 다음 것으로 맞춰지고(VDA state와 같은 QoS),
  화면이 늦게 붙어도 마지막 길을 바로 받는다(E `eyetoarm/agent/status`처럼 retained).
- 비우기: 끝난 길도 끝 상태(done·failed·cancelled)로 retained에 남겨 다음 주행 길이 덮어쓴다. 연결부가 정상 종료하거나
  다시 시작해 브로커에 처음 붙을 때(아직 길을 보내지 않았으면) 빈 retained 메시지로 지운다(옛 실행의 길이 남지 않게).
- 보내기 실패는 주행을 막지 않는다. 실패는 경고 로그로 남기되, 같은 사유가 이어지면 처음 한 번만 남기고 다시 보내는
  데 성공할 때 그동안 못 보낸 수를 알린다(브로커가 꺼진 동안 단계마다 경고가 쌓이지 않게).
"""
from __future__ import annotations

import json
import threading
import time
from typing import Callable

from eyetoarm_amr import vda_messages as vm
from eyetoarm_amr.graph_drive import ROUTE_STATUSES, RouteUpdate

DEFAULT_ROUTE_TOPIC = 'eyetoarm/amr/{serial}/order_route'
SERIAL_SLOT = '{serial}'
ROUTE_QOS = 0
ROUTE_RETAIN = True
ROUTE_FORMAT_VERSION = '0.1'          # 가안(C·E와 형식을 맞추면 1.0)


def route_topic(template: str, serial: str) -> str:
    """설정 토픽에 serialNumber를 채운다. 비었거나 와일드카드(+ #)·$로 시작·빈 단계가 있으면 ValueError."""
    if not isinstance(template, str) or not template:
        raise ValueError('order_route_topic이 비어 있음')
    topic = template.replace(SERIAL_SLOT, serial)
    if '+' in topic or '#' in topic:
        raise ValueError(f'order_route_topic에 와일드카드(+ #)를 쓸 수 없음: {topic!r}')
    if topic.startswith('$'):
        raise ValueError(f'order_route_topic은 $로 시작할 수 없음(브로커 예약): {topic!r}')
    if any(level == '' for level in topic.split('/')):
        raise ValueError(f'order_route_topic에 빈 단계가 있음(앞뒤·연속 /): {topic!r}')
    return topic


class RouteExporter:
    """RouteUpdate → JSON → publish. GraphDriver on_route 자리에 `on_route`를 넣는다.

    부르는 스레드: on_route는 주행 스레드(order 실행), clear_if_idle은 MQTT 수신 스레드(연결됨), clear는 종료 스레드.
    셋이 같이 쓰는 값(headerId·보냄 여부·실패 기록)은 self._lock으로 지킨다. publish 호출도 잠금 안에서 해 retained
    지우기와 새 길이 엇갈려 새 길이 지워지지 않게 한다(paho publish는 막지 않고 바로 돌아옴).
    """

    def __init__(self, publish: Callable[[str, str, int, bool], None], topic: str, manufacturer: str, serial: str,
                 map_id: str, order_info: Callable[[], tuple[str, int]],
                 wall_clock: Callable[[], float] = time.time, warn: Callable[[str], None] = lambda _t: None,
                 info: Callable[[str], None] = lambda _t: None):
        """publish(topic, payload, qos, retain): 실패면 예외. order_info: 지금 (orderId, orderUpdateId).

        map_id: VDA agvPosition.mapId와 같은 값. wall_clock: timestamp용 벽시계(VDA state와 같은 형식).
        """
        self.topic = topic
        self._publish = publish
        self._manufacturer = manufacturer
        self._serial = serial
        self._map_id = map_id
        self._order_info = order_info
        self._wall = wall_clock
        self._warn = warn
        self._info = info
        self._headers = vm.HeaderCounter()
        self._lock = threading.Lock()
        self._route_sent = False           # 이번 실행에서 길을 한 번이라도 보냈는지(연결 때 지우기 판단)
        self._fail_reason = ''             # 이어지는 보내기 실패의 사유('' = 실패 중 아님)
        self._fail_count = 0               # 그 사유로 못 보낸 수

    # ── 만들기 ───────────────────────────────────────────────────────
    def build(self, update: RouteUpdate, header_id: int) -> dict:
        """알림 하나 → 메시지 사전(필드 설명은 _workspace/721_report.md 형식 초안)."""
        if update.status not in ROUTE_STATUSES:
            raise ValueError(f'모르는 길 상태 {update.status!r}')
        order_id, order_update_id = self._order_info()
        steps = update.steps
        return {
            'headerId': header_id,
            'timestamp': vm.iso_timestamp(self._wall()),
            'version': ROUTE_FORMAT_VERSION,
            'manufacturer': self._manufacturer,
            'serialNumber': self._serial,
            'orderId': order_id,
            'orderUpdateId': order_update_id,
            'mapId': self._map_id,
            'routeSeq': update.route_seq,
            'orderNodeId': update.order_node_id,
            'status': update.status,
            'currentStep': update.current_step,
            'nodes': [{'nodeId': n.node_id, 'x': n.x, 'y': n.y, 'theta': n.theta, 'kind': n.kind}
                      for n in update.nodes],
            'edges': [{'startNodeId': s.edge.start, 'endNodeId': s.edge.end, 'motion': s.kind,
                       'straight': s.edge.straight} for s in steps],
            'detail': update.detail,
        }

    # ── 보내기 ───────────────────────────────────────────────────────
    def on_route(self, update: RouteUpdate) -> None:
        """GraphDriver 알림 하나를 보낸다. 실패해도 예외를 올리지 않는다(경고 로그, 주행은 계속)."""
        with self._lock:
            try:
                payload = json.dumps(self.build(update, self._headers.next(self.topic)),
                                     ensure_ascii=False, allow_nan=False)
                self._publish(self.topic, payload, ROUTE_QOS, ROUTE_RETAIN)
            except Exception as exc:       # 내보내기 실패가 주행을 멈추지 않게(사유는 경고로 남김)
                self._failed(f'{type(exc).__name__}: {exc}', update)
                return
            self._route_sent = True
            self._recovered()

    def clear_if_idle(self) -> None:
        """브로커에 붙음: 이번 실행에서 아직 길을 보내지 않았으면 retained 길을 지운다(옛 실행의 길 치우기)."""
        with self._lock:
            if self._route_sent:
                return
            self._clear_locked('연결 때 옛 길 지우기')

    def clear(self) -> None:
        """정상 종료: retained 길을 지운다(빈 메시지). 실패는 경고만."""
        with self._lock:
            self._clear_locked('종료 때 길 지우기')

    def _clear_locked(self, what: str) -> None:
        """빈 retained 메시지 = 브로커의 retained 지우기(MQTT 3.1.1 §3.3.1.3). 잠금 쥔 채 부름."""
        try:
            self._publish(self.topic, '', ROUTE_QOS, True)
        except Exception as exc:           # 지우기 실패는 옛 길이 남을 뿐(주행 무관): 경고로 남김
            self._warn(f'주문 길 {what} 실패 {self.topic}: {type(exc).__name__}: {exc}')
            return
        self._info(f'주문 길 {what}: {self.topic}')

    def _failed(self, reason: str, update: RouteUpdate) -> None:
        """보내기 실패 기록. 사유가 바뀔 때만 경고를 남긴다(잠금 쥔 채)."""
        self._fail_count += 1
        if reason != self._fail_reason:
            self._fail_reason = reason
            self._warn(f'주문 길 내보내기 실패(주행은 계속) {self.topic} {update.order_node_id} {update.status}: '
                       f'{reason}. 같은 사유는 다시 보낼 때까지 따로 남기지 않음')

    def _recovered(self) -> None:
        """실패가 이어지다 보냄: 그동안 못 보낸 수를 남긴다(잠금 쥔 채)."""
        if self._fail_count:
            self._info(f'주문 길 내보내기 다시 됨 {self.topic}: 그동안 {self._fail_count}개 못 보냄'
                       f'(마지막 사유 {self._fail_reason})')
        self._fail_reason = ''
        self._fail_count = 0
