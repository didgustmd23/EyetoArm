"""VDA 연결부의 MQTT·ROS 밖 부분: order·instantActions 받기, state·connection 만들기와 보내기 시점. 단위시험 대상.

MQTT 발행은 `publish(topic, payload_text, qos, retain)` 함수로만 한다(시험에서 가짜).
QoS: order·instantActions·state는 0, connection은 1·retained(VDA5050_EN.md 4.1, 6.x connection 절).
"""
from __future__ import annotations

import json
import threading
import time
from dataclasses import dataclass
from typing import Callable

from eyetoarm_amr import vda_messages as vm
from eyetoarm_amr.docking import UnderPallet
from eyetoarm_amr.instant_actions import InstantActions
from eyetoarm_amr.order_runner import OrderRunner, Outcome


@dataclass(frozen=True)
class TopicConfig:
    """MQTT 토픽 앞부분. 기본값은 12/2 확정(안건 11) `vda5050/v3/eyetoarm/amr_1`."""

    interface_name: str = 'vda5050'        # 12/2 확정
    major_version: str = 'v3'
    manufacturer: str = 'eyetoarm'         # 12/2 확정
    serial_number: str = 'amr_1'           # 12/2 확정

    def topic(self, name: str) -> str:
        """`interfaceName/majorVersion/manufacturer/serialNumber/name`."""
        return vm.topic_prefix(self.interface_name, self.major_version, self.manufacturer, self.serial_number) + '/' + name


@dataclass
class Sources:
    """state에 들어갈, 다른 노드에서 오는 값을 읽는 함수들."""

    loads: Callable[[], list[dict]] = lambda: []
    power: Callable[[], dict] = lambda: vm.power_supply(0.0, False)
    position: Callable[[], dict | None] = lambda: None


class ConnectorCore:
    """order를 받아 실행 스레드에 넘기고, 사건마다·주기마다 state를 보낸다."""

    def __init__(self, topics: TopicConfig, base: vm.BaseInfo, runner_factory: Callable[[Callable[[], None]], OrderRunner],
                 publish: Callable[[str, str, int, bool], None], sources: Sources,
                 wall_clock: Callable[[], float] = time.time, start_thread: Callable[[Callable[[], None]], None] | None = None,
                 run_action: Callable[[str, str, dict], Outcome] | None = None,
                 stop_charging_service: str = 'battery/stop_charging', under_pallet: UnderPallet | None = None,
                 zone_lock_errors: Callable[[], list[dict]] = lambda: []):
        """runner_factory(on_change)로 OrderRunner를 만든다(on_change = state 보내기).

        start_thread: order 실행·instant action 서비스 호출을 띄우는 함수(기본은 데몬 스레드, 시험에서는 바로 실행).
        run_action·stop_charging_service: instant action `stopCharging`이 부를 동작 함수와 서비스 이름
        (order의 `stopCharging`과 같은 것, settings.action_map). run_action이 없으면 stopCharging은 FAILED.
        under_pallet: 파레트 밑 표시(BA-05). 켜져 있으면 그 FATAL 오류를 state `errors`에 더한다
        (order 거부는 OrderRunner가 Ports.order_block으로 함).
        zone_lock_errors: 교대 구역 임대 갱신 실패 경고(잠금 클라이언트가 구역마다 하나 들고 있음). 기본은 없음.
        """
        self.topics = topics
        self.base = base
        self._publish = publish
        self._sources = sources
        self._wall = wall_clock
        self._headers = vm.HeaderCounter()
        self._send_lock = threading.Lock()
        self.under_pallet = under_pallet or UnderPallet()
        self._zone_lock_errors = zone_lock_errors
        self.runner = runner_factory(self.publish_state)
        self._start = start_thread or (lambda fn: threading.Thread(target=fn, name='vda_order', daemon=True).start())
        self.instant = InstantActions(self.runner, run_action or _no_action_port, stop_charging_service,
                                      self.publish_state, self._start)

    # ── 받기 ─────────────────────────────────────────────────────────
    def on_order_payload(self, payload: bytes | str) -> bool:
        """MQTT `order` 한 개. 받아 들이면 실행을 띄우고 True."""
        try:
            msg = json.loads(payload)
        except (ValueError, UnicodeDecodeError) as exc:
            # JSON이 아니면 order로 볼 수 없다: VALIDATION_FAILURE로 거부
            msg = {'_bad_json': str(exc)}

        accepted = self.runner.receive(msg)
        if accepted:
            self._start(self.runner.run)
        return accepted

    def on_mqtt_message(self, topic: str, payload: bytes | str) -> bool:
        """구독한 토픽의 메시지를 order·instantActions 받기로 나눈다. 모르는 토픽이면 False."""
        if topic == self.topics.topic('order'):
            self.on_order_payload(payload)
            return True
        if topic == self.topics.topic('instantActions'):
            self.on_instant_actions_payload(payload)
            return True
        return False

    def on_instant_actions_payload(self, payload: bytes | str) -> None:
        """MQTT `instantActions` 한 개. JSON이 아니면 VALIDATION_FAILURE(참조 topic instantActions)."""
        try:
            msg = json.loads(payload)
        except (ValueError, UnicodeDecodeError) as exc:
            # 해석 실패는 그 자리에서 VALIDATION_FAILURE(설명에 원래 예외, #551). 머리 검사로 넘기면 「필수 필드 없음」이 됨
            self.runner.add_error(vm.make_error(vm.VALIDATION_FAILURE, 'WARNING',
                                                f'instantActions JSON 해석 실패 {type(exc).__name__}: {exc}',
                                                [('topic', 'instantActions')]))
            self.publish_state()
            return
        self.instant.receive(msg)

    def clear_under_pallet(self) -> tuple[bool, str]:
        """사용자 확인: 파레트 밑 표시를 끈다(실제 위치는 사람이 확인). 끄면 state를 보낸다."""
        if not self.under_pallet.clear():
            return False, '파레트 밑 상태가 아님(바꾼 것 없음)'
        self.publish_state()
        return True, '파레트 밑 상태 풂: 새 order를 받음'

    # ── 보내기 ─────────────────────────────────────────────────────────
    def build_state(self) -> dict:
        """지금 state 한 개. errors = order 처리 오류 + 파레트 밑 FATAL(켜져 있을 때, 개수 상한과 따로 늘 보임)
        + 교대 구역 임대 갱신 실패 경고(구역마다 하나, 새 order로 지우지 않음 — 잠금 클라이언트가 지움)."""
        order = self.runner.snapshot()
        order['errors'] = order['errors'] + self.under_pallet.errors() + self._zone_lock_errors()
        return vm.build_state(self._headers.next('state'), vm.iso_timestamp(self._wall()), self.base,
                              order, loads=self._sources.loads(), power=self._sources.power(),
                              position=self._sources.position(), instant_action_states=self.instant.states())

    def publish_state(self) -> None:
        """state를 보낸다(사건마다·주기마다 부름). 보내는 순서와 headerId 순서가 같게 잠금."""
        with self._send_lock:
            self._publish(self.topics.topic('state'), json.dumps(self.build_state()), 0, False)

    def connection_payload(self, connection_state: str) -> str:
        """connection 메시지 JSON(마지막 메시지 등록에도 씀)."""
        msg = vm.build_connection(self._headers.next('connection'), vm.iso_timestamp(self._wall()), self.base,
                                  connection_state)
        return json.dumps(msg)

    def publish_connection(self, connection_state: str) -> None:
        """connection을 QoS 1·retained로 보낸다."""
        with self._send_lock:
            self._publish(self.topics.topic('connection'), self.connection_payload(connection_state), 1, True)


def _no_action_port(service: str, action_type: str, params: dict) -> Outcome:
    """동작 함수를 넣지 않았을 때: 실패로 보고(조용히 성공하지 않음)."""
    return Outcome(False, f'{action_type}: 동작 서비스 연결 없음({service})')
