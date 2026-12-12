"""중앙 에이전트 상태 토픽을 구독하고 Qt 신호로 전달한다."""

import json

from PySide6.QtCore import QObject, Signal
from paho.mqtt.client import CallbackAPIVersion, Client, MQTT_ERR_SUCCESS

STATUS_TOPIC = "eyetoarm/agent/status"
COMMAND_TOPIC = "eyetoarm/agent/command"
COMMAND_REPLY_TOPIC = "eyetoarm/agent/command_reply"
ORDER_ROUTE_TOPIC = "eyetoarm/amr/+/order_route"


class AgentStatusSubscriber(QObject):
    transport_changed = Signal(bool, str)
    status_received = Signal(bytes, bool)
    command_reply_received = Signal(bytes)
    order_route_received = Signal(str, bytes)

    def __init__(self, host: str, port: int) -> None:
        super().__init__()
        self._host = host
        self._port = port
        self._subscriptions_ready = False
        self._route_subscription_mid = None
        self._client = Client(CallbackAPIVersion.VERSION2)
        self._client.on_connect = self._on_connect
        self._client.on_connect_fail = self._on_connect_fail
        self._client.on_disconnect = self._on_disconnect
        self._client.on_subscribe = self._on_subscribe
        self._client.on_message = self._on_message

    def start(self) -> None:
        self._client.connect_async(self._host, self._port)
        self._client.loop_start()

    def stop(self) -> None:
        self._subscriptions_ready = False
        self._client.disconnect()
        self._client.loop_stop()

    def publish_command(self, command: dict) -> bool:
        """Queue one command on the confirmed topic; acceptance comes from reply/status."""
        if (not self._subscriptions_ready or not isinstance(command, dict)
                or not isinstance(command.get("request_id"), str)
                or not command["request_id"]
                or not isinstance(command.get("command"), str)
                or not command["command"]):
            return False
        try:
            payload = json.dumps(command, ensure_ascii=False, separators=(",", ":"))
        except (TypeError, ValueError):
            return False
        result = self._client.publish(COMMAND_TOPIC, payload, qos=1, retain=False)
        return result.rc == MQTT_ERR_SUCCESS

    def _on_connect(self, client, _userdata, _flags, reason_code, _properties) -> None:
        self._route_subscription_mid = None
        if reason_code.is_failure:
            self._subscriptions_ready = False
            self.transport_changed.emit(False, f"브로커 접속 거절 · {reason_code}")
            return
        result, _ = client.subscribe([(STATUS_TOPIC, 1), (COMMAND_REPLY_TOPIC, 1)])
        if result != MQTT_ERR_SUCCESS:
            self._subscriptions_ready = False
            self.transport_changed.emit(False, f"상태 구독 요청 실패 · 코드 {result}")
            return
        result, mid = client.subscribe([(ORDER_ROUTE_TOPIC, 0)])
        if result == MQTT_ERR_SUCCESS:
            self._route_subscription_mid = mid

    def _on_connect_fail(self, _client, _userdata) -> None:
        self._subscriptions_ready = False
        self.transport_changed.emit(False, "브로커 접속 실패 · 재시도 중")

    def _on_disconnect(self, _client, _userdata, _flags, _reason_code, _properties) -> None:
        self._subscriptions_ready = False
        self.transport_changed.emit(False, "브로커 연결 끊김")

    def _on_subscribe(self, _client, _userdata, _mid, reasons, _properties) -> None:
        if _mid == self._route_subscription_mid:
            return
        if not reasons or any(reason.is_failure for reason in reasons):
            self._subscriptions_ready = False
            self.transport_changed.emit(False, "브로커 연결됨 · 상태 구독 거절")
            return
        self._subscriptions_ready = True
        self.transport_changed.emit(True, "브로커 연결됨 · 상태 수신 대기")

    def _on_message(self, _client, _userdata, message) -> None:
        if message.topic == STATUS_TOPIC:
            self.status_received.emit(message.payload, message.retain)
        elif message.topic == COMMAND_REPLY_TOPIC:
            self.command_reply_received.emit(message.payload)
        else:
            levels = message.topic.split("/")
            if len(levels) == 4 and levels[:2] == ["eyetoarm", "amr"] and levels[2] and levels[3] == "order_route":
                self.order_route_received.emit(levels[2], message.payload)
