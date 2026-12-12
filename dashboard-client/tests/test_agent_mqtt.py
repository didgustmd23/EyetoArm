import json
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from eyetoarm.gui import agent_mqtt


class _Reason:
    def __init__(self, failure=False):
        self.is_failure = failure


class _FakeClient:
    def __init__(self, _api_version):
        self.published = []
        self.subscriptions = []

    def subscribe(self, topics):
        self.subscriptions.append(topics)
        return agent_mqtt.MQTT_ERR_SUCCESS, len(self.subscriptions)

    def publish(self, topic, payload, qos, retain):
        self.published.append((topic, payload, qos, retain))
        return SimpleNamespace(rc=agent_mqtt.MQTT_ERR_SUCCESS)


class AgentMqttTests(unittest.TestCase):
    def setUp(self):
        self.fake = _FakeClient(None)
        self.client_patch = patch.object(agent_mqtt, "Client", return_value=self.fake)
        self.client_patch.start()
        self.subscriber = agent_mqtt.AgentStatusSubscriber("127.0.0.1", 1883)

    def tearDown(self):
        self.client_patch.stop()

    def test_subscribes_and_publishes_on_confirmed_topics(self):
        self.subscriber._on_connect(self.fake, None, None, _Reason(), None)

        self.assertEqual(self.fake.subscriptions, [[
            (agent_mqtt.STATUS_TOPIC, 1),
            (agent_mqtt.COMMAND_REPLY_TOPIC, 1),
        ], [(agent_mqtt.ORDER_ROUTE_TOPIC, 0)]])
        self.assertFalse(self.subscriber.publish_command({"request_id": "r1", "command": "START"}))

        self.subscriber._on_subscribe(self.fake, None, 1, [_Reason(), _Reason()], None)
        self.assertTrue(self.subscriber.publish_command({"request_id": "r1", "command": "START"}))
        topic, payload, qos, retain = self.fake.published[0]
        self.assertEqual(topic, agent_mqtt.COMMAND_TOPIC)
        self.assertEqual(json.loads(payload), {"request_id": "r1", "command": "START"})
        self.assertEqual((qos, retain), (1, False))

    def test_rejects_malformed_commands_and_forwards_reply(self):
        self.subscriber._subscriptions_ready = True
        self.assertFalse(self.subscriber.publish_command({"command": "START"}))
        self.assertFalse(self.subscriber.publish_command({"request_id": [], "command": "START"}))
        self.assertFalse(self.subscriber.publish_command({
            "request_id": "r1", "command": "START", "bad": object()}))
        self.assertEqual(self.fake.published, [])

        replies = []
        self.subscriber.command_reply_received.connect(replies.append)
        self.subscriber._on_message(None, None, SimpleNamespace(
            topic=agent_mqtt.COMMAND_REPLY_TOPIC, payload=b'{"request_id":"r1"}', retain=False))
        self.assertEqual(replies, [b'{"request_id":"r1"}'])

    def test_forwards_empty_retained_status_clear_marker(self):
        statuses = []
        self.subscriber.status_received.connect(lambda payload, retained: statuses.append((payload, retained)))

        self.subscriber._on_message(None, None, SimpleNamespace(
            topic=agent_mqtt.STATUS_TOPIC, payload=b"", retain=True))

        self.assertEqual(statuses, [(b"", True)])


if __name__ == "__main__":
    unittest.main()
