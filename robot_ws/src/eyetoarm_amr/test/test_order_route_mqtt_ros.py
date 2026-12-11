"""주문 길 MQTT 내보내기 ROS 시험(#721): 연결부 노드(drive_mode graph)가 실제 시험 브로커로 내는 길 메시지와 retained
지우기, 끔 설정, 브로커에 닿지 않을 때도 주행이 끝까지 가는지.

시험 브로커는 이 시험이 띄우는 mosquitto(127.0.0.1, 18830~18832 가운데 빈 포트). 공용 브로커 1883은 쓰지 않는다.
가짜 Nav2 서버·자세 넣기는 test_graph_drive_ros의 고정 장치를 그대로 쓴다. rclpy·mosquitto 필요.
"""
import json
import shutil
import socket
import subprocess
import threading
import time
import uuid

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('nav2_msgs.action')
mqtt = pytest.importorskip('paho.mqtt.client')

from test_graph_drive_ros import connector, go, set_pose, wait_until  # noqa: E402,F401 (connector는 고정 장치)

TEST_PORTS = (18830, 18831, 18832)            # 시험 브로커 포트(공용 1883 금지)
TOPIC = 'eyetoarm/amr/amr_1/order_route'
QUIET_S = 1.0                                 # 「안 옴」을 볼 때 기다리는 시간


def port_free(port):
    """127.0.0.1에서 그 포트를 열 수 있는지(다른 시험 브로커가 쓰는 중이 아닌지).

    SO_REUSEADDR: 앞 시험 브로커를 멈춘 뒤 남은 TIME_WAIT 연결은 「쓰는 중」으로 치지 않는다(mosquitto도 이 옵션으로 연다).
    """
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.bind(('127.0.0.1', port))
        except OSError:
            return False
    return True


def port_open(port):
    """브로커가 연결을 받는지."""
    try:
        with socket.create_connection(('127.0.0.1', port), timeout=0.2):
            return True
    except OSError:
        return False


@pytest.fixture
def route_broker(tmp_path):
    """시험 mosquitto를 빈 시험 포트에 띄우고 포트를 돌려준다(끝나면 멈춤)."""
    exe = shutil.which('mosquitto') or shutil.which('/usr/sbin/mosquitto')
    if exe is None:
        pytest.skip('mosquitto 없음(시험 브로커를 띄울 수 없음)')
    port = next((p for p in TEST_PORTS if port_free(p)), None)
    if port is None:
        pytest.fail(f'시험 브로커 포트 {TEST_PORTS}가 모두 쓰는 중')

    conf = tmp_path / 'mosquitto.conf'
    conf.write_text(f'listener {port} 127.0.0.1\nallow_anonymous true\npersistence false\n')
    proc = subprocess.Popen([exe, '-c', str(conf)], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    try:
        if not wait_until(lambda: port_open(port) or proc.poll() is not None, 5.0) or proc.poll() is not None:
            pytest.fail(f'시험 브로커가 뜨지 않음: {proc.stderr.read().decode(errors="replace") if proc.stderr else ""}')
        yield port
    finally:
        proc.terminate()
        try:
            proc.wait(5.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(5.0)


class Sub:
    """시험 구독자: 받은 (내용 문자열, retain 깃발)을 차례대로 모은다."""

    def __init__(self, port, topic=TOPIC):
        """연결하고 구독이 받아들여질 때까지 기다린다."""
        self.msgs = []
        self._lock = threading.Lock()
        subscribed = threading.Event()
        self.client = mqtt.Client(client_id=f'route_sub_{uuid.uuid4().hex[:8]}', clean_session=True)
        self.client.on_connect = lambda c, _u, _f, _rc: c.subscribe(topic, 0)
        self.client.on_subscribe = lambda *_a: subscribed.set()
        self.client.on_message = self._on_message
        self.client.connect('127.0.0.1', port)
        self.client.loop_start()
        assert subscribed.wait(5.0), '시험 구독 실패'

    def _on_message(self, _c, _u, msg):
        """받은 메시지 하나."""
        with self._lock:
            self.msgs.append((msg.payload.decode(), bool(msg.retain)))

    def received(self):
        """지금까지 받은 것(사본)."""
        with self._lock:
            return list(self.msgs)

    def close(self):
        """끊는다."""
        self.client.disconnect()
        self.client.loop_stop()


def routes(sub):
    """받은 길 메시지(빈 내용 = 지우기는 뺌)를 JSON으로."""
    return [json.loads(p) for p, _r in sub.received() if p]


@pytest.mark.parametrize('connector', [{'broker': True}], indirect=True)
def test_route_reaches_broker_retained_then_cleared_on_shutdown(connector):
    """시험 브로커: 위치 모름 → CELL_2 주행에서 running 0·1·2 → done 3이 차례대로 오고(orderId·mapId·길), 늦게 붙은 구독자는
    retained done을 받는다. 정상 종료하면 빈 retained로 지워져 새 구독자는 아무것도 받지 않는다."""
    node, servers = connector
    core = node._core
    port = request_port(node)
    assert wait_until(node._mqtt.is_connected), '연결부가 시험 브로커에 붙지 않음'
    sub = Sub(port)
    try:
        # 1) 주행
        set_pose(node, -6.8, 5.2, 0.2)
        assert core.on_order_payload(go('CELL_2', 'o1'))
        assert wait_until(lambda: not core.runner.active) and core.runner.result == 'SUCCEEDED'
        assert wait_until(lambda: any(m['status'] == 'done' for m in routes(sub)))

        # 2) 받은 차례·내용
        msgs = routes(sub)
        assert [(m['status'], m['currentStep']) for m in msgs] == [('running', 0), ('running', 1), ('running', 2),
                                                                   ('done', 3)]
        first = msgs[0]
        assert (first['orderId'], first['orderNodeId'], first['routeSeq']) == ('o1', 'CELL_2', 1)
        assert first['mapId'] == node.get_parameter('map_id').value
        assert [n['nodeId'] for n in first['nodes']] == ['AISLE_L_B', 'TP_CELL_2', 'PRE_CELL_2']
        assert [e['motion'] for e in first['edges']] == ['navigate', 'spin', 'drive']
        assert [m['headerId'] for m in msgs] == sorted(m['headerId'] for m in msgs)

        # 3) 늦게 붙은 구독자: retained done
        late = Sub(port)
        assert wait_until(lambda: late.received())
        (payload, retained), = late.received()
        assert retained and json.loads(payload)['status'] == 'done'
        late.close()

        # 4) 정상 종료: 지우기(빈 내용)가 오고, 새 구독자는 retained를 받지 않음
        node.shutdown_connection()
        assert wait_until(lambda: sub.received()[-1][0] == '')
        after = Sub(port)
        time.sleep(QUIET_S)
        assert after.received() == []
        after.close()
    finally:
        sub.close()


@pytest.mark.parametrize('connector', [{'broker': True, 'route': False}], indirect=True)
def test_route_off_publishes_nothing_and_drives_the_same(connector):
    """order_route_enabled false: 내보내기·알림 함수를 만들지 않고, 같은 주행이 끝까지 가며 길 토픽에는 아무것도 없다."""
    node, servers = connector
    core = node._core
    assert node._route_exporter is None and node._graph_driver._on_route is None
    assert wait_until(node._mqtt.is_connected)
    sub = Sub(request_port(node))
    try:
        set_pose(node, -6.8, 5.2, 0.2)
        assert core.on_order_payload(go('CELL_2', 'o1'))
        assert wait_until(lambda: not core.runner.active) and core.runner.result == 'SUCCEEDED'
        assert len(servers['nav'].goals) == 2 and len(servers['drive'].goals) == 1
        time.sleep(QUIET_S)
        assert sub.received() == []
    finally:
        sub.close()


def test_unreachable_broker_route_fails_but_drive_succeeds(connector):
    """브로커에 닿지 않음(포트 1): 길 4개를 모두 못 보내지만(경고 한 번) 주행은 끝까지 성공한다."""
    node, servers = connector
    core = node._core
    assert node._route_exporter is not None
    set_pose(node, -6.8, 5.2, 0.2)
    assert core.on_order_payload(go('CELL_2', 'o1'))
    assert wait_until(lambda: not core.runner.active) and core.runner.result == 'SUCCEEDED'
    assert len(servers['drive'].goals) == 1 and core.build_state()['lastNodeId'] == 'CELL_2'
    assert node._route_exporter._fail_count == 4 and 'rc=' in node._route_exporter._fail_reason


def request_port(node):
    """연결부 노드의 mqtt_port(시험 브로커 포트)."""
    return node.get_parameter('mqtt_port').value
