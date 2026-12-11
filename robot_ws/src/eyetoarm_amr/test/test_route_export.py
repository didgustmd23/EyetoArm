"""주문 길 내보내기 시험(#721, A 제안): 길 그래프 주행이 길을 펼친 때·단계가 바뀔 때·끝날 때 내는 메시지의 내용·순서,
끝 상태(done·failed·cancelled), 칸 들어가기·나오기, 끔(알림 함수 없음), 보내기·알림 실패에도 주행이 그대로 이어지는지,
retained 지우기, 토픽 검사.

그래프·가짜 Nav2 동작은 test_graph_drive와 같다(실제 D layout.yaml v0 + 패키지 설정). MQTT 발행은 가짜(부른 차례 기록).
"""
import json
import math

import pytest

from eyetoarm_amr.graph_drive import GraphDriveConfig, GraphDriver, RouteUpdate
from eyetoarm_amr.order_runner import OrderRunner, Outcome, Ports
from eyetoarm_amr.route_export import DEFAULT_ROUTE_TOPIC, ROUTE_QOS, ROUTE_RETAIN, RouteExporter, route_topic
from test_graph_drive import NODES, FakeMotion, graph

HALF_PI = math.pi / 2
TOPIC = 'eyetoarm/amr/amr_1/order_route'
CELL_1_DOCKED = dict(docked='CELL_1', pose=(0.16, -0.50, HALF_PI))   # CELL_1 자리에 도킹해 +y를 봄
# CELL_1 → SHIP_1 길(test_graph_drive test_cell_1_pick_to_ship_1_drop과 같은 길): 그래프 node와 단계
CELL_1_TO_SHIP_1_NODES = ['CELL_1', 'TP_CELL_1', 'AISLE_R_B', 'AISLE_M_B', 'TP_SHIP', 'PRE_SHIP_1']
CELL_1_TO_SHIP_1_EDGES = [('CELL_1', 'TP_CELL_1', 'backup', True), ('TP_CELL_1', 'AISLE_R_B', 'navigate', False),
                          ('AISLE_R_B', 'AISLE_M_B', 'navigate', False), ('AISLE_M_B', 'TP_SHIP', 'navigate', False),
                          ('TP_SHIP', 'PRE_SHIP_1', 'spin', True), ('TP_SHIP', 'PRE_SHIP_1', 'drive', True)]


class Bus:
    """MQTT 발행 가짜: (토픽, 내용, QoS, retain, 그때까지 부른 Nav2 동작 수)를 기록. fail이면 예외."""

    def __init__(self, motion=None):
        """motion: 발행 때 동작 수를 같이 남길 FakeMotion(없으면 0)."""
        self.sent = []
        self.motion = motion
        self.fail = None                   # 예외 객체를 넣으면 그 예외로 실패

    def publish(self, topic, payload, qos, retain):
        """발행 하나."""
        if self.fail is not None:
            raise self.fail
        self.sent.append((topic, payload, qos, retain, len(self.motion.calls) if self.motion else 0))

    def messages(self):
        """보낸 JSON(빈 내용 = retained 지우기는 None)."""
        return [json.loads(p) if p else None for _t, p, _q, _r, _n in self.sent]


class Logs:
    """경고·정보 로그 기록."""

    def __init__(self):
        """빈 기록."""
        self.warn = []
        self.info = []


def exporter(bus, logs=None, order=('o1', 0), wall=1765411200.123):
    """가짜 발행을 쓰는 RouteExporter(벽시계 고정)."""
    logs = logs or Logs()
    return RouteExporter(bus.publish, TOPIC, 'eyetoarm', 'amr_1', 'sort_warehouse_racks_v1', lambda: order,
                         wall_clock=lambda: wall, warn=logs.warn.append, info=logs.info.append)


def driver(motion, ex=None, at=None, warn=None):
    """가짜 동작과 (있으면) 내보내기를 쓰는 GraphDriver."""
    d = GraphDriver(graph(), motion.ports(), GraphDriveConfig(), on_route=ex.on_route if ex else None,
                    warn=warn)
    d._set_at(at)
    return d


def summary(messages):
    """(status, currentStep, routeSeq) 목록."""
    return [(m['status'], m['currentStep'], m['routeSeq']) for m in messages]


# ---------------------------------------------------------------- 내용·순서

def test_route_messages_content_and_order_for_whole_drive():
    """CELL_1 → SHIP_1: 길 펼친 때 running(단계 0) → 단계마다 running → done(단계 = 단계 수). 머리·order·mapId·node·edge가
    맞고, 각 단계 알림은 그 단계 동작을 부르기 전에 나간다(spin 생략 단계는 동작 없이 넘어감)."""
    motion = FakeMotion(**CELL_1_DOCKED)
    bus = Bus(motion)
    out = driver(motion, exporter(bus)).navigate('SHIP_1', NODES['SHIP_1'])
    assert out.ok, out.detail

    msgs = bus.messages()
    assert summary(msgs) == [('running', i, 1) for i in range(6)] + [('done', 6, 1)]
    assert [n for *_x, n in bus.sent] == [0, 1, 2, 3, 4, 4, 5]          # 알림 때까지 부른 동작 수(TP_SHIP spin 생략)
    assert {(t, q, r) for t, _p, q, r, _n in bus.sent} == {(TOPIC, ROUTE_QOS, ROUTE_RETAIN)} == {(TOPIC, 0, True)}

    first = msgs[0]
    assert [m['headerId'] for m in msgs] == list(range(7))
    assert first['timestamp'] == '2025-12-11T00:00:00.123Z'              # VDA state와 같은 형식(UTC, 밀리초, Z)
    assert (first['version'], first['manufacturer'], first['serialNumber']) == ('0.1', 'eyetoarm', 'amr_1')
    assert (first['orderId'], first['orderUpdateId'], first['mapId']) == ('o1', 0, 'sort_warehouse_racks_v1')
    assert first['orderNodeId'] == 'SHIP_1' and first['detail'] == ''
    assert [n['nodeId'] for n in first['nodes']] == CELL_1_TO_SHIP_1_NODES
    assert first['nodes'][1] == {'nodeId': 'TP_CELL_1', 'x': 0.16, 'y': -5.3, 'theta': 0.0, 'kind': 'turn'}
    edges = [(e['startNodeId'], e['endNodeId'], e['motion'], e['straight']) for e in first['edges']]
    assert edges == CELL_1_TO_SHIP_1_EDGES
    assert all(m['nodes'] == first['nodes'] and m['edges'] == first['edges'] for m in msgs)   # 길은 끝까지 같음
    assert msgs[-1]['detail'] == out.detail


def test_two_drives_get_new_route_seq_and_order_id_from_runner():
    """OrderRunner에 끼우면 orderId는 그때 order 값, 주행 한 번마다 routeSeq가 1씩 는다(SHIP_1 → CELL_2)."""
    motion = FakeMotion(**CELL_1_DOCKED)
    bus = Bus(motion)
    runner = None
    ex = RouteExporter(bus.publish, TOPIC, 'eyetoarm', 'amr_1', 'map',
                       lambda: (runner.snapshot()['orderId'], runner.snapshot()['orderUpdateId']))
    d = driver(motion, ex)
    runner = OrderRunner(Ports(d.navigate, lambda *a: Outcome(True, 'ok')), {}, NODES)

    for order_id, node_id in (('o1', 'SHIP_1'), ('o2', 'CELL_2')):
        msg = {'headerId': 1, 'timestamp': '2026-12-11T00:00:00.000Z', 'version': '3.0.0', 'manufacturer': 'e',
               'serialNumber': 'amr_1', 'orderId': order_id, 'orderUpdateId': 0, 'edges': [],
               'nodes': [{'nodeId': node_id, 'sequenceId': 0, 'released': True, 'actions': []}]}
        assert runner.receive(msg)
        assert runner.run() == 'SUCCEEDED'

    msgs = bus.messages()
    assert {(m['orderId'], m['routeSeq']) for m in msgs} == {('o1', 1), ('o2', 2)}
    ends = [m for m in msgs if m['status'] != 'running']
    assert [(m['orderNodeId'], m['status']) for m in ends] == [('SHIP_1', 'done'), ('CELL_2', 'done')]
    assert next(m for m in msgs if m['orderId'] == 'o2')['nodes'][0]['nodeId'] == 'PRE_SHIP_1'   # 지난 도착에서 출발


def test_failed_step_ends_with_failed_at_that_step():
    """세 번째 동작(AISLE_R_B → AISLE_M_B navigate) 실패: running 0~2 → failed(단계 2, 설명에 Nav2 오류)."""
    motion = FakeMotion(fail={2}, **CELL_1_DOCKED)
    bus = Bus(motion)
    out = driver(motion, exporter(bus)).navigate('SHIP_1', NODES['SHIP_1'])
    assert not out.ok
    msgs = bus.messages()
    assert summary(msgs) == [('running', 0, 1), ('running', 1, 1), ('running', 2, 1), ('failed', 2, 1)]
    assert msgs[-1]['detail'] == out.detail and 'COLLISION_AHEAD' in msgs[-1]['detail']


def test_cancel_ends_with_cancelled():
    """두 번째 동작 중 취소: running 0~1 → cancelled(단계 1)."""
    motion = FakeMotion(cancel_at=1, **CELL_1_DOCKED)
    bus = Bus(motion)
    out = driver(motion, exporter(bus)).navigate('SHIP_1', NODES['SHIP_1'])
    assert not out.ok
    assert summary(bus.messages()) == [('running', 0, 1), ('running', 1, 1), ('cancelled', 1, 1)]


def test_refused_departure_sends_route_then_failed_without_moving():
    """회전 금지 node에서 방향이 어긋나 움직이지 않음: 펼친 길(running 0) → failed(단계 0), 동작 없음."""
    motion = FakeMotion(docked='CELL_1', pose=(0.16, -0.50, 0.0))     # +y가 아니라 +x를 봄
    bus = Bus(motion)
    out = driver(motion, exporter(bus)).navigate('SHIP_1', NODES['SHIP_1'])
    assert not out.ok and motion.calls == []
    assert summary(bus.messages()) == [('running', 0, 1), ('failed', 0, 1)]


def test_failure_before_route_sends_only_failed_with_empty_route():
    """길을 펼치기 전 실패(위치 모름, AMCL 없음): 길 없이 failed 하나(새 routeSeq, 설명에 사유)."""
    motion = FakeMotion(pose=None)
    bus = Bus(motion)
    out = driver(motion, exporter(bus)).navigate('SHIP_1', NODES['SHIP_1'])
    assert not out.ok
    (msg,) = bus.messages()
    assert (msg['status'], msg['routeSeq'], msg['nodes'], msg['edges'], msg['currentStep']) == ('failed', 1, [], [], 0)
    assert msg['detail'] == out.detail and '출발 위치 모름' in msg['detail']


def test_already_docked_at_order_node_sends_done_without_edges():
    """이미 그 자리에 도킹해 있어 움직이지 않음: done 하나(node는 그 자리, edge 없음)."""
    motion = FakeMotion(**CELL_1_DOCKED)
    bus = Bus(motion)
    assert driver(motion, exporter(bus)).navigate('CELL_1', NODES['CELL_1']).ok
    (msg,) = bus.messages()
    assert (msg['status'], [n['nodeId'] for n in msg['nodes']], msg['edges']) == ('done', ['CELL_1'], [])


def test_enter_and_leave_slot_are_one_step_routes():
    """칸 들어가기(접근점 → 칸 drive)·나오기(칸 → 접근점 backup)도 한 단계짜리 길: running 0 → done 1, 따로 routeSeq."""
    motion = FakeMotion(pose=(-7.425, 1.45, -HALF_PI))                 # PRE_SHIP_1에서 −y(출하 줄 방향)를 봄
    bus = Bus(motion)
    d = driver(motion, exporter(bus), at='PRE_SHIP_1')
    assert d.enter_slot('SHIP_1').ok and d.leave_slot('SHIP_1').ok

    msgs = bus.messages()
    assert summary(msgs) == [('running', 0, 1), ('done', 1, 1), ('running', 0, 2), ('done', 1, 2)]
    edges = [[(e['startNodeId'], e['endNodeId'], e['motion']) for e in m['edges']] for m in msgs]
    assert edges == [[('PRE_SHIP_1', 'SHIP_1', 'drive')]] * 2 + [[('SHIP_1', 'PRE_SHIP_1', 'backup')]] * 2
    assert {m['orderNodeId'] for m in msgs} == {'SHIP_1'}


def test_enter_slot_from_wrong_place_sends_failed():
    """접근점이 아닌 곳에서 칸 들어가기: 움직이지 않고 running 0 → failed 0."""
    motion = FakeMotion(pose=(-7.425, 1.45, -HALF_PI))
    bus = Bus(motion)
    out = driver(motion, exporter(bus), at='TP_SHIP').enter_slot('SHIP_1')
    assert not out.ok and motion.calls == []
    assert summary(bus.messages()) == [('running', 0, 1), ('failed', 0, 1)]


def test_slot_without_drive_in_sends_nothing():
    """칸까지 들어가지 않는 자리(셀)는 enter_slot이 None이고 알림도 없다."""
    motion = FakeMotion(**CELL_1_DOCKED)
    bus = Bus(motion)
    assert driver(motion, exporter(bus)).enter_slot('CELL_1') is None
    assert bus.sent == []


# ---------------------------------------------------------------- 끔·실패해도 주행 그대로

def test_off_drives_exactly_the_same():
    """알림 함수가 없으면(끔) 아무것도 내지 않고, 동작 순서·결과는 켰을 때와 같다."""
    on, off = FakeMotion(**CELL_1_DOCKED), FakeMotion(**CELL_1_DOCKED)
    bus = Bus(on)
    out_on = driver(on, exporter(bus)).navigate('SHIP_1', NODES['SHIP_1'])
    out_off = driver(off).navigate('SHIP_1', NODES['SHIP_1'])
    assert out_on == out_off and on.calls == off.calls and len(bus.sent) == 7


def test_publish_failure_keeps_driving_and_warns_once_per_reason():
    """발행이 계속 실패(브로커 연결 안 됨): 주행은 끝까지 성공하고, 같은 사유 경고는 한 번만. 다시 되면 못 보낸 수를 알림."""
    on, off = FakeMotion(**CELL_1_DOCKED), FakeMotion(**CELL_1_DOCKED)
    bus, logs = Bus(on), Logs()
    bus.fail = ConnectionError('MQTT 발행 못 함 rc=4(The client is not currently connected.)')
    d = driver(on, exporter(bus, logs))
    out = d.navigate('SHIP_1', NODES['SHIP_1'])
    assert out.ok and on.calls == (driver(off).navigate('SHIP_1', NODES['SHIP_1']), off.calls)[1]
    assert len(logs.warn) == 1
    assert '주문 길 내보내기 실패(주행은 계속)' in logs.warn[0] and 'ConnectionError' in logs.warn[0]
    assert 'rc=4' in logs.warn[0] and bus.sent == []

    bus.fail = None                                    # 다시 연결됨
    assert d.navigate('CELL_2', NODES['CELL_2']).ok
    assert len(bus.sent) > 0 and any('그동안 7개 못 보냄' in t for t in logs.info)


def test_new_failure_reason_is_warned_again():
    """실패 사유가 바뀌면 다시 경고한다(첫 사유만 남고 다음 사유가 묻히지 않게)."""
    motion = FakeMotion(fail={1}, **CELL_1_DOCKED)
    bus, logs = Bus(motion), Logs()
    ex = exporter(bus, logs)
    d = driver(motion, ex)
    bus.fail = ConnectionError('rc=4')
    d.navigate('SHIP_1', NODES['SHIP_1'])
    bus.fail = ValueError('payload too large')
    d.navigate('SHIP_1', NODES['SHIP_1'])
    assert [('rc=4' in w, 'payload too large' in w) for w in logs.warn] == [(True, False), (False, True)]


def test_listener_exception_is_warned_and_drive_continues():
    """알림 함수 자체가 예외를 내도(내보내기 밖 결함) GraphDriver가 경고만 남기고 주행은 끝까지 간다."""
    on, off = FakeMotion(**CELL_1_DOCKED), FakeMotion(**CELL_1_DOCKED)
    warns = []

    def broken(_update):
        """늘 실패하는 알림 함수."""
        raise RuntimeError('broken listener')
    d = GraphDriver(graph(), on.ports(), GraphDriveConfig(), on_route=broken, warn=warns.append)
    out = d.navigate('SHIP_1', NODES['SHIP_1'])
    assert out.ok and on.calls == (driver(off).navigate('SHIP_1', NODES['SHIP_1']), off.calls)[1]
    assert len(warns) == 7 and all('주문 길 알림 실패(주행은 계속)' in w and 'broken listener' in w for w in warns)


def test_order_info_failure_is_warned_not_raised():
    """order 값 읽기가 실패해도 예외를 올리지 않고 경고(주행 그대로)."""
    motion = FakeMotion(**CELL_1_DOCKED)
    bus, logs = Bus(motion), Logs()

    def no_order():
        """늘 실패하는 order 읽기."""
        raise KeyError('orderId')
    ex = RouteExporter(bus.publish, TOPIC, 'eyetoarm', 'amr_1', 'map', no_order, warn=logs.warn.append)
    assert driver(motion, ex).navigate('SHIP_1', NODES['SHIP_1']).ok
    assert bus.sent == [] and len(logs.warn) == 1 and 'KeyError' in logs.warn[0]


# ---------------------------------------------------------------- retained 지우기

def test_clear_if_idle_only_before_first_route():
    """연결 때 지우기는 이번 실행에서 길을 보내기 전만(빈 retained), 보낸 뒤 다시 연결되면 지우지 않는다."""
    motion = FakeMotion(**CELL_1_DOCKED)
    bus = Bus(motion)
    ex = exporter(bus)
    ex.clear_if_idle()
    assert bus.sent == [(TOPIC, '', 0, True, 0)]

    driver(motion, ex).navigate('SHIP_1', NODES['SHIP_1'])
    count = len(bus.sent)
    ex.clear_if_idle()
    assert len(bus.sent) == count


def test_clear_publishes_empty_retained_and_failure_is_warned():
    """종료 때 지우기 = 빈 retained 메시지. 실패하면 경고만(예외 없음)."""
    bus, logs = Bus(), Logs()
    ex = exporter(bus, logs)
    ex.clear()
    assert bus.sent == [(TOPIC, '', 0, True, 0)]
    bus.fail = ConnectionError('rc=4')
    ex.clear()
    assert len(logs.warn) == 1 and '종료 때 길 지우기 실패' in logs.warn[0]


# ---------------------------------------------------------------- 토픽

def test_default_topic_uses_serial():
    """기본 토픽 = eyetoarm/amr/<serialNumber>/order_route."""
    assert route_topic(DEFAULT_ROUTE_TOPIC, 'amr_1') == TOPIC
    assert route_topic('lab/route', 'amr_1') == 'lab/route'


@pytest.mark.parametrize('template', ['', 'eyetoarm/amr/+/order_route', 'eyetoarm/#', '$SYS/route', '/route',
                                      'route/', 'a//b'])
def test_bad_topic_is_rejected(template):
    """빈 토픽·와일드카드·$ 시작·빈 단계는 시작할 때 거부."""
    with pytest.raises(ValueError):
        route_topic(template, 'amr_1')


def test_unknown_status_is_not_sent():
    """모르는 상태는 보내지 않고 경고(형식 밖 메시지가 나가지 않게)."""
    bus, logs = Bus(), Logs()
    exporter(bus, logs).on_route(RouteUpdate(1, 'SHIP_1', 'paused'))
    assert bus.sent == [] and len(logs.warn) == 1 and 'paused' in logs.warn[0]
