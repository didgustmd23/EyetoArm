"""교대 구역 임대 갱신 실패를 state `errors`에 경고로 남기는지 시험(A 로봇 실행 상세설계 §6.3 남는 것 ⓐ).

갱신이 예상 밖 예외·거절·`LEASE_MISMATCH`(임대를 잃음)로 실패하면 잠금 클라이언트가 구역마다 경고 오류 하나
(`ZONE_LOCK_RENEW_FAILED`, 가안)를 들고, 연결부가 state `errors`에 싣는다. 실패가 이어져도 하나이고, 그 구역 갱신이
성공하거나 그 구역을 떠나 반납을 부르면 지운다. 동작(임대 표·다음 주기 다시 갱신)은 바꾸지 않는다.
"""
import json
import os

import pytest

from eyetoarm_amr import vda_messages as vm
from eyetoarm_amr.connector_core import ConnectorCore, Sources, TopicConfig
from eyetoarm_amr.order_runner import NoZoneLock, OrderRunner, Ports

from test_vda_messages import order
from test_zone_lock_client import ACTION_MAP, SEC, World
from test_zone_lock_unexpected_error import BoomWorld

SCHEMA_DIR = os.environ.get('EYETOARM_VDA_SCHEMA_DIR', '')


def renew_errors(client):
    """지금 갱신 실패 오류의 (구역, 사유, 참조 사전)."""
    out = []
    for e in client.errors():
        assert e['errorType'] == vm.ZONE_LOCK_RENEW_FAILED and e['errorLevel'] == 'WARNING'
        refs = {r['referenceKey']: r['referenceValue'] for r in e['errorReferences']}
        out.append((refs['zoneId'], refs['reason'], refs))
    return out


def due(w):
    """두 구역 임대(끝 20 s)가 갱신 여유(5 s) 안에 들어오게 시각을 옮긴다."""
    w.now_ns = 16 * SEC


def make_core(w, zone_lock_errors=None):
    """가짜 주행·잠금으로 연결부를 만든다(state를 바로 만들어 볼 수 있게)."""
    ports = Ports(w.navigate, w.run_action, zone_lock=w.client)
    kwargs = {} if zone_lock_errors is None else {'zone_lock_errors': zone_lock_errors}
    return ConnectorCore(TopicConfig(), vm.BaseInfo('3.0.0', 'eyetoarm', 'amr_1'),
                         lambda on_change: OrderRunner(ports, ACTION_MAP, {}, on_change), lambda *_a: None,
                         Sources(), wall_clock=lambda: 0.0, start_thread=lambda fn: fn(), **kwargs)


# ── 실패 종류별 ─────────────────────────────────────────────────────

def test_renew_exception_adds_one_warning_and_keeps_the_lease():
    """갱신 호출이 예상 밖 예외면 그 구역 경고 하나(참조 구역·node·예외 종류), 임대는 쥔 채 둔다."""
    w = BoomWorld({'A': 'ZA'})
    assert w.client.acquire('A')
    w.boom[('RENEW', 'ZA')] = RuntimeError('rclpy 내부 오류')
    due(w)

    w.client.renew_due()

    [(zone, reason, refs)] = renew_errors(w.client)
    assert (zone, reason, refs['nodeId']) == ('ZA', 'RuntimeError', 'A')
    assert 'rclpy 내부 오류' in w.client.errors()[0]['errorDescription']
    assert 'ZA' in w.client.held()


def test_renew_rejection_adds_one_warning_and_keeps_the_lease():
    """갱신이 거절(LEASE_MISMATCH 아님)이면 사유를 참조에 담은 경고 하나, 임대는 쥔 채 다음 주기에 다시."""
    w = World({'A': 'ZA'})
    assert w.client.acquire('A')
    w.service.renew_reply = 'AGENT_OFF'
    due(w)

    w.client.renew_due()

    assert [(z, r) for z, r, _ in renew_errors(w.client)] == [('ZA', 'AGENT_OFF')]
    assert '거절' in w.client.errors()[0]['errorDescription']
    assert 'ZA' in w.client.held()


def test_lease_mismatch_adds_a_distinct_warning_and_drops_the_lease():
    """LEASE_MISMATCH면 「임대 잃음」으로 구분되는 경고를 남기고 임대를 표에서 뺀다(다시 갱신하지 않음)."""
    w = World({'A': 'ZA'})
    assert w.client.acquire('A')
    w.service.renew_reply = 'LEASE_MISMATCH'
    due(w)

    w.client.renew_due()

    assert [(z, r) for z, r, _ in renew_errors(w.client)] == [('ZA', 'LEASE_MISMATCH')]
    assert '임대 잃음' in w.client.errors()[0]['errorDescription']
    assert w.client.held() == {}


# ── 하나만·지우기 ───────────────────────────────────────────────────

def test_repeated_failures_keep_one_warning_and_notify_once():
    """같은 사유로 갱신이 거듭 실패해도 경고는 하나이고 on_change는 처음 한 번만 부른다."""
    w = World({'A': 'ZA'})
    calls = []
    w.client._on_change = lambda: calls.append(1)
    assert w.client.acquire('A')
    w.service.renew_reply = 'AGENT_OFF'
    due(w)

    for _ in range(5):
        w.client.renew_due()

    assert len(w.client.errors()) == 1
    assert calls == [1]


def test_successful_renew_clears_the_warning():
    """다음 주기 갱신이 성공하면 그 구역 경고를 지우고 on_change를 부른다."""
    w = World({'A': 'ZA'})
    calls = []
    w.client._on_change = lambda: calls.append(1)
    assert w.client.acquire('A')
    w.service.renew_reply = 'AGENT_OFF'
    due(w)
    w.client.renew_due()

    w.service.renew_reply = None
    w.client.renew_due()

    assert w.client.errors() == []
    assert w.client.held()['ZA'][1] == 36 * SEC
    assert calls == [1, 1]


def test_release_clears_the_warning_even_after_the_lease_was_lost():
    """LEASE_MISMATCH로 임대를 잃은 뒤에도 그 구역을 떠나 반납을 부르면 경고를 지운다(반납 호출은 없음)."""
    w = World({'A': 'ZA', 'B': 'ZB'})
    assert w.client.acquire('A')
    w.service.renew_reply = 'LEASE_MISMATCH'
    due(w)
    w.client.renew_due()
    assert len(w.client.errors()) == 1

    assert w.client.acquire('B')
    w.client.release('A')

    assert w.client.errors() == []
    assert not [s for s in w.log if s[:3] == ('srv', 'RELEASE', 'ZA')]


def test_release_of_a_held_zone_clears_the_warning():
    """임대를 쥔 채 거절 경고가 있던 구역을 떠나 반납하면 반납 호출과 함께 경고를 지운다."""
    w = World({'A': 'ZA', 'B': 'ZB'})
    assert w.client.acquire('A')
    w.service.renew_reply = 'AGENT_OFF'
    due(w)
    w.client.renew_due()

    assert w.client.acquire('B')
    w.client.release('A')

    assert w.client.errors() == []
    assert [s for s in w.log if s[:3] == ('srv', 'RELEASE', 'ZA')]


def test_only_the_failing_zone_gets_a_warning():
    """두 구역 중 ZA 갱신만 예외면 ZA 경고만 있고 ZB는 갱신된다."""
    w = BoomWorld()
    assert w.client.acquire('A') and w.client.acquire('B')
    w.boom[('RENEW', 'ZA')] = RuntimeError('rclpy 내부 오류')
    due(w)

    w.client.renew_due()

    assert [z for z, _, _ in renew_errors(w.client)] == ['ZA']
    assert w.client.held()['ZB'][1] == 36 * SEC


def test_on_change_is_called_without_holding_the_client_lock():
    """on_change는 클라이언트 잠금 밖에서 부른다(그 안에서 errors()를 불러도 멈추지 않음)."""
    w = World({'A': 'ZA'})
    seen = []

    def on_change():
        """잠금을 바로 얻을 수 있어야 한다."""
        assert w.client._lock.acquire(timeout=1.0)
        w.client._lock.release()
        seen.append(len(w.client.errors()))

    w.client._on_change = on_change
    assert w.client.acquire('A')
    w.service.renew_reply = 'AGENT_OFF'
    due(w)

    w.client.renew_due()

    assert seen == [1]


# ── 알림 실패 ───────────────────────────────────────────────────────

def failing_notify(w):
    """기록(log)에 「notify」를 남긴 뒤 예외를 내는 on_change를 끼운다(state 발행 실패 흉내)."""
    def on_change():
        """차례를 남기고 실패한다."""
        w.log.append(('notify',))
        raise RuntimeError('state 발행 실패')

    w.client._on_change = on_change


def test_release_sends_the_release_before_notifying_even_if_notify_fails():
    """경고가 있던 구역을 떠날 때 알림이 예외를 내도 반납 호출은 알림보다 먼저 나가고, 예외는 기록만 한다."""
    w = BoomWorld({'A': 'ZA', 'B': 'ZB'})
    assert w.client.acquire('A')
    w.service.renew_reply = 'AGENT_OFF'
    due(w)
    w.client.renew_due()
    w.service.renew_reply = None
    failing_notify(w)
    assert w.client.acquire('B')

    w.client.release('A')

    tail = [e[:3] for e in w.log[-2:]]
    assert tail == [('srv', 'RELEASE', 'ZA'), ('notify',)]
    assert 'ZA' not in w.client.held() and w.client.errors() == []
    assert [r for r in w.records if r[0] == 'error' and '알림 오류' in r[1] and 'state 발행 실패' in r[1]]


def test_release_exception_still_notifies_and_keeps_the_lease():
    """반납 호출이 예상 밖 예외여도 경고를 지운 알림은 나가고, 임대는 쥔 것으로 되돌린 채 예외를 올린다."""
    w = BoomWorld({'A': 'ZA', 'B': 'ZB'})
    calls = []
    w.client._on_change = lambda: calls.append(1)
    assert w.client.acquire('A')
    w.service.renew_reply = 'AGENT_OFF'
    due(w)
    w.client.renew_due()
    w.service.renew_reply = None
    assert w.client.acquire('B')
    w.boom[('RELEASE', 'ZA')] = RuntimeError('rclpy 내부 오류')

    with pytest.raises(RuntimeError, match='rclpy 내부 오류'):
        w.client.release('A')

    assert calls == [1, 1]
    assert 'ZA' in w.client.held() and w.client.errors() == []


def test_acquire_after_lost_lease_succeeds_even_if_notify_fails():
    """임대를 잃은 구역을 새로 얻을 때 경고를 지우는 알림이 예외를 내도 얻기는 성공하고 임대를 쥔다."""
    w = BoomWorld({'A': 'ZA'})
    assert w.client.acquire('A')
    w.service.renew_reply = 'LEASE_MISMATCH'
    due(w)
    w.client.renew_due()
    w.service.renew_reply = None
    failing_notify(w)

    assert w.client.acquire('A')

    assert 'ZA' in w.client.held() and w.client.errors() == []
    assert w.log[-1] == ('notify',)
    assert [r for r in w.records if r[0] == 'error' and '알림 오류' in r[1]]


def test_renew_keeps_the_warning_even_if_notify_fails():
    """갱신 실패 경고를 올리는 알림이 예외를 내도 renew_due는 끝까지 돌고 경고는 남는다."""
    w = BoomWorld()
    assert w.client.acquire('A') and w.client.acquire('B')
    w.boom[('RENEW', 'ZA')] = RuntimeError('rclpy 내부 오류')
    failing_notify(w)
    due(w)

    w.client.renew_due()

    assert [z for z, _, _ in renew_errors(w.client)] == ['ZA']
    assert w.client.held()['ZB'][1] == 36 * SEC
    assert [r for r in w.records if r[0] == 'error' and '알림 오류' in r[1]]


# ── 연결부 state ────────────────────────────────────────────────────

def test_state_carries_the_warning_and_a_new_order_keeps_it():
    """연결부 state errors에 경고가 실리고, 새 order를 받아도 남는다(지우는 것은 잠금 클라이언트)."""
    w = World({'A': 'ZA'})
    core = make_core(w, w.client.errors)
    assert w.client.acquire('A')
    w.service.renew_reply = 'AGENT_OFF'
    due(w)
    w.client.renew_due()

    assert [e['errorType'] for e in core.build_state()['errors']] == [vm.ZONE_LOCK_RENEW_FAILED]
    assert core.runner.receive(order())
    assert [e['errorType'] for e in core.build_state()['errors']] == [vm.ZONE_LOCK_RENEW_FAILED]


def test_disabled_lock_adds_nothing_to_state():
    """잠금 꺼짐(NoZoneLock, 연결부 기본값)이면 오류 공급이 없고 state errors는 예전과 같다."""
    w = World({'A': 'ZA'})
    w.client = NoZoneLock()
    core = make_core(w, getattr(w.client, 'errors', lambda: []))
    default_core = make_core(w)

    assert not hasattr(NoZoneLock(), 'errors')
    assert core.build_state()['errors'] == [] == default_core.build_state()['errors']


@pytest.mark.skipif(not SCHEMA_DIR, reason='EYETOARM_VDA_SCHEMA_DIR 없음(공식 스키마 사본 경로)')
def test_state_with_renew_warnings_matches_official_schema():
    """예외·LEASE_MISMATCH 경고가 함께 실린 state가 공식 state 스키마를 통과한다."""
    jsonschema = pytest.importorskip('jsonschema')
    w = BoomWorld()
    core = make_core(w, w.client.errors)
    assert w.client.acquire('A') and w.client.acquire('B')
    w.boom[('RENEW', 'ZA')] = RuntimeError('rclpy 내부 오류')
    w.service.renew_reply = 'LEASE_MISMATCH'
    due(w)
    w.client.renew_due()

    state = core.build_state()
    assert sorted(e['errorReferences'][0]['referenceValue'] for e in state['errors']) == ['ZA', 'ZB']
    with open(os.path.join(SCHEMA_DIR, 'state.schema'), encoding='utf-8') as f:
        jsonschema.validate(state, json.load(f))
