"""서비스 요청 기억과 시간 초과 시험 (이슈 #264).

이슈 재현: get_run 요청이 나간 사이 C가 다시 켜져 응답이 오지 않음 → 예전에는 다시 조회하지 않아
분류 팔 사본이 오래되고 계획이 멈춤. 노드(agent_node)는 Calls로 요청을 기억해 시간이 지나면
잃은 것으로 처리한다(get_run 다시 조회, set_sort_plan 다시 보냄, recover_run 사용자에게).
실제 ROS 재현(첫 get_run에 끝까지 답하지 않는 가짜 C)은 고치기 전 요청 1개에서 멈췄고,
고친 뒤 2 s 뒤 다시 조회해 이어 감(2026-12-02 확인).
"""

from central_agent.calls import Calls


def clock(start=100.0):
    now = [start]
    return now, (lambda: now[0])


def test_issue_264_lost_get_run_is_expired_and_polled_again():
    now, fn = clock()
    calls = Calls(2.0, fn)
    first = calls.start('get_run')
    assert calls.busy('get_run')                       # 시간 안: 다시 보내지 않음
    now[0] += 2.5                                      # 응답이 끝내 오지 않음
    assert not calls.busy('get_run')                   # 다시 조회해도 됨
    assert calls.expired() == [('get_run', None)]
    assert calls.expired() == []                       # 한 번만 꺼냄
    second = calls.start('get_run')
    assert calls.finish(first) == (False, None)        # 늦게 온 옛 응답은 버림
    assert calls.finish(second) == (True, None)


def test_issue_264_lost_sort_plan_payload_comes_back_for_resend():
    now, fn = clock()
    calls = Calls(2.0, fn)
    entries = [{'part_class': 'BOLT_A', 'action': 'HOLD', 'place_table_generation': 2}]
    token = calls.start('set_sort_plan', entries)
    now[0] += 3.0
    assert calls.expired() == [('set_sort_plan', entries)]   # 노드가 「모름」으로 되돌려 다시 냄
    assert calls.finish(token) == (False, None)


def test_names_are_independent_and_answered_calls_never_expire():
    now, fn = clock()
    calls = Calls(2.0, fn)
    run = calls.start('get_run')
    calls.start('recover_run', '1/4')
    assert calls.finish(run) == (True, None)
    now[0] += 5.0
    assert calls.expired() == [('recover_run', '1/4')]


def test_per_call_timeout_waits_longer_for_slow_service():
    # EF-09: 팔 복구 응답은 3 s 넘게 걸려도 잃은 것으로 치면 안 됨
    now, fn = clock()
    calls = Calls(2.0, fn)
    calls.start('get_run')
    rec = calls.start('recover_run', 'k', 30.0)
    now[0] += 5.0
    assert calls.expired() == [('get_run', None)]
    assert calls.busy('recover_run')
    assert calls.finish(rec) == (True, 'k')
