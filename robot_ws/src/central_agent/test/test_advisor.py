"""LLM 조언자 시험 (A 요청 E-19). 모델·네트워크 없이 가짜 백엔드로 확인한다."""

from pathlib import Path

import pytest

from central_agent import advisor as adv
from central_agent.advisor import Advice, LlmAdvisor, parse_choice
from central_agent.config import load_config
from central_agent.model import AmrView, PalletState as P, Priority, Task, TaskKind, TaskState as T
from central_agent.planner import D, Params, _assign, _choose
from central_agent.registry import build_world

CONFIG_DIR = Path(__file__).resolve().parent.parent / 'config'
PRM = Params()
IDS = {'T1', 'T2'}


# ---- 답 검사 ----

def test_parse_accepts_valid_choice():
    a = parse_choice('{"pick": "T2", "reason": "배터리가 낮아 충전이 먼저"}', IDS)
    assert a == Advice('T2', '배터리가 낮아 충전이 먼저')


@pytest.mark.parametrize('text', [
    '', 'no json here', '{"pick": "T9", "reason": "x"}',      # 후보에 없음
    '{"pick": 2, "reason": "x"}', '{"reason": "x"}', '[1, 2]', '{broken',
])
def test_parse_rejects_invalid(text):
    assert parse_choice(text, IDS) is None


def test_parse_handles_fences_think_and_long_reason():
    text = '<think>음...</think>```json\n{"pick": "T1", "reason": "' + 'ㅁ' * 500 + '"}\n```'
    a = parse_choice(text, IDS)
    assert a.task_id == 'T1' and len(a.reason) == adv.REASON_MAX_CHARS


def test_parse_non_string_reason_becomes_empty():
    assert parse_choice('{"pick": "T1", "reason": ["a"]}', IDS) == Advice('T1', '')


# ---- 조언자: 기억·제한·실패 ----

class FakeBackend:
    name = 'fake'

    def __init__(self, reply='{"pick": "T2", "reason": "이유"}', error=None):
        self.reply, self.error, self.calls = reply, error, 0

    def complete(self, system, user, timeout_s):
        self.calls += 1
        if self.error:
            raise self.error
        return self.reply


def opts(*ids):
    return [{'task_id': i, 'kind': 'GO_TO', 'priority': 3} for i in ids]


def make(backend, **kw):
    clock = {'t': 0.0}
    a = LlmAdvisor(backend, threaded=False, clock=lambda: clock['t'], **kw)
    return a, clock


def test_asks_once_per_candidate_list_and_remembers():
    b = FakeBackend()
    a, _ = make(b)
    for _ in range(5):
        assert a.advise('amr_1', opts('T1', 'T2'), {}) == Advice('T2', '이유')   # 동기 호출: 바로 답
    assert b.calls == 1                                     # 같은 목록은 다시 묻지 않음


def test_candidate_change_asks_again():
    b = FakeBackend()
    a, _ = make(b)
    a.advise('amr_1', opts('T1', 'T2'), {})
    a.advise('amr_1', opts('T1', 'T2', 'T3'), {})
    assert b.calls == 2


def test_battery_band_change_asks_again():
    b = FakeBackend()
    a, _ = make(b)
    a.advise('amr_1', opts('T1', 'T2'), {'battery_band': 'OK'})
    a.advise('amr_1', opts('T1', 'T2'), {'battery_band': 'LOW'})
    assert b.calls == 2


def test_recheck_after_interval_asks_again():
    b = FakeBackend()
    a, clock = make(b, recheck_s=30.0)
    a.advise('amr_1', opts('T1', 'T2'), {})
    clock['t'] = 31.0
    b.reply = '{"pick": "T1", "reason": "새 답"}'
    assert a.advise('amr_1', opts('T1', 'T2'), {}) == Advice('T1', '새 답')
    assert b.calls == 2


def test_backend_error_falls_back_and_backs_off():
    b = FakeBackend(error=TimeoutError('느림'))
    events = []
    a, clock = make(b, on_event=events.append)
    for _ in range(4):
        assert a.advise('amr_1', opts('T1', 'T2'), {}) is None
    assert b.calls == 1                                     # 실패해도 recheck_s 동안 다시 안 부름
    assert any('실패' in e for e in events)
    clock['t'] = 31.0
    a.advise('amr_1', opts('T1', 'T2'), {})
    assert b.calls == 2


def test_invalid_answer_is_dropped():
    a, _ = make(FakeBackend(reply='{"pick": "T9", "reason": "x"}'))
    a.advise('amr_1', opts('T1', 'T2'), {})
    assert a.advise('amr_1', opts('T1', 'T2'), {}) is None


def threaded_slow(clock, timeout_s=3.0, reply='{"pick": "T2", "reason": "이유"}'):
    import threading
    gate, started = threading.Event(), threading.Event()

    class Slow(FakeBackend):
        def complete(self, system, user, timeout_s):
            started.set()
            gate.wait(5)
            return super().complete(system, user, timeout_s)

    a = LlmAdvisor(Slow(reply=reply), threaded=True, timeout_s=timeout_s,
                   clock=lambda: clock['t'])
    return a, gate, started


def wait_until(cond, seconds=2.0):
    import time
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


def test_waits_for_answer_then_uses_it():
    clock = {'t': 0.0}
    a, gate, started = threaded_slow(clock)
    assert a.advise('amr_1', opts('T1', 'T2'), {}) is adv.WAIT       # 바로 돌아오고, 배정을 미룸
    assert started.wait(2)
    assert a.advise('amr_1', opts('T1', 'T2'), {}) is adv.WAIT       # 답이 올 때까지 계속
    assert a.advise('amr_1', opts('T1', 'T2', 'T3'), {}) is None     # 다른 목록은 규칙으로
    gate.set()
    assert wait_until(lambda: a.advise('amr_1', opts('T1', 'T2'), {}) == Advice('T2', '이유'))


def test_wait_ends_at_timeout_and_falls_back_to_rules():
    clock = {'t': 0.0}
    a, gate, started = threaded_slow(clock, timeout_s=3.0)
    assert a.advise('amr_1', opts('T1', 'T2'), {}) is adv.WAIT
    clock['t'] = 2.9
    assert a.advise('amr_1', opts('T1', 'T2'), {}) is adv.WAIT
    clock['t'] = 3.1
    assert a.advise('amr_1', opts('T1', 'T2'), {}) is None           # 제한 시간 뒤엔 규칙 순위로
    gate.set()


def test_from_config_off_by_default():
    assert adv.from_config({}) is None
    assert adv.from_config({'enabled': False}) is None
    assert isinstance(adv.from_config({'enabled': True}), LlmAdvisor)


def test_make_backend_rejects_unknown():
    with pytest.raises(ValueError):
        adv.make_backend({'backend': 'gpt'})


OLLAMA_CFG = {'backend': 'ollama', 'model': 'qwen2.5:3b', 'url': 'http://localhost:11434'}


def test_ollama_url_env_overrides_config(monkeypatch):
    """EYETOARM_LLM_URL이 있으면 설정 url 대신 그 값을 쓴다(끝 / 는 떼어 냄)."""
    monkeypatch.setenv(adv.LLM_URL_ENV, 'http://192.0.2.10:11434/')
    assert adv.make_backend(OLLAMA_CFG).url == 'http://192.0.2.10:11434'


def test_ollama_url_from_config_without_env(monkeypatch):
    """EYETOARM_LLM_URL이 없으면 설정 url을 그대로 쓴다."""
    monkeypatch.delenv(adv.LLM_URL_ENV, raising=False)
    assert adv.make_backend(OLLAMA_CFG).url == 'http://localhost:11434'


def test_ollama_url_from_config_with_blank_env(monkeypatch):
    """EYETOARM_LLM_URL이 빈 값(공백만 포함)이면 설정 url을 쓴다."""
    monkeypatch.setenv(adv.LLM_URL_ENV, '  ')
    assert adv.make_backend(OLLAMA_CFG).url == 'http://localhost:11434'


def test_from_config_reports_ollama_url_once(monkeypatch):
    """조언자를 만들 때 쓰는 Ollama 주소를 사건으로 한 번 남긴다(미리 올리기는 안 함)."""
    monkeypatch.setenv(adv.LLM_URL_ENV, 'http://192.0.2.10:11434')
    events = []
    adv.from_config({**OLLAMA_CFG, 'enabled': True}, on_event=events.append)
    assert events == ['LLM ollama 주소 http://192.0.2.10:11434']


def test_claude_backend_uses_sdk_and_checks_refusal():
    class Block:
        type = 'text'
        text = '{"pick": "T1", "reason": "r"}'

    class Resp:
        stop_reason = 'end_turn'
        content = [Block()]

    seen = {}

    class Client:
        def with_options(self, **kw):
            seen['opts'] = kw
            return self

        class messages:
            @staticmethod
            def create(**kw):
                seen['req'] = kw
                return Resp()

    b = adv.ClaudeBackend('claude-haiku-5-5', client=Client())
    assert parse_choice(b.complete('sys', 'user', 2.0), IDS).task_id == 'T1'
    assert seen['opts'] == {'timeout': 2.0, 'max_retries': 0}
    assert seen['req']['model'] == 'claude-haiku-5-5' and 'temperature' not in seen['req']
    Resp.stop_reason = 'refusal'
    with pytest.raises(RuntimeError):
        b.complete('sys', 'user', 2.0)


# ---- planner 연결 ----

@pytest.fixture
def world():
    w = build_world(load_config(CONFIG_DIR))
    w.amrs['amr_1'] = AmrView('amr_1')
    w.amrs['amr_1'].soc = 80.0
    return w


def task(tid, priority, kind=TaskKind.GO_TO, created=0):
    return Task(task_id=tid, kind=kind, priority=priority, created_ns=created, to_slot='PARK')


class Spy:
    def __init__(self, pick=None, reason='이유', error=False):
        self.pick, self.reason, self.error, self.calls = pick, reason, error, []

    def advise(self, serial, options, context):
        self.calls.append((serial, options, context))
        if self.error:
            raise RuntimeError('boom')
        return Advice(self.pick, self.reason) if self.pick else None


def test_choose_without_advisor_is_rule_order(world):
    c = [task('T1', Priority.CHARGE), task('T2', Priority.PARK)]
    assert _choose(world, 'amr_1', c, PRM, None) == (c[0], '')


def test_choose_uses_advice_with_reason(world):
    c = [task('T1', Priority.STAGE_EMPTY), task('T2', Priority.CHARGE)]
    spy = Spy('T2', '배터리 여유')
    t, note = _choose(world, 'amr_1', c, PRM, spy)
    assert t.task_id == 'T2' and note == 'LLM: 배터리 여유'
    serial, options, ctx = spy.calls[0]
    assert [o['task_id'] for o in options] == ['T1', 'T2'] and ctx['battery_pct'] == 80.0


@pytest.mark.parametrize('spy', [Spy(None), Spy('T9'), Spy(error=True)])
def test_choose_falls_back_to_rules(world, spy):
    c = [task('T1', Priority.STAGE_EMPTY), task('T2', Priority.CHARGE)]
    assert _choose(world, 'amr_1', c, PRM, spy) == (c[0], '')


@pytest.mark.parametrize('top', [Priority.RECOVERY, Priority.SWAP, Priority.URGENT_CHARGE])
def test_safety_tasks_never_go_to_llm(world, top):
    spy = Spy('T2')
    c = [task('T1', top), task('T2', Priority.PARK)]
    assert _choose(world, 'amr_1', c, PRM, spy) == (c[0], '')
    assert spy.calls == []


def test_single_candidate_never_asks(world):
    spy = Spy('T1')
    c = [task('T1', Priority.CHARGE)]
    assert _choose(world, 'amr_1', c, PRM, spy) == (c[0], '')
    assert spy.calls == []


def test_assign_with_llm_picks_other_task_and_still_one_per_robot(world):
    t1, t2 = task('T1', Priority.STAGE_EMPTY), task('T2', Priority.PARK, created=1)
    world.tasks.update({'T1': t1, 'T2': t2})
    avail = {'amr_1': 'IDLE'}
    out = _assign(world, avail, 10, PRM, advisor=Spy('T2', '대기가 낫다'))
    assert [(d.task_id, d.note) for d in out] == [('T2', 'LLM: 대기가 낫다')]
    out = _assign(world, avail, 10, PRM, advisor=None)
    assert [(d.task_id, d.note) for d in out] == [('T1', '')]


# ---- 볼트 보류 중 셀 채우기·꽉 찬 파레트 빼기 갈림(r3, 2026-12-17) ----

def fill_task(tid='T1', created=0):
    """보관 자리 P3을 빈 CELL_2로 가져가는 셀 채우기(교체 순위)."""
    return Task(task_id=tid, kind=TaskKind.MOVE_PALLET, priority=Priority.SWAP, created_ns=created,
                pallet_id='P3', from_slot='STORE_1', to_slot='CELL_2', target_state=P.STAGED,
                plan_id='FILL/CELL_2')


def out_task(tid='T2', created=1):
    """꽉 찬 P1을 든 채 출하장으로 가져가는 빼기(교체 순위)."""
    return Task(task_id=tid, kind=TaskKind.MOVE_PALLET, priority=Priority.SWAP, created_ns=created,
                pallet_id='P1', from_slot='CELL_1', to_slot='SHIP_2', target_state=P.AT_DRAIN,
                plan_id='SWAP/BOLT_A', keep_load=True)


class Says:
    """정해 둔 값을 그대로 돌려주는 조언자(형식 오류 흉내)."""

    def __init__(self, value):
        self.value, self.calls = value, []

    def advise(self, serial, options, context):
        self.calls.append(options)
        return self.value


def hold_world(world):
    """옮기는 셀에 쓰는 파레트가 없게(볼트 보류) 하고 셀 채우기·빼기를 대기에 둔다."""
    for p in world.pallets.values():
        if p.state == P.ACTIVE and world.slots[p.slot_id].transport:
            p.state = P.FULL_WAITING
    fill, out = fill_task(), out_task()
    world.tasks.update({'T1': fill, 'T2': out})
    return fill, out


def test_hold_split_asks_advisor_with_fill_and_out_only(world):
    """보류 중 같은 순위의 셀 채우기·빼기면 조언자를 부르고, 그 둘만 묻는다(낮은 순위 후보는 빼고)."""
    spy = Spy(None)
    c = [fill_task(), out_task(), task('T3', Priority.PARK)]
    assert _choose(world, 'amr_1', c, PRM, spy, hold=True) == (c[0], '')
    assert [o['task_id'] for o in spy.calls[0][1]] == ['T1', 'T2']


def test_hold_split_default_is_fill_first(world):
    """조언자가 없거나 답이 없으면 W6 규칙대로 셀 채우기 먼저."""
    c = [fill_task(), out_task()]
    assert _choose(world, 'amr_1', c, PRM, None, hold=True) == (c[0], '')
    assert _choose(world, 'amr_1', c, PRM, Spy(None), hold=True) == (c[0], '')


def test_hold_split_follows_advisor_pick_of_out(world):
    """조언자가 빼기를 고르면 따르고 고른 이유를 남긴다."""
    c = [fill_task(), out_task()]
    warn = []
    t, note = _choose(world, 'amr_1', c, PRM, Spy('T2', '출하장이 비었다'), hold=True, warn=warn)
    assert t.task_id == 'T2' and note == 'LLM: 출하장이 비었다' and warn == []


@pytest.mark.parametrize('adv, said', [
    (Spy('T9'), '후보 밖'),
    (Spy('T3'), '후보 밖'),               # 후보에는 있어도 묻지 않은 낮은 순위 작업
    (Spy(error=True), '조언자 오류'),
    (Says('T2'), '형식 오류'),            # Advice가 아닌 값
    (Says(Advice(None, 'x')), '형식 오류'),
])
def test_hold_split_bad_answer_falls_back_and_is_recorded(world, adv, said):
    """후보 밖 답·형식 오류·조언자 오류는 셀 채우기(기본)로 가고 그 사실을 적는다."""
    c = [fill_task(), out_task(), task('T3', Priority.PARK)]
    warn = []
    assert _choose(world, 'amr_1', c, PRM, adv, hold=True, warn=warn) == (c[0], '')
    assert len(warn) == 1 and said in warn[0] and 'T1' in warn[0]


def test_no_hold_split_never_asks(world):
    """보류가 아니면 같은 순위 셀 채우기·빼기여도 조언자를 부르지 않는다(교체는 안전 작업)."""
    spy = Spy('T2')
    c = [fill_task(), out_task()]
    assert _choose(world, 'amr_1', c, PRM, spy, hold=False) == (c[0], '')
    assert spy.calls == []


def test_swap_split_needs_both_fill_and_out(world):
    """보류 중이어도 셀 채우기 둘(또는 빼기만)이면 갈림이 아니므로 부르지 않는다."""
    spy = Spy('T2')
    c = [fill_task('T1'), fill_task('T2', created=1)]
    assert _choose(world, 'amr_1', c, PRM, spy, hold=True) == (c[0], '')
    assert spy.calls == []


def test_assign_hold_split_records_pick_and_fallback(world):
    """_assign: 보류 중 갈림에서 고른 배정은 이유와 함께, 잘못된 답은 기록 결정과 함께 셀 채우기로."""
    hold_world(world)
    avail = {'amr_1': 'IDLE'}

    out = _assign(world, avail, 10, PRM, advisor=None)
    assert [(d.kind, d.task_id, d.note) for d in out] == [(D.ASSIGN, 'T1', '')]

    out = _assign(world, avail, 10, PRM, advisor=Spy('T2', '빼기 먼저'))
    assert [(d.kind, d.task_id, d.note) for d in out] == [(D.ASSIGN, 'T2', 'LLM: 빼기 먼저')]

    out = _assign(world, avail, 10, PRM, advisor=Spy('T9'))
    assert [(d.kind, d.task_id) for d in out] == [(D.LLM_FALLBACK, 'T1'), (D.ASSIGN, 'T1')]
    assert '후보 밖' in out[0].note and out[1].note == ''


def test_assign_without_hold_does_not_ask_for_same_tasks(world):
    """_assign: 쓰는 파레트가 있으면(보류 아님) 같은 두 작업이어도 조언자를 부르지 않는다."""
    world.tasks.update({'T1': fill_task(created=1), 'T2': out_task(created=0)})
    spy = Spy('T1')
    out = _assign(world, {'amr_1': 'IDLE'}, 10, PRM, advisor=spy)
    assert spy.calls == [] and [(d.task_id, d.note) for d in out] == [('T2', '')]   # 생긴 순서 그대로


def test_core_advisor_is_off_by_default():
    from central_agent.core import AgentCore
    cfg = load_config(CONFIG_DIR)
    assert cfg.agent['llm']['enabled'] is False
    assert AgentCore(cfg, build_world(cfg)).advisor is None
    on = AgentCore(cfg, build_world(cfg), advisor=Spy())
    assert on.advisor is not None


def test_warmup_runs_backend_warmup_once_and_swallows_errors():
    import threading
    done = threading.Event()
    events = []

    class B(FakeBackend):
        def warmup(self):
            done.set()
            raise TimeoutError('로딩 중')

    a = LlmAdvisor(B(), threaded=False, on_event=events.append)
    a.warmup()
    assert done.wait(2)
    for _ in range(50):
        if events:
            break
        threading.Event().wait(0.02)
    assert any('준비 실패' in e for e in events)
    LlmAdvisor(FakeBackend(), threaded=False).warmup()        # warmup이 없는 백엔드는 그냥 넘김


def test_choose_waits_when_advisor_says_wait(world):
    class Waiter:
        def advise(self, *a):
            return adv.WAIT

    c = [task('T1', Priority.STAGE_EMPTY), task('T2', Priority.CHARGE)]
    assert _choose(world, 'amr_1', c, PRM, Waiter()) == (None, 'WAIT')


def test_assign_skips_robot_while_waiting_then_assigns(world):
    class Late:
        def __init__(self):
            self.answer = adv.WAIT

        def advise(self, *a):
            return self.answer

    late = Late()
    world.tasks.update({'T1': task('T1', Priority.STAGE_EMPTY), 'T2': task('T2', Priority.CHARGE, created=1)})
    avail = {'amr_1': 'IDLE'}
    assert _assign(world, avail, 10, PRM, advisor=late) == []        # 기다리는 동안 아무것도 안 줌
    late.answer = Advice('T2', '늦게 온 답')
    out = _assign(world, avail, 11, PRM, advisor=late)
    assert [(d.task_id, d.note) for d in out] == [('T2', 'LLM: 늦게 온 답')]
    late.answer = None                                               # 제한 시간 뒤(답 없음)
    out = _assign(world, avail, 12, PRM, advisor=late)
    assert [(d.task_id, d.note) for d in out] == [('T1', '')]
