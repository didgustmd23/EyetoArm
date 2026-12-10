"""LLM 조언 시험용 장면 S10 (A 요청 E-19, 선택지 ①)과 실행기 연결 시험."""

import json
from pathlib import Path

import pytest

from central_agent.advisor import Advice
from central_agent.eventlog import EventLog
from central_agent.tools import run_scenarios
from central_agent.tools.scenarios import ALL, LLM_SCENES, S10, LlmScene, Verdict
from test_fakes import Loop
from test_harness import LoopCtx, play


def test_s10_passes_without_llm_and_counts_split_moments():
    v, ctx = play(S10())
    assert v.ok, (v.reason, ctx.notes)
    assert sum('후보가 갈린 순간' in n for n in ctx.notes) >= 3


class PickLast:
    """후보 가운데 마지막을 고르는 가짜 조언자(규칙 순위와 다르게 고르는지 보려고)."""

    def __init__(self):
        self.calls = []

    def advise(self, serial, options, context):
        self.calls.append(len(options))
        return Advice(options[-1]['task_id'], '마지막 후보')


def test_s10_with_advisor_records_llm_choices():
    lines = []
    sc = S10()
    loop = Loop(classes=sc.classes, interval_s=sc.interval_s, advisor=PickLast(),
                log=EventLog(sink=lines.append))
    ctx = LoopCtx(loop)
    assert loop.cmd('START')['accepted']
    verdict = None
    for _ in range(int(sc.timeout_s)):
        loop.run(1)
        verdict = sc.step(loop.core.status(loop.t * 1_000_000_000, 0), ctx)
        if verdict is not None:
            break
    assert verdict is not None and verdict.ok, (verdict, ctx.notes)
    assert loop.core.advisor.calls and all(n >= 2 for n in loop.core.advisor.calls)
    assert any('LLM: 마지막 후보' in e for e in loop.events)             # 화면 이벤트
    recs = [json.loads(x) for x in lines]
    picks = [r for r in recs if r['event'] == 'llm_assign']
    assert picks and all(r['note'] == 'LLM: 마지막 후보' for r in picks)  # 사건 기록(jsonl)


def test_scenes_are_pluggable_for_choice_two():
    """선택지 ②를 더할 때는 LlmScene을 LLM_SCENES에 넣고 S10(scene)을 부르면 된다."""
    LLM_SCENES['__test'] = LlmScene(
        '시험용 가짜 장면', '아무 순간도 안 생김', lambda snap: None, timeout_s=3.0)
    try:
        sc = S10('__test')
        assert sc.name == 'S10-__test' and sc.timeout_s == 3.0
        v, _ = play(sc)
        assert v == Verdict(False, 'timeout')
    finally:
        del LLM_SCENES['__test']


def test_s10_is_registered_with_default_scene():
    assert ALL['S10']().name == 'S10' and ALL['S10']().classes == ('BOLT_A', 'BOLT_B')


# ---- 실행기 ----

def runner(llm='', model=''):
    r = object.__new__(run_scenarios.Runner)        # MQTT 없이 인자·기록 정리만 시험
    r.config_dir, r.llm, r.llm_model = '', llm, model
    r.notes = []
    return r


def test_runner_passes_llm_params_only_when_asked():
    assert not any('llm' in a for a in runner()._agent_args(Path('/tmp/x')))
    args = runner('ollama', 'qwen2.5:3b')._agent_args(Path('/tmp/x'))
    assert 'llm_backend:=ollama' in args and 'llm_model:=qwen2.5:3b' in args
    assert not any('llm_model' in a for a in runner('claude')._agent_args(Path('/tmp/x')))


def test_runner_counts_llm_picks_from_event_log(tmp_path):
    (tmp_path / 'central_agent-1.jsonl').write_text(
        '\n'.join(json.dumps({'event': e, **kw}, ensure_ascii=False, separators=(',', ':')) for e, kw in [
            ('llm_assign', {'note': 'LLM: a'}), ('llm_assign', {'note': 'LLM: b'}),
            ('llm', {'text': 'LLM ollama 실패 TimeoutError: x'}), ('llm', {'text': 'LLM ollama 준비됨'}),
            ('decision', {'note': ''})]) + '\n', encoding='utf-8')
    r = runner('ollama')
    r._note_llm(tmp_path)
    assert r.notes == ['LLM(ollama) 고른 배정 2건, 호출 실패 1건']
    r2 = runner()
    r2._note_llm(tmp_path)
    assert r2.notes == []                                  # 끄면 적지 않음


def test_node_param_names_match_runner():
    src = (Path(__file__).resolve().parent.parent / 'central_agent' / 'agent_node.py').read_text(
        encoding='utf-8')
    assert "declare_parameter('llm_backend'" in src and "declare_parameter('llm_model'" in src
