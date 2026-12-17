"""LLM 조언 시험용 장면 S10 (A 요청 E-19, 2026-12-17 A 결정: 시작 배치로 보류 중 갈림 1번)과 실행기 연결 시험."""

import json
from pathlib import Path

import pytest

from central_agent.advisor import Advice
from central_agent.eventlog import EventLog
from central_agent.tools import run_scenarios
from central_agent.tools.scenarios import ALL, LLM_SCENES, S10, LlmScene, Verdict
from test_fakes import Loop
from test_harness import LoopCtx, play

CONFIG = Path(__file__).resolve().parent.parent / 'config'


def test_s10_passes_without_llm_and_fills_cell_first():
    """조언 없이도 통과하고, 갈린 순간 1번에서 규칙대로 셀 채우기를 먼저 맡는다."""
    v, ctx = play(S10())
    assert v.ok, (v.reason, ctx.notes)
    assert sum('후보가 갈린 순간' in n for n in ctx.notes) >= 1
    assert [n for n in ctx.notes if n.startswith('먼저 맡은 작업')] == [
        f'먼저 맡은 작업: {taken_id(ctx)} 셀 채우기']


def taken_id(ctx):
    """notes에서 먼저 맡은 작업 번호를 꺼낸다."""
    return next(n.split()[3] for n in ctx.notes if n.startswith('먼저 맡은 작업'))


class PickLast:
    """후보 가운데 마지막을 고르는 가짜 조언자(규칙 순위와 다르게 고르는지 보려고)."""

    def __init__(self):
        self.calls = []

    def advise(self, serial, options, context):
        self.calls.append(len(options))
        return Advice(options[-1]['task_id'], '마지막 후보')


def test_s10_with_advisor_records_llm_choices():
    """조언자를 켜면 갈린 순간에 조언자를 부르고, 고른 배정(빼기)을 화면 이벤트와 사건 기록에 남긴다."""
    lines = []
    sc = S10()
    loop = Loop(classes=sc.classes, interval_s=sc.interval_s, sorter=sc.sorter, advisor=PickLast(),
                log=EventLog(sink=lines.append), empty_cells=sc.empty_cells,
                full_pallets=sc.full_pallets, **sc.amr)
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
    assert [n for n in ctx.notes if n.startswith('먼저 맡은 작업')] == [
        f'먼저 맡은 작업: {picks[0]["task_id"]} 꽉 찬 파레트 빼기']        # 규칙(셀 채우기)과 다르게 고름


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
    """기본 S10은 보류 중 갈림 장면이고 시작 배치(CELL_2 비움, P1 꽉 참)와 순간 1번을 쓴다."""
    sc = ALL['S10']()
    assert sc.name == 'S10' and sc.classes == ('BOLT_A', 'BOLT_B')
    assert (sc.empty_cells, sc.full_pallets, sc.scene.min_moments) == (('CELL_2',), ('P1',), 1)


# ---- 실행기 ----

def runner(llm='', model=''):
    r = object.__new__(run_scenarios.Runner)        # MQTT 없이 인자·기록 정리만 시험
    r.config_dir, r.llm, r.llm_model = '', llm, model
    r.run_config_dir = ''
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


# ---- 시작 배치(S10) ----

def test_start_layout_rejects_wrong_names():
    """시작 배치에 셀이 아닌 자리나 쓰는 파레트가 아닌 것을 주면 바로 알린다."""
    from central_agent.config import load_config
    from central_agent.tools.scenarios import start_config, start_world
    cfg = load_config(CONFIG)
    with pytest.raises(ValueError):
        start_config(cfg, ('STORE_1',))
    with pytest.raises(ValueError):
        start_world(cfg, ('P2',))                         # P2는 처음에 대기(STAGED)


def test_runner_writes_start_config_and_state_that_restores(tmp_path):
    """실행기가 시작 배치용 설정 사본과 상태 파일을 만들고, E가 그 둘로 복원하면 같은 배치가 된다."""
    from central_agent.config import load_config
    from central_agent.core import AgentCore
    from central_agent.registry import build_world
    sc = S10()
    dst = run_scenarios.write_start(sc, str(CONFIG), tmp_path)
    assert dst == str(tmp_path / 'config')
    assert run_scenarios.write_start(ALL['S1'](), str(CONFIG), tmp_path / 's1') == ''

    r = runner()
    r.run_config_dir = dst
    assert f'config_dir:={dst}' in r._agent_args(tmp_path)

    cfg = load_config(dst)
    core = AgentCore(cfg, build_world(cfg))
    note = core.restore_from(json.loads((tmp_path / 'state.json').read_text(encoding='utf-8')), 0)
    assert note.startswith('상태 파일 복원'), note
    w = core.world
    assert 'P2' not in w.pallets and w.slots['CELL_2'].occupied_by is None
    assert w.pallets['P1'].state == 'FULL_WAITING' and w.pallets['P1'].slot_id == 'CELL_1'
    assert all(b.count == w.thresholds[b.part_class].max_count for b in w.pallets['P1'].bins.values())



def test_runner_gives_fake_amr_same_config_dir(tmp_path):
    """실행기는 가짜 로봇에도 E 노드와 같은 설정 폴더(시작 배치 사본이 있으면 그것)를 넘긴다."""
    r = runner()
    assert r._amr_config() == []
    r.config_dir = str(CONFIG)
    assert r._amr_config() == ['--config-dir', str(CONFIG)]
    r.run_config_dir = str(tmp_path / 'config')
    assert r._amr_config() == ['--config-dir', str(tmp_path / 'config')]
