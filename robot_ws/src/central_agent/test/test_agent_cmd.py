"""agent_cmd(화면 대신 명령·상태 보기) 시험: 요청 JSON과 상태 요약. 브로커 없이."""

import json
from pathlib import Path

import pytest

from central_agent.core import COMMANDS
from central_agent.tools.agent_cmd import UsageError, build_request, summarize
from test_fakes import SEC, Loop

EXAMPLES = Path(__file__).resolve().parents[4] / 'docs' / 'protocol' / 'examples'


@pytest.mark.parametrize('words,fields', [
    (['start'], {'command': 'START'}),
    (['SET_AUTO_RECOVERY', 'on'], {'command': 'SET_AUTO_RECOVERY', 'flag': True}),
    (['RETRY', 'T3'], {'command': 'RETRY', 'task_id': 'T3'}),
    (['SET_MAX_COUNT', 'bolt_a', '8'], {'command': 'SET_MAX_COUNT', 'part_class': 'BOLT_A',
                                        'max_count': 8}),
    (['EMPTY_BIN', 'nut'], {'command': 'EMPTY_BIN', 'part_class': 'NUT'}),
    (['recover_arm'], {'command': 'RECOVER_ARM'}),
])
def test_requests_match_command_examples(words, fields):
    req = build_request(words, 'r1')
    assert {k: req[k] for k in fields} == fields and req['request_id'] == 'r1'
    assert req['command'] in COMMANDS


def test_request_shape_matches_published_example():
    ex = json.loads((EXAMPLES / 'agent_command' / 'empty_bin_request.json').read_text())
    req = build_request(['EMPTY_BIN', 'NUT'], ex['request_id'])
    assert {k: ex[k] for k in req if k != 'requester'} == {k: v for k, v in req.items()
                                                           if k != 'requester'}


@pytest.mark.parametrize('words', [[], ['JUMP'], ['RETRY'], ['SET_MAX_COUNT', 'NUT', 'ten'],
                                   ['SET_AUTO_RECOVERY', 'maybe'], ['START', 'now'],
                                   ['RECOVER_ARM', '7']])
def test_bad_words_are_usage_errors(words):
    with pytest.raises(UsageError):
        build_request(words)


def test_request_is_accepted_by_core():
    loop = Loop()
    for words in (['START'], ['SET_MAX_COUNT', 'BOLT_A', '8'], ['PAUSE']):
        assert loop.core.on_command(build_request(words), SEC, 0.0)['accepted'], words


@pytest.mark.parametrize('name', ['status_running.json', 'status_paused.json',
                                  'status_needs_user.json'])
def test_summary_reads_published_examples(name):
    st = json.loads((EXAMPLES / 'agent_status' / name).read_text())
    lines = summarize(st)
    assert lines[0].startswith(f"#{st['status_seq']} {st['mode']}")
    assert any('파레트 P2' in line and 'BOLT_A' in line and 'BOLT_B' in line for line in lines)
    if name == 'status_needs_user.json':
        assert 'EMPTY_BIN NUT' in lines[-1] and 'GRIPPER_JAMMED' in lines[-1]
