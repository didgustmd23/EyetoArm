"""평가 취합(eval_report) 시험: 메모리 루프로 만든 사건 기록에서 §10.6 지표가 맞게 나오는지."""

import json

from central_agent.tools import eval_report as er
from central_agent.tools.scenarios import S2A, S9
from test_eventlog import recorded
from test_fakes import Loop, swapped


def started(loop, *cmds):
    lines = recorded(loop)
    for c, kw in cmds:
        loop.cmd(c, **kw)
    return lines


def rows_of(lines, path='run.jsonl'):
    rows = [json.loads(x) for x in lines]
    for r in rows:
        r['_file'] = path
    return rows


def test_swap_round_gives_transport_and_hold_metrics():
    loop = Loop()
    lines = started(loop, ('START', {}))
    loop.run(120, until=swapped)                  # 교체 한 바퀴(P1이 출하장에서 셀로 돌아옴)
    assert swapped(loop)
    rep = er.aggregate(rows_of(lines))
    t = rep['transport']
    done = [x for x in loop.world.tasks.values() if x.state == 'SUCCEEDED' and x.kind == 'MOVE_PALLET']
    assert t['succeeded'] == len(done) and t['attempts'] >= len(done) and t['failed'] == 0
    assert t['success_rate'] == 1.0
    assert t['order_to_done_sim_s']['n'] == len(done) and 0 < t['order_to_done_sim_s']['median'] < 30
    assert rep['runs'] == [loop.world.agent.run_id]
    tp = rep['throughput']['by_class']['BOLT_A']
    assert tp['applied'] >= 10 and 0 < tp['per_min'] <= 61         # 1 s에 하나, HOLD 동안은 멈춤
    md = er.render_markdown(rep)
    assert '| 운반 성공률 | 100.0%' in md and '3/n' in md        # 계획 §10.6 횟수 규칙
    assert er.upper_bound_note(20, 20) == '모두 성공이어도 실패율 95 % 상한 약 15%(3/n)'
    assert er.upper_bound_note(19, 20) == ''


def test_auto_retry_counts_as_recovered_with_time():
    sc = S2A()
    loop = Loop(classes=sc.classes, interval_s=sc.interval_s, sorter=sc.sorter, **sc.amr)
    lines = started(loop, ('SET_AUTO_RECOVERY', {'flag': True}), ('START', {}))
    loop.run(40)
    rep = er.aggregate(rows_of(lines))
    a = rep['recovery']['amr_auto']
    assert (a['tried'], a['ok'], a['success_rate']) == (1, 1, 1.0)
    assert a['time_sim_s']['n'] == 1 and a['time_sim_s']['median'] > 0
    assert rep['transport']['fail_reasons'] == {'ACTION_FAILED': 1}


def test_user_retry_and_arm_recovery_failure():
    loop = Loop(fail='pick', fail_count=1)
    lines = started(loop, ('START', {}))
    loop.run(40, until=lambda lp: any(t.state == 'BLOCKED' for t in lp.world.tasks.values()))
    t = next(t for t in loop.world.tasks.values() if t.state == 'BLOCKED')
    loop.cmd('RETRY', task_id=t.task_id)
    loop.run(20)
    rep = er.aggregate(rows_of(lines))
    u = rep['recovery']['amr_user']
    assert (u['tried'], u['ok']) == (1, 1)
    assert rep['recovery']['to_user'] == {'AMR:SWITCH_OFF': 1}

    sc = S9()
    loop = Loop(classes=sc.classes, interval_s=sc.interval_s, sorter=sc.sorter, **sc.amr)
    lines = started(loop, ('SET_AUTO_RECOVERY', {'flag': True}), ('START', {}))
    loop.run(20)
    arm = er.aggregate(rows_of(lines))['recovery']['arm_auto']
    assert (arm['tried'], arm['ok'], arm['causes']) == (1, 0, {'PURGE_FAILED': 1})


def test_charge_wait_and_open_hold():
    rows = [
        {'event': 'robot', 'serial': 'amr_1', 'state': 'CHARGING', 'pending': 1, 'sim_time_ns': 0,
         'wall_time': 0.0},
        {'event': 'robot', 'serial': 'amr_1', 'state': 'BUSY', 'pending': 0, 'sim_time_ns': 7e9,
         'wall_time': 7.0},
        {'event': 'decision', 'kind': 'SET_SORT_PLAN', 'part_class': 'BOLT_A', 'value': 'HOLD',
         'sim_time_ns': 8e9, 'wall_time': 8.0},
        {'event': 'robot', 'serial': 'amr_1', 'state': 'LOW_BATTERY', 'pending': 0,
         'sim_time_ns': 9e9, 'wall_time': 9.0},
        {'event': 'command', 'command': 'PAUSE', 'sim_time_ns': 12e9, 'wall_time': 14.0},
    ]
    for r in rows:
        r['_file'] = 'f'
    cw = er.charge_wait(rows)
    assert (cw['episodes'], cw['total_sim_s']) == (1, 7.0)     # 기다리는 작업이 없으면 안 셈
    hold = er.sort_hold(rows)
    assert hold['BOLT_A'] == {'holds': 1, 'total_sim_s': 4.0, 'total_wall_s': 6.0}
    assert hold['_open_at_end'] == ['BOLT_A']


def test_cli_reads_folder_and_writes_files(tmp_path):
    loop = Loop()
    lines = started(loop, ('START', {}))
    loop.run(30)
    (tmp_path / 'a').mkdir()
    (tmp_path / 'a' / 'central_agent-x.jsonl').write_text(''.join(lines))
    assert er.main([str(tmp_path), '--md', str(tmp_path / 'r.md'),
                    '--json', str(tmp_path / 'r.json')]) == 0
    assert json.loads((tmp_path / 'r.json').read_text())['files'] == 1
    assert (tmp_path / 'r.md').read_text().startswith('# 물류 연동 평가')
    (tmp_path / 'empty').mkdir()
    assert er.main([str(tmp_path / 'empty')]) == 1          # 기록 없음
