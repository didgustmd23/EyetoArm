"""시나리오 판정(tools/scenarios.py)을 메모리 루프로 검사한다 (실제 실행기 run_scenarios와 같은 판정).

실제 실행기는 프로세스·MQTT로 같은 시나리오를 돈다. 여기서는 판정이 맞는 흐름에 PASS를 내고,
틀린 흐름에 FAIL을 내는지만 본다.
"""

import pytest

from central_agent.tools import run_scenarios
from central_agent.tools.scenarios import ALL, S1, Ctx, Verdict
from test_fakes import SEC, Loop


class LoopCtx(Ctx):
    def __init__(self, loop):
        self.loop, self.notes = loop, []

    def send(self, command, **kw):
        return self.loop.cmd(command, **kw)

    def kill_amr(self):
        self.loop.kill_amr()

    def restart_agent(self):
        self.loop.restart_agent()

    def note(self, text):
        self.notes.append(text)


def play(sc, seconds=None) -> tuple[Verdict, LoopCtx]:
    loop = Loop(classes=sc.classes, interval_s=sc.interval_s, sorter=sc.sorter,
                empty_cells=sc.empty_cells, full_pallets=sc.full_pallets, **sc.amr)
    ctx = LoopCtx(loop)
    if sc.auto_recovery:
        assert loop.cmd('SET_AUTO_RECOVERY', flag=True)['accepted']
    assert loop.cmd('START')['accepted']
    for _ in range(int(seconds or sc.timeout_s)):
        loop.run(1)
        v = sc.step(loop.core.status(loop.t * SEC, 0), ctx)
        if v is not None:
            return v, ctx
    return Verdict(False, 'timeout'), ctx


@pytest.mark.parametrize('name', list(ALL))
def test_scenario_passes_in_memory(name):
    v, ctx = play(ALL[name]())
    assert v.ok, (v.reason, ctx.notes, ctx.loop.events[-8:])
    assert ctx.notes                                      # 무엇을 봤는지 남김


def test_s1_fails_when_robot_fails():
    sc = S1()
    sc.amr = {'fail': 'pick', 'fail_count': 1}            # S1은 실패 없는 흐름을 기대
    v, _ = play(sc)
    assert not v.ok and 'ACTION_FAILED' in v.reason


def test_runner_turns_amr_settings_into_flags():
    flags = run_scenarios.amr_flags({'fail': 'pick', 'fail_count': 1, 'charge_pct_per_s': 3.0})
    assert flags[-6:] == ['--fail', 'pick', '--fail-count', '1', '--charge-pct-per-s', '3.0']


def test_runner_turns_sorter_settings_into_ros_params():
    assert run_scenarios.sorter_params({'lock_at_count': 3, 'recover_ok': False}) == \
        ['-p', 'lock_at_count:=3', '-p', 'recover_ok:=false']


def test_s8_fails_if_switch_is_off():
    from central_agent.tools.scenarios import S8
    sc = S8()
    sc.auto_recovery = False                    # 스위치 꺼짐 → 사용자 대기 → S8 판정은 실패
    v, _ = play(sc)
    assert not v.ok and '사용자 대기' in v.reason
