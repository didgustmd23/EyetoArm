"""처음 붙이기(entity/system/add) 요청 글과 명령 순서 시험(명령 실행은 가짜)."""
import pytest

from eyetoarm_amr import gz_attach


def test_topics_match_506_bridge():
    """Gazebo 토픽은 amr1/pallet/<파레트>/{attach,detach,state}(#506 브리지와 같음)."""
    assert gz_attach.pallet_topic('/amr1/', 'pallet_nut', 'state') == 'amr1/pallet/pallet_nut/state'
    with pytest.raises(ValueError):
        gz_attach.pallet_topic('amr1', 'p', 'lift')


def test_request_uses_entity_id_and_escapes_quotes():
    """요청은 로봇을 엔티티 번호로 가리키고, innerxml에 세 토픽과 부모·자식 링크를 넣는다."""
    req = gz_attach.system_add_request(73, 'amr1', 'pallet_bolt_a')
    assert req.startswith('entity { id: 73 }')
    assert '<child_model>pallet_bolt_a</child_model>' in req
    assert '<attach_topic>amr1/pallet/pallet_bolt_a/attach</attach_topic>' in req
    assert 'filename: "gz-sim-detachable-joint-system"' in req


@pytest.mark.parametrize('bad', [0, -1, True, '73'])
def test_bad_entity_id_rejected(bad):
    """엔티티 번호는 양의 정수만(이름·bool 거부)."""
    with pytest.raises(ValueError):
        gz_attach.system_add_request(bad, 'amr1', 'p')


def test_model_entity_id_parse():
    """`gz model -m` 출력에서 Model: [번호]를 읽고, 없으면 ValueError."""
    assert gz_attach.model_entity_id('Requesting state...\nModel: [73]\n  - Name: amr1') == 73
    with pytest.raises(ValueError):
        gz_attach.model_entity_id('no such model')


def test_first_attach_runs_model_then_service():
    """first_attach는 gz model → gz service(system/add) 차례로 부르고 data: true면 성공."""
    calls = []

    def run(cmd, timeout):
        """명령 기록, 정해 둔 출력."""
        calls.append(cmd)
        return (0, 'Model: [73]') if cmd[1] == 'model' else (0, 'data: true')

    ok, why = gz_attach.first_attach('sort_cell', 'amr1', 'amr1', 'pallet_nut', 3.0, run)
    assert ok, why
    assert calls[0] == ['gz', 'model', '-m', 'amr1']
    assert calls[1][:3] == ['gz', 'service', '-s'] and calls[1][3] == '/world/sort_cell/entity/system/add'
    assert 'entity { id: 73 }' in calls[1][-1]


def test_first_attach_failures():
    """로봇을 못 찾거나 서비스가 true가 아니면 실패와 이유를 돌려준다."""
    no_sleep = {'sleep': lambda s: None}
    assert gz_attach.first_attach('w', 'amr1', 'amr1', 'p', 1.0, lambda c, t: (1, 'not found'), **no_sleep)[0] is False
    assert gz_attach.first_attach('w', 'amr1', 'amr1', 'p', 1.0, lambda c, t: (0, 'nothing'), **no_sleep)[0] is False

    def run(cmd, timeout):
        """서비스만 false."""
        return (0, 'Model: [5]') if cmd[1] == 'model' else (0, 'data: false')

    ok, why = gz_attach.first_attach('w', 'amr1', 'amr1', 'p', 1.0, run)
    assert not ok and 'system/add 실패' in why


def test_run_command_missing_program():
    """없는 명령은 예외 없이 실패 코드로 돌려준다."""
    code, out = gz_attach.run_command(['/nonexistent/gz_507_test'], 1.0)
    assert code == -2 and 'FileNotFoundError' in out


def test_dock_by_distance_within_tolerance():
    """#506 도킹 자리(0.049 m)는 허용 0.10 m 안이라 확인됨."""
    ok, why = gz_attach.dock_by_distance((1.049, 0.0), (1.0, 0.0), 0.10)
    assert ok, why


def test_dock_by_distance_far_refused():
    """1.04 m 떨어진 채(#506: attach 토픽이 그래도 붙였음)는 확인 안 됨."""
    ok, why = gz_attach.dock_by_distance((-0.04, 0.0), (1.0, 0.0), 0.10)
    assert not ok and '1.040' in why


def test_dock_by_distance_unknown_or_stale_refused():
    """자세를 모르거나 오래된 자세면 확인 안 됨."""
    assert gz_attach.dock_by_distance(None, (1.0, 0.0), 0.1)[0] is False
    assert gz_attach.dock_by_distance((1.0, 0.0), (1.0, 0.0), 0.1, age_s=5.0)[0] is False


# ── #824 로봇 번호 읽기 다시 시도 ─────────────────────────────────────
class FakeGz:
    """gz model 출력을 차례로 돌려주는 가짜 runner와 가짜 시계·잠(실제로 쉬지 않음)."""

    def __init__(self, model_outputs, service_output=(0, 'data: true'), model_cost_s=0.0):
        """model_outputs: gz model 호출마다 돌려줄 (종료 코드, 출력). model_cost_s: 한 번 부를 때 흐르는 가짜 초."""
        self.model_outputs = list(model_outputs)
        self.service_output = service_output
        self.model_cost_s = model_cost_s
        self.t = 0.0
        self.calls = []
        self.slept = []
        self.logs = []

    def run(self, cmd, timeout):
        """명령과 한도를 기록하고 정해 둔 출력을 돌려준다."""
        self.calls.append((cmd, timeout))
        if cmd[1] == 'model':
            self.t += self.model_cost_s
            return self.model_outputs.pop(0)
        return self.service_output

    def sleep(self, s):
        """쉰 시간만 기록하고 가짜 시계를 민다."""
        self.slept.append(s)
        self.t += s

    def kw(self):
        """first_attach·read_robot_entity_id에 넘길 가짜 인자."""
        return {'sleep': self.sleep, 'now': lambda: self.t, 'log': self.logs.append}

    def model_calls(self):
        """gz model 호출 수."""
        return sum(1 for c, _ in self.calls if c[1] == 'model')


def test_retry_after_output_without_number_then_succeeds():
    """첫 출력에 번호가 없으면(종료 코드 0) 0.5 s 쉬고 다시 물어 성공하고, 실패한 시도는 출력과 함께 기록된다."""
    gz = FakeGz([(0, 'Requesting state for world [sort_cell]...\nNo model named <amr1> was found'),
                 (0, 'Requesting state...\nModel: [855]\n  - Name: amr1')])

    ok, why = gz_attach.first_attach('sort_cell', 'amr1', 'amr1', 'pallet_p1', 5.0, gz.run, **gz.kw())

    assert ok, why
    assert '855' in why and '2회째' in why
    assert gz.model_calls() == 2 and gz.slept == [0.5]
    assert 'entity { id: 855 }' in gz.calls[-1][0][-1]
    assert len(gz.logs) == 1 and '1/3회 실패' in gz.logs[0] and 'No model named <amr1>' in gz.logs[0]


def test_number_never_appears_fails_with_output_and_attempts():
    """끝까지 번호가 없으면 3회 시도 뒤 실패하고, 결과 글과 기록에 시도 횟수와 실제 출력 앞부분이 남으며 system/add는 부르지 않는다."""
    out = 'Requesting state for world [sort_cell]...\nNo model named <amr1> was found'
    gz = FakeGz([(0, out)] * 3)

    ok, why = gz_attach.first_attach('sort_cell', 'amr1', 'amr1', 'pallet_p1', 5.0, gz.run, **gz.kw())

    assert not ok
    assert '3회 시도' in why and 'No model named <amr1> was found' in why and '종료 코드 0' in why
    assert gz.model_calls() == 3 and len(gz.calls) == 3          # system/add 안 부름
    assert gz.slept == [0.5, 1.0]
    assert len(gz.logs) == 3
    assert all(f'{k}/3회 실패' in log for k, log in zip((1, 2, 3), gz.logs))


def test_exit_code_failure_is_retried_and_reported():
    """gz model 종료 코드가 0이 아니면(시간 초과 −1 포함) 다시 시도하고, 끝내 실패하면 코드와 출력이 결과에 남는다."""
    gz = FakeGz([(1, 'Service call to [/gazebo/worlds] failed'), (-1, '시간 초과 5.0 s'), (1, 'boom')])

    ok, why = gz_attach.first_attach('w', 'amr1', 'amr1', 'p', 5.0, gz.run, **gz.kw())

    assert not ok
    assert 'gz model 실패(1)' in why and 'boom' in why and '3회 시도' in why
    assert 'gz model 실패(-1)' in gz.logs[1]

    gz2 = FakeGz([(1, 'Service call to [/gazebo/worlds] failed'), (0, 'Model: [7]')])
    ok2, why2 = gz_attach.first_attach('w', 'amr1', 'amr1', 'p', 5.0, gz2.run, **gz2.kw())
    assert ok2 and '7' in why2


def test_missing_program_is_not_retried():
    """gz 명령 자체를 실행할 수 없으면(코드 −2) 다시 해도 같으므로 한 번만 시도한다."""
    gz = FakeGz([(gz_attach.NO_PROGRAM, 'FileNotFoundError: gz')])

    ok, why = gz_attach.first_attach('w', 'amr1', 'amr1', 'p', 5.0, gz.run, **gz.kw())

    assert not ok and '1회 시도' in why and gz.slept == []


def test_total_budget_limits_attempts_and_per_try_timeout():
    """한 시도가 오래 걸리면 전체 한도(10 s) 안에서 멈추고, 각 시도 한도는 남은 시간으로 줄어든다."""
    gz = FakeGz([(-1, '시간 초과')] * 3, model_cost_s=6.0)

    entity, why = gz_attach.read_robot_entity_id('amr1', 30.0, gz.run, **gz.kw())

    assert entity is None
    timeouts = [t for c, t in gz.calls]
    assert timeouts[0] == 10.0                    # gz_timeout_s 30 s여도 전체 한도로 줄임
    assert timeouts[1] == pytest.approx(3.5)      # 10 − 6 − 0.5
    assert gz.model_calls() == 2 and gz.t <= 10.0 + 6.0
    assert '2회 시도' in why


def test_output_head_one_line_and_limited():
    """기록용 출력은 한 줄로 합치고 200자로 자르며, 빈 출력은 '(출력 없음)'이다."""
    assert gz_attach.output_head('a\n\n b \n') == 'a | b'
    assert len(gz_attach.output_head('x' * 500)) == 200
    assert gz_attach.output_head('  ') == '(출력 없음)'
