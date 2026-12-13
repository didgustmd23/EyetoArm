"""#764 들기 노드의 붙임·뗌 직후 자세 기록 한 줄 시험. rclpy 필요(Gazebo 없음).

- 줄 만들기: 파레트·로봇 x·y·yaw와 상대 yaw(−π~π로 감음), 없거나 오래된 자세는 「자세 없음」.
- 노드: pick·drop 성공 뒤 INFO 한 줄이 나오고, 자세 읽기가 실패·지연돼도 서비스 응답(성공·글)이 그대로인지.
  순서 담당과 자세 읽기는 가짜로 바꾼다.
"""
import math
import threading
import time

import pytest

rclpy = pytest.importorskip('rclpy')

from std_srvs.srv import Trigger  # noqa: E402

from eyetoarm_amr import lift_node as ln  # noqa: E402
from eyetoarm_amr.lift_sequence import LiftResult  # noqa: E402

PALLET = 'pallet_p2'
ROBOT = 'amr1'


# ---------------------------------------------------------------- 줄 만들기(ROS 노드 없음)

def test_yaw_from_quaternion():
    """z축 회전 사원수에서 yaw를 되찾는다(0°, 90°, −178.9°)."""
    for deg in (0., 90., -178.9):
        h = math.radians(deg) / 2
        assert math.degrees(ln.yaw_from_quaternion(0., 0., math.sin(h), math.cos(h))) == pytest.approx(deg)


def test_line_has_both_poses_and_wrapped_relative_yaw():
    """한 줄에 파레트·로봇 x·y·yaw와 상대 yaw가 들고, 상대 yaw는 ±180°를 넘으면 감긴다(179° − (−179°) = −2°)."""
    line = ln.pose_log_line('뗌', PALLET, ROBOT, (.1, .2, math.radians(-179.), 0.),
                            (.169085, .502963, math.radians(179.), 0.))
    assert line.startswith('자세 기록 뗌 pallet_p2: ')
    assert 'x 0.1691 y 0.5030 yaw 179.00°' in line
    assert f'로봇 {ROBOT} x 0.1000 y 0.2000 yaw -179.00°' in line
    assert '상대 yaw -2.00°' in line
    assert '기록만' in line


@pytest.mark.parametrize('robot_pose, pallet_pose, missing', [
    (None, (0., 0., 0., 0.), ROBOT),
    ((0., 0., 0., 0.), None, PALLET),
    (None, None, f'{ROBOT}, {PALLET}'),
    ((0., 0., 0., ln.POSE_LOG_MAX_AGE_S + .1), (0., 0., 0., 0.), ROBOT),
])
def test_missing_or_stale_pose_gives_no_pose_line(robot_pose, pallet_pose, missing):
    """로봇·파레트 자세가 없거나 오래됐으면 「자세 없음(이름)」 한 줄."""
    line = ln.pose_log_line('붙임', PALLET, ROBOT, robot_pose, pallet_pose)
    assert line == f'자세 기록 붙임 {PALLET}: 자세 없음({missing})'


# ---------------------------------------------------------------- 노드(가짜 순서 담당·자세 읽기)

class FakeSeq:
    """pick·drop 결과를 정해 두는 순서 담당 대역."""

    def __init__(self, ok=True):
        self.ok = ok
        self.calls = []

    def pick(self, pallet):
        self.calls.append(('pick', pallet))
        return LiftResult(self.ok, f'{pallet} 붙임·올림(가짜)' if self.ok else f'{pallet} 도킹 확인 실패(가짜)')

    def drop(self, pallet):
        self.calls.append(('drop', pallet))
        return LiftResult(self.ok, f'{pallet} 내림·뗌(가짜)' if self.ok else f'{pallet} 떼기 실패(가짜)')

    def load_state_json(self):
        return '{}'


class FakeLogger:
    """INFO·WARN 줄을 모으는 기록기 대역."""

    def __init__(self):
        self.lines = []

    def info(self, text):
        self.lines.append(('info', text))

    def warn(self, text):
        self.lines.append(('warn', text))

    def error(self, text):
        self.lines.append(('error', text))


@pytest.fixture
def node():
    """dock_check topic 들기 노드(로봇 amr1, 파레트 pallet_p2)에 가짜 순서 담당·기록기를 넣는다."""
    rclpy.init(args=['--ros-args', '-r', '__ns:=/amr1', '-p', 'dock_check:=topic',
                     '-p', f'pallets:=["{PALLET}"]'])
    lift = ln.LiftNode()
    lift._seq = FakeSeq()
    log = FakeLogger()
    lift.get_logger = lambda: log
    lift.fake_log = log
    try:
        yield lift
    finally:
        lift.destroy_node()
        rclpy.shutdown()


def _call(lift, service):
    """서비스 콜백을 바로 부르고 자세 기록 스레드가 끝날 때까지 기다린다. (응답, 걸린 초)."""
    lift._pose_log_thread = None
    t0 = time.monotonic()
    res = (lift._on_pick if service == 'pick' else lift._on_drop)(PALLET, Trigger.Response())
    elapsed = time.monotonic() - t0
    if lift._pose_log_thread is not None:
        lift._pose_log_thread.join(5.)
    return res, elapsed


@pytest.mark.parametrize('service, event', [('pick', '붙임'), ('drop', '뗌')])
def test_success_logs_one_pose_line_after_attach_and_detach(node, service, event):
    """pick·drop 성공 뒤 응답 기록 한 줄과 자세 기록 INFO 한 줄(로봇·파레트 이름으로 읽음)이 나온다."""
    asked = []

    def read(names):
        asked.append(list(names))
        return {ROBOT: (.10, .20, 0., 0.), PALLET: (.169085, .502963, math.radians(-176.88), 0.)}

    node._read_poses = read
    res, _ = _call(node, service)
    assert res.success
    assert asked == [[ROBOT, PALLET]]
    pose_lines = [(lvl, t) for lvl, t in node.fake_log.lines if t.startswith('자세 기록')]
    assert pose_lines == [('info', f'자세 기록 {event} {PALLET}: 파레트 x 0.1691 y 0.5030 yaw -176.88° / '
                                   f'로봇 {ROBOT} x 0.1000 y 0.2000 yaw 0.00° / 상대 yaw -176.88° (gz 자세, 기록만)')]


@pytest.mark.parametrize('service', ['pick', 'drop'])
def test_failure_logs_no_pose_line(node, service):
    """pick·drop이 실패하면(붙임·뗌 없음) 자세를 읽지도 기록하지도 않는다."""
    node._seq = FakeSeq(ok=False)
    node._read_poses = lambda names: pytest.fail('실패 뒤에 자세를 읽음')
    res, _ = _call(node, service)
    assert not res.success
    assert not [t for _, t in node.fake_log.lines if t.startswith('자세 기록')]


@pytest.mark.parametrize('service', ['pick', 'drop'])
def test_pose_read_error_gives_no_pose_line_and_same_answer(node, service):
    """자세 읽기가 예외를 내도(gz 모듈 없음 등) 응답은 그대로 성공·같은 글이고 「자세 없음」 INFO 한 줄만 남는다."""
    def broken(names):
        raise ImportError('No module named gz')

    node._read_poses = broken
    res, _ = _call(node, service)
    expected = FakeSeq().pick(PALLET) if service == 'pick' else FakeSeq().drop(PALLET)
    assert (res.success, res.message) == (expected.ok, expected.detail)
    pose_lines = [(lvl, t) for lvl, t in node.fake_log.lines if t.startswith('자세 기록')]
    assert len(pose_lines) == 1 and pose_lines[0][0] == 'info'
    assert '자세 없음(읽기 실패 ImportError: No module named gz)' in pose_lines[0][1]


def test_empty_pose_read_gives_no_pose_line(node):
    """gz가 이름들을 못 찾으면(빈 묶음) 「자세 없음(로봇, 파레트)」."""
    node._read_poses = lambda names: {}
    _call(node, 'drop')
    assert ('info', f'자세 기록 뗌 {PALLET}: 자세 없음({ROBOT}, {PALLET})') in node.fake_log.lines


def test_slow_pose_read_does_not_delay_the_answer(node):
    """자세 읽기가 오래 걸려도(gz 대기) 서비스 응답은 그것을 기다리지 않는다."""
    release = threading.Event()

    def slow(names):
        release.wait(5.)
        return {}

    node._read_poses = slow
    node._pose_log_thread = None
    t0 = time.monotonic()
    res = node._on_drop(PALLET, Trigger.Response())
    assert res.success and time.monotonic() - t0 < 1.
    release.set()
    node._pose_log_thread.join(5.)


def test_read_gz_poses_once_raises_without_gz(monkeypatch):
    """gz 파이썬 모듈을 못 불러오면 read_gz_poses_once가 예외를 낸다(조용히 빈 값이 아님, 노드가 「자세 없음」으로 바꿈)."""
    import builtins

    real_import = builtins.__import__

    def no_gz(name, *args, **kwargs):
        if name.startswith('gz'):
            raise ImportError(f'No module named {name}')
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, '__import__', no_gz)
    with pytest.raises(ImportError):
        ln.read_gz_poses_once('sort_cell', [ROBOT, PALLET], timeout_s=.1)
