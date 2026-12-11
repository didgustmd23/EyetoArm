"""기다림 한도를 시뮬 시간으로 재는 시험(#710, #708 EA-13): 느린 시뮬·한도 넘김·시계 멈춤·벽시계(use_sim_time 꺼짐).

가짜 시계와 가짜 Event로 실제로 기다리지 않는다. Nav2Motion·들기·spin 전 기다림도 같은 시계로 도는지 본다.
"""
import threading

import pytest

from eyetoarm_amr.graph_drive import PoseSettler, SettleConfig
from eyetoarm_amr.lift_sequence import LiftConfig, LiftIO, LiftSequencer
from eyetoarm_amr.sim_wait import (DONE, STALLED, TIMEOUT, WALL_CLOCK, WaitClock, node_wait_clock, stall_text,
                                   wait_event, wait_future)


class FakeTime:
    """벽시계와 시뮬 시계. 벽시계가 dt 흐르면 시뮬은 rtf × dt 흐른다(rtf 0이면 시뮬 멈춤)."""

    def __init__(self, rtf: float):
        """두 시계를 0에서 시작한다."""
        self.rtf = rtf
        self.wall = 0.0
        self.sim = 0.0

    def advance(self, dt: float) -> None:
        """벽시계 dt만큼 흐르게 한다."""
        self.wall += dt
        self.sim += self.rtf * dt

    def clock(self, stall_s: float = 30.0) -> WaitClock:
        """이 가짜 시계로 재는 시뮬용 WaitClock."""
        return WaitClock(lambda: self.sim, stall_s, wall=lambda: self.wall)


class FakeEvent:
    """wait(t)를 부르면 실제로 기다리지 않고 가짜 시계를 t만큼 흐르게 한다. done_at_sim 시뮬 초가 되면 선다."""

    def __init__(self, time_: FakeTime, done_at_sim: float | None = None):
        """done_at_sim이 None이면 끝까지 서지 않는다."""
        self.time = time_
        self.done_at_sim = done_at_sim
        self.waits = []

    def wait(self, timeout: float) -> bool:
        """시계를 흐르게 하고 섰는지 돌려준다."""
        self.waits.append(timeout)
        self.time.advance(timeout)
        return self.done_at_sim is not None and self.time.sim >= self.done_at_sim


# ── 도우미 단위 ──────────────────────────────────────────────────────

def test_slow_sim_finishes_before_sim_limit():
    """RTF 0.1에서 시뮬 26 s 걸리는 동작을 한도 62 s로 기다리면, 벽시계 62 s가 지나도 끝나기를 기다려 DONE이다(#708 셀 직선)."""
    t = FakeTime(rtf=0.1)
    event = FakeEvent(t, done_at_sim=26.0)

    assert wait_event(event, 62.0, t.clock()) == DONE
    assert t.wall > 62.0                       # 벽시계로는 이미 예전 한도를 넘김
    assert t.sim < 62.0


def test_sim_limit_exceeded_times_out():
    """시뮬 시간이 한도를 넘으면 TIMEOUT이고, 그때 흐른 시뮬 시간은 한도 이상이다."""
    t = FakeTime(rtf=0.1)
    event = FakeEvent(t)

    assert wait_event(event, 5.0, t.clock()) == TIMEOUT
    assert t.sim >= 5.0
    assert t.wall >= 50.0 - 1e-9     # RTF 0.1이라 벽시계로는 10배


def test_stalled_clock_fails_after_wall_safety_limit():
    """시뮬 시계가 전혀 안 흐르면 벽시계 stall_s가 지난 뒤 STALLED로 끝나고, 그 전에는 끝나지 않는다."""
    t = FakeTime(rtf=0.0)
    event = FakeEvent(t)

    assert wait_event(event, 1000.0, t.clock(stall_s=30.0)) == STALLED
    assert 30.0 <= t.wall < 30.0 + 0.2


def test_slow_but_moving_clock_is_not_stall():
    """RTF 0.01처럼 아주 느려도 시계가 조금씩 흐르면 멈춤이 아니라 시뮬 한도로 끝난다."""
    t = FakeTime(rtf=0.01)
    event = FakeEvent(t)

    assert wait_event(event, 1.0, t.clock(stall_s=5.0)) == TIMEOUT
    assert t.wall >= 100.0 - 1e-9


def test_clock_going_back_counts_as_movement_not_time():
    """시계가 뒤로 가면(시뮬 재시작) 흐른 시간에 더하지 않고 움직임으로만 본다."""
    t = FakeTime(rtf=0.0)
    clock = t.clock(stall_s=30.0)
    deadline = clock.deadline(10.0)

    t.wall, t.sim = 20.0, -5.0
    assert deadline.status() == ''             # 뒤로 감 = 움직임(멈춤 아님), 흐른 시간 0
    t.wall, t.sim = 40.0, -5.0
    assert deadline.status() == ''             # 마지막 움직임(20 s)에서 20 s뿐
    t.wall, t.sim = 41.0, 4.0
    assert deadline.status() == ''             # -5 → 4: 9 s 흐름, 한도 10 s 전
    t.sim = 5.5
    assert deadline.status() == TIMEOUT


def test_wall_clock_waits_once_for_whole_limit():
    """use_sim_time이 꺼진 벽시계 모드는 전처럼 한도 전체를 한 번에 기다리고, 시계 멈춤 검사를 하지 않는다."""
    t = FakeTime(rtf=0.0)
    event = FakeEvent(t)
    clock = WaitClock(lambda: t.wall)

    assert wait_event(event, 62.0, clock) == TIMEOUT
    assert event.waits == [62.0]
    assert not clock.simulated


def test_wait_future_returns_done_when_future_finishes():
    """rclpy Future 모양(add_done_callback)이 끝나면 DONE, 안 끝나면 벽시계 한도로 TIMEOUT."""
    class DoneFuture:
        """붙이는 즉시 콜백을 부르는 Future."""

        def add_done_callback(self, cb):
            """끝난 Future처럼 바로 부른다."""
            cb(self)

    class NeverFuture:
        """끝나지 않는 Future."""

        def add_done_callback(self, cb):
            """콜백을 부르지 않는다."""

    assert wait_future(DoneFuture(), 1.0) == DONE
    assert wait_future(NeverFuture(), 0.01) == TIMEOUT


def test_wait_clock_rejects_bad_values():
    """멈춤 한도·나눔 간격은 0보다 큰 유한한 수."""
    for bad in (0.0, -1.0, float('inf'), float('nan')):
        with pytest.raises(ValueError):
            WaitClock(lambda: 0.0, bad)
        with pytest.raises(ValueError):
            WaitClock(lambda: 0.0, 1.0, slice_s=bad)


class FakeParam:
    """get_parameter 값."""

    def __init__(self, value):
        """값을 담는다."""
        self.value = value


class FakeNode:
    """use_sim_time과 노드 시계만 있는 가짜 노드."""

    def __init__(self, use_sim_time: bool, now_ns: int = 0):
        """매개변수와 시계 값을 정한다."""
        self.use_sim_time = use_sim_time
        self.now_ns = now_ns

    def get_parameter(self, name):
        """use_sim_time만 안다."""
        assert name == 'use_sim_time'
        return FakeParam(self.use_sim_time)

    def get_clock(self):
        """now().nanoseconds가 now_ns인 시계."""
        node = self

        class Now:
            """rclpy Time 모양."""

            @property
            def nanoseconds(self):
                """지금 값."""
                return node.now_ns

        class Clock:
            """rclpy Clock 모양."""

            def now(self):
                """지금 시각."""
                return Now()

        return Clock()


def test_node_wait_clock_follows_use_sim_time():
    """use_sim_time이 꺼지면 벽시계(전과 같음), 켜지면 노드 시계(ns → 초)와 멈춤 한도를 쓴다."""
    assert node_wait_clock(FakeNode(False)) is WALL_CLOCK

    node = FakeNode(True, now_ns=12_500_000_000)
    clock = node_wait_clock(node, stall_s=7.0)
    assert clock.simulated and clock.stall_s == 7.0
    assert clock.now() == pytest.approx(12.5)


# ── Nav2Motion: 결과 기다림(실패 글·취소 경로 그대로) ─────────────────────


class FakeResultFuture:
    """get_result_async가 돌려주는 Future. finish()로 끝낸다."""

    def __init__(self):
        """콜백을 기억한다."""
        self.callbacks = []
        self.value = None

    def add_done_callback(self, cb):
        """끝났으면 바로, 아니면 끝날 때 부른다."""
        if self.value is not None:
            cb(self)
        else:
            self.callbacks.append(cb)

    def finish(self, value):
        """결과를 넣고 콜백을 부른다."""
        self.value = value
        for cb in self.callbacks:
            cb(self)

    def result(self):
        """결과."""
        return self.value


class FakeHandle:
    """받아들여진 목표 손잡이. 취소 요청 수를 센다."""

    accepted = True

    def __init__(self, result_future):
        """결과 Future를 정한다."""
        self.result_future = result_future
        self.cancels = 0

    def get_result_async(self):
        """결과 Future."""
        return self.result_future

    def cancel_goal_async(self):
        """취소 요청을 센다."""
        self.cancels += 1


class FakeSendFuture(FakeResultFuture):
    """send_goal_async Future: 바로 끝남."""

    def __init__(self, handle):
        """손잡이로 바로 끝낸다."""
        super().__init__()
        self.value = handle


class FakeClient:
    """서버가 있고 목표를 바로 받아들이는 액션 클라이언트."""

    def __init__(self, handle):
        """돌려줄 손잡이를 정한다."""
        self.handle = handle

    def wait_for_server(self, timeout_sec):
        """서버 있음."""
        return True

    def send_goal_async(self, goal):
        """바로 받아들여진 손잡이."""
        return FakeSendFuture(self.handle)


def make_motion(handle, clock):
    """ROS 노드 없이 Nav2Motion을 만든다(클라이언트만 가짜로 바꿈). nav2_msgs가 없으면 그 시험만 건너뜀."""
    pytest.importorskip('nav2_msgs.action')
    from eyetoarm_amr import nav2_motion

    motion = nav2_motion.Nav2Motion.__new__(nav2_motion.Nav2Motion)
    motion._clients = {'drive': (FakeClient(handle), None, 'drive_on_heading')}
    motion._names = {'drive': {}}
    motion._wait_s = 5.0
    motion._cancelled = lambda: False
    motion._clock = clock
    motion._lock = threading.Lock()
    motion._handle = None
    return motion


class TickingClock:
    """부를 때마다 벽시계가 wall_step, 시뮬이 sim_step 흐르는 시계(실제 기다림은 slice_s 1 ms뿐)."""

    def __init__(self, sim_step: float, wall_step: float):
        """한 번 부를 때 흐르는 양을 정한다."""
        self.sim = 0.0
        self.wall = 0.0
        self.sim_step = sim_step
        self.wall_step = wall_step

    def now(self):
        """시뮬 시각(부를 때마다 흐름)."""
        self.sim += self.sim_step
        return self.sim

    def wall_now(self):
        """벽시계 시각(부를 때마다 흐름)."""
        self.wall += self.wall_step
        return self.wall


def test_motion_stalled_clock_cancels_with_stall_text():
    """시계가 멈추면 Nav2Motion은 목표 취소를 요청하고 「시계 멈춤」 실패 글을 낸다(시간 초과 글과 구분)."""
    ticking = TickingClock(sim_step=0.0, wall_step=10.0)
    clock = WaitClock(ticking.now, 30.0, wall=ticking.wall_now, slice_s=0.001)
    handle = FakeHandle(FakeResultFuture())

    outcome = make_motion(handle, clock).drive_on_heading(2.6, 0.10, 52.0)

    assert not outcome.ok
    assert handle.cancels == 1
    assert outcome.detail == f'drive_on_heading: drive_on_heading 2.600 m 결과 없음({stall_text(clock)}), 취소 요청'


def test_motion_sim_limit_keeps_old_text():
    """시뮬 한도를 넘으면 전과 같은 글 「결과 없음(62 s), 취소 요청」으로 취소한다(E가 읽는 형식 그대로)."""
    ticking = TickingClock(sim_step=1.0, wall_step=10.0)
    clock = WaitClock(ticking.now, 30.0, wall=ticking.wall_now, slice_s=0.001)
    handle = FakeHandle(FakeResultFuture())

    outcome = make_motion(handle, clock).drive_on_heading(2.6, 0.10, 52.0)

    assert handle.cancels == 1
    assert outcome.detail == 'drive_on_heading: drive_on_heading 2.600 m 결과 없음(62 s), 취소 요청'
    assert ticking.sim >= 62.0


def test_motion_slow_sim_gets_result():
    """시뮬이 느려 벽시계로 62 s를 넘겨도 시뮬 한도 전에 결과가 오면 취소하지 않고 결과를 그대로 낸다."""
    GoalStatus = pytest.importorskip('action_msgs.msg').GoalStatus
    ticking = TickingClock(sim_step=0.1, wall_step=1.0)    # RTF 0.1
    clock = WaitClock(ticking.now, 30.0, wall=ticking.wall_now, slice_s=0.001)
    future = FakeResultFuture()
    handle = FakeHandle(future)

    class Result:
        """성공 결과."""

        error_code = 0
        error_msg = ''

    class Wrapped:
        """get_result 응답 모양."""

        status = GoalStatus.STATUS_SUCCEEDED
        result = Result()

    def finish_when_sim_26():
        """시뮬 26 s(벽시계 260 s)가 되면 서버가 성공을 낸다."""
        while ticking.sim < 26.0:
            threading.Event().wait(0.0005)
        future.finish(Wrapped())

    threading.Thread(target=finish_when_sim_26, daemon=True).start()
    outcome = make_motion(handle, clock).drive_on_heading(2.6, 0.10, 52.0)

    assert outcome.ok, outcome.detail
    assert handle.cancels == 0
    assert ticking.wall > 62.0


# ── 들기·spin 전 기다림도 같은 시계 ───────────────────────────────────

def test_lift_stalled_clock_adds_stall_text():
    """들기 판 올림을 기다리는 중 시계가 멈추면 기존 글 끝에 「시계 멈춤」이 붙는다(앞 글은 그대로)."""
    ticking = TickingClock(sim_step=0.0, wall_step=10.0)
    clock = WaitClock(ticking.now, 30.0, wall=ticking.wall_now, slice_s=0.001)
    seq = None

    def first_attach(pallet):
        """붙이기 요청 즉시 붙음 상태를 넣는다."""
        seq.on_pallet_state(pallet, 'attached')
        return True, ''

    io = LiftIO(first_attach, lambda p: None, lambda p: None, lambda pos: None, lambda p: (True, '도킹됨'))
    seq = LiftSequencer(LiftConfig(lift_timeout_s=5.0), io, clock=clock)

    res = seq.pick('pallet_bolt_a')

    assert not res.ok
    assert res.detail == f'들기 판 올림 시간 초과(5.0 s, None m), 붙은 채, {stall_text(clock)}'


def test_settler_slow_sim_does_not_time_out_early():
    """spin 전 멈춤 기다림(한도 10 s)이 RTF 0.1에서 벽시계 10 s를 넘겨도 시뮬 한도 전이면 끝내지 않는다."""
    ticking = TickingClock(sim_step=0.01, wall_step=0.1)    # RTF 0.1
    clock = WaitClock(ticking.now, 30.0, wall=ticking.wall_now, slice_s=0.001)
    box = []

    def request_update():
        """요청이 오면 멈춘 뒤 스캔의 위치를 낸다."""
        box[0].on_pose(10.6, (1.0, 2.0, 0.3))
        return ''

    s = PoseSettler(request_update, SettleConfig(hold_s=0.5), clock=clock)
    box.append(s)
    result = {}
    thread = threading.Thread(target=lambda: result.update(r=s.wait(10.0)), daemon=True)
    thread.start()

    while ticking.wall < 20.0:                  # 벽시계로 예전 한도(10 s)를 넘길 때까지 odom 없음
        threading.Event().wait(0.0005)
    t = 10.0
    while t <= 10.6:
        s.on_odom(t, 0.0, 0.0)
        t += 0.02
    thread.join(5.0)

    assert result['r'] == ((1.0, 2.0, 0.3), '')


def test_settler_stalled_clock_reports_stall():
    """spin 전 기다림 중 시계가 멈추면 「시계 멈춤」 설명으로 실패한다."""
    ticking = TickingClock(sim_step=0.0, wall_step=10.0)
    clock = WaitClock(ticking.now, 30.0, wall=ticking.wall_now, slice_s=0.001)
    s = PoseSettler(lambda: '', SettleConfig(hold_s=0.5), clock=clock)

    pose, why = s.wait(10.0)

    assert pose is None
    assert stall_text(clock) in why
