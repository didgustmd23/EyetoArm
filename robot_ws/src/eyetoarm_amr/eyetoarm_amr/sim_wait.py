"""기다림 한도를 시뮬레이션 시간으로 재기(#710, #708 EA-13). ROS에 의존하지 않는다(단위시험 대상).

#708: 연결부가 Nav2 동작 결과를 벽시계로 기다려, 시뮬이 느린 PC(RTF 0.13~0.15)에서는 서버의 시간 여유(시뮬 시간)가
끝나기 전에 먼저 포기했다(셀 직선 2.6 m, 여유 52 s + 10 s를 벽시계 62 s로 기다려 시뮬 8~18 s만 흐름).

- 한도는 `WaitClock.now`(초)로 센다. 시뮬이면 노드 시계(`use_sim_time` → `/clock`), 실제 로봇이면 `time.monotonic`
  (전과 같은 `Event.wait`와 같은 시계라 동작이 그대로다).
- 시뮬 시계가 멈추면(Gazebo 멈춤·`/clock` 끊김) 한도가 끝나지 않으므로, 시계 값이 벽시계 `stall_s` 동안 전혀 늘지 않으면
  「시계 멈춤」으로 끝낸다. 느리게라도 흐르면 멈춤이 아니다(RTF 0.13에서도 `/clock`은 수 ms마다 온다).
- 시뮬에서는 벽시계 `slice_s`씩 나눠 기다리며 매번 시계를 다시 본다. 남은 시뮬 초를 그대로 벽시계 기다림에 넣지 않는다.
- 시계가 뒤로 가면(시뮬 재시작) 흐른 시간에 더하지 않고 「움직임」으로만 본다.
"""
from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Callable

DONE = ''
TIMEOUT = 'timeout'          # 한도(시계 초)를 넘김
STALLED = 'stalled'          # 시계가 stall_s(벽시계) 동안 전혀 안 흐름

CLOCK_STALL_S = 30.0         # 가안: 시뮬 시계 멈춤 판정(벽시계 초). /clock은 RTF 0.13에서도 수 ms마다 와서 30 s 무변화면 멈춤
SLICE_S = 0.1                # 시뮬일 때 한 번에 기다리는 벽시계 초(시계를 다시 보는 간격)


@dataclass(frozen=True)
class WaitClock:
    """한도를 재는 시계. stall_s가 None이면 멈춤 검사 없이 남은 시간을 한 번에 기다린다(벽시계, 전과 같음)."""

    now: Callable[[], float]
    stall_s: float | None = None
    wall: Callable[[], float] = time.monotonic
    slice_s: float = SLICE_S

    def __post_init__(self):
        """멈춤 한도·나눔 간격은 0보다 커야 한다(0이면 바로 멈춤·끝없는 돌기)."""
        if self.stall_s is not None and not 0.0 < self.stall_s < float('inf'):
            raise ValueError(f'stall_s는 0보다 큰 유한한 수: {self.stall_s!r}')
        if not 0.0 < self.slice_s < float('inf'):
            raise ValueError(f'slice_s는 0보다 큰 유한한 수: {self.slice_s!r}')

    @property
    def simulated(self) -> bool:
        """시뮬 시계인지(멈춤 검사를 하는지)."""
        return self.stall_s is not None

    def deadline(self, limit_s: float) -> 'Deadline':
        """지금부터 limit_s(이 시계 초) 뒤의 한도."""
        return Deadline(self, limit_s)


WALL_CLOCK = WaitClock(time.monotonic)


class Deadline:
    """한 번의 기다림 한도. status()로 상태를 보고, slice()만큼 기다린 뒤 다시 본다."""

    def __init__(self, clock: WaitClock, limit_s: float):
        """시작 시각을 적는다."""
        self._clock = clock
        self._limit = float(limit_s)
        self._last = clock.now()
        self._elapsed = 0.0
        self._last_move_wall = clock.wall()

    def _update(self) -> None:
        """시계를 다시 읽어 흐른 시간과 마지막으로 움직인 벽시계 시각을 고친다."""
        now = self._clock.now()
        if now != self._last:
            if now > self._last:
                self._elapsed += now - self._last
            self._last = now
            self._last_move_wall = self._clock.wall()

    def status(self) -> str:
        """DONE(아직 기다림)·TIMEOUT·STALLED."""
        self._update()

        if self._elapsed >= self._limit:
            return TIMEOUT
        if self._clock.simulated and self._clock.wall() - self._last_move_wall >= self._clock.stall_s:
            return STALLED
        return DONE

    def slice(self) -> float:
        """다음에 기다릴 벽시계 초. 벽시계면 남은 시간 전부, 시뮬이면 slice_s."""
        left = max(0.0, self._limit - self._elapsed)
        if not self._clock.simulated:
            return left
        return self._clock.slice_s


def wait_event(event: threading.Event, limit_s: float, clock: WaitClock = WALL_CLOCK) -> str:
    """event가 설 때까지 기다린다. DONE이면 섰음, 아니면 TIMEOUT·STALLED."""
    deadline = clock.deadline(limit_s)
    while True:
        if event.wait(deadline.slice()):
            return DONE
        why = deadline.status()
        if why:
            return why


def wait_future(future, limit_s: float, clock: WaitClock = WALL_CLOCK) -> str:
    """rclpy Future가 끝날 때까지 부른 스레드에서 기다린다(실행기는 다른 스레드에서 돈다). 값은 wait_event와 같음."""
    done = threading.Event()
    future.add_done_callback(lambda _f: done.set())
    return wait_event(done, limit_s, clock)


def stall_text(clock: WaitClock) -> str:
    """실패 글에 넣는 「시계 멈춤」 설명."""
    return f'시계 멈춤({clock.stall_s:g} s 동안 시뮬 시간 안 흐름)'


def node_wait_clock(node, stall_s: float = CLOCK_STALL_S) -> WaitClock:
    """노드의 use_sim_time에 맞는 시계. 꺼져 있으면 벽시계(전과 같음), 켜져 있으면 노드 시계(/clock) + 멈춤 검사."""
    if not node.get_parameter('use_sim_time').value:
        return WALL_CLOCK

    ros_clock = node.get_clock()
    return WaitClock(lambda: ros_clock.now().nanoseconds * 1e-9, float(stall_s))
