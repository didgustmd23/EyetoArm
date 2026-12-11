"""Nav2 동작 서버 클라이언트: 직선 후진 `backup`(nav2_msgs/BackUp)·직선 전진 `drive_on_heading`(DriveOnHeading)·
제자리 회전 `spin`(Spin). 길 그래프 주행(#582)의 셀 직선 구간에 쓴다.

정의(설치본 `/opt/ros/jazzy/share/nav2_msgs/action/`):
- BackUp·DriveOnHeading: `target`(Point, x = 거리)·`speed`·`time_allowance`. DriveOnHeading은 x와 speed 부호가 같아야 하고
  (`drive_on_heading.hpp` 70~73행), BackUp은 둘 다 절댓값을 취해 뒤로 간다(`back_up.cpp` 29~31행). 그래서 둘 다 양수로 보낸다.
- Spin: `target_yaw` = **지금 방향에서의 상대 각**(`spin.cpp` 88·132행)·`time_allowance`.
- 결과 `error_code`(예: BackUp 714·DriveOnHeading 723 COLLISION_AHEAD, 711·721 TIMEOUT)를 이름과 함께 실패 설명에 넣는다.
결과 기다림(#710): 한도 = time_allowance + RESULT_MARGIN_S를 `WaitClock`(시뮬이면 노드 시계)으로 센다. 서버의 time_allowance도
시뮬 시간이라 느린 시뮬에서 연결부가 먼저 포기하지 않는다(#708). 시계가 멈추면 「시계 멈춤」으로 취소하고 실패.
취소: 지금 도는 목표 하나를 기억했다가 `cancel()`이 취소한다. 보내기 전·받아들여진 뒤 두 번 취소 여부를 본다(놓치지 않게).
"""
from __future__ import annotations

import math
import threading
from typing import Callable

from action_msgs.msg import GoalStatus
from nav2_msgs.action import BackUp, DriveOnHeading, Spin
from rclpy.action import ActionClient

from eyetoarm_amr.order_runner import Outcome
from eyetoarm_amr.sim_wait import DONE, STALLED, WALL_CLOCK, WaitClock, stall_text, wait_future

RESULT_MARGIN_S = 10.0       # 결과 기다림 = time_allowance + 이만큼(서버가 시간 초과를 먼저 내게). 같은 시계(#710)


def error_names(action_type) -> dict[int, str]:
    """액션 결과의 error_code 상수 → 이름(예: 714 → COLLISION_AHEAD)."""
    result = action_type.Result
    return {getattr(result, name): name for name in dir(result)
            if name.isupper() and isinstance(getattr(result, name), int)}


def describe(name: str, status: int, error_code: int, error_msg: str, names: dict[int, str]) -> Outcome:
    """상태·결과 → Outcome. 실패면 error_code와 그 이름."""
    if status == GoalStatus.STATUS_SUCCEEDED and error_code == 0:
        return Outcome(True, f'{name} 성공')
    if status == GoalStatus.STATUS_CANCELED:
        return Outcome(False, f'{name} 취소됨')
    code = f'error_code={error_code} {names.get(error_code, "?")}'
    return Outcome(False, f'{name} 실패: {code} {error_msg}'.rstrip() + f' (상태 {status})')


def _duration(seconds: float):
    """초 → builtin_interfaces/Duration."""
    from builtin_interfaces.msg import Duration

    sec = int(seconds)
    return Duration(sec=sec, nanosec=int(round((seconds - sec) * 1e9)))


class Nav2Motion:
    """세 동작을 부르는 클라이언트(실행 스레드에서 부른다)."""

    def __init__(self, node, backup_action: str, drive_action: str, spin_action: str, server_wait_s: float,
                 cancelled: Callable[[], bool] = lambda: False, callback_group=None,
                 clock: WaitClock = WALL_CLOCK):
        """액션 이름은 로봇 이름공간 기준 상대 이름. cancelled: 지금 order가 취소됐는지.
        clock: 결과 기다림 한도를 재는 시계(#710, 시뮬이면 노드 시계). 서버·목표 전송 기다림은 벽시계 그대로."""
        self._clients = {
            'backup': (ActionClient(node, BackUp, backup_action, callback_group=callback_group), BackUp, backup_action),
            'drive': (ActionClient(node, DriveOnHeading, drive_action, callback_group=callback_group), DriveOnHeading,
                      drive_action),
            'spin': (ActionClient(node, Spin, spin_action, callback_group=callback_group), Spin, spin_action),
        }
        self._names = {kind: error_names(action) for kind, (_c, action, _n) in self._clients.items()}
        self._wait_s = server_wait_s
        self._cancelled = cancelled
        self._clock = clock
        self._lock = threading.Lock()
        self._handle = None

    # ── 동작 ─────────────────────────────────────────────────────────
    def backup(self, distance: float, speed: float, time_s: float) -> Outcome:
        """distance m 직선 후진(양수로 보냄, 서버가 뒤로)."""
        goal = BackUp.Goal(speed=float(abs(speed)), time_allowance=_duration(time_s))
        goal.target.x = float(abs(distance))
        return self._call('backup', goal, time_s, f'backup {distance:.3f} m')

    def drive_on_heading(self, distance: float, speed: float, time_s: float) -> Outcome:
        """distance m 직선 전진(x·speed 모두 양수)."""
        goal = DriveOnHeading.Goal(speed=float(abs(speed)), time_allowance=_duration(time_s))
        goal.target.x = float(abs(distance))
        return self._call('drive', goal, time_s, f'drive_on_heading {distance:.3f} m')

    def spin(self, relative_yaw: float, time_s: float) -> Outcome:
        """지금 방향에서 relative_yaw rad 제자리 회전."""
        goal = Spin.Goal(target_yaw=float(relative_yaw), time_allowance=_duration(time_s))
        return self._call('spin', goal, time_s, f'spin {math.degrees(relative_yaw):.1f}°')

    def cancel(self) -> None:
        """도는 목표가 있으면 취소를 요청한다(기다리지 않음)."""
        with self._lock:
            handle = self._handle
        if handle is not None:
            handle.cancel_goal_async()

    # ── 공통 ─────────────────────────────────────────────────────────
    def _call(self, kind: str, goal, time_s: float, name: str) -> Outcome:
        """목표 하나를 보내고 결과까지 기다린다."""
        client, _action, action_name = self._clients[kind]
        label = f'{action_name}: {name}'

        # 1) 서버, 보내기 전 취소 확인
        if not client.wait_for_server(timeout_sec=self._wait_s):
            return Outcome(False, f'{label} 서버 없음({self._wait_s} s)')
        if self._cancelled():
            return Outcome(False, f'cancelOrder: {label} 시작 안 함')

        # 2) 보내고 받아들여졌는지
        send = client.send_goal_async(goal)
        if wait_future(send, self._wait_s) != DONE or send.result() is None:
            return Outcome(False, f'{label} 목표 전송 응답 없음')
        handle = send.result()
        if not handle.accepted:
            return Outcome(False, f'{label} 목표 거부')

        # 3) 목표를 기억한 뒤 취소 여부를 다시 본다(기억 전에 온 취소를 놓치지 않게)
        with self._lock:
            self._handle = handle
        if self._cancelled():
            handle.cancel_goal_async()

        # 4) 결과(서버 시간 여유 + 여분을 넘거나 시계가 멈추면 취소). 한도는 self._clock 초(시뮬이면 시뮬 초)
        try:
            result = handle.get_result_async()
            limit = time_s + RESULT_MARGIN_S
            why = wait_future(result, limit, self._clock)
            if why == STALLED:
                handle.cancel_goal_async()
                return Outcome(False, f'{label} 결과 없음({stall_text(self._clock)}), 취소 요청')
            if why != DONE:
                handle.cancel_goal_async()
                return Outcome(False, f'{label} 결과 없음({limit:g} s), 취소 요청')
        finally:
            with self._lock:
                self._handle = None
        wrapped = result.result()
        res = wrapped.result
        return describe(label, wrapped.status, int(res.error_code), res.error_msg, self._names[kind])
