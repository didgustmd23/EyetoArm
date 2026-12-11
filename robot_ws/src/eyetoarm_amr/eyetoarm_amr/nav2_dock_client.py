"""Nav2 도킹 액션 클라이언트: `dock_robot`(nav2_msgs/DockRobot)·`undock_robot`(nav2_msgs/UndockRobot).

도킹 서버(`opennav_docking`)는 인식·주행 기능(담당자 B) 몫이다. 여기서는 부르기만 한다(B 요청 BA-01, #522).
- dock: `use_dock_id` true, `dock_id` = pick이 붙은 node의 dock_id(BA-04), `navigate_to_staging_pose` false
  (node 도착은 이미 `navigate_to_pose`로 했으므로 대기 자세로 다시 가지 않는다).
- undock: `dock_type`은 비운다(같은 서버로 도킹했으면 서버가 마지막 도킹 정보를 쓴다). `max_undocking_time`은 정의 기본 30 s.
  실패 뒤 재시도는 docking.py(BA-05).
- dock_at(셀 내려놓기, BA-08, #568): `use_dock_id` false, `dock_pose` = 자리 자세(frame 포함), `dock_type` = `place_dock`,
  `navigate_to_staging_pose` false. 서버가 이 목표로 임시 자리를 만든다(opennav_docking 1.3.14 `docking_server.cpp` 374~388행).
- undock_as: `dock_type`을 채운 undock(도킹 서버가 다시 켜져 마지막 도킹 종류를 잊어도 빠져나오게, 602~605행).
- 결과: 상태 SUCCEEDED이고 `success` true일 때만 성공. 그 밖은 `error_code`·`error_msg`를 설명에 담아 실패.
  서버 없음·목표 거부·시간 초과(취소 요청)도 실패.
- 결과 기다림 한도(dock_timeout_s·undock_timeout_s)는 `WaitClock`으로 센다(#710, 시뮬이면 노드 시계). 시계가 멈추면
  「시계 멈춤」으로 취소 요청하고 실패. 서버·목표 전송 기다림은 벽시계 그대로(중간 계층 응답이라 시뮬 속도와 무관).
"""
from __future__ import annotations

import math

from action_msgs.msg import GoalStatus
from nav2_msgs.action import DockRobot, UndockRobot
from rclpy.action import ActionClient

from eyetoarm_amr.docking import PlacePose
from eyetoarm_amr.order_runner import Outcome
from eyetoarm_amr.sim_wait import DONE, STALLED, WALL_CLOCK, WaitClock, stall_text, wait_future


def describe_result(name: str, status: int, success: bool, error_code: int, error_msg: str) -> Outcome:
    """액션 상태·결과 → Outcome. 실패 설명에 Nav2 error_code를 넣는다."""
    if status == GoalStatus.STATUS_SUCCEEDED and success:
        return Outcome(True, f'{name} 성공')
    detail = f'{name} 실패: error_code={error_code}'
    if error_msg:
        detail += f' {error_msg}'
    return Outcome(False, f'{detail} (상태 {status})')


class Nav2DockClient:
    """두 액션을 차례로 부르는 클라이언트(실행 스레드에서 부른다)."""

    def __init__(self, node, dock_action: str, undock_action: str, server_wait_s: float,
                 dock_timeout_s: float, undock_timeout_s: float, callback_group=None,
                 clock: WaitClock = WALL_CLOCK):
        """액션 이름은 로봇 이름공간 기준 상대 이름(예 dock_robot → /amr1/dock_robot). clock: 결과 한도 시계(#710)."""
        self._dock = ActionClient(node, DockRobot, dock_action, callback_group=callback_group)
        self._undock = ActionClient(node, UndockRobot, undock_action, callback_group=callback_group)
        self._dock_name, self._undock_name = dock_action, undock_action
        self._wait_s = server_wait_s
        self._dock_timeout = dock_timeout_s
        self._undock_timeout = undock_timeout_s
        self._clock = clock

    def dock(self, dock_id: str) -> Outcome:
        """그 dock_id로 도킹한다."""
        goal = DockRobot.Goal()
        goal.use_dock_id = True
        goal.dock_id = dock_id
        goal.navigate_to_staging_pose = False
        return self._call(self._dock, goal, self._dock_timeout, f'{self._dock_name}({dock_id})')

    def dock_at(self, pose: PlacePose, dock_type: str) -> Outcome:
        """자리 자세로 도킹한다(도킹 목록의 dock_id가 아니라 목표에 준 자세, BA-08)."""
        goal = DockRobot.Goal()
        goal.use_dock_id = False
        goal.dock_pose.header.frame_id = pose.frame
        goal.dock_pose.pose.position.x = pose.x
        goal.dock_pose.pose.position.y = pose.y
        goal.dock_pose.pose.orientation.z = math.sin(pose.theta / 2.0)
        goal.dock_pose.pose.orientation.w = math.cos(pose.theta / 2.0)
        goal.dock_type = dock_type
        goal.navigate_to_staging_pose = False
        name = f'{self._dock_name}({dock_type} {pose.frame} {pose.x:.3f},{pose.y:.3f},{pose.theta:.4f})'
        return self._call(self._dock, goal, self._dock_timeout, name)

    def undock(self) -> Outcome:
        """도킹을 푼다."""
        return self._call(self._undock, UndockRobot.Goal(), self._undock_timeout, self._undock_name)

    def undock_as(self, dock_type: str) -> Outcome:
        """그 도킹 종류로 도킹을 푼다(dock_type을 채움, BA-08)."""
        goal = UndockRobot.Goal()
        goal.dock_type = dock_type
        return self._call(self._undock, goal, self._undock_timeout, f'{self._undock_name}({dock_type})')

    def _call(self, client: ActionClient, goal, timeout_s: float, name: str) -> Outcome:
        """목표 하나를 보내고 결과까지 기다린다. 한도를 넘으면 취소를 요청하고 실패."""
        # 1) 서버
        if not client.wait_for_server(timeout_sec=self._wait_s):
            return Outcome(False, f'{name} 서버 없음({self._wait_s} s)')

        # 2) 보내고 받아들여졌는지
        send = client.send_goal_async(goal)
        if wait_future(send, self._wait_s) != DONE or send.result() is None:
            return Outcome(False, f'{name} 목표 전송 응답 없음')
        handle = send.result()
        if not handle.accepted:
            return Outcome(False, f'{name} 목표 거부')

        # 3) 결과(한도를 넘거나 시계가 멈추면 취소). 한도는 self._clock 초(시뮬이면 시뮬 초)
        result = handle.get_result_async()
        why = wait_future(result, timeout_s, self._clock)
        if why == STALLED:
            handle.cancel_goal_async()
            return Outcome(False, f'{name} {stall_text(self._clock)}, 취소 요청')
        if why != DONE:
            handle.cancel_goal_async()
            return Outcome(False, f'{name} 시간 초과({timeout_s} s), 취소 요청')
        wrapped = result.result()
        res = wrapped.result
        return describe_result(name, wrapped.status, bool(res.success), int(res.error_code), res.error_msg)
