"""분류 팔 진행 상태(TCP 명세 §14.11 `ARM_STATUS`의 내용)를 C 실행 관리자 안에서 모은다.

목표 단계·마지막 결과·교대 구역 잠금을 한곳에 두고, 내용이 바뀔 때만 `publish`에 전체를 넘긴다. 시각(`*_ms`)과
상태 번호(`arm_seq`)는 TCP 서버가 붙인다. 이 모듈은 ROS에 의존하지 않는다.

모든 메서드는 예외를 내지 않는다(화면 표시 때문에 목표가 실패하면 안 됨). 목표 스레드, 갱신 스레드, 구독 콜백에서
부르므로 상태는 `_lock`으로 보호하고, 내는 순서가 뒤바뀌지 않게 `publish`도 잠금 안에서 부른다.
"""
from __future__ import annotations

import math
import threading
from typing import Callable

ARM_STATUS_TOPIC = "~/arm_status"                       # /c_sort_goal_receiver/arm_status
ARM_STATUS_DEPTH = 10                                   # 늦게 붙은 구독자에게 남겨 두는 수(단계가 빠르게 바뀜)
ARM_PART_CLASSES = ("BOLT_A", "BOLT_B")                 # 너트 통과 목표는 싣지 않음
ARM_STAGES = ("ACCEPTED", "PLANNING", "EXECUTING", "PLACING", "PAUSED")
ARM_TARGET_SOURCES = ("B", "GRIPPER")
DETAIL_LIMIT = 256

_EMPTY_GOAL = {"goal_id": "", "goal_part_class": "", "goal_stage": ""}
_EMPTY_TARGET = {"has_target": False, "target_x_mm": 0.0, "target_y_mm": 0.0, "target_theta_deg": 0.0,
                 "target_source": ""}
_EMPTY_RESULT = {"result_goal_id": "", "result_part_class": "", "result_status": "", "result_reason": "",
                 "result_detail": "", "result_bin_id": ""}
_EMPTY_ZONE = {"zone_state": "", "zone_id": "", "zone_held_id": "", "zone_reason": "", "zone_detail": ""}


def split_reason(text: str) -> tuple[str, str]:
    """실패 사유 글을 (코드, 설명)으로 나눈다. 첫 `:` 앞이 코드다(예: `HOME_TRACKING_ERROR: 0.01 rad`)."""
    code, _, rest = str(text or "").partition(":")

    return code.strip(), rest.strip()


def grasp_theta_deg(closing_yaw_deg: float) -> float:
    """손가락이 닫히는 방향 각도에서 볼트 긴 축의 각도 θ(0 ≤ θ < 180, B의 `theta_deg` 정의)를 구한다.

    B는 닫는 방향을 θ + 90°로 만든다. 180° 돌린 후보 둘은 같은 θ가 된다.
    """
    return (float(closing_yaw_deg) - 90.0) % 180.0


def target_fields(x_mm, y_mm, theta_deg, source: str) -> dict | None:
    """집기 좌표 하나를 메시지 필드로. 유한하지 않거나 모르는 출처면 None. 0.1 단위로 반올림한다."""
    try:
        x, y, theta = float(x_mm), float(y_mm), float(theta_deg)
    except (TypeError, ValueError, OverflowError):
        return None

    if source not in ARM_TARGET_SOURCES or not all(math.isfinite(v) for v in (x, y, theta)):
        return None

    return {"has_target": True, "target_x_mm": round(x, 1), "target_y_mm": round(y, 1),
            "target_theta_deg": round(theta % 180.0, 1) % 180.0, "target_source": source}


class ArmStatusReporter:
    """분류 팔 진행 상태 하나. 필드 이름은 `eyetoarm_interfaces/msg/ArmStatus.msg`와 같다."""

    def __init__(self, publish: Callable[[dict], None], zone_enabled: bool = False,
                 log: Callable[[str], None] | None = None):
        """publish(내용 dict): 내용이 바뀔 때마다 부른다. zone_enabled면 구역은 `FREE`로 시작한다."""
        self._publish = publish
        self._log = log or (lambda _text: None)
        self._lock = threading.Lock()
        self._state = {**_EMPTY_GOAL, **_EMPTY_TARGET, **_EMPTY_RESULT, "zone_enabled": bool(zone_enabled), **_EMPTY_ZONE}

        if zone_enabled:
            self._state["zone_state"] = "FREE"

        self._sent = None
        self._send()

    def _send(self):
        """직전에 낸 내용과 다르면 낸다(잠금을 잡은 쪽 또는 생성자에서 부른다)."""
        if self._state == self._sent:
            return

        try:
            self._publish(dict(self._state))
            self._sent = dict(self._state)
        except Exception as exc:   # noqa: BLE001  표시용 알림이 목표를 멈추지 않게 남기고 계속
            self._log(f"arm status publish failed: {type(exc).__name__}: {exc}")

    def goal_started(self, goal_id: str, part_class: str, target: dict | None = None) -> None:
        """팔이 이 목표를 맡음(실행 잠금을 잡음). 볼트가 아니면 아무것도 하지 않는다. target: `target_fields`의 값."""
        if part_class not in ARM_PART_CLASSES or not goal_id:
            return

        with self._lock:
            self._state.update(goal_id=str(goal_id), goal_part_class=part_class, goal_stage="ACCEPTED")
            self._state.update(target or _EMPTY_TARGET)
            self._send()

    def target(self, goal_id: str, x_mm, y_mm, theta_deg, source: str) -> None:
        """진행 중인 목표에서 팔이 향하는 집기 좌표가 바뀜. 지금 목표가 아니거나 값이 틀리면 무시한다."""
        fields = target_fields(x_mm, y_mm, theta_deg, source)

        with self._lock:
            if fields is None or not goal_id or goal_id != self._state["goal_id"]:
                return

            self._state.update(fields)
            self._send()

    def stage(self, goal_id: str, stage: str) -> None:
        """진행 중인 목표의 단계가 바뀜. 지금 목표가 아니거나 모르는 단계면 무시한다."""
        with self._lock:
            if not goal_id or goal_id != self._state["goal_id"] or stage not in ARM_STAGES:
                return

            self._state["goal_stage"] = stage
            self._send()

    def goal_finished(self, goal_id: str, status: str, reason: str = "", detail: str = "",
                      bin_id: str | None = None) -> None:
        """지금 목표가 끝남. 맡지 않은 목표(BUSY 거절 등)의 결과는 싣지 않는다.

        reason은 `코드` 또는 `코드: 설명` 꼴이며 설명이 따로 없으면 `:` 뒤를 설명으로 쓴다.
        """
        with self._lock:
            if not goal_id or goal_id != self._state["goal_id"]:
                return

            code, rest = split_reason(reason)
            part_class = self._state["goal_part_class"]
            self._state.update(_EMPTY_GOAL)
            self._state.update(_EMPTY_TARGET)
            self._state.update(
                result_goal_id=goal_id, result_part_class=part_class, result_status=status,
                result_reason="" if status == "SUCCEEDED" else code,
                result_detail=str(detail or rest)[:DETAIL_LIMIT],
                result_bin_id=str(bin_id or "") if status == "SUCCEEDED" else "")
            self._send()

    def zone(self, state: str, zone_id: str, held_zone_id: str, reason: str, detail: str) -> None:
        """교대 구역 잠금 상태(`ArmZoneLock`의 `on_status`). 구역 잠금을 쓰지 않으면 무시한다."""
        with self._lock:
            if not self._state["zone_enabled"]:
                return

            self._state.update(zone_state=state, zone_id=zone_id or "", zone_held_id=held_zone_id or "",
                               zone_reason=reason or "", zone_detail=str(detail or "")[:DETAIL_LIMIT])
            self._send()


__all__ = ["ARM_PART_CLASSES", "ARM_STAGES", "ARM_STATUS_DEPTH", "ARM_STATUS_TOPIC", "ARM_TARGET_SOURCES",
           "ArmStatusReporter", "grasp_theta_deg", "split_reason", "target_fields"]
