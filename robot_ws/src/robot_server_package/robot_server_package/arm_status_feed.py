"""TCP 서버 쪽 분류 팔 진행 상태(TCP 명세 §14.11): C가 낸 내용에 서버 시각과 상태 번호를 붙인다.

`apply`(C의 새 내용)와 `lost`(C를 읽지 못함)는 내용이 바뀌었으면 참을 돌려주고 `arm_seq`를 1 올린다. 한 스레드
(서버 이벤트 루프)에서만 부른다. 처음 `arm_seq`는 1이고 `available`은 거짓이다.
"""
from __future__ import annotations

import logging
from typing import Any, Callable

from .protocol import (ProtocolError, validate_arm_goal, validate_arm_result, validate_arm_target,
                       validate_arm_zone)

LOG = logging.getLogger("robot_server_package.tcp_server")
TARGET_MIN_INTERVAL_MS = 200   # 같은 목표에서 좌표만 바뀐 알림의 최소 간격(최대 5 Hz)


def _text(value: Any) -> str | None:
    """빈 문자열은 null."""
    return value if value else None


class ArmStatusFeed:
    """`ARM_STATUS`의 지금 내용(available·goal·last_result·zone)과 상태 번호."""

    def __init__(self, now_ms: Callable[[], int]):
        """now_ms: `server_time_ms`와 같은 서버 단조 시계."""
        self._now_ms = now_ms
        self.arm_seq = 1
        self.available = False
        self.goal: dict | None = None
        self.last_result: dict | None = None
        self.zone: dict | None = None
        self._target_at: int | None = None      # 좌표를 마지막으로 알린 시각
        self._held: dict | None = None          # 간격 때문에 미룬 좌표(시각 포함)

    @staticmethod
    def _keep_time(new: dict | None, old: dict | None, key: str, now: int) -> dict | None:
        """시각을 뺀 내용이 같으면 전의 객체(시각 포함)를, 다르면 지금 시각을 붙인 새 객체를 돌려준다."""
        if new is None:
            return None

        if old is not None and {k: v for k, v in old.items() if k != key} == new:
            return old

        return {**new, key: now}

    def _checked(self, value: dict | None, check: Callable[[Any], None], name: str) -> dict | None:
        """§14.11에 맞지 않는 내용은 남기고 null로 둔다(형식이 틀린 줄은 보내지 않음)."""
        if value is None:
            return None

        try:
            check(value)
        except ProtocolError as exc:
            LOG.warning("ARM_STATUS %s from C dropped: %s: %r", name, exc, value)
            return None

        return value

    def _set(self, available: bool, goal, last_result, zone) -> bool:
        """내용이 바뀌었으면 저장하고 번호를 올린다."""
        if (available, goal, last_result, zone) == (self.available, self.goal, self.last_result, self.zone):
            return False

        self.available, self.goal, self.last_result, self.zone = available, goal, last_result, zone
        self.arm_seq += 1

        return True

    def apply(self, report: dict) -> bool:
        """C의 `ArmStatus` 내용 하나(필드 이름은 msg 그대로)를 반영한다.

        C에 마지막 결과가 없으면(C만 다시 켬) 서버가 가진 값을 유지한다(다음 목표가 끝날 때까지 유지, §14.11).
        """
        now = self._now_ms()
        goal = target = result = zone = None

        if report.get("goal_id"):
            goal = {"goal_id": report["goal_id"], "part_class": report["goal_part_class"],
                    "stage": report["goal_stage"]}

            if report.get("has_target"):
                target = {"x_mm": report["target_x_mm"], "y_mm": report["target_y_mm"],
                          "theta_deg": report["target_theta_deg"], "source": report["target_source"]}
        if report.get("result_goal_id"):
            result = {"goal_id": report["result_goal_id"], "part_class": report["result_part_class"],
                      "status": report["result_status"], "reason": _text(report["result_reason"]),
                      "detail": _text(report["result_detail"]), "bin_id": _text(report["result_bin_id"])}
        if report.get("zone_enabled"):
            zone = {"state": report["zone_state"], "zone_id": _text(report["zone_id"]),
                    "held_zone_id": _text(report["zone_held_id"]), "reason": _text(report["zone_reason"]),
                    "detail": _text(report["zone_detail"])}

        goal = self._with_target(goal, target, now)
        zone = self._checked(self._keep_time(zone, self.zone, "since_ms", now), validate_arm_zone, "zone")
        result = self._checked(self._keep_time(result, self.last_result, "ended_ms", now), validate_arm_result,
                               "last_result") or self.last_result

        return self._set(True, goal, result, zone)

    def _with_target(self, goal: dict | None, target: dict | None, now: int) -> dict | None:
        """goal에 시각과 집기 좌표를 붙이고 검사한다. 같은 목표·단계에서 좌표만 200 ms 안에 다시 바뀌면 미룬다."""
        self._held = None
        old = self.goal

        if goal is None:
            self._target_at = None
            return None

        same_goal = old is not None and old["goal_id"] == goal["goal_id"]
        old_target = old["target"] if same_goal else None
        target = self._checked(self._keep_time(target, old_target, "since_ms", now), validate_arm_target, "target")
        # 단계 시각은 좌표와 따로: goal_id·part_class·stage가 같으면 유지
        unchanged = old is not None and all(old[k] == goal[k] for k in goal)
        since = old["since_ms"] if unchanged else now
        new = {**goal, "since_ms": since, "target": target}

        if (unchanged and target is not old_target and target is not None and old_target is not None
                and self._target_at is not None and now - self._target_at < TARGET_MIN_INTERVAL_MS):
            self._held = target
            return old

        if target is not old_target:
            self._target_at = now if target is not None else None

        return self._checked(new, validate_arm_goal, "goal")

    def delay_ms(self) -> int | None:
        """미룬 좌표를 알릴 때까지 남은 시간. 미룬 것이 없으면 None."""
        if self._held is None or self._target_at is None:
            return None

        return max(0, self._target_at + TARGET_MIN_INTERVAL_MS - self._now_ms())

    def flush(self) -> bool:
        """미룬 좌표를 간격이 지났으면 반영한다. 바뀌었으면 참."""
        if self._held is None or self.goal is None or self.delay_ms():
            return False

        target, self._held = self._held, None
        self._target_at = self._now_ms()

        return self._set(self.available, {**self.goal, "target": target}, self.last_result, self.zone)

    def lost(self) -> bool:
        """C를 읽지 못함: `available=false`, goal·zone은 null. 마지막 결과는 남긴다."""
        self._held = self._target_at = None
        return self._set(False, None, self.last_result, None)
