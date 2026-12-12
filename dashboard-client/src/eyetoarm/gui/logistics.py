"""E의 AgentStatus 스냅샷을 물류 관제 화면에 표시할 값으로 변환한다."""

from __future__ import annotations

import json
from dataclasses import dataclass
from math import isfinite
from pathlib import Path

EXAMPLE_DIR = Path(__file__).resolve().parents[4] / "docs" / "protocol" / "examples" / "agent_status"
SCENES = (
    ("정상 운영", "status_running.json"),
    ("일시정지", "status_paused.json"),
    ("사용자 확인 대기", "status_needs_user.json"),
    ("오래된 상태·비상정지", "status_stale_estop.json"),
    ("위치 미확정", "status_unlocalized.json"),
    ("비상정지·오류", "status_estop_error.json"),
)
MODE_LABELS = {"RUNNING": "운영 중", "PAUSED": "일시정지", "STOPPING": "정지 중", "OFF": "꺼짐"}
TASK_LABELS = {"RUNNING": "진행 중", "PENDING": "대기", "DISPATCHED": "전송됨",
               "BLOCKED": "확인 대기", "FAILED": "실패", "CANCELED": "취소됨"}
PART_LABELS = {"BOLT_A": "볼트 A", "BOLT_B": "볼트 B", "NUT": "너트"}

RouteSegment = tuple[tuple[float, float], tuple[float, float], bool, bool]


@dataclass(frozen=True)
class OrderRoute:
    order_id: str
    order_update_id: int
    map_id: str
    segments: tuple[RouteSegment, ...]

    @classmethod
    def from_payload(cls, serial: str, payload: bytes) -> OrderRoute | None:
        if not payload:
            return None
        route = json.loads(payload)
        if (not isinstance(route, dict) or route.get("version") != "0.1"
                or route.get("serialNumber") != serial or route.get("status") != "running"):
            return None
        order_id, update_id, map_id = (route[key] for key in ("orderId", "orderUpdateId", "mapId"))
        if (not isinstance(order_id, str) or not order_id or not isinstance(map_id, str)
                or not map_id or type(update_id) is not int or update_id < 0):
            return None
        nodes = {}
        for node in route["nodes"]:
            point = (node["x"], node["y"])
            if not all(type(value) in (int, float) and isfinite(value) for value in point):
                return None
            nodes[node["nodeId"]] = point
        step = route["currentStep"]
        edges = route["edges"]
        if type(step) is not int or not 0 <= step < len(edges):
            return None
        return cls(order_id, update_id, map_id, tuple(
            (nodes[edge["startNodeId"]], nodes[edge["endNodeId"]], edge["motion"] == "navigate", index >= step)
            for index, edge in enumerate(edges)
        ))
TASK_REASONS = {"NUT_SWAP_NEEDS_USER": "너트 교체 확인", "NODE_UNREACHABLE": "목적지 도달 실패"}
ARM_REASONS = {"GRIPPER_JAMMED": "그리퍼 걸림"}
ROBOT_CONNECTION_LABELS = {
    "ONLINE": "연결됨",
    "OFFLINE": "연결 끊김",
    "CONNECTION_BROKEN": "연결 끊김",
    "CONNECTIONBROKEN": "연결 끊김",
}


def map_robot_poses(robots: list[dict], map_id: str) -> tuple[tuple[float, float, float], ...]:
    """현재 지도와 좌표 기준이 일치하는 로봇의 유효한 자세를 반환한다."""
    poses = []
    for robot in robots:
        if (robot.get("stale") is not False or robot.get("connection") != "ONLINE"
                or robot.get("localized") is not True or robot.get("map_id") != map_id):
            continue
        x, y, yaw = (robot.get(key) for key in ("x", "y", "theta"))
        if not all(type(value) in (int, float) for value in (x, y, yaw)):
            continue
        try:
            if all(isfinite(value) for value in (x, y, yaw)):
                poses.append((float(x), float(y), float(yaw)))
        except OverflowError:
            continue
    return tuple(poses)


def _robot_line(robot: dict) -> str:
    """Show only current motion/pose when the snapshot is fresh and usable."""
    serial = robot.get("serial") or "로봇 미확인"
    stale = bool(robot.get("stale", True))
    connection = robot.get("connection") or "UNKNOWN"
    if stale:
        connection_text = "오래된 상태"
        motion_text = "주행 상태 미확인"
        order_text = "주문 상태 미확인"
    else:
        connection_text = ROBOT_CONNECTION_LABELS.get(connection, f"연결 상태 미확인({connection})")
        if connection == "ONLINE":
            motion_text = "주행 중" if robot.get("driving") else "정지"
            order_id = robot.get("order_id")
            order_text = f"주문 {order_id}" if order_id else "주문 없음"
        else:
            motion_text = "주행 상태 미확인"
            order_text = "주문 상태 미확인"

    parts = [serial, connection_text, motion_text, order_text]
    soc = robot.get("state_of_charge")
    if isinstance(soc, (int, float)) and 0 <= soc <= 100:
        parts.append(f"배터리 {soc:.0f}%")
    else:
        parts.append("배터리 미확인")
    if robot.get("charging") and not stale and connection == "ONLINE":
        parts.append("충전 중")
    if robot.get("estop"):
        parts.append("비상정지(마지막 수신 기준)" if stale else "비상정지")

    if not stale and connection == "ONLINE" and robot.get("localized"):
        x, y, map_id = robot.get("x"), robot.get("y"), robot.get("map_id")
        if all(isinstance(value, (int, float)) for value in (x, y)) and map_id:
            parts.append(f"위치 ({x:.2f}, {y:.2f}) / {map_id}")
        else:
            parts.append("위치 미확인")
    else:
        parts.append("위치 미확정" if not robot.get("localized") else "마지막 위치(현재 위치 아님)")

    errors = robot.get("error_types") or []
    levels = robot.get("error_levels") or []
    error_details = [f"{error_type} ({levels[index]})" if index < len(levels) and levels[index]
                     else str(error_type) for index, error_type in enumerate(errors) if error_type]
    if error_details:
        suffix = " (마지막 수신 기준)" if stale else ""
        parts.append(f"오류 {', '.join(error_details)}{suffix}")
    return " · ".join(parts)


@dataclass(frozen=True)
class LogisticsDisplay:
    mode: str
    tasks: tuple[str, ...]
    robots: tuple[str, ...]
    bins: tuple[str, ...]
    alerts: tuple[str, ...]

    @classmethod
    def from_status(cls, status: dict) -> LogisticsDisplay:
        mode = status["mode"]
        if not isinstance(mode, str):
            raise ValueError("잘못된 mode")
        tasks = []
        robots = []
        alerts = []
        blocked_ids = set(status["blocked_task_ids"])
        for task in status["tasks"]:
            task_id, state = task["task_id"], task["state"]
            order_id = task.get("order_id", "")
            order_text = f"  ·  주문 {order_id}" if order_id else ""
            tasks.append(f"{task_id}  ·  {TASK_LABELS.get(state, state)}{order_text}")
            if task_id in blocked_ids or state == "FAILED":
                reason = task["fail_reason"]
                alerts.append(f"물류 작업 {task_id}  ·  {TASK_REASONS.get(reason, reason or '사유 미확인')}")

        for robot in status.get("robots", []):
            robots.append(_robot_line(robot))

        bins = []
        for pallet in status["pallets"]:
            slot = pallet.get("slot_id") or "자리 미확인"
            state = pallet.get("state") or "상태 미확인"
            robot = pallet.get("on_robot_serial")
            location = f"파레트 {pallet.get('pallet_id') or '미확인'} · {slot} · {state}"
            if robot:
                location += f" · 운반 로봇 {robot}"
            if pallet.get("slot_id") == "CELL_NUT" and pallet.get("state") == "FULL_WAITING":
                alerts.append("너트 상자 비우기 · 사람이 비운 뒤 ‘너트 상자 비움 확인’을 누르세요.")
            for bin_info in pallet["bins"]:
                part = bin_info["part_class"]
                full = (pallet.get("state") == "FULL_WAITING"
                        or (type(bin_info.get("count")) is int
                            and type(bin_info.get("max_count")) is int
                            and bin_info["max_count"] > 0
                            and bin_info["count"] >= bin_info["max_count"]))
                fill_label = " · 가득 참" if full else ""
                bins.append(f"{PART_LABELS.get(part, part)}  ·  {bin_info['bin_id']}"
                            f"  ·  {bin_info['count']} / {bin_info['max_count']}{fill_label}"
                            f"\n  {location}")

        if status["arm_lock_waiting_user"] is True:
            cause = status["arm_lock_cause"]
            alerts.append(f"분류 팔 복구 대기  ·  {ARM_REASONS.get(cause, cause or '원인 미확인')}")
        return cls(MODE_LABELS.get(mode, mode), tuple(tasks), tuple(robots), tuple(bins), tuple(alerts))


def load_example(filename: str) -> LogisticsDisplay:
    return LogisticsDisplay.from_status(load_example_status(filename))


def load_example_status(filename: str) -> dict:
    """예제 AgentStatus 원문을 반환한다. 대시보드 표시와 개수 카드는 같은 원문을 쓴다."""
    return json.loads((EXAMPLE_DIR / filename).read_text(encoding="utf-8"))
