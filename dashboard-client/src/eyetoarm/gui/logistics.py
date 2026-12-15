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
TASK_REASONS = {
    "NUT_SWAP_NEEDS_USER": "너트 교체 확인",
    "NODE_UNREACHABLE": "목적지 도달 실패",
    # 아래는 #846에서 central_agent 코드(vda.py·core.py·planner.py·persistence.py)와
    # 로봇 errorType(eyetoarm_amr)에서 찾은 작업 실패·보류·취소 사유다
    "ACTION_FAILED": "로봇 동작 실패",
    "ACCEPT_TIMEOUT": "로봇이 주문을 받지 않음",
    "CONNECTION_LOST": "로봇 연결 끊김",
    "ORDER_BUILD_ERROR": "주문 만들기 실패",
    "RESTART_MISMATCH": "재시작 뒤 기록 불일치",
    "CANCELED_BY_STOP": "정지로 취소",
    "STOPPING": "정지로 취소",
    "USER_CANCEL": "사용자 취소",
    "INVALID_ORDER_ACTION": "로봇이 주문 동작 거부",
    "OTHER_ORDER_ACTIVE": "로봇이 다른 주문 수행 중",
    "INSUFFICIENT_BATTERY": "배터리 부족",
    "WAIT_TIMEOUT": "대기 시간 초과",
}
ARM_REASONS = {"GRIPPER_JAMMED": "그리퍼 걸림"}

# 알림 줄의 「할 일」(#846). 사유를 모르면 할 일을 붙이지 않는다
ALERT_ACTION_TASK = "작업 재시도 또는 작업 취소"
ALERT_ACTION_ARM = "확인 뒤 RECOVER 복구"
ALERT_ACTION_NUT = "너트 상자 비움 확인"


@dataclass(frozen=True)
class AlertItem:
    """알림 띠 한 줄(#846). text가 알림의 키이고, action은 모르는 사유면 빈 글이다."""

    text: str
    action: str = ""

    @property
    def line(self) -> str:
        """화면 한 줄: 「내용 — 할 일」, 할 일이 없으면 내용만."""
        return f"{self.text} — {self.action}" if self.action else self.text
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


# 배터리 잔량 기준(#844): 50% 이상 ok, 20% 이상 50% 미만 warn, 20% 미만 low, 값 없음·오래된 상태는 unknown
BATTERY_OK_PCT = 50.0
BATTERY_WARN_PCT = 20.0


def _finite_number(value) -> float | None:
    """bool이 아닌 유한한 int·float만 float으로 돌려주고, 아니면 None을 돌려준다."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        number = float(value)
    except OverflowError:
        return None
    return number if isfinite(number) else None


def battery_level(battery_pct: float | None, stale: bool) -> str:
    """배터리 잔량을 칩 색 단계(ok·warn·low·unknown)로 바꾼다."""
    if stale or battery_pct is None:
        return "unknown"

    if battery_pct >= BATTERY_OK_PCT:
        return "ok"
    if battery_pct >= BATTERY_WARN_PCT:
        return "warn"
    return "low"


@dataclass(frozen=True)
class RobotCard:
    """E 서버 연결 칸의 로봇 칩 한 장에 그릴 값. 조건은 _robot_line 한 줄 글과 같다."""

    serial: str
    stale: bool
    connection: str | None      # ONLINE이 아닐 때만 표시할 연결 글(오래된 상태·연결 끊김 등), ONLINE이면 None
    motion: str                 # 정지 · 주행 중 · 주행 상태 미확인
    order: str                  # 주문 {id} · 주문 없음 · 주문 상태 미확인
    battery_pct: float | None   # 0~100 유효값만, 아니면 None
    charging: bool              # 새 상태·ONLINE일 때만 참
    estop: bool
    position: str | None        # 「(x, y)」 소수 둘째 자리. 새 상태·ONLINE·위치 확정일 때만
    position_note: str          # 위치를 보일 수 없을 때 대신 쓸 글
    level: str                  # ok · warn · low · unknown
    summary: str                # 접근성 이름에 넣을 한 줄 요약(_robot_line과 같은 글)


def _robot_card(robot: dict) -> RobotCard:
    """AgentStatus 로봇 한 대를 칩 표시 값으로 바꾼다. 오래된 상태면 현재 주행·위치·충전을 주장하지 않는다."""
    serial = robot.get("serial") or "로봇 미확인"
    stale = bool(robot.get("stale", True))
    connection = robot.get("connection") or "UNKNOWN"
    online = not stale and connection == "ONLINE"

    if stale:
        connection_text = "오래된 상태"
    elif connection != "ONLINE":
        connection_text = ROBOT_CONNECTION_LABELS.get(connection, f"연결 상태 미확인({connection})")
    else:
        connection_text = None

    if online:
        motion_text = "주행 중" if robot.get("driving") else "정지"
        order_id = robot.get("order_id")
        order_text = f"주문 {order_id}" if order_id else "주문 없음"
    else:
        motion_text = "주행 상태 미확인"
        order_text = "주문 상태 미확인"

    battery_pct = _finite_number(robot.get("state_of_charge"))
    if battery_pct is not None and not 0.0 <= battery_pct <= 100.0:
        battery_pct = None

    position = None
    if online and robot.get("localized"):
        x, y = _finite_number(robot.get("x")), _finite_number(robot.get("y"))
        if x is not None and y is not None and robot.get("map_id"):
            position = f"({x:.2f}, {y:.2f})"
            position_note = ""
        else:
            position_note = "위치 미확인"
    else:
        position_note = "위치 미확정" if not robot.get("localized") else "마지막 위치(현재 위치 아님)"

    return RobotCard(
        serial=serial,
        stale=stale,
        connection=connection_text,
        motion=motion_text,
        order=order_text,
        battery_pct=battery_pct,
        charging=bool(robot.get("charging")) and online,
        estop=bool(robot.get("estop")),
        position=position,
        position_note=position_note,
        level=battery_level(battery_pct, stale),
        summary=_robot_line(robot),
    )


# 파레트 상태 코드 → (한국어 배지, 색 등급). 코드 목록은 central_agent model.PalletState.ALL·PalletInfo.msg와 같다(#845).
# 색 등급: ok 초록 · info 파랑 · idle 회색 · fail 빨강. 모르는 코드는 원문 그대로 회색으로 보인다
PALLET_STATE_BADGES = {
    "ACTIVE": ("분류 중", "ok"),
    "IN_TRANSIT": ("운반 중", "info"),
    "STAGED": ("대기", "idle"),
    "FULL_WAITING": ("가득 참·교체 대기", "fail"),
    "EMPTY_READY": ("비움 완료", "idle"),
    "AT_DRAIN": ("비우는 곳 도착", "idle"),
    "EMPTIED": ("비움 처리 중", "idle"),
}
# 상자 막대 기준(#845): count/max 80% 미만 ok, 80% 이상 warn, 가득(count >= max) full, 값 이상 unknown.
# 파레트가 FULL_WAITING이어도 덜 찬 상자는 자기 비율 색이다(상태 배지가 이미 「가득 참·교체 대기」를 알린다).
# E의 near_full 판정과는 기준이 다를 수 있다. 이 80%는 대시보드 표시 기준이다
BIN_WARN_RATIO = 0.8


def bin_level(count, max_count, pallet_state: str | None) -> str:
    """상자 개수·상한으로 막대 등급(ok·warn·full·unknown)을 정한다.

    pallet_state는 예전 호출과 맞추려고 받기만 한다. FULL_WAITING이어도 등급은 개수 비율대로다.
    """
    if isinstance(count, bool) or isinstance(max_count, bool):
        return "unknown"
    if not isinstance(count, int) or not isinstance(max_count, int) or max_count <= 0 or count < 0:
        return "unknown"

    if count >= max_count:
        return "full"
    if count >= BIN_WARN_RATIO * max_count:
        return "warn"
    return "ok"


@dataclass(frozen=True)
class BinRow:
    """파레트 칸 안의 상자 한 줄 값."""

    part: str               # 부품 한국어 이름(모르는 부품은 원문)
    bin_id: str
    count: object           # E가 보낸 값 그대로(등급이 unknown이면 정수가 아닐 수 있다)
    max_count: object
    level: str              # ok · warn · full · unknown


@dataclass(frozen=True)
class PalletCard:
    """적재함 현황 칸의 파레트 한 칸 값. bins 글 튜플과 같은 원문에서 만든다."""

    pallet_id: str
    slot: str               # 자리 이름, 없으면 「자리 미확인」
    on_robot: str | None    # 운반 중이면 「이동 중 · <로봇>」
    state: str              # 상태 코드 원문
    state_label: str        # 한국어 배지
    state_level: str        # ok · info · idle · fail
    near_full: bool         # 가득 찬 상자 없이 warn 상자가 있으면 참(「거의 참」 배지)
    full: bool              # 상자 하나라도 full이면 참(빨강 「가득 참」 배지). 두 배지는 함께 켜지지 않는다
    bins: tuple[BinRow, ...]
    summary: str            # 접근성 이름에 넣을 기존 상자 글(여러 줄)


def _pallet_card(pallet: dict, bin_lines: list[str]) -> PalletCard:
    """AgentStatus 파레트 하나를 파레트 칸 값으로 바꾼다."""
    state = pallet.get("state") or ""
    label, level = PALLET_STATE_BADGES.get(state, (state or "상태 미확인", "idle"))
    robot = pallet.get("on_robot_serial")

    rows = []
    for bin_info in pallet.get("bins", []):
        part = bin_info.get("part_class")
        count, max_count = bin_info.get("count"), bin_info.get("max_count")
        rows.append(BinRow(PART_LABELS.get(part, part or "부품 미확인"), bin_info.get("bin_id") or "",
                           count, max_count, bin_level(count, max_count, state)))

    # 머리 배지: 가득 찬 상자가 있으면 「가득 참」, 없고 주황만 있으면 「거의 참」.
    # FULL_WAITING이면 상태 배지가 이미 「가득 참·교체 대기」라 둘 다 달지 않는다
    any_full = state != "FULL_WAITING" and any(row.level == "full" for row in rows)
    any_warn = state != "FULL_WAITING" and not any_full and any(row.level == "warn" for row in rows)

    return PalletCard(
        pallet_id=pallet.get("pallet_id") or "미확인",
        slot=pallet.get("slot_id") or "자리 미확인",
        on_robot=f"이동 중 · {robot}" if robot else None,
        state=state,
        state_label=label,
        state_level=level,
        near_full=any_warn,
        full=any_full,
        bins=tuple(rows),
        summary="\n".join(bin_lines),
    )


@dataclass(frozen=True)
class LogisticsDisplay:
    mode: str
    tasks: tuple[str, ...]
    robots: tuple[str, ...]
    bins: tuple[str, ...]
    alerts: tuple[str, ...]
    robot_cards: tuple[RobotCard, ...] = ()   # 로봇별 칩 값(#844). robots 한 줄 글과 같은 순서
    pallet_cards: tuple[PalletCard, ...] = ()   # 파레트별 칸 값(#845). pallets 순서
    alert_items: tuple[AlertItem, ...] = ()     # 알림 띠 줄(#846). alerts와 같은 순서

    @classmethod
    def from_status(cls, status: dict) -> LogisticsDisplay:
        mode = status["mode"]
        if not isinstance(mode, str):
            raise ValueError("잘못된 mode")
        tasks = []
        robots = []
        alerts = []
        alert_items = []
        blocked_ids = set(status["blocked_task_ids"])
        for task in status["tasks"]:
            task_id, state = task["task_id"], task["state"]
            order_id = task.get("order_id", "")
            order_text = f"  ·  주문 {order_id}" if order_id else ""
            tasks.append(f"{task_id}  ·  {TASK_LABELS.get(state, state)}{order_text}")
            if task_id in blocked_ids or state == "FAILED":
                reason = task["fail_reason"]
                alerts.append(f"물류 작업 {task_id}  ·  {TASK_REASONS.get(reason, reason or '사유 미확인')}")
                alert_items.append(AlertItem(
                    f"물류 작업 {task_id} · {TASK_REASONS.get(reason, reason or '사유 미확인')}",
                    ALERT_ACTION_TASK if reason in TASK_REASONS else ""))

        robot_cards = []
        for robot in status.get("robots", []):
            robots.append(_robot_line(robot))
            robot_cards.append(_robot_card(robot))

        bins = []
        pallet_cards = []
        for pallet in status["pallets"]:
            first_line = len(bins)
            slot = pallet.get("slot_id") or "자리 미확인"
            state = pallet.get("state") or "상태 미확인"
            robot = pallet.get("on_robot_serial")
            location = f"파레트 {pallet.get('pallet_id') or '미확인'} · {slot} · {state}"
            if robot:
                location += f" · 운반 로봇 {robot}"
            if pallet.get("slot_id") == "CELL_NUT" and pallet.get("state") == "FULL_WAITING":
                alerts.append("너트 상자 비우기 · 사람이 비운 뒤 ‘너트 상자 비움 확인’을 누르세요.")
                alert_items.append(AlertItem("너트 상자 가득 참 · 사람이 비워야 함", ALERT_ACTION_NUT))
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
            pallet_cards.append(_pallet_card(pallet, bins[first_line:]))

        if status["arm_lock_waiting_user"] is True:
            cause = status["arm_lock_cause"]
            alerts.append(f"분류 팔 복구 대기  ·  {ARM_REASONS.get(cause, cause or '원인 미확인')}")
            alert_items.append(AlertItem(
                f"분류 팔 복구 대기 · {ARM_REASONS.get(cause, cause or '원인 미확인')}",
                ALERT_ACTION_ARM if cause in ARM_REASONS else ""))
        return cls(MODE_LABELS.get(mode, mode), tuple(tasks), tuple(robots), tuple(bins), tuple(alerts),
                   robot_cards=tuple(robot_cards), pallet_cards=tuple(pallet_cards),
                   alert_items=tuple(alert_items))


def load_example(filename: str) -> LogisticsDisplay:
    return LogisticsDisplay.from_status(load_example_status(filename))


def load_example_status(filename: str) -> dict:
    """예제 AgentStatus 원문을 반환한다. 대시보드 표시와 개수 카드는 같은 원문을 쓴다."""
    return json.loads((EXAMPLE_DIR / filename).read_text(encoding="utf-8"))
