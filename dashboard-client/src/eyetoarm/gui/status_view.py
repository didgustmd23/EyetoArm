"""물류 관제 화면 재배치(#846)에 쓰는 순수 표시 값. PySide6 없이 시험한다.

- 알림 띠: 알림을 처음 본 시각(대시보드 monotonic 시계)과 지난 시간 글, 새 알림 판정, 마지막으로 해결된 알림
- 상태 칩: C STATUS의 not_ready_reasons 코드를 한국어로
- 물류 작업 상태 칸: 운전 상태별 큰 글·색 등급·작은 안내, 강조할 명령 단추
- 작업 목록: 작업 이름·배지, 끝난 작업 누적(에이전트는 끝난 작업을 10초만 보낸다)

시각은 모두 인자로 받는다(초 단위 monotonic). 이 모듈은 시계를 직접 읽지 않는다.
"""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass

from eyetoarm.gui.logistics import MODE_LABELS, TASK_REASONS

NO_VALUE = "—"


# ── 지난 시간 글 ────────────────────────────────────────────────────────────

def elapsed_text(seconds: float) -> str:
    """지난 시간을 「n초」(1분 미만) 또는 「n분」으로 쓴다. 음수(시계 역행)는 0초로 본다."""
    whole = max(0, int(seconds))
    return f"{whole}초" if whole < 60 else f"{whole // 60}분"


def alert_age_text(seconds: float) -> str:
    """알림 줄 오른쪽 글. 1분 미만이면 「12초 전 새로 옴」, 넘으면 「n분 전」."""
    whole = max(0, int(seconds))
    return f"{whole}초 전 새로 옴" if whole < 60 else f"{whole // 60}분 전"


# ── 알림 띠 ─────────────────────────────────────────────────────────────────

@dataclass(frozen=True)
class AlertUpdate:
    """한 번 갱신한 결과. new_keys가 있으면 띠 테두리를 몇 번 깜빡인다."""

    new_keys: tuple[str, ...]
    resolved_keys: tuple[str, ...]


class AlertTracker:
    """알림 글(키)을 처음 본 시각과 마지막으로 해결된 알림을 기억한다.

    GUI 스레드에서만 쓴다. 대시보드가 켜진 동안만 기억하고 저장하지 않는다.
    사라졌다가 다시 나온 알림은 새 알림으로 본다(처음 본 시각도 새로 잡는다).
    """

    def __init__(self) -> None:
        self._first_seen: dict[str, float] = {}
        self._last_resolved: tuple[str, float] | None = None

    def update(self, keys: Iterable[str], now: float) -> AlertUpdate:
        """지금 알림 목록으로 갱신하고 새로 나온 키·해결된 키를 돌려준다."""
        current = list(dict.fromkeys(keys))   # 순서를 지키며 중복 제거
        new_keys = tuple(key for key in current if key not in self._first_seen)
        resolved = tuple(key for key in self._first_seen if key not in current)

        for key in new_keys:
            self._first_seen[key] = now
        for key in resolved:
            del self._first_seen[key]

        if resolved:
            # 한 번에 여러 개가 풀리면 마지막 줄(목록 순서상 뒤)을 마지막 알림으로 둔다
            self._last_resolved = (resolved[-1], now)
        return AlertUpdate(new_keys, resolved)

    def first_seen(self, key: str) -> float | None:
        """그 알림을 처음 본 시각. 지금 없는 알림이면 None."""
        return self._first_seen.get(key)

    def age_text(self, key: str, now: float) -> str:
        """알림 줄 오른쪽 지난 시간 글. 모르는 키면 빈 글."""
        seen = self._first_seen.get(key)
        return "" if seen is None else alert_age_text(now - seen)

    def last_resolved_text(self, now: float) -> str:
        """알림 없음 띠 옆 글: 「마지막 알림: … (n분 전 해결)」. 본 적이 없으면 빈 글."""
        if self._last_resolved is None:
            return ""
        key, resolved_at = self._last_resolved
        return f"마지막 알림: {key} ({elapsed_text(now - resolved_at)} 전 해결)"


def alert_accessible_name(lines: Iterable[str]) -> str:
    """알림 띠 접근성 이름: 「알림 N건: 줄1; 줄2」, 없으면 「알림 없음」."""
    items = list(lines)
    if not items:
        return "알림 없음"
    return f"알림 {len(items)}건: " + "; ".join(items)


# ── 상태 칩(C STATUS not_ready_reasons) ─────────────────────────────────────

# TCP 명세서 §6.3·§14.5 표와 s2c.schema.json reason_code 주석의 17개 코드
READY_REASON_LABELS = {
    "COMMAND_ACTIVE": "명령 실행 중",
    "ROS_DISCONNECTED": "ROS 연결 이상",
    "SIM_PAUSED": "시뮬레이션 멈춤",
    "CONTROLLER_INACTIVE": "컨트롤러 꺼짐",
    "TRAJECTORY_ACTIVE": "궤적 실행 중",
    "ACTION_STATUS_UNKNOWN": "액션 상태 모름",
    "FEEDBACK_STALE": "관절 피드백 오래됨",
    "NOT_STOPPED": "로봇이 아직 움직임",
    "SCENE_NOT_READY": "작업 공간 미등록",
    "RECOVERING": "재시작 복구 중",
    "RECOVERY_FAILED": "복구 실패",
    "LOG_UNAVAILABLE": "명령 기록 불가",
    "SORT_RUN_ACTIVE": "분류 실행 중",
    "RUN_LOCKED": "비상정지·복구 잠금",
    "HOLDING_OBJECT": "부품 잡고 있음",
    "HOLD_UNKNOWN": "부품 보유 모름",
    "RUN_STATE_UNKNOWN": "실행 상태 모름",
}


def ready_chip_text(reasons: Iterable[str]) -> str:
    """로봇 준비 칩의 미준비 글: 「미준비 · 복구 실패, 명령 실행 중」. 모르는 코드는 원문 그대로."""
    names = [READY_REASON_LABELS.get(code, code) for code in reasons]
    return "미준비 · " + ", ".join(names) if names else "미준비"


# ── 물류 작업 상태 칸 ───────────────────────────────────────────────────────

RUN_MODE_TEXT = MODE_LABELS   # 기존 작업 상태 칸 글과 같게 둔다
# 색 등급: ok 초록 · warn 주황 · fail 빨강 · idle 회색
RUN_MODE_LEVEL = {"RUNNING": "ok", "PAUSED": "warn", "STOPPING": "fail", "OFF": "idle"}
# central_agent planner.decide·core._send_cancel_orders에서 확인한 실제 동작
PAUSED_HINT = "새 운반 작업을 보내지 않음 · 로봇이 하던 운반은 마저 함 · 적재함 표 갱신은 계속"
STOPPING_HINT = "남은 작업 취소 · 진행 중인 로봇 주문에 취소 요청 · 로봇 작업이 모두 끝나면 꺼짐"
OFF_HINT = "시작을 누르면 운영 시작"
SUGGESTED_COMMAND = {"OFF": "START", "PAUSED": "RESUME"}


@dataclass(frozen=True)
class RunStateView:
    """물류 작업 상태 칸 값. suggested는 강조할 명령(START·RESUME) 또는 None."""

    text: str
    level: str
    hint: str
    suggested: str | None = None


def run_state_view(status: dict | None, last_age_s: float | None = None) -> RunStateView:
    """최신 상태(dict) 또는 오래된 상태의 지난 시간으로 칸 값을 만든다.

    status가 None이고 last_age_s가 있으면 수신 끊김(전에 받은 상태가 오래됨)이다.
    둘 다 없으면 아직 받은 상태가 없다.
    """
    if status is None:
        if last_age_s is None:
            return RunStateView(NO_VALUE, "idle", "")
        # 큰 글은 지금 모드를 모르므로 「—」로 둔다(오래된 값을 지금 값처럼 보이지 않게)
        return RunStateView(NO_VALUE, "idle", f"수신 끊김 · 마지막 상태 {elapsed_text(last_age_s)} 전 · 연결 확인")

    mode = status.get("mode")
    if not isinstance(mode, str) or not mode:
        return RunStateView(NO_VALUE, "idle", "운영 상태 값 없음")
    text = RUN_MODE_TEXT.get(mode, mode)
    level = RUN_MODE_LEVEL.get(mode, "idle")

    if mode == "RUNNING":
        auto = status.get("auto_recovery")
        auto_text = "자동 복구 켬" if auto is True else "자동 복구 끔" if auto is False else "자동 복구 미확인"
        seq = status.get("status_seq")
        seq_text = f"상태 순번 {seq}" if type(seq) is int else "상태 순번 미확인"
        hint = f"{auto_text} · {seq_text}"
    elif mode == "PAUSED":
        hint = PAUSED_HINT
    elif mode == "STOPPING":
        hint = STOPPING_HINT
    elif mode == "OFF":
        hint = OFF_HINT
    else:
        hint = ""
    return RunStateView(text, level, hint, SUGGESTED_COMMAND.get(mode))


# ── 작업 목록 ───────────────────────────────────────────────────────────────

# central_agent model.TaskState. DONE(SUCCEEDED·CANCELED)만 끝난 작업이다.
# FAILED·BLOCKED는 자동 재시도나 사용자 결정을 기다리므로 「진행 중」 쪽에 둔다(model.TaskState.OPEN)
TASK_DONE_STATES = ("SUCCEEDED", "CANCELED")
TASK_BADGES = {
    "PENDING": ("대기", "idle"),
    "ASSIGNED": ("배정됨", "info"),
    "WAIT_LOCK": ("구역 대기", "idle"),
    "DISPATCHED": ("진행 중", "info"),
    "RUNNING": ("진행 중", "info"),
    "BLOCKED": ("확인 대기", "fail"),
    "FAILED": ("실패", "fail"),
    "SUCCEEDED": ("완료", "ok"),
    "CANCELED": ("취소", "idle"),
}
EMPTY_PALLET_STATES = ("EMPTY_READY", "EMPTIED")


def task_badge(state) -> tuple[str, str]:
    """작업 상태 배지 (글, 색 등급). 모르는 상태는 원문 회색."""
    if not isinstance(state, str) or not state:
        return ("상태 미확인", "idle")
    return TASK_BADGES.get(state, (state, "idle"))


def _pallet_is_empty(pallet: dict) -> bool | None:
    """파레트가 비었는지. 상태가 빈 파레트 상태거나 상자 개수가 모두 0이면 True, 모르면 None."""
    if pallet.get("state") in EMPTY_PALLET_STATES:
        return True
    bins = pallet.get("bins")
    if not isinstance(bins, list) or not bins:
        return None
    counts = [item.get("count") if isinstance(item, dict) else None for item in bins]
    if not all(type(count) is int and count >= 0 for count in counts):
        return None
    return all(count == 0 for count in counts)


def task_name(task: dict, pallets: Iterable[dict]) -> str:
    """작업의 뜻 있는 이름. 근거는 상태 자료의 필드(kind·pallet_id·pallets[]의 상태·개수)뿐이다.

    MOVE_PALLET이고 파레트가 비었으면 「빈 P1 되돌리기」, 비지 않았으면 「P2 내보내기」.
    파레트를 찾지 못하거나 비었는지 모르면 종류 원문과 파레트 이름을 쓴다.
    """
    kind = task.get("kind")
    pallet_id = task.get("pallet_id") or ""
    if kind == "MOVE_PALLET":
        pallet = next((item for item in pallets if isinstance(item, dict)
                       and item.get("pallet_id") == pallet_id and pallet_id), None)
        empty = None if pallet is None else _pallet_is_empty(pallet)
        if empty is True:
            return f"빈 {pallet_id} 되돌리기"
        if empty is False:
            return f"{pallet_id} 내보내기"
        return f"MOVE_PALLET {pallet_id}".rstrip()
    if kind == "CHARGE":
        return "충전"
    if kind == "GO_TO":
        return "자리 이동"
    return kind if isinstance(kind, str) and kind else "종류 미확인"


def duration_text(start_ns, end_ns) -> str:
    """걸린 시간 「1분 40초」·「42초」. 시각이 없거나(0) 거꾸로면 빈 글."""
    if type(start_ns) is not int or type(end_ns) is not int or start_ns <= 0 or end_ns < start_ns:
        return ""
    seconds = (end_ns - start_ns) // 10**9
    minutes, rest = divmod(seconds, 60)
    return f"{minutes}분 {rest}초" if minutes else f"{rest}초"


@dataclass(frozen=True)
class TaskRow:
    """작업 목록 한 줄. key는 (task_id, run_id)."""

    key: tuple[str, str]
    task_id: str
    badge: str
    level: str
    name: str
    route: str
    robot: str
    detail: str

    @property
    def line(self) -> str:
        """접근성·한 줄 글: 「T4 · 진행 중 · 빈 P1 되돌리기 · SHIP_2 → CELL_1 · amr_1」."""
        parts = [self.task_id, self.badge, self.name, self.route, self.robot, self.detail]
        return " · ".join(part for part in parts if part)


def task_row(task: dict, pallets: Iterable[dict], run_id) -> TaskRow:
    """상태의 작업 하나를 목록 줄로 바꾼다. 끝난 작업이면 걸린 시간 또는 사유를 붙인다."""
    task_id = task.get("task_id") if isinstance(task.get("task_id"), str) else ""
    state = task.get("state")
    badge, level = task_badge(state)
    origin, target = task.get("from_slot") or "", task.get("to_slot") or ""
    route = f"{origin} → {target}" if origin and target else target or origin

    reason = task.get("fail_reason") or ""
    reason_text = TASK_REASONS.get(reason, reason)
    if state == "SUCCEEDED":
        start = task.get("dispatched_stamp_ns") or task.get("created_stamp_ns")
        detail = duration_text(start, task.get("finished_stamp_ns"))
    else:
        # 진행 중 줄에도 실패·확인 대기 사유는 붙인다(무엇을 해야 하는지 알 수 있게)
        detail = reason_text if state in ("CANCELED", "FAILED", "BLOCKED") else ""

    return TaskRow((task_id, run_id if isinstance(run_id, str) else ""), task_id or "작업 미확인",
                   badge, level, task_name(task, pallets), route,
                   task.get("robot_serial") or "", detail)


class FinishedTasks:
    """끝난 작업(SUCCEEDED·CANCELED)을 대시보드가 쌓는다. GUI 스레드에서만 쓴다.

    (task_id, run_id) 기준으로 한 번만 넣고, limit을 넘으면 오래된 것부터 버린다.
    대시보드가 다시 켜지면 비어 있다(저장하지 않는다).
    """

    def __init__(self, limit: int = 20) -> None:
        self.limit = limit
        self._rows: dict[tuple[str, str], tuple[float, int, TaskRow]] = {}

    def update(self, status: dict, now: float) -> None:
        """상태의 끝난 작업을 처음 볼 때만 넣는다."""
        pallets = status.get("pallets") or []
        for task in status.get("tasks") or []:
            if not isinstance(task, dict) or task.get("state") not in TASK_DONE_STATES:
                continue
            row = task_row(task, pallets, status.get("run_id"))
            if row.key in self._rows or not row.key[0]:
                continue
            finished = task.get("finished_stamp_ns")
            self._rows[row.key] = (now, finished if type(finished) is int else 0, row)

        # 상한을 넘으면 가장 오래된(먼저 본) 것부터 버린다
        if len(self._rows) > self.limit:
            for key in [key for key, _ in sorted(self._rows.items(), key=lambda item: item[1][:2])][
                    :len(self._rows) - self.limit]:
                del self._rows[key]

    def rows(self) -> tuple[TaskRow, ...]:
        """최근 순(대시보드가 본 시각, 같으면 에이전트가 끝낸 시각이 늦은 것 먼저)."""
        ordered = sorted(self._rows.values(), key=lambda item: item[:2], reverse=True)
        return tuple(row for _seen, _finished, row in ordered)


def open_task_rows(status: dict) -> tuple[TaskRow, ...]:
    """끝나지 않은 작업 줄(상태 자료의 순서 그대로)."""
    pallets = status.get("pallets") or []
    return tuple(task_row(task, pallets, status.get("run_id")) for task in status.get("tasks") or []
                 if isinstance(task, dict) and task.get("state") not in TASK_DONE_STATES)


def task_selector_text(task_id: str, state, reason) -> str:
    """작업 고르기 칸 글: 「T3 · 실패 · 목적지 도달 실패」. 사유가 없으면 상태까지만."""
    badge, _level = task_badge(state)
    reason_text = TASK_REASONS.get(reason, reason) if isinstance(reason, str) else ""
    return " · ".join(part for part in (task_id, badge, reason_text) if part)
