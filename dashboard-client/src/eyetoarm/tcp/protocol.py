"""TCP 1.1 신호 작성과 수신 검사 (D 클라이언트). TCP 패킷 정의서 §2·§4·§8.

송신: MOVE·GET_STATUS·CANCEL 을 JSON 한 줄 + LF 바이트로 만든다.
수신: STATUS 한 줄을 §2.3 해석 규칙과 스키마로 검사한다. 통과하지 못한 줄은 기록만 하고 상태에 반영하지 않는다.
"""

from __future__ import annotations

import json
import math
import re
import uuid
from dataclasses import dataclass
from pathlib import Path
from typing import Any

VERSION = "1.1"
SCHEMA_DIR = Path(__file__).resolve().parents[3] / "docs" / "protocol"
MAX_SAFE_INT = 9007199254740991
STATE_RANK = {"ACK": 1, "PLANNING": 2, "MOVING": 3, "REACHED": 4, "FAILED": 4}
FINAL_STATES = ("REACHED", "FAILED")


class ProtocolError(ValueError):
    """수신 줄이 정의서를 지키지 않음. 메시지는 화면·기록에 그대로 쓴다."""


@dataclass(frozen=True)
class MoveTarget:
    """사용자 실행 시점에 고정한 목표(스냅샷). 이후 새 입력으로 바뀌지 않는다."""

    position_mm: tuple[float, ...]
    theta_deg: float | None  # PLANAR
    source_id: str
    image_seq: int
    timestamp_ms: int
    timestamp_base: str
    calibration_id: str
    mode: str = "PLANAR"
    orientation_xyzw: tuple[float, float, float, float] | None = None  # POSE_6D
    created_monotonic_ms: int = 0  # 유효 시간 판정용. 전송하지 않는다


def new_command_id() -> str:
    return str(uuid.uuid4())


def encode(message: dict[str, Any]) -> bytes:
    """JSON 객체 1개 + LF 1개. 들여쓰기 없음, NaN·Infinity 금지(§2.2·§2.3)."""
    return (json.dumps(message, ensure_ascii=False, separators=(",", ":"), allow_nan=False) + "\n").encode("utf-8")


def build_get_status(command_id: str | None = None, version: str = VERSION) -> bytes:
    """command_id 없음 = 준비 조회, 있음 = 명령 상태 조회(§4.4). version="1.2" 는 부록 A.6 후보 모드 전용."""
    message: dict[str, Any] = {"version": version, "type": "GET_STATUS"}
    if command_id is not None:
        message["command_id"] = command_id
    return encode(message)


def build_cancel(command_id: str) -> bytes:
    return encode({"version": VERSION, "type": "CANCEL", "command_id": command_id})


def build_move(command_id: str, target: MoveTarget) -> bytes:
    """MOVE 한 줄. 보낸 바이트를 보관해 재전송 때 그대로 다시 보낸다(§8.2)."""
    message: dict[str, Any] = {
        "version": VERSION, "type": "MOVE", "command_id": command_id, "mode": target.mode, "frame": "work",
        "source_id": target.source_id, "image_seq": int(target.image_seq), "timestamp_ms": int(target.timestamp_ms),
        "timestamp_base": target.timestamp_base, "calibration_id": target.calibration_id, "valid": True,
        "position_mm": [float(v) for v in target.position_mm],
    }
    if target.mode == "PLANAR":
        if target.theta_deg is None or not 0 <= target.theta_deg < 180 or len(target.position_mm) != 2:
            raise ValueError("PLANAR 목표는 position_mm 2개와 0 ≤ theta_deg < 180 이 필요하다")
        message["theta_deg"] = float(target.theta_deg)
    else:
        if target.orientation_xyzw is None or len(target.position_mm) != 3:
            raise ValueError("POSE_6D 목표는 position_mm 3개와 orientation_xyzw 가 필요하다")
        message["orientation_xyzw"] = [float(v) for v in target.orientation_xyzw]
    return encode(message)


# ── 수신 ─────────────────────────────────────────────────────────────

def _no_duplicates(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    keys = [key for key, _ in pairs]
    if len(keys) != len(set(keys)):
        raise ProtocolError("중복 키")
    return dict(pairs)


def _reject_constant(name: str) -> Any:
    raise ProtocolError(f"허용하지 않는 숫자 {name}")


def _finite_float(text: str) -> float:
    value = float(text)
    if not math.isfinite(value):
        raise ProtocolError(f"표현 범위를 넘는 숫자 {text}")
    return value


def _safe_int(text: str) -> int:
    value = int(text)
    if abs(value) > MAX_SAFE_INT:
        raise ProtocolError(f"표현 범위를 넘는 정수 {text}")
    return value


def _load_schema() -> Any:
    try:
        import jsonschema  # 있으면 저장소 스키마 원본으로 검사한다

        schema = json.loads((SCHEMA_DIR / "s2c.schema.json").read_text(encoding="utf-8"))
        return jsonschema.Draft202012Validator(schema)
    except Exception:  # noqa: BLE001 - 라이브러리·파일이 없으면 아래 핵심 검사로 대신한다
        return None


_VALIDATOR = _load_schema()
_ALLOWED = {"version", "type", "command_id", "state", "stage", "code", "detail", "robot_ready", "not_ready_reasons",
            "active_command_id", "server_time_ms", "reach_error"}
_REQUIRED = ("version", "type", "robot_ready", "not_ready_reasons", "active_command_id", "server_time_ms")

_READY_REASONS = {
    "COMMAND_ACTIVE", "ROS_DISCONNECTED", "SIM_PAUSED", "CONTROLLER_INACTIVE", "TRAJECTORY_ACTIVE",
    "ACTION_STATUS_UNKNOWN", "FEEDBACK_STALE", "NOT_STOPPED", "SCENE_NOT_READY", "RECOVERING", "RECOVERY_FAILED",
    "LOG_UNAVAILABLE", "SORT_RUN_ACTIVE", "RUN_LOCKED", "HOLDING_OBJECT", "HOLD_UNKNOWN", "RUN_STATE_UNKNOWN",
}
_REASON_CODE = re.compile(r"[A-Z][A-Z0-9_]{0,63}")


def _check_readiness(message: dict[str, Any]) -> None:
    ready = message.get("robot_ready")
    reasons = message.get("not_ready_reasons")
    if not isinstance(ready, bool) or not isinstance(reasons, list):
        raise ProtocolError("robot_ready·not_ready_reasons 형식 오류")
    if any(not isinstance(reason, str) or not _REASON_CODE.fullmatch(reason) for reason in reasons):
        raise ProtocolError("not_ready_reasons 코드 형식 오류")
    if len(set(reasons)) != len(reasons):
        raise ProtocolError("not_ready_reasons 중복")
    if ready == bool(reasons):
        raise ProtocolError("robot_ready 와 not_ready_reasons 가 서로 맞지 않음")


def _core_check(message: dict[str, Any]) -> None:
    """jsonschema 미설치 환경에서도 TCP 1.1 STATUS 핵심 스키마를 검사한다."""
    unknown = set(message) - _ALLOWED
    if unknown:
        raise ProtocolError(f"정의되지 않은 필드 {sorted(unknown)}")
    missing = [key for key in _REQUIRED if key not in message]
    if missing:
        raise ProtocolError(f"필수 필드 없음 {missing}")
    if message["version"] != VERSION or message["type"] != "STATUS":
        raise ProtocolError("version·type 불일치")
    reasons = message["not_ready_reasons"]
    if isinstance(message["server_time_ms"], bool) or not isinstance(message["server_time_ms"], int):
        raise ProtocolError("server_time_ms 는 정수여야 함")
    if not 0 <= message["server_time_ms"] <= MAX_SAFE_INT:
        raise ProtocolError("server_time_ms 범위 오류")

    command_id = message.get("command_id")
    if command_id is not None:
        try:
            parsed_id = uuid.UUID(command_id) if isinstance(command_id, str) else None
        except ValueError as error:
            raise ProtocolError("command_id UUID 오류") from error
        if parsed_id is None or parsed_id.version != 4 or str(parsed_id) != command_id:
            raise ProtocolError("command_id UUID v4 형식 오류")
    active_id = message["active_command_id"]
    if active_id is not None:
        try:
            parsed_active_id = uuid.UUID(active_id) if isinstance(active_id, str) else None
        except ValueError as error:
            raise ProtocolError("active_command_id UUID 오류") from error
        if parsed_active_id is None or parsed_active_id.version != 4 or str(parsed_active_id) != active_id:
            raise ProtocolError("active_command_id UUID v4 형식 오류")

    state = message.get("state")
    stage = message.get("stage")
    code = message.get("code")
    if state is not None and not isinstance(state, str):
        raise ProtocolError("state 형식 오류")
    if stage is not None and not isinstance(stage, str):
        raise ProtocolError("stage 형식 오류")
    if code is not None and not isinstance(code, str):
        raise ProtocolError("code 형식 오류")
    if state is not None:
        if state not in STATE_RANK or command_id is None:
            raise ProtocolError("명령 상태 형식 오류")
    if stage is not None and stage not in {"PLANNING", "EXECUTION", "REACH_CHECK", "RECOVERY"}:
        raise ProtocolError("stage 형식 오류")
    all_codes = {
        "BAD_FORMAT", "BAD_VALUE", "OUT_OF_WORKSPACE", "ID_CONFLICT", "BUSY", "NOT_READY", "UNKNOWN_COMMAND",
        "PLAN_FAILED", "EXEC_FAILED", "FEEDBACK_LOST", "REACH_TOLERANCE", "CANCELLED",
        "CANCEL_UNCONFIRMED", "SERVER_RESTARTED", "LOG_WRITE_FAILED",
    }
    if code is not None and code not in all_codes:
        raise ProtocolError("code 형식 오류")
    if "detail" in message and (not isinstance(message["detail"], str) or len(message["detail"]) > 256):
        raise ProtocolError("detail 형식 오류")
    if command_id is not None and state is None and code is None:
        raise ProtocolError("command_id 단독 응답에는 code가 필요함")
    if state == "FAILED":
        failed_stage = {
            "PLAN_FAILED": {"PLANNING"},
            "EXEC_FAILED": {"EXECUTION"},
            "FEEDBACK_LOST": {"EXECUTION"},
            "REACH_TOLERANCE": {"REACH_CHECK"},
            "CANCELLED": {"PLANNING", "EXECUTION"},
            "CANCEL_UNCONFIRMED": {"EXECUTION"},
            "SERVER_RESTARTED": {"RECOVERY"},
            "LOG_WRITE_FAILED": {"PLANNING"},
        }
        if code not in failed_stage or stage not in failed_stage[code]:
            raise ProtocolError("FAILED의 stage/code 조합 오류")
    elif state is not None and stage is not None:
        raise ProtocolError("FAILED가 아닌 상태에는 stage를 넣을 수 없음")
    if state in {"ACK", "PLANNING", "MOVING", "REACHED"} and code is not None:
        raise ProtocolError("진행 상태에는 code를 넣을 수 없음")
    if state is None and code is not None:
        reject_codes = {"BAD_FORMAT", "BAD_VALUE", "OUT_OF_WORKSPACE", "ID_CONFLICT", "BUSY", "NOT_READY", "UNKNOWN_COMMAND"}
        if code not in reject_codes:
            raise ProtocolError("거부 응답에 실패 코드를 사용할 수 없음")
        if code != "BAD_FORMAT" and command_id is None:
            raise ProtocolError("BAD_FORMAT 외 거부에는 command_id가 필요함")
    if code == "NOT_READY" and message["robot_ready"]:
        raise ProtocolError("NOT_READY 응답은 robot_ready=false여야 함")
    if code == "BUSY" and (message["robot_ready"] or (
        active_id is None and not {"SORT_RUN_ACTIVE", "RUN_LOCKED"}.intersection(reasons)
    )):
        raise ProtocolError("BUSY 응답에는 MOVE 점유 또는 분류 실행 점유·잠금 사유가 필요함")

    reach_error = message.get("reach_error")
    needs_reach_error = state == "REACHED" or stage == "REACH_CHECK"
    if needs_reach_error != (reach_error is not None):
        raise ProtocolError("reach_error 필수 여부 오류")
    if reach_error is not None:
        if not isinstance(reach_error, dict) or set(reach_error) != {"position_mm", "rotation_deg"}:
            raise ProtocolError("reach_error 필드 오류")
        for value in reach_error.values():
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
                raise ProtocolError("reach_error 값 범위 오류")

    if active_id is not None:
        if message["robot_ready"] or "COMMAND_ACTIVE" not in reasons:
            raise ProtocolError("활성 명령과 준비 상태 필드 불일치")
    elif "COMMAND_ACTIVE" in reasons:
        raise ProtocolError("COMMAND_ACTIVE에 active_command_id가 없음")


def _load_object(line: bytes) -> dict[str, Any]:
    """§2.3 해석 규칙: UTF-8, 중복 키·NaN·Infinity·비유한 수 거부, 정수는 float 변환 없이 정확히 읽는다."""
    if line.endswith(b"\r"):
        line = line[:-1]
    try:
        text = line.decode("utf-8")
        message = json.loads(text, object_pairs_hook=_no_duplicates, parse_constant=_reject_constant,
                             parse_float=_finite_float, parse_int=_safe_int)
    except ProtocolError:
        raise
    except (UnicodeDecodeError, ValueError, RecursionError) as error:
        raise ProtocolError(f"JSON 해석 실패: {error}") from error
    if not isinstance(message, dict):
        raise ProtocolError("최상위가 객체가 아님")
    return message


def parse_status(line: bytes) -> dict[str, Any]:
    """LF 를 뗀 한 줄을 STATUS 로 해석한다. 위반이면 ProtocolError."""
    message = _load_object(line)
    if message.get("version") != VERSION or message.get("type") != "STATUS":
        raise ProtocolError("version·type 불일치")
    _check_readiness(message)
    if _VALIDATOR is not None:
        errors = sorted(_VALIDATOR.iter_errors(message), key=lambda e: list(e.path))
        if errors:
            raise ProtocolError("스키마 위반: " + errors[0].message[:160])
    else:
        _core_check(message)
    # 정수 필드는 소수점·지수 표기 없는 JSON 정수여야 한다(§2.3). jsonschema 는 1.0 을 정수로 받아들이므로 따로 본다
    if type(message.get("server_time_ms")) is not int:
        raise ProtocolError("server_time_ms 는 소수점 없는 정수여야 함")
    message["not_ready_reasons"] = [reason for reason in message["not_ready_reasons"] if reason in _READY_REASONS]
    return message


def status_kind(message: dict[str, Any]) -> str:
    """§4.7: state 있음 = 명령 상태, state 없고 code 있음 = 거부, 둘 다 없음 = 준비 응답."""
    if "state" in message:
        return "command"
    return "reject" if "code" in message else "ready"


# ── TCP 1.2 후보(명세 부록 A.6, 미승인) ───────────────────────────────────
# --tcp-version 1.2 로 고른 때 쓰는 분류 실행·상태 프로토콜이다.

VERSION_12 = "1.2"
RUN_ACTIONS = ("START", "STOP", "RECOVER")   # allowed 의 고정 순서(A.6.4)
RUN_STATES = {"IDLE", "RUNNING", "STOP_REQUESTED", "STOPPED", "RECOVERY_REQUIRED", "RECOVERING", "UNAVAILABLE"}
# run_state 로 확인할 수 있는 allowed 범위(A.6.6 응답 검증). C 자격 조건 자체는 D 가 판정하지 않는다
ALLOWED_BY_STATE = {
    "IDLE": ((), ("START",)), "STOPPED": ((), ("START",)),
    "RUNNING": (("STOP",),), "STOP_REQUESTED": (("STOP",),),
    "RECOVERY_REQUIRED": (("STOP",), ("STOP", "RECOVER"), ("START", "STOP", "RECOVER")),
    "RECOVERING": ((),), "UNAVAILABLE": ((),),
}
HOLD_STATES = {"DETACHED", "HELD", "HOLD_UNKNOWN"}
SLOT_KINDS = {"MOVE", "SORT_RUN", "RECOVER", "LOCKED"}
RUN_CODES = {
    "ACCEPTED": {"RUN_STARTED", "ALREADY_RUNNING", "STOP_REQUESTED", "STOP_ALREADY_REQUESTED", "NO_ACTIVE_RUN",
                 "RECOVER_STARTED", "ALREADY_RECOVERING"},
    "REJECTED": {"STALE_REVISION", "BUSY", "NOT_APPLIED", "HOLDING_OBJECT", "HOLD_UNKNOWN", "RECOVERY_REQUIRED",
                 "RECOVER_NOT_APPLICABLE", "ID_CONFLICT", "RUN_SERVICE_UNAVAILABLE", "BAD_FORMAT", "BAD_VALUE",
                 "NOT_READY", "A_B_DISCARD_REQUIRED"},
    "UNKNOWN": {"RUN_SERVICE_TIMEOUT", "RUN_UNEXPECTED_REPLY"},
    "PENDING": {None},
}
_SNAPSHOT_KEYS = {"c_session_id", "run_revision", "run_state", "sort_job_id", "run_epoch", "hold_state", "stop_cause",
                  "slot_owner", "allowed"}
_RUN_STATUS_KEYS = {"version", "type", "request_id", "outcome", "code", "detail", "snapshot", "server_time_ms"}
_LAST_REQUEST_KEYS = {"request_id", "type", "outcome", "code", "detail"}
_READY_12_REQUIRED = {"version", "type", "robot_ready", "not_ready_reasons", "active_command_id", "server_time_ms",
                      "slot_owner", "run"}


# E-Stop 응용 요청(D 제안 · C 미합의). C 가 실제 동작을 정하고 결과를 E_STOP_STATUS 로 보낸다. D 는 안전 장치가 아니다
E_STOP_STATES = {"REQUESTED", "CONFIRMED", "REJECTED", "UNCONFIRMED"}   # REQUESTED = C 접수만, 나머지 셋 = C 최종 보고
_E_STOP_STATUS_KEYS = {"version", "type", "request_id", "state", "detail", "server_time_ms"}


def build_e_stop(request_id: str) -> bytes:
    return encode({"version": VERSION_12, "type": "E_STOP", "request_id": _uuid4(request_id, "request_id")})


def build_run_request(action: str, request_id: str, session: str | None = None, revision: int | None = None,
                      user_confirmed: bool = False) -> bytes:
    """START·STOP·RECOVER 한 줄(A.6.5). START·RECOVER 는 마지막 유효 스냅샷의 세션·순번, STOP 은 둘 다 없음."""
    message: dict[str, Any] = {"version": VERSION_12, "type": action, "request_id": _uuid4(request_id, "request_id")}
    if action in ("START", "RECOVER"):
        if type(revision) is not int or not 0 <= revision <= MAX_SAFE_INT:
            raise ValueError("expected_revision 은 0..2^53-1 정수")
        message["expected_session"] = _uuid4(session, "expected_session")
        message["expected_revision"] = revision
        if action == "RECOVER":
            if user_confirmed is not True:
                raise ValueError("RECOVER 는 사용자 확정 뒤에만 만든다")
            message["user_confirmed"] = True
    elif action != "STOP":
        raise ValueError(f"알 수 없는 분류 명령 {action}")
    return encode(message)


def _uuid4(value: Any, field: str) -> str:
    try:
        parsed = uuid.UUID(value) if isinstance(value, str) else None
    except ValueError as error:
        raise ProtocolError(f"{field} UUID 오류") from error
    if parsed is None or parsed.version != 4 or str(parsed) != value:
        raise ProtocolError(f"{field} UUID v4 형식 오류")
    return value


def _safe_nonneg(value: Any, field: str) -> None:
    # bool 은 int 의 하위형이라 type 으로 본다. 12.0·1e1 은 float 로 들어와 여기서 걸린다
    if type(value) is not int or not 0 <= value <= MAX_SAFE_INT:
        raise ProtocolError(f"{field} 는 0..2^53-1 JSON 정수여야 함")


def _is_enum(value: Any, allowed: Any) -> bool:
    # 문자열인지 먼저 본다. dict·list 는 해시할 수 없어 set 멤버 검사에서 TypeError 가 난다
    return isinstance(value, str) and value in allowed


def _check_slot_owner(slot: Any, field: str = "slot_owner") -> None:
    if slot is None:
        return
    if not isinstance(slot, dict) or set(slot) != {"kind", "id"} or not _is_enum(slot["kind"], SLOT_KINDS):
        raise ProtocolError(f"{field} 형식 오류")
    if slot["kind"] == "LOCKED":
        if slot["id"] is not None:
            raise ProtocolError(f"{field} LOCKED 의 id 는 null")
    else:
        _uuid4(slot["id"], f"{field}.id")


def check_snapshot(snapshot: Any, field: str = "snapshot") -> None:
    """A.6.6 스냅샷 검사. None 은 '유효 스냅샷 없음'으로 허용한다."""
    if snapshot is None:
        return
    if not isinstance(snapshot, dict) or set(snapshot) != _SNAPSHOT_KEYS:
        raise ProtocolError(f"{field} 필드 집합 오류")
    _uuid4(snapshot["c_session_id"], "c_session_id")
    _safe_nonneg(snapshot["run_revision"], "run_revision")
    _safe_nonneg(snapshot["run_epoch"], "run_epoch")
    state = snapshot["run_state"]
    if not _is_enum(state, RUN_STATES):
        raise ProtocolError("run_state 값 오류")
    if snapshot["sort_job_id"] is not None:
        _uuid4(snapshot["sort_job_id"], "sort_job_id")
    if not _is_enum(snapshot["hold_state"], HOLD_STATES):
        raise ProtocolError("hold_state 값 오류")
    cause = snapshot["stop_cause"]
    if cause is not None and (not isinstance(cause, str) or not cause or len(cause) > 64
                              or not all(ch.isascii() and (ch.isupper() or ch == "_" or ch.isdigit()) for ch in cause)):
        raise ProtocolError("stop_cause 형식 오류")
    _check_slot_owner(snapshot["slot_owner"], f"{field}.slot_owner")
    allowed = snapshot["allowed"]
    if not isinstance(allowed, list) or any(not isinstance(a, str) for a in allowed):
        raise ProtocolError("allowed 는 문자열 배열")
    if tuple(allowed) not in ALLOWED_BY_STATE[state]:
        raise ProtocolError(f"allowed {allowed} 가 {state} 에 맞지 않음(값·순서·중복)")
    estop_resume = (state == "RECOVERY_REQUIRED" and cause == "E_STOP"
                    and tuple(allowed) == ("START", "STOP", "RECOVER")
                    and snapshot["hold_state"] == "HOLD_UNKNOWN"
                    and snapshot["slot_owner"] == {"kind": "LOCKED", "id": None})
    if "START" in allowed and not estop_resume and (snapshot["hold_state"] != "DETACHED" or snapshot["slot_owner"] is not None):
        raise ProtocolError("START 는 DETACHED·빈 슬롯에서만 allowed(A.6.4)")


def _check_detail(detail: Any) -> None:
    # 코드 포인트 수 = Python str 길이(\u 서로게이트 쌍은 json 이 한 글자로 합친다). 넘으면 자르지 않고 버린다
    if detail is not None and (not isinstance(detail, str) or len(detail) > 256):
        raise ProtocolError("detail 은 null 또는 코드 포인트 256개 이하")


def parse_v12(line: bytes) -> dict[str, Any]:
    """1.2 후보 수신 한 줄: RUN_STATUS 또는 무ID STATUS(준비 응답 확장). 하나라도 어기면 통째로 ProtocolError."""
    message = _load_object(line)
    if not _is_enum(message.get("version"), {VERSION_12}):
        raise ProtocolError(f"version {message.get('version')!r} · 1.2 후보 응답 아님")
    if _is_enum(message.get("type"), {"RUN_STATUS"}):
        if not _RUN_STATUS_KEYS <= message.keys() <= (_RUN_STATUS_KEYS | {"last_request"}):
            raise ProtocolError("RUN_STATUS 필드 집합 오류")
        _safe_nonneg(message["server_time_ms"], "server_time_ms")
        _check_detail(message["detail"])
        check_snapshot(message["snapshot"])
        request_id, outcome, code = message["request_id"], message["outcome"], message["code"]
        if request_id is None:
            if outcome is not None or code is not None or message["detail"] is not None:
                raise ProtocolError("알림(request_id=null)의 요청 결과 필드는 null")
            if "last_request" in message:
                last = message["last_request"]
                if not isinstance(last, dict) or last.keys() != _LAST_REQUEST_KEYS:
                    raise ProtocolError("last_request 필드 집합 오류")
                _uuid4(last["request_id"], "last_request.request_id")
                if not _is_enum(last["type"], RUN_ACTIONS):
                    raise ProtocolError("last_request.type 값 오류")
                last_outcome, last_code = last["outcome"], last["code"]
                if (not _is_enum(last_outcome, {"ACCEPTED", "REJECTED", "UNKNOWN"})
                        or not _is_enum(last_code, RUN_CODES[last_outcome])):
                    raise ProtocolError("last_request outcome·code 조합 오류")
                _check_detail(last["detail"])
        else:
            if "last_request" in message:
                raise ProtocolError("last_request는 알림(request_id=null)에만 허용")
            _uuid4(request_id, "request_id")
            if not _is_enum(outcome, RUN_CODES) or not (code is None or isinstance(code, str)) or code not in RUN_CODES[outcome]:
                raise ProtocolError(f"outcome·code 조합 오류 {outcome}/{code}")
        return message
    if _is_enum(message.get("type"), {"E_STOP_STATUS"}):
        if set(message) != _E_STOP_STATUS_KEYS:
            raise ProtocolError("E_STOP_STATUS 필드 집합 오류")
        _uuid4(message["request_id"], "request_id")
        if not _is_enum(message["state"], E_STOP_STATES):
            raise ProtocolError("E_STOP_STATUS state 값 오류")
        _check_detail(message["detail"])
        _safe_nonneg(message["server_time_ms"], "server_time_ms")
        return message
    if _is_enum(message.get("type"), {"ARM_STATUS"}):
        if _VALIDATOR is None:
            raise ProtocolError("ARM_STATUS 검사에 필요한 스키마를 읽을 수 없음")
        errors = sorted(_VALIDATOR.iter_errors(message), key=lambda e: list(e.path))
        if errors:
            raise ProtocolError("ARM_STATUS 스키마 위반: " + errors[0].message[:160])
        # JSON Schema는 1.0도 integer로 간주하므로 정수 타임스탬프는 별도로 검사한다.
        for field in ("arm_seq", "server_time_ms"):
            _safe_nonneg(message[field], field)
        for section, field in (("goal", "since_ms"), ("last_result", "ended_ms"), ("zone", "since_ms")):
            value = message[section]
            if value is not None:
                _safe_nonneg(value[field], f"{section}.{field}")
        return message
    if not _is_enum(message.get("type"), {"STATUS"}):
        raise ProtocolError("type 오류")
    missing = _READY_12_REQUIRED - set(message)
    if missing or set(message) - (_READY_12_REQUIRED | {"detail", "e_stop_available"}):
        raise ProtocolError("1.2 후보 클라이언트는 무ID 준비 STATUS 만 해석함(필드 집합 오류)")
    if "e_stop_available" in message and not isinstance(message["e_stop_available"], bool):
        raise ProtocolError("e_stop_available 은 bool")   # 생략 = false
    _safe_nonneg(message["server_time_ms"], "server_time_ms")
    if "detail" in message and (not isinstance(message["detail"], str) or len(message["detail"]) > 256):
        raise ProtocolError("detail 형식 오류")   # 1.1 의미 그대로(null 불가)
    _check_readiness(message)
    reasons = message["not_ready_reasons"]
    slot = message["slot_owner"]
    _check_slot_owner(slot)
    if (slot is not None) != ("COMMAND_ACTIVE" in reasons):
        raise ProtocolError("COMMAND_ACTIVE 와 slot_owner 불일치(A.4)")
    active = message["active_command_id"]
    expected_active = slot["id"] if slot is not None and slot["kind"] == "MOVE" else None
    if active != expected_active:
        raise ProtocolError("active_command_id 는 slot_owner.kind=MOVE 일 때만 그 id(A.4)")
    check_snapshot(message["run"], "run")
    if (message["run"] is None) != ("RUN_STATE_UNKNOWN" in reasons):
        raise ProtocolError("run=null 과 RUN_STATE_UNKNOWN 불일치")
    message["not_ready_reasons"] = [reason for reason in reasons if reason in _READY_REASONS]
    return message
