"""TCP 1.1 motion protocol plus TCP 1.2 managed sort-run control."""
from __future__ import annotations
import argparse, asyncio, copy, itertools, json, logging, math, os, signal, time
import uuid
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any
from .command_log import CommandLog, CommandLogError
from .command_manager import CommandManager, CommandRecord
from .execution_manager import ExecutionManager
from .protocol import (ProtocolError, build_bad_format_status, build_command_status,
    build_get_status_response, build_rejection_status, encode_response, parse_request,
    same_move_content, validate_cancel_request, validate_get_status_request,
    validate_move_request, valid_command_id_from_request, build_arm_status)
from .arm_status_feed import ArmStatusFeed
from .readiness import ReadinessFields, get_readiness_fields
from .robot_backend import UnconfiguredRobotBackend

HOST, PORT, MAX_LINE_BYTES, RECORD_RETENTION, LOG_RETRY_MS = "127.0.0.1", 47090, 4096, 1000, 1000
LOG = logging.getLogger("robot_server_package.tcp_server")

def _project_root() -> Path:
    root = os.environ.get("EYETOARM_ROOT")
    if root: return Path(root).expanduser().resolve()
    for p in (Path.cwd().resolve(), *Path.cwd().resolve().parents, *Path(__file__).resolve().parents):
        if (p / "config/gui/client.json").is_file(): return p
    return Path(__file__).resolve().parents[4]

PROJECT_ROOT = _project_root()
DEFAULT_CONFIG_PATH = PROJECT_ROOT / "config/gui/client.json"
DEFAULT_COMMAND_LOG_PATH = PROJECT_ROOT / "logs/command_log.jsonl"
DEFAULT_SERVER_LOG_PATH = PROJECT_ROOT / "logs/tcp_server.log"

@dataclass
class _ClientSession:
    connection_id: int
    writer: asyncio.StreamWriter
    outgoing: asyncio.Queue[dict[str, Any]] = field(default_factory=asyncio.Queue)
    writer_task: asyncio.Task[None] | None = None
    command_ids: set[str] = field(default_factory=set)
    last_command_status: dict[str, dict[str, Any]] = field(default_factory=dict)
    direct_response_queued: bool = False
    initial_status_logged: bool = False

class _CancelledBeforeDispatch(Exception): pass
class _BadV12Value(ProtocolError):
    code = "BAD_VALUE"

# C run-control reply message -> TCP 1.2 RUN_STATUS (outcome, code), spec appendix A.6.6.
# The first ":"-separated word of the C message is the key (e.g. "RECOVERY_FAILED: ...").
# A reason without a row becomes REJECTED/NOT_APPLIED with the C message in detail (#494 G-09).
RUN_REPLY_CODES: dict[str, dict[str, tuple[str, str]]] = {
    "START": {
        "RUN_STARTED": ("ACCEPTED", "RUN_STARTED"),
        "RUN_RESUMED": ("ACCEPTED", "RUN_STARTED"),
        "ALREADY_RUNNING": ("ACCEPTED", "ALREADY_RUNNING"),
        "BUSY": ("REJECTED", "BUSY"),
        "RECOVERY_REQUIRED": ("REJECTED", "RECOVERY_REQUIRED"),
        "HOLDING_OBJECT_USE_RECOVER": ("REJECTED", "HOLDING_OBJECT"),
    },
    "STOP": {},
    "RECOVER": {
        "OBJECT_RELEASED_HOME_REACHED_DATA_DISCARDED": ("ACCEPTED", "RECOVER_STARTED"),
        "E_STOP_REQUIRED": ("REJECTED", "RECOVER_NOT_APPLICABLE"),
        "EXECUTION_NOT_CONFIGURED": ("REJECTED", "RUN_SERVICE_UNAVAILABLE"),
        "BUSY": ("REJECTED", "BUSY"),
    },
}
RUN_SUCCESS_CODES = {"START": "RUN_STARTED", "STOP": "STOP_REQUESTED", "RECOVER": "RECOVER_STARTED"}
# The sort server's STOP can wait 35 s for the active goal, then issue a HOME
# trajectory whose executor budget is 67.5 s plus up to 30 s to settle. RECOVER
# can perform multiple such trajectories. Keep the ROS caller alive long enough
# for those bounded operations to return; status snapshots remain available while
# the TCP request is pending. E_STOP only waits for stop confirmation, not HOME.
ARM_STATUS_CHECK_S = 0.5   # §14.11: C 실행 관리자를 읽을 수 있는지 보는 주기
RUN_CONTROL_TIMEOUT_S = {"START": 8.0, "STOP": 240.0, "E_STOP": 60.0, "RECOVER": 360.0}
# Codes the spec #496 added that the current GUI does not accept yet: sent only with new_reason_codes on.
# With it off the reason falls back to REJECTED/NOT_APPLIED and the C message in detail (old behaviour).
NEW_RUN_REPLY_CODES: dict[str, dict[str, tuple[str, str]]] = {
    "START": {"A_B_DISCARD_REQUIRED": ("REJECTED", "A_B_DISCARD_REQUIRED")},
}


def run_reply_code(action: str, success: bool, message: str | None, new_codes: bool = False) -> tuple[str, str]:
    """Map one C run-control reply to (outcome, code); unknown reasons keep the C success flag."""
    key = (message or "").split(":", 1)[0].strip()
    row = RUN_REPLY_CODES.get(action, {}).get(key)
    if row is None and new_codes:
        row = NEW_RUN_REPLY_CODES.get(action, {}).get(key)

    if row is not None and (row[0] == "ACCEPTED") == bool(success):
        return row
    if success:
        return "ACCEPTED", RUN_SUCCESS_CODES[action]
    return "REJECTED", "NOT_APPLIED"

class TcpServer:
    """TCP transport for legacy motion commands and managed sort-run controls."""
    def __init__(self, host: str = HOST, port: int = PORT, max_line_bytes: int = MAX_LINE_BYTES,
        readiness_provider: Callable[[], ReadinessFields] = get_readiness_fields,
        command_log_path: str | Path = DEFAULT_COMMAND_LOG_PATH,
        workspace_mm: dict[str, tuple[float, float]] | None = None,
        move_executor: Callable[..., Any] | None = None,
        record_retention: int = RECORD_RETENTION, log_retry_ms: int = LOG_RETRY_MS,
        run_control=None, new_reason_codes: bool = False, two_stage_results: bool = False,
        arm_status_messages: bool = False) -> None:
        if not isinstance(host, str) or not host or type(port) is not int or not 1 <= port <= 65535:
            raise ValueError("invalid TCP host/port")
        if type(max_line_bytes) is not int or max_line_bytes < 1: raise ValueError("invalid max_line_bytes")
        if type(record_retention) is not int or record_retention < 1: raise ValueError("invalid record_retention")
        if type(log_retry_ms) is not int or log_retry_ms < 1: raise ValueError("invalid log_retry_ms")
        self.host, self.port, self.max_line_bytes = host, port, max_line_bytes
        self.readiness_provider, self.workspace_mm, self.move_executor = readiness_provider, workspace_mm, move_executor
        self.record_retention, self.log_retry_ms = record_retention, log_retry_ms
        self.run_control = run_control
        # One switch for codes the spec #496 added but the current GUI rejects (#494 G-18·G-09). Default off.
        if type(new_reason_codes) is not bool: raise ValueError("invalid new_reason_codes")
        self.new_reason_codes = new_reason_codes
        # Spec §14.4 two-stage replies (#494 G-07, A decision (가)): on = START/RECOVER final state only as a
        # request_id=null notice; off (default) = the final result also goes, with its request_id, to the
        # connection that sent it (what the current GUI waits for). Separate from new_reason_codes because
        # the GUI changes needed for the two are different.
        if type(two_stage_results) is not bool: raise ValueError("invalid two_stage_results")
        self.two_stage_results = two_stage_results
        # 명세 §14.11 분류 팔 진행 알림 ARM_STATUS. 끄면(기본) 구독하지도 보내지도 않아 지금과 같다.
        if type(arm_status_messages) is not bool: raise ValueError("invalid arm_status_messages")
        self.arm_status_messages = arm_status_messages
        self._arm = ArmStatusFeed(self._now_ms) if arm_status_messages else None
        self._arm_task: asyncio.Task | None = None
        self._arm_flush: asyncio.TimerHandle | None = None
        self._c_session_id = str(uuid.uuid4())
        self._run_revision = 0
        self._run_signature = None
        self._run_snapshot = None
        self._run_refresh_task: asyncio.Task | None = None
        self._run_refresh_next_at = 0.0
        self._purge_required = False
        self._run_override = None
        self._last_sort_job_id = None
        self._e_stop_latched = False
        self._run_action_pending = False
        self._run_requests: dict[str, tuple[dict[str, Any], dict[str, Any]]] = {}
        self._run_lock = asyncio.Lock()
        self.command_manager = CommandManager(CommandLog(command_log_path), record_retention=record_retention,
                                              notify=self._notify_subscribers)
        self._server: asyncio.AbstractServer | None = None
        self._connections = itertools.count(1)
        self._sessions: dict[int, _ClientSession] = {}
        self._client_tasks: set[asyncio.Task] = set()
        self._log_retry_task: asyncio.Task[None] | None = None

    def _readiness(self, include_active: bool = True, include_run: bool = True) -> ReadinessFields:
        m = self.command_manager
        if m.recovery_failed: return {"robot_ready": False, "not_ready_reasons": ["RECOVERY_FAILED"], "active_command_id": None}
        base = self.readiness_provider()
        reasons = [x for x in base["not_ready_reasons"] if x not in {"RECOVERING", "COMMAND_ACTIVE"}]
        if m.recovering: reasons.append("RECOVERING")
        if self.workspace_mm is None and "SCENE_NOT_READY" not in reasons: reasons.append("SCENE_NOT_READY")
        if self.move_executor is None and "ROS_DISCONNECTED" not in reasons: reasons.append("ROS_DISCONNECTED")
        if m.log_unavailable and "LOG_UNAVAILABLE" not in reasons: reasons.append("LOG_UNAVAILABLE")
        active = m.active_command_id if include_active and not m.recovering else None
        if active is not None: reasons.append("COMMAND_ACTIVE")
        if include_run and self.new_reason_codes:
            reasons.extend(r for r in self._run_reasons() if r not in reasons)
        ready = bool(base["robot_ready"]) and not reasons and active is None
        return {"robot_ready": ready, "not_ready_reasons": reasons if not ready else [], "active_command_id": active}

    def _run_reasons(self) -> list[str]:
        """Spec #496 run reasons from the cached run view: SORT_RUN_ACTIVE while the sort run owns the slot,
        RUN_LOCKED while locked (E-STOP latch, RECOVERY_REQUIRED, RECOVERING)."""
        state = self._run_snapshot["run_state"] if self._run_snapshot else None
        reasons = []
        if self._run_action_pending or state in {"RUNNING", "STOP_REQUESTED"}:
            reasons.append("SORT_RUN_ACTIVE")
        if self._latched() or state in {"RECOVERY_REQUIRED", "RECOVERING"}:
            reasons.append("RUN_LOCKED")
        return reasons

    @staticmethod
    def _now_ms() -> int:
        return time.monotonic_ns() // 1_000_000

    async def _managed_snapshot(self):
        """Return the latest cached run view and refresh it without delaying TCP replies."""
        now = time.monotonic()
        if (now >= self._run_refresh_next_at
                and self.run_control is not None and self.run_control.available("GET_RUN")
                and (self._run_refresh_task is None or self._run_refresh_task.done())):
            self._run_refresh_next_at = now + 0.5
            self._run_refresh_task = asyncio.create_task(self._refresh_managed_snapshot())
        return copy.deepcopy(self._run_snapshot)

    async def _refresh_managed_snapshot(self):
        """Refresh the run cache in the background; ROS service latency must not hold TCP status."""
        try:
            source = await asyncio.to_thread(self.run_control.call, "GET_RUN", 1.5)
        except Exception as exc:
            LOG.warning("GetSortRun unavailable: %s", exc)
            return

        # #494 G-12: once C's get_run reports the latch itself (fields listed in the #494 report), use it;
        # until then the TCP-side memory below stays the only source.
        c_latch = getattr(source, "e_stop_latched", None)
        if isinstance(c_latch, bool):
            self._e_stop_latched = c_latch
        job_id = source.sort_job_id or self._last_sort_job_id
        self._purge_required = bool(getattr(source, "purge_required", False))
        # #776: C가 오류 잠금(HOME 확인 실패 등, recovery_required)으로 런을 멈췄으면 복구 필요로 보인다.
        # 명세 A.6.4 「RECOVERY_REQUIRED = 확인 불가 또는 오류 잠금」, §14.8 G-12 「잠금 상태는 C 조회로 읽음」.
        # 이 필드가 없는 C(bool이 아님)는 지금처럼 본다.
        c_recovery = getattr(source, "recovery_required", None)
        recovery_required = c_recovery if isinstance(c_recovery, bool) else False
        if source.sort_job_id:
            self._last_sort_job_id = source.sort_job_id
        state = "RUNNING" if source.active else ("STOPPED" if job_id else "IDLE")
        if self._run_override:
            state = self._run_override
        if self._e_stop_latched:
            state = "RECOVERY_REQUIRED"
        elif self._purge_required and state != "STOP_REQUESTED":
            state = "RECOVERY_REQUIRED"
        elif recovery_required and state not in {"STOP_REQUESTED", "RECOVERING"}:
            # #776: 비상 정지 없는 오류 잠금. C ~/stop_run이 HOME으로 가면 풀리므로 allowed는 ["STOP"](아래).
            # C ~/recover는 비상 정지 잠금이 없으면 E_STOP_REQUIRED로 거부하므로 RECOVER는 넣지 않는다.
            state = "RECOVERY_REQUIRED"
        epoch = max(0, int(source.run_epoch))
        active_job = source.sort_job_id or (job_id if state in {"STOPPED", "RECOVERY_REQUIRED", "STOP_REQUESTED"} else None)
        hold_state = "HOLD_UNKNOWN" if self._e_stop_latched else "DETACHED"
        if state == "RUNNING":
            owner = {"kind": "SORT_RUN", "id": active_job}
            allowed = ["STOP"]
        elif state in {"STOP_REQUESTED", "RECOVERY_REQUIRED"}:
            owner = {"kind": "LOCKED", "id": None} if state == "RECOVERY_REQUIRED" else {"kind": "SORT_RUN", "id": active_job}
            # #494 G-03 (A decision): after E-STOP, RECOVER comes first; START is not offered
            allowed = ((["STOP", "RECOVER"] if self._e_stop_latched else ["STOP"])
                       if state == "RECOVERY_REQUIRED" else ["STOP"])
        elif state == "UNAVAILABLE":
            owner, allowed = None, []
        else:
            owner = None
            allowed = ["START"] if hold_state == "DETACHED" else []
        active_move = self.command_manager.active_command_id
        if active_move and state in {"IDLE", "STOPPED"}:
            owner, allowed = {"kind": "MOVE", "id": active_move}, []
        signature = (state, active_job, epoch, hold_state, self._e_stop_latched,
                     json.dumps(owner, sort_keys=True), tuple(allowed))
        if signature != self._run_signature:
            self._run_revision += 1
            self._run_signature = signature
        snapshot = {"c_session_id": self._c_session_id, "run_revision": self._run_revision,
                    "run_state": state, "sort_job_id": active_job, "run_epoch": epoch,
                    "hold_state": hold_state, "stop_cause": "E_STOP" if self._e_stop_latched else None,
                    "slot_owner": owner, "allowed": allowed}
        self._run_snapshot = snapshot
        return snapshot

    def _latched(self) -> bool:
        """E-STOP latch as currently known (C value when get_run carries it, else TCP memory, #494 G-12)."""
        return self._e_stop_latched

    async def _v12_ready(self) -> dict[str, Any]:
        snapshot = await self._managed_snapshot()
        base = self._readiness(include_run=False)
        reasons = [r for r in base["not_ready_reasons"] if r in {
            "COMMAND_ACTIVE", "ROS_DISCONNECTED", "SIM_PAUSED", "CONTROLLER_INACTIVE",
            "TRAJECTORY_ACTIVE", "ACTION_STATUS_UNKNOWN", "FEEDBACK_STALE", "NOT_STOPPED",
            "SCENE_NOT_READY", "RECOVERING", "RECOVERY_FAILED", "LOG_UNAVAILABLE"}]
        slot = snapshot["slot_owner"] if snapshot else None
        if slot is None and base["active_command_id"]:
            slot = {"kind": "MOVE", "id": base["active_command_id"]}
        if slot is not None and slot["kind"] == "MOVE" and snapshot is not None:
            snapshot["slot_owner"] = slot
            if "START" in snapshot["allowed"]:
                snapshot["allowed"].remove("START")
        if slot is None and "COMMAND_ACTIVE" in reasons:
            reasons.remove("COMMAND_ACTIVE")
        elif slot is not None and "COMMAND_ACTIVE" not in reasons:
            reasons.append("COMMAND_ACTIVE")
        if snapshot is None:
            reasons.append("RUN_STATE_UNKNOWN")
        if self._e_stop_latched and "HOLD_UNKNOWN" not in reasons:
            reasons.append("HOLD_UNKNOWN")
        if (self._e_stop_latched or (snapshot is not None and snapshot["run_state"] in {"RECOVERY_REQUIRED", "RECOVERING"})) \
                and "RUN_LOCKED" not in reasons:
            reasons.append("RUN_LOCKED")
        if self.new_reason_codes and slot is not None and slot["kind"] == "SORT_RUN" and "SORT_RUN_ACTIVE" not in reasons:
            reasons.append("SORT_RUN_ACTIVE")
        reasons = list(dict.fromkeys(reasons))
        if not base["robot_ready"] and not reasons:
            reasons.append("ROS_DISCONNECTED")
        ready = not reasons and bool(base["robot_ready"])
        result = {"version": "1.2", "type": "STATUS", "robot_ready": ready,
                  "not_ready_reasons": [] if ready else reasons,
                  "active_command_id": (slot["id"] if slot and slot["kind"] == "MOVE" else None),
                  "server_time_ms": self._now_ms(), "slot_owner": slot, "run": snapshot}
        result["e_stop_available"] = bool(self.run_control and self.run_control.available("E_STOP"))
        return result

    @staticmethod
    def _run_status(request_id, outcome, code, detail, snapshot):
        return {"version": "1.2", "type": "RUN_STATUS", "request_id": request_id,
                "outcome": outcome, "code": code, "detail": detail,
                "snapshot": copy.deepcopy(snapshot), "server_time_ms": TcpServer._now_ms()}

    @staticmethod
    def _valid_uuid(value) -> bool:
        try:
            parsed = uuid.UUID(value) if isinstance(value, str) else None
            return parsed is not None and parsed.version == 4 and str(parsed) == value
        except (ValueError, AttributeError):
            return False

    def _validate_v12_run_request(self, request):
        action = request.get("type")
        common = {"version", "type", "request_id"}
        if action in {"START", "RECOVER"}:
            required = common | {"expected_session", "expected_revision"}
            if action == "RECOVER":
                required |= {"user_confirmed"}
            if set(request) != required:
                raise ProtocolError("1.2 run request fields invalid")
            if not self._valid_uuid(request.get("expected_session")):
                raise ProtocolError("expected_session must be UUID v4")
            rev = request.get("expected_revision")
            if type(rev) is not int:
                raise ProtocolError("expected_revision must be an integer")
            if not 0 <= rev <= 9_007_199_254_740_991:
                raise _BadV12Value("expected_revision out of range")
            if action == "RECOVER" and request.get("user_confirmed") is not True:
                raise ProtocolError("RECOVER requires user_confirmed=true")
        elif action == "STOP":
            if set(request) != common:
                raise ProtocolError("STOP fields invalid")
        else:
            raise ProtocolError("unsupported run action")
        if request.get("version") != "1.2" or not self._valid_uuid(request.get("request_id")):
            raise ProtocolError("version or request_id invalid")

    async def _handle_v12_run(self, request, session):
        self._validate_v12_run_request(request)
        request_id = request["request_id"]
        action = request["type"]
        old = self._run_requests.get(request_id)
        if old is not None:
            if old[0] != request:
                snapshot = await self._managed_snapshot()
                return self._run_status(request_id, "REJECTED", "ID_CONFLICT", None, snapshot)
            response = copy.deepcopy(old[1])
            response["snapshot"] = await self._managed_snapshot()
            response["server_time_ms"] = self._now_ms()
            return response
        if self.run_control is None or not self.run_control.available(action):
            snapshot = await self._managed_snapshot()
            response = self._run_status(request_id, "REJECTED", "RUN_SERVICE_UNAVAILABLE", None, snapshot)
            self._run_requests[request_id] = (copy.deepcopy(request), response)
            return response
        snapshot = await self._managed_snapshot()
        if action == "START" and (self.command_manager.active_command_id or self._run_action_pending):
            response = self._run_status(request_id, "REJECTED", "BUSY", None, snapshot)
            self._run_requests[request_id] = (copy.deepcopy(request), response)
            return response
        if action == "START" and self._e_stop_latched:
            response = self._run_status(request_id, "REJECTED", "RECOVERY_REQUIRED", None, snapshot)
            self._run_requests[request_id] = (copy.deepcopy(request), response)
            return response
        if action == "START" and self._purge_required:
            response = self._run_status(request_id, *run_reply_code("START", False, "A_B_DISCARD_REQUIRED", self.new_reason_codes),
                                        "A_B_DISCARD_REQUIRED", snapshot)
            self._run_requests[request_id] = (copy.deepcopy(request), response)
            return response
        if action == "STOP" and self._run_override == "STOP_REQUESTED":
            response = self._run_status(request_id, "ACCEPTED", "STOP_ALREADY_REQUESTED", None, snapshot)
            self._run_requests[request_id] = (copy.deepcopy(request), response)
            return response

        # A.6.6: STOP with no run to stop changes nothing and does not call C (#494 G-08).
        # RECOVERY_REQUIRED (E-STOP latch) keeps calling C: that STOP is the current way home (G-03, pending).
        if (action == "STOP" and snapshot is not None and not self._run_action_pending
                and snapshot["run_state"] in {"IDLE", "STOPPED"}):
            response = self._run_status(request_id, "ACCEPTED", "NO_ACTIVE_RUN", None, snapshot)
            self._run_requests[request_id] = (copy.deepcopy(request), response)
            return response
        if action in {"START", "RECOVER"}:
            if (snapshot is None or request["expected_session"] != snapshot["c_session_id"]
                    or request["expected_revision"] != snapshot["run_revision"]):
                response = self._run_status(request_id, "REJECTED", "STALE_REVISION", None, snapshot)
                self._run_requests[request_id] = (copy.deepcopy(request), response)
                return response
        pending = self._run_status(request_id, "PENDING", None, None, snapshot)
        self._run_requests[request_id] = (copy.deepcopy(request), pending)
        if action == "STOP":
            self._run_override = "STOP_REQUESTED"
        elif action == "RECOVER":
            self._run_override = "RECOVERING"
        self._run_action_pending = True
        if action == "STOP":
            stopping_snapshot = await self._managed_snapshot()
            accepted = self._run_status(request_id, "ACCEPTED", "STOP_REQUESTED", None, stopping_snapshot)
            self._run_requests[request_id] = (copy.deepcopy(request), accepted)
            self._queue(session, accepted)
            session.direct_response_queued = True
            asyncio.create_task(self._finish_run_request(request_id, request, session.connection_id))
            return accepted
        self._queue(session, pending)
        session.direct_response_queued = True
        asyncio.create_task(self._finish_run_request(request_id, request, session.connection_id))
        return pending

    async def _handle_v12_e_stop(self, request, session):
        if (request.get("version") != "1.2" or set(request) != {"version", "type", "request_id"}
                or request.get("type") != "E_STOP" or not self._valid_uuid(request.get("request_id"))):
            raise ProtocolError("E_STOP request fields invalid")
        if self.run_control is None or not self.run_control.available("E_STOP"):
            return {"version": "1.2", "type": "E_STOP_STATUS", "request_id": request["request_id"],
                    "state": "REJECTED", "detail": "E_STOP service unavailable", "server_time_ms": self._now_ms()}
        status = {"version": "1.2", "type": "E_STOP_STATUS", "request_id": request["request_id"],
                  "state": "REQUESTED", "detail": None, "server_time_ms": self._now_ms()}
        self._e_stop_latched = True
        self._run_action_pending = True
        self._queue(session, status)
        session.direct_response_queued = True
        snapshot = await self._managed_snapshot()
        notice = self._run_status(None, None, None, None, snapshot)
        for client in tuple(self._sessions.values()):
            if client is not session:
                self._queue(client, notice)
        asyncio.create_task(self._finish_run_request(request["request_id"], request, session.connection_id))
        return status

    async def _finish_run_request(self, request_id, request, connection_id):
        action = request["type"]
        async with self._run_lock:
            try:
                timeout = RUN_CONTROL_TIMEOUT_S[action]
                result = await asyncio.to_thread(self.run_control.call, action, timeout)
                success = bool(result.success)
                detail = str(result.message or "")[:256] or None
                if action == "E_STOP":
                    # C keeps the stop latched even when confirmation fails.
                    self._e_stop_latched = True
                elif action == "START" and success:
                    self._e_stop_latched = False
                    self._run_override = None
                elif action == "STOP" and success:
                    self._e_stop_latched = False
                elif action == "RECOVER" and success:
                    self._e_stop_latched = False
                    self._last_sort_job_id = None
                if action in {"STOP", "RECOVER"}:
                    self._run_override = None

                # A.6.8: a STOP whose stop C could not confirm locks the run (shown through the snapshot)
                if action == "STOP" and not success:
                    self._run_override = "RECOVERY_REQUIRED"
                if action == "E_STOP":
                    outcome, code = ("ACCEPTED" if success else "REJECTED"), None
                else:
                    outcome, code = run_reply_code(action, success, result.message, self.new_reason_codes)
            except TimeoutError as exc:
                success, outcome, code, detail = False, "UNKNOWN", "RUN_SERVICE_TIMEOUT", str(exc)[:256]
                if action == "E_STOP":
                    self._e_stop_latched = True
                if action in {"STOP", "RECOVER"}:
                    self._run_override = "RECOVERY_REQUIRED"
            except Exception as exc:
                success, outcome, code, detail = False, "UNKNOWN", "RUN_UNEXPECTED_REPLY", f"{type(exc).__name__}: {exc}"[:256]
                if action == "E_STOP":
                    self._e_stop_latched = True
                if action in {"STOP", "RECOVER"}:
                    self._run_override = "RECOVERY_REQUIRED"
            finally:
                self._run_action_pending = False

        # The action service has finished, so refresh from C before publishing its
        # terminal result. A background GET_RUN started before STOP/E_STOP may hold
        # an older snapshot and otherwise leave START disabled or stale.
        if self._run_refresh_task is not None and not self._run_refresh_task.done():
            await self._run_refresh_task
        await self._refresh_managed_snapshot()
        snapshot = copy.deepcopy(self._run_snapshot)
        if action == "E_STOP":
            notice = self._run_status(None, None, None, None, snapshot)
            for client in tuple(self._sessions.values()):
                self._queue(client, notice)
            estop_state = "CONFIRMED" if success else "UNCONFIRMED"
            estop = {"version": "1.2", "type": "E_STOP_STATUS", "request_id": request_id,
                     "state": estop_state, "detail": detail, "server_time_ms": self._now_ms()}
            # E_STOP_STATUS is a response, not a broadcast: request IDs are
            # scoped to the connection that sent E_STOP.
            requester = self._sessions.get(connection_id)
            if requester is not None:
                self._queue(requester, estop)
            return
        # A decision #494 G-06·G-07: a long request answers twice. The receipt (PENDING, or STOP's ACCEPTED)
        # went to the sending connection with its request_id and is never changed afterwards; the final
        # state goes to every connection as a request_id=null notice carrying the snapshot. The C outcome
        # itself is kept in the server log only.
        LOG.info("%s %s finished outcome=%s code=%s detail=%s", action, request_id, outcome, code, detail)
        notice = self._run_status(None, None, None, None, snapshot)
        requester = self._sessions.get(connection_id)

        # two_stage_results off: START/RECOVER keep the older reply. The sender gets the final result under
        # the same request_id (its PENDING receipt is superseded, and a resend returns the final result);
        # other connections still get only the null notice (G-06). STOP keeps its single ACCEPTED either way.
        if not self.two_stage_results and action in {"START", "RECOVER"}:
            response = self._run_status(request_id, outcome, code, detail, snapshot)
            self._run_requests[request_id] = (copy.deepcopy(request), response)
            for client in tuple(self._sessions.values()):
                self._queue(client, response if client is requester else notice)
            return

        # Spec #498 (#494 r3): with two-stage replies on, the notice that carries the C result also names
        # that one request and its outcome, so the GUI can show why C refused it. Never on request_id replies.
        if self.two_stage_results:
            notice["last_request"] = {"request_id": request_id, "type": action, "outcome": outcome, "code": code,
                                      "detail": detail}
        for client in tuple(self._sessions.values()):
            self._queue(client, notice)

    def recovery_candidates(self) -> list[dict[str, Any]]:
        m = self.command_manager
        if m.recovery_failed: raise RuntimeError("RECOVERY_FAILED")
        return [{"command_id": r.command_id, "state": r.status.get("state"), "goal_id": r.goal_id,
                 "request": copy.deepcopy(r.request)} for r in m.records.values()
                if m.recovering and r.status.get("state") not in {"REACHED", "FAILED"}]

    def mark_recovery_failed(self, reason: str) -> None:
        m = self.command_manager
        if not m.recovering or not isinstance(reason, str) or not reason.strip(): raise RuntimeError("not recovering or missing reason")
        m.recovery_failed, m.recovering = True, False
        LOG.error("Recovery failed: %s", reason[:256])

    async def complete_recovery(self, *, goals_terminated: bool, robot_stopped: bool) -> None:
        m = self.command_manager
        if not m.recovering or m.recovery_failed: raise RuntimeError("not recovering")
        if not goals_terminated or not robot_stopped: raise ValueError("goals and stopped state must be confirmed")
        for r in list(m.records.values()):
            if r.status.get("state") not in {"REACHED", "FAILED"}:
                await self._set_state(r, "FAILED", stage="RECOVERY", code="SERVER_RESTARTED",
                                      detail="Recovery confirmed after server restart")
        if m.log_unavailable: raise CommandLogError("recovery state is not durably stored")
        m.recovering = False

    async def start(self, shutdown_event: asyncio.Event | None = None) -> None:
        if self.command_manager.log_unavailable: self._ensure_log_retry()
        self._server = await asyncio.start_server(self._handle_client, self.host, self.port, limit=self.max_line_bytes + 1)
        LOG.info("TCP server listening at %s", [s.getsockname() for s in self._server.sockets or []])
        if self._arm is not None:
            self._start_arm_status()
        if shutdown_event is None:
            await self._server.serve_forever()
        else:
            await shutdown_event.wait()

    def _start_arm_status(self) -> None:
        """C의 진행 상태를 구독하고, 읽을 수 있는지 주기로 본다. 콜백은 ROS 스레드에서 오므로 이벤트 루프로 넘긴다."""
        if self.run_control is None:
            LOG.warning("arm_status_messages on but no run control: ARM_STATUS stays unavailable")
            return

        loop = asyncio.get_running_loop()

        def deliver(report: dict) -> None:
            if not loop.is_closed():
                loop.call_soon_threadsafe(self._on_arm_report, report)

        self.run_control.subscribe_arm_status(deliver)
        self._arm_task = loop.create_task(self._watch_arm_source())

    def _on_arm_report(self, report: dict) -> None:
        """C의 새 내용: 바뀌었으면 모든 연결에 알린다."""
        try:
            if self._arm.apply(report):
                self._broadcast_arm_status()
            self._schedule_arm_flush()
        except Exception:
            LOG.exception("ARM_STATUS report handling failed: %r", report)

    def _schedule_arm_flush(self) -> None:
        """간격 때문에 미룬 집기 좌표가 있으면 간격 끝에 알리도록 예약한다(같은 목표 최대 5 Hz)."""
        delay = self._arm.delay_ms()
        if delay is None or self._arm_flush is not None:
            return

        self._arm_flush = asyncio.get_running_loop().call_later(delay / 1000, self._flush_arm_status)

    def _flush_arm_status(self) -> None:
        """예약한 때: 미룬 좌표를 반영해 알린다."""
        self._arm_flush = None
        try:
            if self._arm.flush():
                self._broadcast_arm_status()
            self._schedule_arm_flush()
        except Exception:
            LOG.exception("ARM_STATUS target flush failed")

    async def _watch_arm_source(self) -> None:
        """C 실행 관리자가 사라지면 available=false를 알린다."""
        while True:
            await asyncio.sleep(ARM_STATUS_CHECK_S)
            try:
                if not self.run_control.arm_status_alive() and self._arm.lost():
                    self._broadcast_arm_status()
            except Exception:
                LOG.exception("ARM_STATUS source check failed")

    def _arm_status_line(self) -> dict[str, Any] | None:
        """지금 상태의 ARM_STATUS 한 줄. 만들 수 없으면 남기고 None(그 줄은 보내지 않음)."""
        arm = self._arm
        try:
            return build_arm_status(self._c_session_id, arm.arm_seq, arm.available, arm.goal, arm.last_result,
                                    arm.zone, self._now_ms())
        except ProtocolError:
            LOG.exception("ARM_STATUS not sent")
            return None

    def _broadcast_arm_status(self) -> None:
        """알림 대상 연결 모두(§14.4 알림과 같은 대상)에 보낸다. 스냅샷과 run_revision은 건드리지 않는다."""
        line = self._arm_status_line()
        if line is None:
            return

        for session in tuple(self._sessions.values()):
            self._queue(session, line)

    async def close(self) -> None:
        if self._arm_task is not None:
            self._arm_task.cancel()
            await asyncio.gather(self._arm_task, return_exceptions=True)
            self._arm_task = None
        if self._arm_flush is not None:
            self._arm_flush.cancel()
            self._arm_flush = None
        server, self._server = self._server, None
        if server:
            LOG.info("Shutdown: closing TCP listener")
            server.close()
        # Closing the listening socket does not close established TCP clients. Close
        # each session so reader.read() wakes up and its writer task can be joined.
        sessions = tuple(self._sessions.values())
        LOG.info("Shutdown: closing %d TCP client sessions", len(sessions))
        for session in sessions:
            if not session.writer.is_closing():
                session.writer.close()
        client_tasks = tuple(task for task in self._client_tasks if task is not asyncio.current_task())
        if client_tasks:
            done, pending = await asyncio.wait(client_tasks, timeout=2.0)
            LOG.info("Shutdown: client handlers done=%d pending=%d", len(done), len(pending))
            for task in pending:
                task.cancel()
            if pending:
                await asyncio.gather(*pending, return_exceptions=True)
        for session in sessions:
            if session.writer_task is not None and not session.writer_task.done():
                session.writer_task.cancel()
        writer_tasks = tuple(session.writer_task for session in sessions
                             if session.writer_task is not None)
        if writer_tasks:
            await asyncio.gather(*writer_tasks, return_exceptions=True)
        LOG.info("Shutdown: client writers closed")
        if server:
            await server.wait_closed()
            LOG.info("Shutdown: TCP listener closed")
        if self._log_retry_task:
            self._log_retry_task.cancel()
            try: await self._log_retry_task
            except asyncio.CancelledError: pass
            self._log_retry_task = None

    def _ensure_log_retry(self) -> None:
        if self._log_retry_task is None or self._log_retry_task.done(): self._log_retry_task = asyncio.create_task(self._retry_log())

    async def _retry_log(self) -> None:
        m = self.command_manager
        while m.log_unavailable and not m.recovery_failed:
            await asyncio.sleep(self.log_retry_ms / 1000)
            try: m.command_log.probe()
            except CommandLogError as e: LOG.warning("Log probe failed: %s", e); continue
            if not m.pending_terminal_statuses: m.log_unavailable = False

    async def _handle_client(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        current_task = asyncio.current_task()
        if current_task is not None:
            self._client_tasks.add(current_task)
        cid = next(self._connections); session = _ClientSession(cid, writer); self._sessions[cid] = session
        session.writer_task = asyncio.create_task(self._writer_loop(session))
        if self._arm is not None:   # §14.11: 연결이 생기면 지금 상태를 한 번
            line = self._arm_status_line()
            if line is not None:
                self._queue(session, line)
        buf = bytearray(); discard = False; signature: list[str | None] = [None]
        try:
            while chunk := await reader.read(4096):
                pos = 0
                while pos < len(chunk):
                    if discard:
                        end = chunk.find(b"\n", pos)
                        if end < 0: break
                        await self._bad_format(session); pos, discard = end + 1, False; continue
                    end = chunk.find(b"\n", pos)
                    if end < 0:
                        buf.extend(chunk[pos:])
                        if len(buf) > self.max_line_bytes: buf.clear(); discard = True
                        break
                    part = chunk[pos:end]
                    if len(buf) + len(part) > self.max_line_bytes:
                        buf.clear(); await self._bad_format(session)
                    else:
                        line = bytes(buf) + part; buf.clear()
                        await self._handle_line(line, session, signature)
                    pos = end + 1
        except (ConnectionError, asyncio.CancelledError): raise
        except Exception: LOG.exception("Client handler failed: %s", cid)
        finally:
            if session.writer_task:
                session.writer_task.cancel()
                try: await session.writer_task
                except asyncio.CancelledError: pass
            writer.close()
            try: await writer.wait_closed()
            except ConnectionError: pass
            self._sessions.pop(cid, None)
            if current_task is not None:
                self._client_tasks.discard(current_task)
            for key in session.command_ids:
                r = self.command_manager.records.get(key)
                if r: r.subscribers.discard(cid)

    async def _handle_line(self, line: bytes, session: _ClientSession, previous: list[str | None]) -> None:
        session.direct_response_queued = False; request: dict[str, Any] = {}
        try:
            request = parse_request(line); kind = request.get("type"); ready = self._readiness()
            version = request.get("version")
            if version == "1.2":
                if kind == "GET_STATUS":
                    # A.6.5 (#494 G-16): same request form as 1.1; only the no-ID reply is extended
                    if set(request) - {"version", "type", "command_id"}:
                        raise ProtocolError("1.2 GET_STATUS has undefined fields")
                    key = request.get("command_id")
                    if key is not None and not self._valid_uuid(key):
                        raise ProtocolError("command_id must be UUID v4")

                    if key is None:
                        response = await self._v12_ready()
                    else:
                        rec = self.command_manager.find_record(key)
                        response = (self._now(rec) if rec
                                    else build_rejection_status("UNKNOWN_COMMAND", self._readiness(), key))
                        response["version"] = "1.2"
                # The handlers queue their own reply when they start a C call; a reply they only return
                # (rejection, duplicate, NO_ACTIVE_RUN) is queued below like every other direct reply (#494).
                elif kind in {"START", "STOP", "RECOVER"}:
                    response = await self._handle_v12_run(request, session)
                elif kind == "E_STOP":
                    response = await self._handle_v12_e_stop(request, session)
                else:
                    raise ProtocolError("Unsupported TCP 1.2 request type")
            elif kind == "GET_STATUS":
                key = validate_get_status_request(request)
                if key is None: response = build_get_status_response(request, ready)
                else:
                    rec = self.command_manager.find_record(key)
                    response = await self._snapshot(session, rec) if rec else build_rejection_status("UNKNOWN_COMMAND", self._readiness(), key)
            elif kind == "MOVE":
                try: valid = validate_move_request(request)
                except ProtocolError as e: response = build_rejection_status(e.code, ready, valid_command_id_from_request(request), detail=str(e)[:256])
                else: response = await self._move(valid, session, ready)
            elif kind == "CANCEL": response = await self._cancel(validate_cancel_request(request), session, ready)
            else: raise ProtocolError("Unsupported request type")
        except ProtocolError as e:
            if request.get("version") == "1.2":
                snapshot = await self._managed_snapshot()
                request_id = request.get("request_id") if self._valid_uuid(request.get("request_id")) else None
                if request.get("type") == "E_STOP" and request_id:
                    response = {"version": "1.2", "type": "E_STOP_STATUS", "request_id": request_id,
                                "state": "REJECTED", "detail": str(e)[:256], "server_time_ms": self._now_ms()}
                elif request_id:
                    response = self._run_status(request_id, "REJECTED", e.code, str(e)[:256], snapshot)
                else:
                    # §4.7/§7.1 (#494 G-05): an unreadable request still gets a reply carrying the code
                    response = await self._v12_ready()
                    response["code"], response["detail"] = e.code, str(e)[:256]
            else:
                response = build_rejection_status(e.code, self._readiness(), valid_command_id_from_request(request), detail=str(e)[:256])
        sig = json.dumps({k:v for k,v in response.items() if k != "server_time_ms"}, sort_keys=True)
        if sig != previous[0]: LOG.info("STATUS %s", sig); previous[0] = sig
        if request.get("type") == "GET_STATUS" and not session.initial_status_logged:
            LOG.info("Initial GET_STATUS connection=%s response=%s", session.connection_id, sig)
            session.initial_status_logged = True
        if not session.direct_response_queued: self._queue(session, response)
        if response.get("state") == "ACK" and request.get("type") == "MOVE":
            r = self.command_manager.records.get(response["command_id"])
            if r and r.task is None: r.task = asyncio.create_task(self._run_move(r))

    async def _snapshot(self, session: _ClientSession, r: CommandRecord) -> dict[str, Any]:
        async with r.lock:
            if r.status.get("state") not in {"REACHED", "FAILED"}:
                r.subscribers.add(session.connection_id); session.command_ids.add(r.command_id)
            result = self._now(r); self._queue(session, result); session.direct_response_queued = True
            return result

    @staticmethod
    def _now(r: CommandRecord) -> dict[str, Any]:
        result = dict(r.status); result["server_time_ms"] = time.monotonic_ns() // 1_000_000; return result

    def _workspace_error(self, req: dict[str, Any]) -> str | None:
        if self.workspace_mm is None: return "NOT_CONFIGURED"
        axes = ("x", "y") if req["mode"] == "PLANAR" else ("x", "y", "z")
        for axis, value in zip(axes, req["position_mm"]):
            b = self.workspace_mm.get(axis)
            if not isinstance(b, (list,tuple)) or len(b)!=2 or any(type(x) not in (int,float) or not math.isfinite(x) for x in b) or b[0]>b[1]: return "NOT_CONFIGURED"
            if not b[0] <= float(value) <= b[1]: return "OUT_OF_WORKSPACE"
        return None

    async def _move(self, req: dict[str, Any], session: _ClientSession, ready: ReadinessFields) -> dict[str, Any]:
        key=req["command_id"]; m=self.command_manager; w=self._workspace_error(req)
        run_snapshot = await self._managed_snapshot() if self.run_control is not None else None
        if self._run_action_pending or (run_snapshot is not None and run_snapshot["run_state"] not in {"IDLE", "STOPPED"}):
            return build_rejection_status("BUSY", self._readiness(), key, detail="managed sort run owns robot controls")
        if w == "OUT_OF_WORKSPACE": return build_rejection_status(w, ready, key)
        if w == "NOT_CONFIGURED": return build_rejection_status("NOT_READY", self._readiness(), key, detail="workspace_mm not configured")
        if m.recovery_failed: return build_rejection_status("NOT_READY", self._readiness(), key)
        async with m.commands_lock:
            old=m.find_record(key)
            if old:
                if same_move_content(old.request, req): return await self._snapshot(session, old)
                return build_rejection_status("ID_CONFLICT", self._readiness(), key)
            current=self._readiness()
            if m.active_command_id is not None: return build_rejection_status("BUSY", current, key)
            if not current["robot_ready"]: return build_rejection_status("NOT_READY", current, key)
            if self.move_executor is None: return build_rejection_status("NOT_READY", {"robot_ready":False,"not_ready_reasons":["ROS_DISCONNECTED"],"active_command_id":None}, key)
            if m.recovering: return build_rejection_status("NOT_READY", current, key)
            ack=build_command_status(key,"ACK",{"robot_ready":False,"not_ready_reasons":["COMMAND_ACTIVE"],"active_command_id":key})
            try: r=m.register(req,ack)
            except CommandLogError as e:
                self._ensure_log_retry(); return build_rejection_status("NOT_READY",self._readiness(),key,detail=f"LOG_UNAVAILABLE: {e}"[:256])
            async with r.lock:
                r.subscribers.add(session.connection_id); session.command_ids.add(key)
                self._queue(session,ack); session.direct_response_queued=True
            return ack

    async def _cancel(self, key: str, session: _ClientSession, ready: ReadinessFields) -> dict[str, Any]:
        r=self.command_manager.find_record(key)
        if r is None: return build_rejection_status("UNKNOWN_COMMAND",ready,key)
        if self.command_manager.recovering: return await self._snapshot(session,r)
        async with r.dispatch_lock:
            async with r.lock:
                pending=key in self.command_manager.pending_terminal_statuses
                if r.status.get("state") not in {"REACHED","FAILED"}:
                    r.subscribers.add(session.connection_id); session.command_ids.add(key)
                    if not pending: r.cancel_event.set()
                response=self._now(r); self._queue(session,response); session.direct_response_queued=True; return response

    async def _run_move(self, r: CommandRecord) -> None:
        try:
            await self._set_state(r,"PLANNING")
            if r.cancel_event.is_set(): await self._set_state(r,"FAILED",stage="PLANNING",code="CANCELLED"); return
            async def report(state: str, *, stage=None, code=None, detail=None, reach_error=None, goal_id=None, dispatch=None):
                if state != "MOVING":
                    if dispatch is not None or goal_id is not None: raise ValueError("goal_id/dispatch only valid for MOVING")
                    return await self._set_state(r,state,stage=stage,code=code,detail=detail,reach_error=reach_error)
                if not goal_id or dispatch is None: raise ValueError("MOVING requires goal_id and dispatch")
                async with r.dispatch_lock:
                    if r.cancel_event.is_set():
                        await self._set_state(r,"FAILED",stage="PLANNING",code="CANCELLED"); raise _CancelledBeforeDispatch()
                    await self._set_state(r,"MOVING",goal_id=goal_id,stage=stage,detail=detail)
                    return await dispatch()
            await self.move_executor(copy.deepcopy(r.request),report,r.cancel_event)
            if r.status.get("state") not in {"REACHED","FAILED"}:
                moving=r.status.get("state")=="MOVING"
                if not moving and r.cancel_event.is_set(): await report("FAILED",stage="PLANNING",code="CANCELLED")
                else: await report("FAILED",stage="EXECUTION" if moving else "PLANNING",code="EXEC_FAILED" if moving else "PLAN_FAILED",detail="executor returned without terminal state")
        except _CancelledBeforeDispatch: return
        except asyncio.CancelledError: raise
        except CommandLogError as e:
            if r.status.get("state") not in {"REACHED","FAILED"}:
                moving=r.status.get("state")=="MOVING"
                await self._set_state(r,"FAILED",stage="EXECUTION" if moving else "PLANNING",code="LOG_WRITE_FAILED",detail=str(e)[:256])
        except Exception as e:
            LOG.exception("MOVE executor failed: %s",r.command_id)
            if r.status.get("state") not in {"REACHED","FAILED"}:
                moving=r.status.get("state")=="MOVING"
                await self._set_state(r,"FAILED",stage="EXECUTION" if moving else "PLANNING",code="EXEC_FAILED" if moving else "PLAN_FAILED",detail=str(e)[:256])

    async def _set_state(self,r: CommandRecord,state: str,*,stage=None,code=None,detail=None,reach_error=None,goal_id=None):
        if state in {"MOVING","PLANNING"}: ready={"robot_ready":False,"not_ready_reasons":["COMMAND_ACTIVE"],"active_command_id":r.command_id}
        else: ready=self._readiness(include_active=False)
        await self.command_manager.transition(r,state,ready,stage=stage,code=code,detail=detail,reach_error=reach_error,goal_id=goal_id,retry_ms=self.log_retry_ms)

    async def _notify_subscribers(self,r: CommandRecord,status: dict[str,Any]):
        terminal=status.get("state") in {"REACHED","FAILED"}
        for cid in tuple(r.subscribers):
            s=self._sessions.get(cid)
            if s is None: r.subscribers.discard(cid); continue
            self._queue(s,status)
            if terminal: r.subscribers.discard(cid); s.command_ids.discard(r.command_id)

    async def _bad_format(self,s:_ClientSession): self._queue(s,build_bad_format_status(self._readiness()))

    def _queue(self,s:_ClientSession,response:dict[str,Any]):
        out=dict(response); key=out.get("command_id"); state=out.get("state")
        if isinstance(key,str) and isinstance(state,str):
            rank={"ACK":0,"PLANNING":1,"MOVING":2,"REACHED":3,"FAILED":3}; old=s.last_command_status.get(key); oldstate=old.get("state") if old else None
            if oldstate in rank and (rank[oldstate]>rank.get(state,-1) or (rank[oldstate]==3 and state!=oldstate)):
                out=dict(old); out["server_time_ms"]=time.monotonic_ns()//1_000_000
            s.last_command_status[key]=dict(out)
            if len(s.last_command_status)>self.record_retention:
                for old_id, old_status in tuple(s.last_command_status.items()):
                    if old_status.get("state") in {"REACHED","FAILED"} and old_id!=key:
                        s.last_command_status.pop(old_id,None)
                        if len(s.last_command_status)<=self.record_retention: break
        s.outgoing.put_nowait(out)

    async def _writer_loop(self,s:_ClientSession):
        try:
            while True:
                item=await s.outgoing.get()
                try: s.writer.write(encode_response(item)); await s.writer.drain()
                finally: s.outgoing.task_done()
        except asyncio.CancelledError: raise
        except (ConnectionError,OSError): LOG.info("TCP writer disconnected: %s",s.connection_id)
        finally:
            if not s.writer.is_closing(): s.writer.close()


def load_tcp_settings(config_path: str | Path = DEFAULT_CONFIG_PATH) -> dict[str,Any]:
    path=Path(config_path).expanduser().resolve()
    try: root=json.loads(path.read_text(encoding="utf-8")); tcp=root["tcp"]
    except (OSError,UnicodeDecodeError,json.JSONDecodeError,KeyError,TypeError) as e: raise ValueError(f"cannot read TCP config {path}: {e}") from e
    if not isinstance(tcp,dict): raise ValueError("tcp settings must be an object")
    host=tcp.get("host",HOST); port=tcp.get("port",PORT); maximum=tcp.get("max_line_bytes",MAX_LINE_BYTES)
    retention=tcp.get("record_retention",RECORD_RETENTION); retry=tcp.get("log_retry_ms",LOG_RETRY_MS)
    if not isinstance(host,str) or not host or type(port) is not int or not 1<=port<=65535: raise ValueError("invalid TCP host/port")
    if any(type(x) is not int or x<1 for x in (maximum,retention,retry)): raise ValueError("TCP integer settings must be positive")
    if tcp.get("command_log_retention","project_lifetime")!="project_lifetime": raise ValueError("command log must be retained for project lifetime")
    lp=Path(tcp.get("command_log_path","logs/command_log.jsonl")).expanduser(); lp=lp if lp.is_absolute() else PROJECT_ROOT/lp
    new_codes=tcp.get("new_reason_codes",False)   # #494: spec #496 codes the GUI must accept first; default off
    if type(new_codes) is not bool: raise ValueError("new_reason_codes must be true or false")
    two_stage=tcp.get("two_stage_results",False)  # #494 G-07: spec §14.4 two-stage replies; default off
    if type(two_stage) is not bool: raise ValueError("two_stage_results must be true or false")
    arm_status=tcp.get("arm_status_messages",False)   # 명세 §14.11 ARM_STATUS; 기본 끔
    if type(arm_status) is not bool: raise ValueError("arm_status_messages must be true or false")
    workspace=tcp.get("workspace_mm")
    if workspace is not None:
        if not isinstance(workspace,dict): raise ValueError("workspace_mm must be an object")
        for axis in ("x","y","z"):
            b=workspace.get(axis)
            if not isinstance(b,list) or len(b)!=2 or any(type(v) not in (int,float) or not math.isfinite(v) for v in b) or b[0]>b[1]: raise ValueError(f"invalid workspace_mm.{axis}")
    return {"host":host,"port":port,"max_line_bytes":maximum,"record_retention":retention,"log_retry_ms":retry,"command_log_path":lp.resolve(),"workspace_mm":workspace,"new_reason_codes":new_codes,"two_stage_results":two_stage,"arm_status_messages":arm_status}

async def serve(host=None,port=None,*,config_path=DEFAULT_CONFIG_PATH,readiness_provider=get_readiness_fields,workspace_mm=None,move_executor=None,execution_manager=None,run_control=None,shutdown_event=None):
    cfg=load_tcp_settings(config_path)
    if host is not None: cfg["host"]=host
    if port is not None: cfg["port"]=port
    if workspace_mm is not None: cfg["workspace_mm"]=workspace_mm
    if execution_manager is not None:
        readiness_provider=execution_manager.readiness_provider
        move_executor=execution_manager.execute_move
    server=TcpServer(**cfg,readiness_provider=readiness_provider,move_executor=move_executor,run_control=run_control)
    try: await server.start(shutdown_event=shutdown_event)
    finally:
        try:
            await server.close()
        finally:
            if execution_manager is not None:
                await execution_manager.close()

async def _serve_until_signal(config_path: str | Path, execution_manager: ExecutionManager, run_control=None) -> None:
    """Use one idempotent signal path so launch Ctrl-C always reaches async cleanup."""
    loop = asyncio.get_running_loop()
    stopping = asyncio.Event()
    handled_signals = (signal.SIGINT, signal.SIGTERM)
    for sig in handled_signals:
        loop.add_signal_handler(sig, stopping.set)
    server_task = asyncio.create_task(serve(config_path=config_path, execution_manager=execution_manager,
                                            run_control=run_control, shutdown_event=stopping))
    stop_task = asyncio.create_task(stopping.wait())
    try:
        done, _ = await asyncio.wait((server_task, stop_task), return_when=asyncio.FIRST_COMPLETED)
        if stop_task in done:
            LOG.info("Server shutdown requested")
        await server_task
    finally:
        stop_task.cancel()
        await asyncio.gather(stop_task, return_exceptions=True)
        for sig in handled_signals:
            loop.remove_signal_handler(sig)


def main():
    parser=argparse.ArgumentParser(description="EyetoArm TCP 1.1/1.2 server"); parser.add_argument("--config",default=str(DEFAULT_CONFIG_PATH))
    # 두 초기화 옵션은 서버를 띄우지 않고 끝나는 별도 명령이다(명세서 §7.8 명시적 초기화). 함께 줄 수 없다.
    init_group=parser.add_mutually_exclusive_group()
    init_group.add_argument("--initialize-command-log",action="store_true",
                            help="빈 명령 로그를 만들고 끝냄. 파일이 이미 있으면 오류")
    init_group.add_argument("--initialize-command-log-if-missing",action="store_true",
                            help="명령 로그가 없을 때만 빈 로그를 만들고 끝냄. 이미 있으면(손상 포함) 건드리지 않음")
    args=parser.parse_args()
    logging.basicConfig(level=logging.INFO,format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    try:
        cfg=load_tcp_settings(args.config)
        if args.initialize_command_log: CommandLog.initialize(cfg["command_log_path"]); return
        if args.initialize_command_log_if_missing:
            if CommandLog.initialize_if_missing(cfg["command_log_path"]):
                LOG.warning("Command log initialized (explicit launch option, empty log): %s", cfg["command_log_path"])
            else:
                LOG.info("Command log already exists, left untouched: %s", cfg["command_log_path"])
            return
        DEFAULT_SERVER_LOG_PATH.parent.mkdir(parents=True, exist_ok=True)
        file_handler = logging.FileHandler(DEFAULT_SERVER_LOG_PATH, encoding="utf-8")
        file_handler.setLevel(logging.INFO)
        file_handler.setFormatter(logging.Formatter("%(asctime)s %(levelname)s %(name)s: %(message)s"))
        LOG.addHandler(file_handler)
        backend=UnconfiguredRobotBackend()
        manager=ExecutionManager(backend)
        from .run_control_client import RunControlClient
        run_control = RunControlClient()
        try:
            asyncio.run(_serve_until_signal(args.config, manager, run_control))
        finally:
            run_control.close()
    except KeyboardInterrupt: LOG.info("Server shutdown requested")
    except (ValueError,CommandLogError) as e: LOG.error("TCP configuration failed: %s",e); raise SystemExit(2) from e

if __name__=="__main__": main()
