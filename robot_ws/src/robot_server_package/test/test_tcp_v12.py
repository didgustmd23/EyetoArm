"""TCP 1.2 후보 경로(명세 부록 A.6·A.6.16) 서버 시험: 가짜 C 실행 관리 서비스로, ROS·Gazebo 없이 #494 수정 동작을 본다."""
import asyncio
import json
import threading
import uuid
from types import SimpleNamespace

import pytest

from robot_server_package.tcp_server import NEW_RUN_REPLY_CODES, RUN_REPLY_CODES, TcpServer, run_reply_code


class FakeRunControl:
    """C sort_goal_receiver의 start/stop/e_stop/recover(Trigger)·get_run 대역. 호출은 to_thread에서 온다."""

    def __init__(self):
        self.lock = threading.Lock()
        self.calls = []
        self.replies = {}            # action -> (success, message)
        self.gate = {}               # action -> threading.Event: 설정되면 그 호출이 풀릴 때까지 기다림
        self.job_id = ""
        self.active = False
        self.epoch = 1
        self.purge_required = False
        self.recovery_required = False   # #776: C 오류 잠금(HOME 확인 실패 등) 대역
        self.timeouts = set()        # 이 action 호출은 TimeoutError(C 무응답 대역)

    def available(self, action):
        return True

    def call(self, action, timeout_s=8.0):
        with self.lock:
            self.calls.append(action)
            gate = self.gate.get(action)
        if gate is not None:
            gate.wait(5)

        if action in self.timeouts:
            raise TimeoutError(f"{action} service timed out")

        if action == "GET_RUN":
            with self.lock:
                return SimpleNamespace(sort_job_id=self.job_id, run_epoch=self.epoch,
                                       active=self.active and not self.recovery_required,
                                       purge_required=self.purge_required,
                                       recovery_required=self.recovery_required)

        success, message = self.replies.get(action, (True, {"START": "RUN_STARTED", "STOP": "STOPPED",
                                                            "E_STOP": "E_STOPPED_IN_PLACE",
                                                            "RECOVER": "OBJECT_RELEASED_HOME_REACHED_DATA_DISCARDED"}[action]))
        with self.lock:
            if action == "START" and success:
                self.job_id = self.job_id or str(uuid.uuid4())
                self.active = True
            elif action in {"STOP", "E_STOP"} and success:
                self.active = False
                if action == "STOP":
                    self.recovery_required = False   # C ~/stop_run은 HOME에 가면 오류 잠금을 푼다
            elif action == "RECOVER" and success:
                self.active, self.job_id = False, ""
        return SimpleNamespace(success=success, message=message)

    def count(self, action):
        with self.lock:
            return self.calls.count(action)


def ready():
    """준비 상태 대역: 늘 준비됨."""
    return {"robot_ready": True, "not_ready_reasons": [], "active_command_id": None}


class Client:
    """한 연결: 줄 보내기와 다음 응답 받기."""

    def __init__(self, reader, writer):
        self.reader, self.writer = reader, writer

    async def send(self, message):
        line = message if isinstance(message, bytes) else json.dumps(message, separators=(",", ":")).encode()
        self.writer.write(line + b"\n")
        await self.writer.drain()

    async def recv(self, timeout=3.0):
        return json.loads(await asyncio.wait_for(self.reader.readline(), timeout))

    async def recv_until(self, predicate, timeout=3.0):
        """조건에 맞는 응답이 올 때까지 받고, 그 사이 받은 것과 함께 돌려준다."""
        seen = []
        while True:
            message = await self.recv(timeout)
            seen.append(message)
            if predicate(message):
                return message, seen

    async def quiet(self, wait=0.3):
        """wait초 동안 더 온 응답 목록."""
        got = []
        try:
            while True:
                got.append(await self.recv(wait))
        except asyncio.TimeoutError:
            return got


async def execute(request, report, cancel):
    """MOVE 실행기 대역(1.1 준비에 ROS_DISCONNECTED가 붙지 않게만 둔다)."""
    await report("FAILED", stage="PLANNING", code="PLAN_FAILED")


async def with_server(body, tmp_path, run=None, new_codes=False, two_stage=False):
    """가짜 C로 서버를 띄우고 body(server, run, connect)를 실행한 뒤 닫는다. new_codes·two_stage = 두 설정."""
    run = run or FakeRunControl()
    (tmp_path / "command_log.jsonl").touch()      # 초기화된 빈 명령 로그(없으면 RECOVERY_FAILED)
    server = TcpServer(readiness_provider=ready, command_log_path=tmp_path / "command_log.jsonl",
                       workspace_mm={"x": (-1000, 1000), "y": (-1000, 1000)}, run_control=run,
                       move_executor=execute, new_reason_codes=new_codes, two_stage_results=two_stage)
    listener = await asyncio.start_server(server._handle_client, "127.0.0.1", 0)
    port = listener.sockets[0].getsockname()[1]
    clients = []

    async def connect():
        client = Client(*await asyncio.open_connection("127.0.0.1", port))
        clients.append(client)
        return client

    try:
        await body(server, run, connect)
    finally:
        for client in clients:
            client.writer.close()
        listener.close()
        await listener.wait_closed()
        await server.close()


async def snapshot_of(client):
    """1.2 무ID 준비 조회로 유효 스냅샷이 생길 때까지 받는다(스냅샷은 백그라운드 get_run으로 채워짐)."""
    for _ in range(40):
        await client.send({"version": "1.2", "type": "GET_STATUS"})
        status = await client.recv()
        if status["run"] is not None:
            return status["run"]
        await asyncio.sleep(0.05)
    raise AssertionError("snapshot never arrived")


def start_request(snapshot, request_id=None):
    """마지막 스냅샷 세션·순번으로 만든 START."""
    return {"version": "1.2", "type": "START", "request_id": request_id or str(uuid.uuid4()),
            "expected_session": snapshot["c_session_id"], "expected_revision": snapshot["run_revision"]}


def stop_request(request_id=None):
    """STOP 요청 한 줄."""
    return {"version": "1.2", "type": "STOP", "request_id": request_id or str(uuid.uuid4())}


# ── 코드 대응표(G-09) ───────────────────────────────────────────────────────────

@pytest.mark.parametrize("action, success, message, expected", [
    ("START", True, "RUN_STARTED", ("ACCEPTED", "RUN_STARTED")),
    ("START", True, "RUN_RESUMED", ("ACCEPTED", "RUN_STARTED")),
    ("START", True, "ALREADY_RUNNING", ("ACCEPTED", "ALREADY_RUNNING")),
    ("START", False, "BUSY", ("REJECTED", "BUSY")),
    ("START", False, "RECOVERY_REQUIRED", ("REJECTED", "RECOVERY_REQUIRED")),
    ("START", False, "HOLDING_OBJECT_USE_RECOVER", ("REJECTED", "HOLDING_OBJECT")),
    ("START", False, "A_B_DISCARD_REQUIRED", ("REJECTED", "NOT_APPLIED")),           # 설정 끔(기본)
    ("RECOVER", False, "E_STOP_REQUIRED", ("REJECTED", "RECOVER_NOT_APPLICABLE")),
    ("RECOVER", False, "EXECUTION_NOT_CONFIGURED", ("REJECTED", "RUN_SERVICE_UNAVAILABLE")),
    ("RECOVER", False, "RECOVERY_FAILED: RuntimeError: x", ("REJECTED", "NOT_APPLIED")),
    ("RECOVER", True, "OBJECT_RELEASED_HOME_REACHED_DATA_DISCARDED", ("ACCEPTED", "RECOVER_STARTED")),
    ("START", False, "RUN_STARTED", ("REJECTED", "NOT_APPLIED")),
    ("START", True, "SOMETHING_NEW", ("ACCEPTED", "RUN_STARTED")),
])
def test_run_reply_code_table(action, success, message, expected):
    """C 이유 문자열 → A.6.6 코드 대응: 표에 있으면 그 코드, 없거나 성공 여부가 어긋나면 기본(NOT_APPLIED 등)."""
    assert run_reply_code(action, success, message) == expected


def test_new_codes_only_with_switch():
    """명세 #496의 새 코드 A_B_DISCARD_REQUIRED는 설정을 켰을 때만, 끄면 NOT_APPLIED(G-09·G-18)."""
    assert run_reply_code("START", False, "A_B_DISCARD_REQUIRED", True) == ("REJECTED", "A_B_DISCARD_REQUIRED")
    assert run_reply_code("START", False, "A_B_DISCARD_REQUIRED", False) == ("REJECTED", "NOT_APPLIED")
    assert run_reply_code("START", False, "HOLDING_OBJECT_USE_RECOVER", True) == ("REJECTED", "HOLDING_OBJECT")
    assert "A_B_DISCARD_REQUIRED" not in RUN_REPLY_CODES["START"] and NEW_RUN_REPLY_CODES["START"]


def test_reply_codes_are_ones_the_gui_accepts():
    """설정과 무관한 대응표의 모든 코드가 A.6.6 표의 이름이다(지금 GUI 허용 목록 안)."""
    spec = {"ACCEPTED": {"RUN_STARTED", "ALREADY_RUNNING", "STOP_REQUESTED", "STOP_ALREADY_REQUESTED",
                         "NO_ACTIVE_RUN", "RECOVER_STARTED", "ALREADY_RECOVERING"},
            "REJECTED": {"STALE_REVISION", "BUSY", "NOT_APPLIED", "HOLDING_OBJECT", "HOLD_UNKNOWN",
                         "RECOVERY_REQUIRED", "RECOVER_NOT_APPLICABLE", "ID_CONFLICT", "RUN_SERVICE_UNAVAILABLE"}}
    for rows in RUN_REPLY_CODES.values():
        for outcome, code in rows.values():
            assert code in spec[outcome]


# ── 요청 흐름 ────────────────────────────────────────────────────────────────────

def test_start_two_stage_on_receipt_then_notice_to_all(tmp_path):
    """two_stage_results 켬: START는 보낸 연결에 접수(PENDING, request_id 있음) 한 번, 최종 상태는 모든 연결에
    request_id=null 알림. 같은 ID 재전송은 처음 접수 그대로(명세 §14.4, #494 G-06·G-07)."""
    async def body(server, run, connect):
        a, b = await connect(), await connect()
        snapshot = await snapshot_of(a)
        await snapshot_of(b)
        request = start_request(snapshot)
        await a.send(request)

        first = await a.recv()
        assert (first["type"], first["request_id"], first["outcome"]) == ("RUN_STATUS", request["request_id"], "PENDING")
        later = await a.quiet(0.6)
        assert all(m.get("request_id") is None for m in later)
        assert later[-1]["snapshot"]["run_state"] == "RUNNING"

        others = await b.quiet()
        assert others and all(m["request_id"] is None and m["outcome"] is None for m in others)

        await a.send(request)
        again = await a.recv()
        assert (again["request_id"], again["outcome"]) == (request["request_id"], "PENDING")
        assert run.count("START") == 1

    asyncio.run(with_server(body, tmp_path, two_stage=True))


def test_start_two_stage_off_final_result_to_sender(tmp_path):
    """two_stage_results 끔(기본): 보낸 연결은 PENDING 뒤 같은 request_id로 ACCEPTED/RUN_STARTED를 받고(지금 GUI가
    기다리는 응답), 다른 연결은 null 알림만. 재전송은 최종 결과를 돌려준다(G-06의 「값 불변」은 끔에서 적용 안 함)."""
    async def body(server, run, connect):
        a, b = await connect(), await connect()
        snapshot = await snapshot_of(a)
        await snapshot_of(b)
        request = start_request(snapshot)
        await a.send(request)

        assert (await a.recv())["outcome"] == "PENDING"
        final, _ = await a.recv_until(lambda m: m.get("request_id") == request["request_id"])
        assert (final["outcome"], final["code"], final["snapshot"]["run_state"]) == ("ACCEPTED", "RUN_STARTED", "RUNNING")
        others = await b.quiet()
        assert others and all(m["request_id"] is None for m in others)

        await a.send(request)
        again = await a.recv()
        assert (again["outcome"], again["code"]) == ("ACCEPTED", "RUN_STARTED")
        assert run.count("START") == 1

    asyncio.run(with_server(body, tmp_path))


@pytest.mark.parametrize("two_stage", [True, False])
def test_start_rejected_by_c(tmp_path, two_stage):
    """C가 START를 거부(HOLDING_OBJECT_USE_RECOVER): 켬이면 같은 request_id로 다른 결과 없이 알림 IDLE만(G-07),
    끔이면 보낸 연결에 REJECTED/HOLDING_OBJECT와 C 원문(G-09)."""
    run = FakeRunControl()
    run.replies["START"] = (False, "HOLDING_OBJECT_USE_RECOVER")

    async def body(server, run, connect):
        a = await connect()
        request = start_request(await snapshot_of(a))
        await a.send(request)
        assert (await a.recv())["outcome"] == "PENDING"
        later = await a.quiet(0.6)
        assert later[-1]["snapshot"]["run_state"] == "IDLE"
        mine = [m for m in later if m.get("request_id") == request["request_id"]]
        if two_stage:
            assert not mine
        else:
            assert [(m["outcome"], m["code"], m["detail"]) for m in mine] == [
                ("REJECTED", "HOLDING_OBJECT", "HOLDING_OBJECT_USE_RECOVER")]

    asyncio.run(with_server(body, tmp_path, run, two_stage=two_stage))


@pytest.mark.parametrize("new_codes, code", [(False, "NOT_APPLIED"), (True, "A_B_DISCARD_REQUIRED")])
def test_purge_required_start_code_follows_switch(tmp_path, new_codes, code):
    """A·B 데이터 미폐기 중 START: 끔이면 NOT_APPLIED+detail, 켬이면 A_B_DISCARD_REQUIRED(G-09·G-18 설정)."""
    run = FakeRunControl()
    run.purge_required = True

    async def body(server, run, connect):
        a = await connect()
        snapshot = await snapshot_of(a)
        await a.send(start_request(snapshot))
        reply = await a.recv()
        assert (reply["outcome"], reply["code"], reply["detail"]) == ("REJECTED", code, "A_B_DISCARD_REQUIRED")
        assert run.count("START") == 0

    asyncio.run(with_server(body, tmp_path, run, new_codes))


def test_stop_result_is_sent_once_and_never_changes(tmp_path):
    """STOP: 받자마자 ACCEPTED/STOP_REQUESTED 한 번. C가 실패해도 그 request_id로 다른 결과를 다시 보내지 않고
    상태는 알림 스냅샷(RECOVERY_REQUIRED)으로 알린다. 같은 ID 재전송도 처음 결과를 돌려준다(G-06, A.6.6·A.6.8)."""
    run = FakeRunControl()
    run.replies["STOP"] = (False, "STOP_UNCONFIRMED")

    async def body(server, run, connect):
        a = await connect()
        await started(a)
        await snapshot_of(a)

        request = stop_request()
        await a.send(request)
        first = await a.recv()
        assert (first["request_id"], first["outcome"], first["code"]) == (request["request_id"], "ACCEPTED", "STOP_REQUESTED")

        later = await a.quiet(0.5)
        assert all(m.get("request_id") != request["request_id"] for m in later)
        notices = [m for m in later if m["type"] == "RUN_STATUS" and m["request_id"] is None]
        assert notices and notices[-1]["snapshot"]["run_state"] == "RECOVERY_REQUIRED"

        await a.send(request)
        again = await a.recv()
        assert (again["outcome"], again["code"]) == ("ACCEPTED", "STOP_REQUESTED")
        assert run.count("STOP") == 1

    asyncio.run(with_server(body, tmp_path, run))


def test_stop_without_active_run_is_no_active_run(tmp_path):
    """IDLE에서 STOP: ACCEPTED/NO_ACTIVE_RUN, C stop_run을 부르지 않는다(G-08)."""
    async def body(server, run, connect):
        a = await connect()
        snapshot = await snapshot_of(a)
        assert snapshot["run_state"] == "IDLE"
        await a.send(stop_request())
        reply = await a.recv()
        assert (reply["outcome"], reply["code"]) == ("ACCEPTED", "NO_ACTIVE_RUN")
        assert run.count("STOP") == 0

    asyncio.run(with_server(body, tmp_path))


def test_duplicate_request_id_with_other_content_is_id_conflict(tmp_path):
    """같은 request_id로 다른 내용(START → STOP)을 보내면 REJECTED/ID_CONFLICT, C 재호출 없음(A.6.10)."""
    async def body(server, run, connect):
        a = await connect()
        request = start_request(await snapshot_of(a))
        await a.send(request)
        await a.recv_until(lambda m: m.get("snapshot") and m["snapshot"]["run_state"] == "RUNNING")
        await a.send(stop_request(request["request_id"]))
        reply = await a.recv()
        assert (reply["outcome"], reply["code"]) == ("REJECTED", "ID_CONFLICT")
        assert run.count("STOP") == 0 and run.count("START") == 1

    asyncio.run(with_server(body, tmp_path))


def test_stale_revision_rejected_without_calling_c(tmp_path):
    """옛 순번의 START는 STALE_REVISION, C를 부르지 않는다(A.6.3)."""
    async def body(server, run, connect):
        a = await connect()
        request = start_request(await snapshot_of(a))
        request["expected_revision"] += 7
        await a.send(request)
        reply = await a.recv()
        assert (reply["outcome"], reply["code"]) == ("REJECTED", "STALE_REVISION")
        assert run.count("START") == 0

    asyncio.run(with_server(body, tmp_path))


def test_e_stop_requested_then_confirmed(tmp_path):
    """E_STOP: 보낸 연결에 REQUESTED 뒤 CONFIRMED, 다른 연결엔 E_STOP_STATUS 없이 알림만(A.6.16)."""
    async def body(server, run, connect):
        a, b = await connect(), await connect()
        await snapshot_of(a)
        await snapshot_of(b)
        request_id = str(uuid.uuid4())
        await a.send({"version": "1.2", "type": "E_STOP", "request_id": request_id})
        first = await a.recv()
        assert (first["type"], first["state"]) == ("E_STOP_STATUS", "REQUESTED")
        final, _ = await a.recv_until(lambda m: m["type"] == "E_STOP_STATUS" and m["state"] != "REQUESTED")
        assert (final["request_id"], final["state"]) == (request_id, "CONFIRMED")
        assert all(m["type"] != "E_STOP_STATUS" for m in await b.quiet())

    asyncio.run(with_server(body, tmp_path))


# ── 형식 오류(G-05)·GET_STATUS(G-16) ─────────────────────────────────────────────

@pytest.mark.parametrize("line, code", [
    ({"version": "1.2", "type": "START", "request_id": "not-a-uuid"}, "BAD_FORMAT"),
    ({"version": "1.2", "type": "STOP"}, "BAD_FORMAT"),
    ({"version": "1.2", "type": "JUMP", "request_id": "x"}, "BAD_FORMAT"),
])
def test_unreadable_request_id_reply_carries_code(tmp_path, line, code):
    """request_id를 읽을 수 없는 1.2 형식 오류도 code가 있는 STATUS로 답한다(§4.7·§7.1, G-05)."""
    async def body(server, run, connect):
        a = await connect()
        await a.send(line)
        reply = await a.recv()
        assert (reply["version"], reply["type"], reply["code"]) == ("1.2", "STATUS", code)
        assert "request_id" not in reply and "state" not in reply

    asyncio.run(with_server(body, tmp_path))


def test_readable_request_id_format_error_is_rejected_run_status(tmp_path):
    """request_id는 읽히지만 다른 필드가 틀리면 RUN_STATUS REJECTED/BAD_FORMAT, C 호출 없음."""
    async def body(server, run, connect):
        a = await connect()
        request_id = str(uuid.uuid4())
        await a.send({"version": "1.2", "type": "STOP", "request_id": request_id, "expected_revision": 1})
        reply = await a.recv()
        assert (reply["type"], reply["request_id"], reply["outcome"], reply["code"]) == (
            "RUN_STATUS", request_id, "REJECTED", "BAD_FORMAT")
        assert run.count("STOP") == 0

    asyncio.run(with_server(body, tmp_path))


def test_expected_revision_out_of_range_is_bad_value(tmp_path):
    """expected_revision 2^53은 BAD_VALUE(A.6.5 정수 규칙)."""
    async def body(server, run, connect):
        a = await connect()
        request = start_request(await snapshot_of(a))
        request["expected_revision"] = 9007199254740992
        await a.send(request)
        reply = await a.recv()
        assert (reply["outcome"], reply["code"]) == ("REJECTED", "BAD_VALUE")

    asyncio.run(with_server(body, tmp_path))


def test_v12_get_status_accepts_command_id(tmp_path):
    """1.2 GET_STATUS에 command_id: 기록 없으면 UNKNOWN_COMMAND 거부(버전 1.2), 형식 오류 아님(A.6.5, G-16)."""
    async def body(server, run, connect):
        a = await connect()
        command_id = str(uuid.uuid4())
        await a.send({"version": "1.2", "type": "GET_STATUS", "command_id": command_id})
        reply = await a.recv()
        assert (reply["version"], reply["command_id"], reply["code"]) == ("1.2", command_id, "UNKNOWN_COMMAND")

    asyncio.run(with_server(body, tmp_path))


def test_v12_get_status_without_id_is_extended_ready(tmp_path):
    """1.2 무ID GET_STATUS는 slot_owner·run이 있는 준비 STATUS(A.6.6)."""
    async def body(server, run, connect):
        a = await connect()
        snapshot = await snapshot_of(a)
        assert snapshot["run_state"] == "IDLE" and snapshot["allowed"] == ["START"]

    asyncio.run(with_server(body, tmp_path))


# ── 비상 정지 뒤(G-03)·준비 사유(G-18) ──────────────────────────────────────────

async def e_stop(client):
    """E_STOP을 보내고 최종 E_STOP_STATUS까지 받는다."""
    await client.send({"version": "1.2", "type": "E_STOP", "request_id": str(uuid.uuid4())})
    await client.recv_until(lambda m: m["type"] == "E_STOP_STATUS" and m["state"] != "REQUESTED")


async def started(client):
    """START를 보내 RUNNING 스냅샷이 보일 때까지 기다린다."""
    await client.send(start_request(await snapshot_of(client)))
    await client.recv_until(lambda m: m.get("snapshot") and m["snapshot"]["run_state"] == "RUNNING")
    await asyncio.sleep(0.6)


def test_after_e_stop_recover_comes_first(tmp_path):
    """E-STOP 뒤 RECOVERY_REQUIRED·HOLD_UNKNOWN에서 allowed는 STOP·RECOVER뿐이고 START는 RECOVERY_REQUIRED로
    거부된다. RECOVER 뒤에야 START가 다시 허용된다(A 결정 #494 G-03)."""
    async def body(server, run, connect):
        a = await connect()
        await started(a)
        await e_stop(a)
        snapshot = await snapshot_of(a)
        assert (snapshot["run_state"], snapshot["hold_state"], snapshot["allowed"]) == (
            "RECOVERY_REQUIRED", "HOLD_UNKNOWN", ["STOP", "RECOVER"])

        await a.send(start_request(snapshot))
        reply = await a.recv()
        assert (reply["outcome"], reply["code"]) == ("REJECTED", "RECOVERY_REQUIRED")
        assert run.count("START") == 1

        await a.send({"version": "1.2", "type": "RECOVER", "request_id": str(uuid.uuid4()),
                      "expected_session": snapshot["c_session_id"], "expected_revision": snapshot["run_revision"],
                      "user_confirmed": True})
        await a.recv_until(lambda m: m.get("snapshot") and m["snapshot"]["run_state"] == "IDLE")
        assert (await snapshot_of(a))["allowed"] == ["START"]

    asyncio.run(with_server(body, tmp_path))


async def ready_11(client):
    """1.1 무ID 준비 조회 응답."""
    await client.send({"version": "1.1", "type": "GET_STATUS"})
    return await client.recv()


@pytest.mark.parametrize("new_codes", [False, True])
def test_v11_readiness_during_sort_run(tmp_path, new_codes):
    """분류 실행 중 1.1 준비 응답: 설정 끔이면 지금 동작(준비됨), 켬이면 robot_ready=false·SORT_RUN_ACTIVE이고
    active_command_id는 null(COMMAND_ACTIVE 없음, §4.6). 1.1 MOVE 거부도 같은 사유를 싣는다(G-18)."""
    async def body(server, run, connect):
        a = await connect()
        assert (await ready_11(a))["robot_ready"] is True
        await started(a)

        status = await ready_11(a)
        if new_codes:
            assert (status["robot_ready"], status["not_ready_reasons"], status["active_command_id"]) == (
                False, ["SORT_RUN_ACTIVE"], None)
        else:
            assert (status["robot_ready"], status["not_ready_reasons"]) == (True, [])

        move = {"version": "1.1", "type": "MOVE", "command_id": str(uuid.uuid4()), "mode": "PLANAR", "frame": "work",
                "source_id": "t", "image_seq": 1, "timestamp_ms": 1, "timestamp_base": "PC_RECEIVE",
                "calibration_id": "t", "valid": True, "position_mm": [1.0, 2.0], "theta_deg": 3.0}
        await a.send(move)
        reply = await a.recv()
        assert reply["code"] == "BUSY"
        assert ("SORT_RUN_ACTIVE" in reply["not_ready_reasons"]) is new_codes

    asyncio.run(with_server(body, tmp_path, new_codes=new_codes))


@pytest.mark.parametrize("new_codes", [False, True])
def test_v11_readiness_after_e_stop(tmp_path, new_codes):
    """E-STOP 잠금 중 1.1 준비 응답: 켬이면 RUN_LOCKED, 끔이면 지금 동작(G-18)."""
    async def body(server, run, connect):
        a = await connect()
        await started(a)
        await e_stop(a)
        await snapshot_of(a)
        status = await ready_11(a)
        assert ("RUN_LOCKED" in status["not_ready_reasons"]) is new_codes
        assert status["robot_ready"] is (not new_codes)

    asyncio.run(with_server(body, tmp_path, new_codes=new_codes))


@pytest.mark.parametrize("new_codes", [False, True])
def test_v12_readiness_sort_run_active_follows_switch(tmp_path, new_codes):
    """분류 실행 중 1.2 준비 응답: slot_owner SORT_RUN·COMMAND_ACTIVE는 늘, SORT_RUN_ACTIVE는 켬일 때만(G-18)."""
    async def body(server, run, connect):
        a = await connect()
        await started(a)
        await a.send({"version": "1.2", "type": "GET_STATUS"})
        status = await a.recv()
        assert status["slot_owner"]["kind"] == "SORT_RUN" and "COMMAND_ACTIVE" in status["not_ready_reasons"]
        assert ("SORT_RUN_ACTIVE" in status["not_ready_reasons"]) is new_codes

    asyncio.run(with_server(body, tmp_path, new_codes=new_codes))


def test_v12_readiness_run_locked_after_e_stop(tmp_path):
    """E-STOP 뒤 1.2 준비 응답에는 설정과 무관하게 HOLD_UNKNOWN·RUN_LOCKED(지금 GUI가 아는 코드)."""
    async def body(server, run, connect):
        a = await connect()
        await started(a)
        await e_stop(a)
        await a.send({"version": "1.2", "type": "GET_STATUS"})
        status = await a.recv()
        assert {"HOLD_UNKNOWN", "RUN_LOCKED"} <= set(status["not_ready_reasons"])

    asyncio.run(with_server(body, tmp_path))


def test_new_reason_codes_setting_is_read_and_checked(tmp_path):
    """설정 파일 tcp.new_reason_codes: 없으면 false, bool이 아니면 거부."""
    from robot_server_package.tcp_server import load_tcp_settings
    path = tmp_path / "client.json"
    path.write_text(json.dumps({"tcp": {}}))
    assert load_tcp_settings(path)["new_reason_codes"] is False
    path.write_text(json.dumps({"tcp": {"new_reason_codes": True}}))
    assert load_tcp_settings(path)["new_reason_codes"] is True
    path.write_text(json.dumps({"tcp": {"new_reason_codes": "yes"}}))
    with pytest.raises(ValueError):
        load_tcp_settings(path)


def test_two_stage_results_setting_is_read_and_checked(tmp_path):
    """설정 파일 tcp.two_stage_results: 없으면 false, true 읽음, bool이 아니면 거부."""
    from robot_server_package.tcp_server import load_tcp_settings
    path = tmp_path / "client.json"
    path.write_text(json.dumps({"tcp": {}}))
    assert load_tcp_settings(path)["two_stage_results"] is False
    path.write_text(json.dumps({"tcp": {"two_stage_results": True}}))
    assert load_tcp_settings(path)["two_stage_results"] is True
    path.write_text(json.dumps({"tcp": {"two_stage_results": 1}}))
    with pytest.raises(ValueError):
        load_tcp_settings(path)


@pytest.mark.parametrize("two_stage", [True, False])
def test_recover_reply_follows_two_stage(tmp_path, two_stage):
    """E-STOP 뒤 RECOVER: 켬이면 접수 PENDING과 null 알림(IDLE)만, 끔이면 보낸 연결에 ACCEPTED/RECOVER_STARTED."""
    async def body(server, run, connect):
        a = await connect()
        await started(a)
        await e_stop(a)
        snapshot = await snapshot_of(a)
        request = {"version": "1.2", "type": "RECOVER", "request_id": str(uuid.uuid4()),
                   "expected_session": snapshot["c_session_id"], "expected_revision": snapshot["run_revision"],
                   "user_confirmed": True}
        await a.send(request)
        assert (await a.recv())["outcome"] == "PENDING"
        later = await a.quiet(0.6)
        assert later[-1]["snapshot"]["run_state"] == "IDLE"
        mine = [(m["outcome"], m["code"]) for m in later if m.get("request_id") == request["request_id"]]
        assert mine == ([] if two_stage else [("ACCEPTED", "RECOVER_STARTED")])

    asyncio.run(with_server(body, tmp_path, two_stage=two_stage))


# ── last_request(명세 #498, #494 r3) ──────────────────────────────────────────────

def last_requests(messages):
    """받은 메시지 가운데 last_request가 있는 것의 (request_id 유무, last_request) 목록."""
    return [(m.get("request_id") is not None, m["last_request"]) for m in messages if "last_request" in m]


@pytest.mark.parametrize("two_stage", [True, False])
def test_last_request_on_start_rejection(tmp_path, two_stage):
    """C가 START를 거부(HOLDING_OBJECT_USE_RECOVER): 켬이면 그 결과 알림(request_id=null)에만 last_request
    {START, REJECTED, HOLDING_OBJECT, C 원문}, 다른 연결 알림에도 같은 값. PENDING·끔에는 없음."""
    run = FakeRunControl()
    run.replies["START"] = (False, "HOLDING_OBJECT_USE_RECOVER")

    async def body(server, run, connect):
        a, b = await connect(), await connect()
        snapshot = await snapshot_of(a)
        await snapshot_of(b)
        request = start_request(snapshot)
        await a.send(request)
        mine, theirs = await a.quiet(0.8), await b.quiet(0.3)
        expected = {"request_id": request["request_id"], "type": "START", "outcome": "REJECTED",
                    "code": "HOLDING_OBJECT", "detail": "HOLDING_OBJECT_USE_RECOVER"}
        if two_stage:
            assert last_requests(mine) == [(False, expected)]
            assert last_requests(theirs) == [(False, expected)]
        else:
            assert last_requests(mine + theirs) == []

    asyncio.run(with_server(body, tmp_path, run, two_stage=two_stage))


@pytest.mark.parametrize("two_stage", [True, False])
@pytest.mark.parametrize("reply, expected", [
    ((True, "STOPPED_HOME_DATA_DISCARDED"), ("ACCEPTED", "STOP_REQUESTED", "STOPPED_HOME_DATA_DISCARDED")),
    ((False, "STOP_UNCONFIRMED"), ("REJECTED", "NOT_APPLIED", "STOP_UNCONFIRMED")),
])
def test_last_request_on_stop(tmp_path, two_stage, reply, expected):
    """STOP의 C 결과(성공·실패) 알림: 켬이면 last_request {STOP, outcome, code, C 원문}, 접수 ACCEPTED에는 없음.
    끔이면 어디에도 없음."""
    run = FakeRunControl()
    run.replies["STOP"] = reply

    async def body(server, run, connect):
        a = await connect()
        await started(a)
        await snapshot_of(a)
        request = stop_request()
        await a.send(request)
        got = await a.quiet(0.8)
        found = last_requests(got)
        if two_stage:
            assert found == [(False, {"request_id": request["request_id"], "type": "STOP", "outcome": expected[0],
                                      "code": expected[1], "detail": expected[2]})]
        else:
            assert found == []

    asyncio.run(with_server(body, tmp_path, run, two_stage=two_stage))


def test_last_request_on_stop_timeout_is_unknown(tmp_path):
    """C가 STOP에 답하지 않으면(시간 초과) 켬에서 last_request outcome UNKNOWN·RUN_SERVICE_TIMEOUT."""
    async def body(server, run, connect):
        a = await connect()
        await started(a)
        await snapshot_of(a)
        run.timeouts.add("STOP")
        request = stop_request()
        await a.send(request)
        found = last_requests(await a.quiet(0.8))
        assert len(found) == 1 and found[0][1]["type"] == "STOP"
        assert (found[0][1]["outcome"], found[0][1]["code"]) == ("UNKNOWN", "RUN_SERVICE_TIMEOUT")

    asyncio.run(with_server(body, tmp_path, two_stage=True))


@pytest.mark.parametrize("two_stage", [True, False])
def test_last_request_on_recover(tmp_path, two_stage):
    """E-STOP 뒤 RECOVER 결과 알림: 켬이면 last_request {RECOVER, ACCEPTED, RECOVER_STARTED}, 끔이면 없음."""
    async def body(server, run, connect):
        a = await connect()
        await started(a)
        await e_stop(a)
        snapshot = await snapshot_of(a)
        request = {"version": "1.2", "type": "RECOVER", "request_id": str(uuid.uuid4()),
                   "expected_session": snapshot["c_session_id"], "expected_revision": snapshot["run_revision"],
                   "user_confirmed": True}
        await a.send(request)
        found = last_requests(await a.quiet(0.8))
        if two_stage:
            assert found == [(False, {"request_id": request["request_id"], "type": "RECOVER", "outcome": "ACCEPTED",
                                      "code": "RECOVER_STARTED",
                                      "detail": "OBJECT_RELEASED_HOME_REACHED_DATA_DISCARDED"})]
        else:
            assert found == []

    asyncio.run(with_server(body, tmp_path, two_stage=two_stage))


# ── #776: 비상 정지 없는 C 오류 잠금 ────────────────────────────────────────────────

def s2c_schema_check(line):
    """서버가 낸 1.2 줄을 s2c 스키마로 확인한다."""
    jsonschema = pytest.importorskip("jsonschema")
    from pathlib import Path
    root = next(p for p in Path(__file__).resolve().parents if (p / "docs/protocol/s2c.schema.json").is_file())
    jsonschema.validate(line, json.loads((root / "docs/protocol/s2c.schema.json").read_text(encoding="utf-8")))


async def status_until(client, predicate):
    """1.2 무ID 준비 조회를 조건에 맞을 때까지 되풀이한다(스냅샷은 백그라운드 get_run으로 0.5 s마다 바뀜)."""
    for _ in range(60):
        await client.send({"version": "1.2", "type": "GET_STATUS"})
        status, _ = await client.recv_until(lambda m: m["type"] == "STATUS")   # 사이에 온 알림은 건너뜀
        if predicate(status):
            return status
        await asyncio.sleep(0.05)
    raise AssertionError("status never matched")


def test_c_recovery_lock_is_recovery_required_and_stop_releases_it(tmp_path):
    """#776: C가 HOME 확인 실패로 잠그면(recovery_required, 비상 정지 없음) STOPPED·["START"]가 아니라
    RECOVERY_REQUIRED·["STOP"]·LOCKED·RUN_LOCKED로 보이고, START는 거부, STOP은 C를 불러 잠금을 푼다."""
    async def body(server, run, connect):
        a = await connect()
        await started(a)
        with run.lock:
            run.recovery_required = True
        status = await status_until(a, lambda st: st["run"] and st["run"]["run_state"] != "RUNNING")
        s2c_schema_check(status)
        snapshot = status["run"]
        assert (snapshot["run_state"], snapshot["allowed"], snapshot["slot_owner"]) == (
            "RECOVERY_REQUIRED", ["STOP"], {"kind": "LOCKED", "id": None})
        assert snapshot["stop_cause"] is None and snapshot["hold_state"] == "DETACHED"
        assert "RUN_LOCKED" in status["not_ready_reasons"]

        # 시작: C가 RECOVERY_REQUIRED로 거부(지금 C 동작, 대응표 그대로)
        run.replies["START"] = (False, "RECOVERY_REQUIRED")
        await a.send(start_request(snapshot))
        reply = await a.recv_until(lambda m: m.get("type") == "RUN_STATUS" and m["outcome"] != "PENDING")
        assert (reply[0]["outcome"], reply[0]["code"]) == ("REJECTED", "RECOVERY_REQUIRED")

        # 정지: NO_ACTIVE_RUN으로 막지 않고 C를 부르며, C가 HOME에 가서 잠금을 풀면 STOPPED·["START"]
        await a.send(stop_request())
        first = await a.recv()
        assert (first["outcome"], first["code"]) == ("ACCEPTED", "STOP_REQUESTED")
        after = (await status_until(a, lambda st: st["run"]["run_state"] == "STOPPED"))["run"]
        assert run.count("STOP") == 1
        assert after["allowed"] == ["START"]

    asyncio.run(with_server(body, tmp_path))


def test_get_run_without_recovery_field_keeps_old_view(tmp_path):
    """#776: recovery_required가 bool이 아닌(필드 없는) get_run은 지금처럼 본다(멈춘 런은 STOPPED·["START"])."""
    class OldRunControl(FakeRunControl):
        def call(self, action, timeout_s=8.0):
            reply = super().call(action, timeout_s)
            if action == "GET_RUN":
                del reply.recovery_required
            return reply

    run = OldRunControl()
    run.job_id, run.active = str(uuid.uuid4()), False

    async def body(server, run, connect):
        a = await connect()
        snapshot = await snapshot_of(a)
        assert (snapshot["run_state"], snapshot["allowed"]) == ("STOPPED", ["START"])

    asyncio.run(with_server(body, tmp_path, run))
