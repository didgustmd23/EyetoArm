"""#705(TCP 명세 1.4 §14.11, A 결정 2026-12-10): 분류 팔 진행 알림 `ARM_STATUS`.

설정 `arm_status_messages`를 켠 서버만 보낸다. 직렬화 규칙은 적합성 벡터 `vectors_arm_status`로, 서버가 내는 줄은
스키마(`docs/protocol/s2c.schema.json`)로 확인한다. C 쪽은 진행 상태 모으기, 교대 구역 알림, 실행 관리자 연결을 본다.
Gazebo 없음.
"""
from __future__ import annotations

import asyncio
import json
import socket
import uuid
from pathlib import Path

import pytest

from robot_server_package.arm_status import ArmStatusReporter, grasp_theta_deg, split_reason, target_fields
from robot_server_package.arm_status_feed import ArmStatusFeed
from robot_server_package.protocol import ProtocolError, build_arm_status
from robot_server_package.tcp_server import TcpServer, load_tcp_settings

import test_arm_zone_lock_578 as zl
import test_tcp_v12 as v12

REPO = Path(__file__).resolve().parents[4]
SESSION = "c1d2e3f4-a5b6-4c7d-8e9f-0a1b2c3d4e5f"
GOAL = "7e1f2a3b-4c5d-4e6f-8a7b-9c0d1e2f3a4b"
OTHER = "2b3c4d5e-6f70-4182-93a4-b5c6d7e8f901"
LINE_KEYS = {"version", "type", "c_session_id", "arm_seq", "available", "goal", "last_result", "zone",
             "server_time_ms"}


def vectors():
    """`test_vectors.json`의 ARM_STATUS 묶음."""
    return json.loads((REPO / "docs/protocol/test_vectors.json").read_text(encoding="utf-8"))["vectors_arm_status"]


def schema_check(line):
    """서버가 낸 줄을 s2c 스키마로 확인한다(정수 필드는 type이 int인지 따로)."""
    jsonschema = pytest.importorskip("jsonschema")
    schema = json.loads((REPO / "docs/protocol/s2c.schema.json").read_text(encoding="utf-8"))
    jsonschema.validate(line, schema)

    assert type(line["arm_seq"]) is int and type(line["server_time_ms"]) is int

    for part, key in (("goal", "since_ms"), ("zone", "since_ms"), ("last_result", "ended_ms")):
        if line[part] is not None:
            assert type(line[part][key]) is int

    if line["goal"] is not None and line["goal"]["target"] is not None:
        assert type(line["goal"]["target"]["since_ms"]) is int


def report(**over):
    """C가 내는 `ArmStatus` 내용(빈 상태)에 값을 덮어쓴다."""
    base = {"goal_id": "", "goal_part_class": "", "goal_stage": "", "result_goal_id": "", "result_part_class": "",
            "result_status": "", "result_reason": "", "result_detail": "", "result_bin_id": "",
            "zone_enabled": False, "zone_state": "", "zone_id": "", "zone_held_id": "", "zone_reason": "",
            "zone_detail": "", "has_target": False, "target_x_mm": 0.0, "target_y_mm": 0.0, "target_theta_deg": 0.0,
            "target_source": ""}
    base.update(over)

    return base


def executing(stage="EXECUTING", goal_id=GOAL):
    """볼트 목표 하나가 진행 중인 내용."""
    return report(goal_id=goal_id, goal_part_class="BOLT_A", goal_stage=stage)


# ---------------------------------------------------------------- 직렬화(적합성 벡터)

def build_from(message):
    """벡터의 한 줄을 서버 생성 함수에 넣는다(키 집합이 다르면 생성 함수로 만들 수 없는 사례)."""
    return build_arm_status(message["c_session_id"], message["arm_seq"], message["available"], message["goal"],
                            message["last_result"], message["zone"], message["server_time_ms"])


def test_accepted_vectors_are_what_the_server_builds():
    """받음 벡터 14개는 서버 생성 함수가 그대로(같은 키·값) 만든다."""
    accepted = [v for v in vectors() if v["expect"] == "accept"]
    assert len(accepted) == 14

    for v in accepted:
        message = json.loads(v["raw"])
        assert build_from(message) == message, v["id"]


def test_rejected_vectors_are_never_built():
    """거부 벡터: 생성 함수에 넣을 수 있는 것은 모두 거부한다(버전·type·키 집합이 다른 것은 애초에 못 만듦)."""
    rejected = [v for v in vectors() if v["expect"] != "accept"]
    assert len(rejected) == 34
    tried = 0

    for v in rejected:
        try:
            message = json.loads(v["raw"], parse_constant=lambda c: float(c))
        except ValueError:
            continue

        if set(message) != LINE_KEYS or message["version"] != "1.2" or message["type"] != "ARM_STATUS":
            continue

        tried += 1

        with pytest.raises(ProtocolError):
            build_from(message)

    assert tried >= 15


@pytest.mark.parametrize("bad", [float("inf"), float("nan"), 10 ** 400, 2 ** 53, -1, 1.0, True])
@pytest.mark.parametrize("field", ["arm_seq", "server_time_ms", "since_ms", "zone_since_ms", "ended_ms"])
def test_non_finite_and_huge_numbers_are_refused(field, bad):
    """정수 필드의 비유한·거대·음수·실수·bool은 보내지 않는다."""
    goal = {"goal_id": GOAL, "part_class": "BOLT_A", "stage": "EXECUTING", "since_ms": 1, "target": None}
    zone = {"state": "FREE", "zone_id": None, "held_zone_id": None, "reason": None, "detail": None, "since_ms": 1}
    result = {"goal_id": OTHER, "part_class": "BOLT_B", "status": "SUCCEEDED", "reason": None, "detail": None,
              "bin_id": "b", "ended_ms": 1}
    values = {"arm_seq": 1, "server_time_ms": 1}

    if field in values:
        values[field] = bad
    elif field == "since_ms":
        goal["since_ms"] = bad
    elif field == "zone_since_ms":
        zone["since_ms"] = bad
    else:
        result["ended_ms"] = bad

    with pytest.raises(ProtocolError):
        build_arm_status(SESSION, values["arm_seq"], True, goal, result, zone, values["server_time_ms"])


# ---------------------------------------------------------------- 상태 번호와 시각(TCP 서버 쪽)

class Ticks:
    """부를 때마다 100씩 커지는 시계."""

    def __init__(self):
        self.t = 1000

    def __call__(self):
        self.t += 100
        return self.t


def test_feed_sequence_times_and_loss():
    """처음 1·읽지 못함, 내용이 바뀔 때만 번호가 오르고 시각은 그 변화 때의 것. 읽지 못하면 goal·zone만 비운다."""
    feed = ArmStatusFeed(Ticks())
    assert (feed.arm_seq, feed.available, feed.goal, feed.last_result, feed.zone) == (1, False, None, None, None)
    assert not feed.lost()

    assert feed.apply(executing("ACCEPTED")) and feed.arm_seq == 2
    first = feed.goal["since_ms"]
    assert not feed.apply(executing("ACCEPTED")) and feed.arm_seq == 2

    assert feed.apply(executing("PLANNING")) and feed.goal["since_ms"] > first
    done = report(result_goal_id=GOAL, result_part_class="BOLT_A", result_status="SUCCEEDED",
                  result_bin_id="sort_bin_bolt_a", zone_enabled=True, zone_state="FREE")
    assert feed.apply(done) and feed.goal is None
    ended, zone_since = feed.last_result["ended_ms"], feed.zone["since_ms"]

    # 구역만 바뀌면 결과 시각은 그대로
    held = dict(done, zone_state="HELD", zone_id="HZ_CELL_1", zone_held_id="HZ_CELL_1")
    assert feed.apply(held) and feed.last_result["ended_ms"] == ended and feed.zone["since_ms"] > zone_since

    seq = feed.arm_seq
    assert feed.lost() and feed.arm_seq == seq + 1
    assert (feed.available, feed.goal, feed.zone) == (False, None, None)
    assert feed.last_result["ended_ms"] == ended
    assert not feed.lost()

    # C만 다시 켬: 마지막 결과가 비어 와도 서버 값을 유지하고 번호는 이어진다
    assert feed.apply(report()) and feed.arm_seq == seq + 2
    assert feed.available and feed.last_result["ended_ms"] == ended


def test_feed_drops_values_outside_the_format():
    """형식에 맞지 않는 C 값은 null로 두고 줄 자체는 유효하다."""
    feed = ArmStatusFeed(Ticks())
    feed.apply(report(goal_id="not-a-uuid", goal_part_class="BOLT_A", goal_stage="EXECUTING"))
    assert feed.available and feed.goal is None
    build_arm_status(SESSION, feed.arm_seq, feed.available, feed.goal, feed.last_result, feed.zone, 1)


# ---------------------------------------------------------------- 서버

class ArmRunControl(v12.FakeRunControl):
    """가짜 C에 진행 상태 구독을 더한 대역."""

    def __init__(self):
        super().__init__()
        self.deliver = None
        self.alive = True

    def subscribe_arm_status(self, callback):
        self.deliver = callback

    def arm_status_alive(self):
        return self.alive


def free_port():
    """빈 TCP 포트."""
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


async def with_started_server(body, tmp_path, run, **kwargs):
    """`TcpServer.start`로 실제 시작 경로를 타고 body(server, connect)를 실행한 뒤 닫는다."""
    (tmp_path / "command_log.jsonl").touch()
    port = free_port()
    server = TcpServer(port=port, readiness_provider=v12.ready, command_log_path=tmp_path / "command_log.jsonl",
                       workspace_mm={"x": (-1000, 1000), "y": (-1000, 1000)}, run_control=run,
                       move_executor=v12.execute, **kwargs)
    stop = asyncio.Event()
    task = asyncio.create_task(server.start(shutdown_event=stop))

    while server._server is None:
        await asyncio.sleep(0.01)

    clients = []

    async def connect():
        client = v12.Client(*await asyncio.open_connection("127.0.0.1", port))
        clients.append(client)
        return client

    try:
        await body(server, connect)
    finally:
        for client in clients:
            client.writer.close()
        stop.set()
        await task
        await server.close()


def test_server_sends_current_state_then_every_change(tmp_path):
    """켜면: 접속 직후 지금 상태 한 줄, 그 뒤 바뀔 때마다 모든 연결에. 번호가 늘고, 새 연결은 지금 번호를 받는다."""
    run = ArmRunControl()
    lines = []

    async def body(server, connect):
        first = await connect()
        hello = await first.recv()
        assert (hello["type"], hello["arm_seq"], hello["available"]) == ("ARM_STATUS", 1, False)
        lines.append(hello)

        for stage in ("ACCEPTED", "PLANNING", "EXECUTING", "PLACING"):
            run.deliver(executing(stage))
            line = await first.recv()
            assert line["goal"]["stage"] == stage
            lines.append(line)

        run.deliver(executing("PLACING"))                    # 같은 내용: 보내지 않음
        assert await first.quiet() == []

        run.deliver(report(result_goal_id=GOAL, result_part_class="BOLT_A", result_status="FAILED",
                           result_reason="MISSED"))
        lines.append(await first.recv())
        assert lines[-1]["goal"] is None and lines[-1]["last_result"]["reason"] == "MISSED"
        assert [x["arm_seq"] for x in lines] == [1, 2, 3, 4, 5, 6]

        # 재접속: 지금 번호와 지금 상태를 한 번
        second = await connect()
        again = await second.recv()
        assert again["arm_seq"] == 6 and again["last_result"] == lines[-1]["last_result"]
        assert again["c_session_id"] == hello["c_session_id"]

        run.deliver(executing("ACCEPTED", OTHER))
        assert (await first.recv())["arm_seq"] == 7 and (await second.recv())["arm_seq"] == 7

        # C 실행 관리자가 사라짐: available=false, 마지막 결과는 남음
        run.alive = False
        gone = await first.recv()
        assert (gone["available"], gone["goal"], gone["zone"], gone["arm_seq"]) == (False, None, None, 8)
        assert gone["last_result"]["goal_id"] == GOAL
        lines.append(gone)

        for line in lines:
            schema_check(line)

    asyncio.run(with_started_server(body, tmp_path, run, arm_status_messages=True))


def test_arm_status_leaves_the_snapshot_and_other_replies_alone(tmp_path):
    """ARM_STATUS는 run_revision을 바꾸지 않고, 준비 응답의 키도 그대로다."""
    run = ArmRunControl()

    async def body(server, connect):
        client = await connect()
        await client.recv()
        await client.send({"version": "1.2", "type": "GET_STATUS"})
        before = await client.recv()
        await asyncio.sleep(0.7)
        await client.send({"version": "1.2", "type": "GET_STATUS"})
        before = await client.recv()

        for stage in ("ACCEPTED", "PLANNING"):
            run.deliver(executing(stage))
            await client.recv()

        await client.send({"version": "1.2", "type": "GET_STATUS"})
        after = await client.recv()
        assert after["run"] == before["run"] and set(after) == set(before)

    asyncio.run(with_started_server(body, tmp_path, run, arm_status_messages=True))


def test_off_by_default_never_subscribes_or_sends(tmp_path):
    """기본(끔)은 구독하지 않고 한 줄도 먼저 보내지 않는다."""
    run = ArmRunControl()

    async def body(server, connect):
        client = await connect()
        assert await client.quiet() == []
        assert run.deliver is None
        await client.send({"version": "1.2", "type": "GET_STATUS"})
        assert (await client.recv())["type"] == "STATUS"

    asyncio.run(with_started_server(body, tmp_path, run))


def test_setting_is_read_and_checked(tmp_path):
    """설정 tcp.arm_status_messages: 없으면 false, bool이 아니면 설정 읽기와 서버 생성이 거부."""
    path = tmp_path / "client.json"
    path.write_text(json.dumps({"tcp": {}}))
    assert load_tcp_settings(path)["arm_status_messages"] is False
    path.write_text(json.dumps({"tcp": {"arm_status_messages": True}}))
    assert load_tcp_settings(path)["arm_status_messages"] is True

    for bad in ("true", 1, None):
        path.write_text(json.dumps({"tcp": {"arm_status_messages": bad}}))

        with pytest.raises(ValueError):
            load_tcp_settings(path)
        with pytest.raises(ValueError):
            TcpServer(command_log_path=tmp_path / "c.jsonl", arm_status_messages=bad)


# ---------------------------------------------------------------- C 쪽: 상태 모으기

def reporter(zone=False):
    """낸 내용을 모으는 보고기."""
    sent = []

    return ArmStatusReporter(sent.append, zone_enabled=zone), sent


def test_reporter_goal_flow_and_ignored_goals():
    """맡은 볼트 목표만 싣고, 다른 목표(BUSY 거절)·너트의 단계와 결과는 바꾸지 않는다. 같은 내용은 다시 안 낸다."""
    r, sent = reporter()
    assert sent[-1]["goal_id"] == "" and not sent[-1]["zone_enabled"]

    r.goal_started("n", "NUT")
    assert len(sent) == 1

    r.goal_started(GOAL, "BOLT_B")
    r.stage(GOAL, "PLANNING")
    r.stage(GOAL, "PLANNING")
    r.stage(OTHER, "PLACING")
    r.stage(GOAL, "HOMING")                      # 명세에 없는 단계는 무시
    r.goal_finished(OTHER, "FAILED", "BUSY")
    assert [x["goal_stage"] for x in sent[1:]] == ["ACCEPTED", "PLANNING"]

    r.goal_finished(GOAL, "FAILED", "HOME_TRACKING_ERROR: 0.012345 rad")
    last = sent[-1]
    assert (last["goal_id"], last["result_reason"], last["result_detail"], last["result_bin_id"]) == (
        "", "HOME_TRACKING_ERROR", "0.012345 rad", "")

    r.goal_started(OTHER, "BOLT_A")
    r.goal_finished(OTHER, "SUCCEEDED", "", "", "P1/sort_bin_bolt_a")
    assert (sent[-1]["result_status"], sent[-1]["result_reason"], sent[-1]["result_bin_id"]) == (
        "SUCCEEDED", "", "P1/sort_bin_bolt_a")
    assert split_reason("SIM_REMOVE_FAILED: RuntimeError: x") == ("SIM_REMOVE_FAILED", "RuntimeError: x")


def test_reporter_publish_failure_does_not_raise():
    """발행이 실패해도 예외를 내지 않고, 다음 변화에서 다시 낸다."""
    calls = []

    def publish(state):
        calls.append(state)

        if len(calls) == 2:
            raise RuntimeError("ros down")

    r = ArmStatusReporter(publish)
    r.goal_started(GOAL, "BOLT_A")
    r.stage(GOAL, "PLANNING")
    assert calls[-1]["goal_stage"] == "PLANNING"


# ---------------------------------------------------------------- C 쪽: 교대 구역 알림

def zone_lock(**kwargs):
    """알림을 모으는 잠금."""
    lock, e, _records, _homes = zl.make(**kwargs)
    seen = []
    lock._on_status = lambda *a: seen.append(a)

    return lock, e, seen


def test_zone_waiting_then_held_then_free():
    """기다림(HELD_BY_OTHER) → 쥠 → 넘김 요청 뒤 반납(FREE)."""
    e = zl.FakeE()
    e.zones["HZ_CELL_1"].holder = "AMR"
    lock, e, seen = zone_lock(e=e, max_wait_s=1.0)

    def call(*args):
        reply = e(*args)
        e.zones["HZ_CELL_1"].holder = "NONE" if not reply.granted else "ARM"
        return reply

    lock._call = call
    assert lock.ensure("CELL_1").ok
    assert seen == [("WAITING", "HZ_CELL_1", "", "HELD_BY_OTHER", ""), ("HELD", "HZ_CELL_1", "HZ_CELL_1", "", "")]

    lock.on_state("HZ_CELL_1", "ARM", True)
    lock.settle()
    assert seen[-1] == ("FREE", "", "", "", "")


def test_zone_refusal_codes():
    """거절 사유는 §14.11 코드로: 기다림 상한, 서비스 시간 초과, 없는 자리, E 응답 그대로."""
    e = zl.FakeE()
    e.zones["HZ_CELL_1"].holder = "AMR"
    lock, _, seen = zone_lock(e=e)
    result = lock.ensure("CELL_1")
    assert seen[-1] == ("REFUSED", "HZ_CELL_1", "", "WAIT_TIMEOUT", "마지막 HELD_BY_OTHER")
    assert result.detail == "WAIT_TIMEOUT 0.05 s, 마지막 HELD_BY_OTHER (구역 HZ_CELL_1)"   # 기존 문구 그대로

    lock, e, seen = zone_lock()
    e.fail = "TIMEOUT"
    lock.ensure("CELL_1")
    assert seen[-1][:4] == ("REFUSED", "HZ_CELL_1", "", "SERVICE_TIMEOUT")

    e.fail = None
    e.off = True
    lock.ensure("CELL_1")
    assert seen[-1][3] == "AGENT_OFF"

    lock.ensure("CELL_9")
    assert seen[-1][:4] == ("REFUSED", "", "", "UNKNOWN_SLOT")


def test_zone_renew_failure_keeps_held_zone():
    """쥔 채 갱신이 거절되면 REFUSED/RENEW_FAILED에 쥔 구역을 싣고, 다시 되면 HELD."""
    lock, e, seen = zone_lock()
    assert lock.ensure("CELL_1").ok
    e.renew_reason = "NOT_GRANTED"
    e.now += zl.LEASE_NS - zl.SEC
    lock.renew_due()
    assert seen[-1] == ("REFUSED", "HZ_CELL_1", "HZ_CELL_1", "RENEW_FAILED", "NOT_GRANTED")

    e.renew_reason = None
    lock.renew_due()
    assert seen[-1][:3] == ("HELD", "HZ_CELL_1", "HZ_CELL_1")


# ---------------------------------------------------------------- C 쪽: 실행 관리자 연결

ros = zl.ros


def captured(node):
    """실행 관리자가 낸 진행 상태를 모은다(생성 뒤 바뀐 것만)."""
    sent = []
    node._arm_status._publish = sent.append

    return sent


def test_receiver_reports_stages_result_and_zone(ros, tmp_path):
    """목표 하나: ACCEPTED → 실행기 단계 → SUCCEEDED와 상자 이름. 구역은 쥠. 너트는 싣지 않는다."""
    node, backend, _ = zl.zone_node(tmp_path, zl.FakeE())

    try:
        zl.slot_table(node)
        sent = captured(node)
        result = zl.pt.run_goal(node, "BOLT_A")
        assert result.status == "SUCCEEDED"
        stages = [x["goal_stage"] for x in sent if x["goal_id"]]
        assert stages[0] == "ACCEPTED"
        done = sent[-1]
        assert (done["goal_id"], done["result_status"], done["result_part_class"]) == ("", "SUCCEEDED", "BOLT_A")
        assert done["zone_state"] == "HELD" and done["zone_held_id"] == "HZ_CELL_1"
        assert done["result_bin_id"]

        count = len(sent)
        zl.pt.run_goal(node, "NUT")
        assert all(x["result_goal_id"] == done["result_goal_id"] for x in sent[count:])
    finally:
        node.destroy_node()


def test_receiver_reports_zone_refusal(ros, tmp_path):
    """구역을 못 받아 끝난 목표: last_result는 ZONE_LOCK_NOT_GRANTED, 설명에 자세한 이유, zone은 REFUSED."""
    e = zl.FakeE()
    e.zones["HZ_CELL_1"].holder = "AMR"
    node, _backend, _ = zl.zone_node(tmp_path, e)

    try:
        zl.slot_table(node)
        sent = captured(node)
        assert zl.pt.run_goal(node, "BOLT_A").reason == "ZONE_LOCK_NOT_GRANTED"
        done = sent[-1]
        assert (done["result_status"], done["result_reason"]) == ("FAILED", "ZONE_LOCK_NOT_GRANTED")
        assert done["result_detail"] == "WAIT_TIMEOUT 0.05 s, 마지막 HELD_BY_OTHER (구역 HZ_CELL_1)"
        assert (done["zone_state"], done["zone_reason"]) == ("REFUSED", "WAIT_TIMEOUT")
    finally:
        node.destroy_node()


def test_receiver_topic_reaches_the_tcp_client(ros, tmp_path):
    """실행 관리자의 토픽을 TCP 서버 쪽 구독(RunControlClient)이 받는다(늦게 붙어도 지금 상태를 받음)."""
    import threading
    import time

    from robot_server_package.run_control_client import RunControlClient

    node, _backend, _ = zl.zone_node(tmp_path, zl.FakeE(), enabled=False)
    client = None

    try:
        got, ready = [], threading.Event()
        client = RunControlClient(f"tcp_run_control_test_705_{uuid.uuid4().hex[:8]}")
        client.subscribe_arm_status(lambda x: (got.append(x), ready.set()))
        assert ready.wait(5.0)
        assert got[0]["goal_id"] == "" and got[0]["zone_enabled"] is False
        deadline = time.monotonic() + 5.0

        while not client.arm_status_alive() and time.monotonic() < deadline:
            time.sleep(0.05)

        assert client.arm_status_alive()
    finally:
        if client is not None:
            client.close()
        node.destroy_node()


def test_goal_in_the_sort_manager_reaches_the_tcp_client(ros, tmp_path):
    """끝까지: 실행 관리자의 목표 → 토픽 → 실제 RunControlClient → TCP 서버 → 클라이언트 줄(스키마 일치)."""
    from robot_server_package.run_control_client import RunControlClient

    node, _backend, _ = zl.zone_node(tmp_path, zl.FakeE())
    client = RunControlClient(f"tcp_run_control_test_705_{uuid.uuid4().hex[:8]}")

    async def body(server, connect):
        tcp = await connect()
        idle, _ = await tcp.recv_until(lambda x: x["type"] == "ARM_STATUS" and x["available"], timeout=8.0)
        assert idle["goal"] is None and idle["zone"]["state"] == "FREE"

        zl.slot_table(node)
        result = await asyncio.to_thread(zl.pt.run_goal, node, "BOLT_A")
        assert result.status == "SUCCEEDED"
        done, seen = await tcp.recv_until(lambda x: x["last_result"] is not None, timeout=8.0)
        assert done["last_result"]["status"] == "SUCCEEDED" and done["goal"] is None
        assert [x["arm_seq"] for x in seen] == sorted({x["arm_seq"] for x in seen})
        assert any(x["goal"] and x["goal"]["stage"] == "ACCEPTED" for x in seen)

        for line in (idle, *seen):
            schema_check(line)

    try:
        asyncio.run(with_started_server(body, tmp_path, client, arm_status_messages=True))
    finally:
        client.close()
        node.destroy_node()


# ---------------------------------------------------------------- #707: 진행 중인 목표의 집기 좌표

class Manual:
    """원하는 시각으로 맞추는 시계."""

    def __init__(self, t=10_000):
        self.t = t

    def __call__(self):
        return self.t


def with_target(x, source="B", stage="EXECUTING", goal_id=GOAL, y=-171.2, theta=92.6):
    """집기 좌표가 있는 C 내용."""
    return report(goal_id=goal_id, goal_part_class="BOLT_A", goal_stage=stage, has_target=True, target_x_mm=x,
                  target_y_mm=y, target_theta_deg=theta, target_source=source)


def test_theta_matches_the_b_definition():
    """닫는 방향 각도 θ+90(180° 돌린 후보 포함)에서 긴 축 각도 θ(0 ≤ θ < 180)를 되돌린다."""
    for theta in (0.0, 35.2, 92.6, 179.9):
        closing = (theta + 90.0 + 180.0) % 360.0 - 180.0
        for yaw in (closing, closing + 180.0):
            assert grasp_theta_deg(yaw) == pytest.approx(theta)


def test_reporter_target_b_then_gripper_and_cleared_at_end():
    """받을 때 B 좌표, 그 뒤 GRIPPER. 다른 목표·비유한 값은 무시, 목표가 끝나면 좌표도 비운다."""
    r, sent = reporter()
    r.goal_started(GOAL, "BOLT_A", target_fields(553.44, -171.26, 92.6, "B"))
    assert (sent[-1]["has_target"], sent[-1]["target_source"], sent[-1]["target_x_mm"],
            sent[-1]["target_y_mm"]) == (True, "B", 553.4, -171.3)

    count = len(sent)
    r.target(OTHER, 1.0, 2.0, 3.0, "GRIPPER")
    for bad in (float("nan"), float("inf"), 10 ** 400, None):
        r.target(GOAL, bad, 2.0, 3.0, "GRIPPER")
        r.target(GOAL, 1.0, 2.0, bad, "GRIPPER")
    r.target(GOAL, 1.0, 2.0, 3.0, "LINK")
    assert len(sent) == count

    r.target(GOAL, 551.0, -150.0, 179.96, "GRIPPER")
    assert (sent[-1]["target_source"], sent[-1]["target_theta_deg"]) == ("GRIPPER", 0.0)   # 반올림 뒤에도 < 180

    r.goal_finished(GOAL, "SUCCEEDED", "", "", "bin")
    assert (sent[-1]["has_target"], sent[-1]["target_source"], sent[-1]["goal_id"]) == (False, "", "")


def test_feed_limits_target_only_changes_to_5_hz():
    """같은 목표에서 좌표만 바뀌면 200 ms에 한 번. 미룬 것은 간격 끝에 마지막 값, 단계 변화는 바로."""
    clock = Manual()
    feed = ArmStatusFeed(clock)
    assert feed.apply(with_target(500.0)) and feed.goal["target"]["since_ms"] == 10_000
    seq = feed.arm_seq

    clock.t = 10_050
    assert not feed.apply(with_target(501.0, "GRIPPER"))
    clock.t = 10_120
    assert not feed.apply(with_target(502.0, "GRIPPER"))
    assert (feed.arm_seq, feed.goal["target"]["x_mm"], feed.delay_ms()) == (seq, 500.0, 80)
    assert not feed.flush()                                    # 아직 간격 안

    clock.t = 10_200
    assert feed.flush() and feed.arm_seq == seq + 1
    assert (feed.goal["target"]["x_mm"], feed.goal["target"]["source"], feed.goal["target"]["since_ms"]) == (
        502.0, "GRIPPER", 10_120)
    assert feed.delay_ms() is None and not feed.flush()

    clock.t = 10_250                                           # 단계가 바뀌면 좌표와 함께 바로
    assert feed.apply(with_target(503.0, "GRIPPER", stage="PLACING"))
    assert feed.goal["target"]["x_mm"] == 503.0 and feed.delay_ms() is None

    clock.t = 10_300                                           # 미룬 뒤 원래 값으로 돌아오면 버린다
    feed.apply(with_target(504.0, "GRIPPER", stage="PLACING"))
    assert not feed.apply(with_target(503.0, "GRIPPER", stage="PLACING")) and feed.delay_ms() is None

    feed.apply(with_target(505.0, "GRIPPER", stage="PLACING"))
    clock.t = 10_310                                           # 목표가 끝나면 미룬 좌표는 사라진다
    assert feed.apply(report()) and feed.goal is None and feed.delay_ms() is None

    for bad in (float("nan"), float("inf"), 10 ** 400):
        feed.apply(with_target(bad, goal_id=OTHER))
        assert feed.goal is not None and feed.goal["target"] is None


def test_server_sends_the_held_target_after_the_interval(tmp_path):
    """서버: 200 ms 안의 좌표 변화는 묶어서 간격 뒤에 마지막 값 하나만 보낸다."""
    run = ArmRunControl()

    async def body(server, connect):
        client = await connect()
        await client.recv()
        run.deliver(with_target(500.0))
        first = await client.recv()
        loop = asyncio.get_running_loop()
        sent_at = loop.time()

        for k in range(1, 6):
            run.deliver(with_target(500.0 + k, "GRIPPER"))

        line = await client.recv()
        assert loop.time() - sent_at >= 0.18
        assert (line["goal"]["target"]["x_mm"], line["goal"]["target"]["source"]) == (505.0, "GRIPPER")
        assert line["arm_seq"] == first["arm_seq"] + 1
        assert await client.quiet() == []

        for each in (first, line):
            schema_check(each)

    asyncio.run(with_started_server(body, tmp_path, run, arm_status_messages=True))


def test_tracker_marks_gripper_samples():
    """추적 도우미는 돌려준 위치가 그리퍼 관측인지 남긴다."""
    from robot_server_package.track_stream_tracker import TrackStreamTracker

    now = [1_000_000_000]
    tracker = TrackStreamTracker("7", "BOLT_A", lambda: now[0])
    assert tracker.used_gripper is False

    for camera, expected in (("link", False), ("gripper", True), ("link", False)):
        now[0] += 25_000_000
        track = zl.N(part_track_id="7", part_class="BOLT_A", position_mm=[550.0, -170.0, 105.0],
                     velocity_mm_per_s=[0.0, 0.0, 0.0], velocity_source="NONE", axis_yaw_deg=0.0,
                     state="TRACKED", last_hit_camera=camera)
        tracker.on_message(zl.N(kind="frame", run_id="r", tracker_epoch=1, capture_stamp_ns=now[0], tracks=[track],
                                handoff_on=True))
        tracker.recent_motion()
        assert tracker.used_gripper is expected


def test_executor_reports_only_gripper_based_targets_and_never_raises():
    """실행기는 그리퍼 관측을 쓴 목표만 알리고, 알림이 실패해도 목표를 멈추지 않는다."""
    from robot_server_package.gazebo_sort_executor import GazeboSortExecutor

    got, warned = [], []
    fake = zl.N(on_target=lambda *a: got.append(a),
                node=zl.N(get_logger=lambda: zl.N(warning=warned.append)))
    report_target = GazeboSortExecutor._report_target
    report_target(fake, zl.N(used_gripper=False), (0.55, -0.17), lambda: (1.0, 0.0))
    report_target(fake, zl.N(), (0.55, -0.17), lambda: (1.0, 0.0))        # 시뮬 정답 추적(표시 없음)
    assert got == []

    report_target(fake, zl.N(used_gripper=True), (0.55, -0.17), lambda: (0.0, 1.0))
    assert got == [(0.55, -0.17, 0.0, 1.0)]

    report_target(fake, zl.N(used_gripper=True), (0.55, -0.17), lambda: 1 / 0)
    assert len(got) == 1 and len(warned) == 1


def test_receiver_sends_b_target_then_gripper_target(ros, tmp_path):
    """실행 관리자: 받을 때 B 후보의 위치와 θ, 실행기가 알리면 GRIPPER, 끝나면 좌표 없음."""
    from eyetoarm_interfaces.msg import GraspCandidate

    node, backend, _ = zl.zone_node(tmp_path, zl.FakeE(), enabled=False)

    try:
        sent = captured(node)
        reporter_ = node._arm_status
        goal_id = str(uuid.uuid4())
        request = zl.N(grasp_pose_candidates=[GraspCandidate(position_mm=[553.4, -171.2, 105.0],
                                                             closing_yaw_deg=-177.4)])
        reporter_.goal_started(goal_id, "BOLT_A", node._goal_target(request))
        assert (sent[-1]["target_x_mm"], sent[-1]["target_y_mm"], sent[-1]["target_theta_deg"],
                sent[-1]["target_source"]) == (553.4, -171.2, 92.6, "B")

        reporter_.target(goal_id, 551.0, -150.0, grasp_theta_deg(0.0), "GRIPPER")
        assert (sent[-1]["target_theta_deg"], sent[-1]["target_source"]) == (90.0, "GRIPPER")
        assert node._goal_target(zl.N(grasp_pose_candidates=[])) is None

        reporter_.goal_finished(goal_id, "FAILED", "MISSED")
        assert not sent[-1]["has_target"]
    finally:
        node.destroy_node()
