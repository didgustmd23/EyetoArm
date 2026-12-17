"""#784: ~/recover_run 복구가 성공하면 C가 실행을 바로 새 실행으로 다시 시작한다. 처음(A 결정 「가」)에는
중앙 에이전트(initiator AGENT)만이었고, 2026-12-17 사용자 결정 안 1(E-16 사람 복구 명령)로 USER도 같다. 조건
(복구 전 실행 중, 사용자 정지 요청 없음)은 그대로다. TCP RECOVER가 쓰는 ~/recover(Trigger)는 다시 시작하지
않는다(TCP 명세서 부록 A.2 RECOVER 「성공은 분류 자동 재개가 아님」).

#781 확인 실행(10:16~10:24)의 빈틈을 재현한다: 팔이 부품을 쥔 채 PLACE_TABLE_STALE로 실패해 잠긴 뒤 E 자동
복구가 성공했지만, C는 STOPPED로 두었고 START가 다시 오지 않아 분류가 멈췄다. 수신기 가짜는
test_run_lock_514 / test_stop_recovery / test_recover_plan_514에서 가져온다. Gazebo 없음.
"""
from __future__ import annotations

import asyncio

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("action_msgs.msg")
import test_recover_plan_514 as plan  # noqa: E402  (recover_run 도우미)
import test_run_lock_514 as lk  # noqa: E402  (잠금 실행기, 관리 수신기, get_run)
import test_stop_recovery as rec  # noqa: E402  (rclpy 맥락)
import test_tcp_v12 as tcp  # noqa: E402  (TCP 서버 가짜 C, 스냅숏)

from robot_server_package import sort_manager as SM  # noqa: E402

ros = rec.ros          # rclpy 맥락 fixture


class Belt:
    """시작·멈춤 호출을 적어 두는 공급기."""

    def __init__(self):
        self.running = []

    def set_running(self, running):
        self.running.append(running)

    def tick(self, spawn_enabled=True):
        return None


def latched_holding(tmp_path, feeder=None):
    """실행 중 목표가 부품을 쥔 채 PLACE_TABLE_STALE로 실패해 HOLDING_AT_HOME으로 잠긴 수신기(#781 10:16)."""
    backend = lk.LockBackend(sim=True)
    node, events = lk.managed(backend, tmp_path, feeder=feeder)
    lk.fail_goal(node, backend, "PLACE_TABLE_STALE", holding=True)
    assert lk.lock_of(node) == (True, 1, "HOLDING_AT_HOME", 0, True)
    return node, backend, events


def restarts(events):
    """실행 기록의 auto_restart 줄들."""
    return [r for r in events.rows if r["event"] == "auto_restart"]


def run_state(node):
    """(실행 중인지, 실행 번호, epoch)."""
    r = lk.get_run(node)
    return r.active, r.sort_job_id, r.run_epoch


# ---------------------------------------------------------------- 다시 시작함

def test_agent_recovery_restarts_a_running_run_as_a_new_run(ros, tmp_path):
    """AGENT 복구 성공, 복구 전 실행 중: 새 실행 번호·epoch +1로 RUNNING, 벨트 다시 켬, 응답은 복구 결과 그대로."""
    belt = Belt()
    node, _, events = latched_holding(tmp_path, feeder=belt)
    try:
        _, old_job, old_epoch = run_state(node)
        node._seen.add("old-goal")

        reply = plan.recover_run(node, 1, "AGENT", switch=True)
        assert (reply.accepted, reply.reason) == (True, "OBJECT_RELEASED_HOME_REACHED_DATA_DISCARDED")

        active, job, epoch = run_state(node)
        assert active and not node._run_paused and not lk.get_run(node).locked
        assert job and job != old_job and epoch == old_epoch + 1
        assert not node._seen and not node._stop_run_requested.is_set()
        assert belt.running[-1] is True
        [row] = restarts(events)
        assert (row["started"], row["result"], row["lock_id"], row["sort_job_id"], row["run_epoch"],
                row["initiator"]) == (True, "RUN_STARTED", 1, job, epoch, "AGENT")
    finally:
        node.destroy_node()


def test_user_recover_run_restarts_a_running_run(ros, tmp_path):
    """2026-12-17 안 1: ~/recover_run initiator USER 복구 성공, 복구 전 실행 중이면 AGENT와 같이 새 실행으로 RUNNING,
    벨트 다시 켬. 기록 auto_restart에 시작한 쪽 USER가 남는다."""
    belt = Belt()
    node, _, events = latched_holding(tmp_path, feeder=belt)
    try:
        _, old_job, old_epoch = run_state(node)

        reply = plan.recover_run(node, 1, "USER")
        assert (reply.accepted, reply.reason) == (True, "OBJECT_RELEASED_HOME_REACHED_DATA_DISCARDED")

        active, job, epoch = run_state(node)
        assert active and not node._run_paused and not lk.get_run(node).locked
        assert job and job != old_job and epoch == old_epoch + 1
        assert belt.running[-1] is True
        [row] = restarts(events)
        assert (row["started"], row["result"], row["initiator"], row["sort_job_id"]) == (
            True, "RUN_STARTED", "USER", job)
    finally:
        node.destroy_node()


# ---------------------------------------------------------------- 다시 시작하지 않음

def test_tcp_recover_trigger_stays_stopped(ros, tmp_path):
    """~/recover(Trigger, TCP RECOVER) 성공은 안 1 뒤에도 STOPPED, auto_restart 기록 없음(TCP 명세서 부록 A.2)."""
    node, _, events = latched_holding(tmp_path)
    try:
        assert lk.call(node, "recover_run").success
        r = lk.get_run(node)
        assert (r.active, r.sort_job_id, r.locked) == (False, "", False) and node._run_paused
        assert restarts(events) == []
    finally:
        node.destroy_node()


@pytest.mark.parametrize("stop", ["stop_run", "e_stop_run"])
def test_user_stop_before_user_recovery_blocks_the_restart(ros, tmp_path, stop):
    """사용자 정지(~/stop_run, ~/e_stop_run) 뒤 잠긴 실행: USER ~/recover_run 복구는 성공하지만 사용자 정지 요청이
    있었으므로 STOPPED로 두고, 기록에 USER와 STOP_REQUESTED_BEFORE_RECOVERY가 남는다."""
    backend = lk.LockBackend(sim=True)
    node, events = lk.managed(backend, tmp_path)
    try:
        backend.holding_object = True
        lk.call(node, stop)
        assert lk.get_run(node).locked

        assert plan.recover_run(node, 1, "USER").accepted
        assert run_state(node)[:2] == (False, "") and node._run_paused
        [row] = restarts(events)
        assert (row["started"], row["result"], row["initiator"]) == (False, "STOP_REQUESTED_BEFORE_RECOVERY", "USER")
    finally:
        node.destroy_node()


@pytest.mark.parametrize("failure", ["RECOVERY_FAILED", "A_B_DISCARD_FAILED"])
def test_failed_agent_recovery_does_not_restart(ros, tmp_path, failure):
    """AGENT 복구 실패(팔 복구 실패, A/B 비우기 실패): 잠금이 남고 다시 시작하지 않는다."""
    node, backend, events = latched_holding(tmp_path)
    try:
        if failure == "RECOVERY_FAILED":
            backend.recover_error = SM.SortFailure("HOME_TIMEOUT")
        else:
            node._discard_vision_detections = lambda reason: (False, "refused")

        reply = plan.recover_run(node, 1, "AGENT", switch=True)
        assert not reply.accepted and reply.reason.startswith(failure)
        assert lk.get_run(node).locked and not lk.get_run(node).active and node._run_paused
        assert restarts(events) == []
    finally:
        node.destroy_node()


@pytest.mark.parametrize("case", ["LOCK_CHANGED", "AUTO_RECOVERY_NOT_ALLOWED"])
def test_refused_agent_recovery_does_not_restart(ros, tmp_path, case):
    """AGENT 거부(잠금 번호 다름, 자동 복구 허용 안 됨): 팔은 움직이지 않고 다시 시작하지 않는다."""
    node, backend, events = latched_holding(tmp_path)
    try:
        lock_id = 1
        if case == "LOCK_CHANGED":
            lock_id = 7
        else:
            backend.sim_poses = None          # 손이 비었는지 확인할 수 없음: HOLDING_AT_HOME은 자동 후보가 아님

        reply = plan.recover_run(node, lock_id, "AGENT", switch=True)
        assert (reply.accepted, reply.reason) == (False, case)
        assert "recover_home" not in backend.calls
        assert lk.get_run(node).locked and not lk.get_run(node).active
        assert restarts(events) == []
    finally:
        node.destroy_node()


def test_user_stop_before_recovery_blocks_the_restart(ros, tmp_path):
    """사용자 ~/stop_run이 부품을 쥔 HOME에서 잠김(자동 후보): AGENT 복구는 성공하지만 사용자 정지 요청이 있었으므로
    STOPPED로 둔다."""
    backend = lk.LockBackend(sim=True)
    node, events = lk.managed(backend, tmp_path)
    try:
        backend.holding_object = True
        assert lk.call(node, "stop_run").message == "HOLDING_OBJECT_AT_HOME: E_STOP_LATCHED_USE_RECOVER"

        assert plan.recover_run(node, 1, "AGENT", switch=True).accepted
        assert run_state(node)[:2] == (False, "")
        [row] = restarts(events)
        assert (row["started"], row["result"]) == (False, "STOP_REQUESTED_BEFORE_RECOVERY")
    finally:
        node.destroy_node()


def test_no_run_before_recovery_blocks_the_restart(ros, tmp_path):
    """복구 전에 실행이 없던 잠금(실행 번호 빔): AGENT 복구는 성공하지만 실행을 새로 만들지 않는다."""
    node, _, events = latched_holding(tmp_path)
    try:
        node._job_id = ""                     # 실행이 없던 잠금 대역

        assert plan.recover_run(node, 1, "AGENT", switch=True).accepted
        assert run_state(node)[:2] == (False, "")
        [row] = restarts(events)
        assert (row["started"], row["result"]) == (False, "NOT_RUNNING_BEFORE_RECOVERY")
    finally:
        node.destroy_node()


def test_purge_only_retry_follows_the_same_rule(ros, tmp_path):
    """A/B 비우기만 남은 잠금(PURGE_FAILED)은 사용자 ~/stop_run에서만 생기는 자동 후보다. 같은 규칙에 따라 AGENT
    재시도가 성공해도 사용자 정지 요청 때문에 STOPPED로 둔다."""
    node, _, events = plan.purge_lock(tmp_path)
    try:
        node._discard_vision_detections = lambda reason: (True, "ok")

        reply = plan.recover_run(node, 1, "AGENT", switch=True)
        assert (reply.accepted, reply.reason) == (True, "A_B_DATA_DISCARDED")
        assert run_state(node)[:2] == (False, "")
        [row] = restarts(events)
        assert (row["started"], row["result"]) == (False, "STOP_REQUESTED_BEFORE_RECOVERY")
    finally:
        node.destroy_node()


def test_restart_failure_is_logged_and_the_run_stays_stopped(ros, tmp_path):
    """복구 뒤 다시 시작이 실패(벨트 켜기 예외): 응답은 복구 성공 그대로, 실행은 STOPPED, 실패가 기록된다."""
    class FailingBelt(Belt):
        """멈춤과 첫 켜기는 되고, 그다음 켜기는 실패하는 공급기."""

        def set_running(self, running):
            if running and True in self.running:
                raise RuntimeError("belt service down")
            self.running.append(running)

    node, _, events = latched_holding(tmp_path, feeder=FailingBelt())
    try:
        reply = plan.recover_run(node, 1, "AGENT", switch=True)
        assert (reply.accepted, reply.reason) == (True, "OBJECT_RELEASED_HOME_REACHED_DATA_DISCARDED")
        assert run_state(node)[:2] == (False, "") and node._run_paused
        [row] = restarts(events)
        assert row["started"] is False and row["result"].startswith("START_FAILED: RuntimeError")
    finally:
        node.destroy_node()


def test_user_start_run_is_unchanged(ros, tmp_path):
    """~/start_run 응답은 그대로: 실행 중이면 ALREADY_RUNNING, 잠김이면 HOLDING_OBJECT_USE_RECOVER."""
    node, backend, _ = latched_holding(tmp_path)
    try:
        reply = lk.call(node, "start_run")
        assert (reply.success, reply.message) == (False, "HOLDING_OBJECT_USE_RECOVER")
        assert plan.recover_run(node, 1, "AGENT", switch=True).accepted
        reply = lk.call(node, "start_run")
        assert (reply.success, reply.message) == (True, "ALREADY_RUNNING")
    finally:
        node.destroy_node()


# ---------------------------------------------------------------- TCP 서버가 다시 시작을 읽음

def test_tcp_snapshot_is_running_after_the_agent_restart(ros, tmp_path):
    """TCP 서버는 잠김 동안 RECOVERY_REQUIRED(STOP, RECOVER)를 보이고, AGENT 복구 뒤 다시 시작하면 C의 get_run을
    읽어 RUNNING·allowed ["STOP"]·새 실행 번호를 보인다."""
    node, _, _ = latched_holding(tmp_path)

    class CRun(tcp.FakeRunControl):
        """GET_RUN이 진짜 C 응답인 TCP 실행 제어."""

        def call(self, action, timeout_s=8.0):
            if action == "GET_RUN":
                return lk.get_run(node)
            return super().call(action, timeout_s)

    async def body(server, run, connect):
        a = await connect()
        snapshot = await tcp.snapshot_of(a)
        assert (snapshot["run_state"], snapshot["allowed"]) == ("RECOVERY_REQUIRED", ["STOP", "RECOVER"])

        assert plan.recover_run(node, 1, "AGENT", switch=True).accepted
        for _ in range(40):
            snapshot = await tcp.snapshot_of(a)
            if snapshot["run_state"] == "RUNNING":
                break
            await asyncio.sleep(0.05)
        assert (snapshot["run_state"], snapshot["allowed"]) == ("RUNNING", ["STOP"])
        assert snapshot["sort_job_id"] == node._job_id and snapshot["run_epoch"] == node._epoch

    try:
        asyncio.run(tcp.with_server(body, tmp_path, CRun()))
    finally:
        node.destroy_node()
