"""#503 executor bundle (A decision 2026-11-30): gripper-jam minimum set (#410 가·다·나, #477 ③·④) and #482
P3 (stale track message at goal start) and P6 (part supply failure does not stop the run).

Each test reproduces a failure of the code before #503 (9077f8a). Executor tests reuse the fake world of
test_track_stream_tracker, receiver tests the fake backend of test_stop_recovery. No Gazebo, no controllers.
"""
from __future__ import annotations

import subprocess
from types import SimpleNamespace

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("action_msgs.msg")
import test_stop_recovery as rec  # noqa: E402  (receiver fakes)
import test_track_stream_tracker as base  # noqa: E402  (fake world, arm and goals)

from robot_server_package import contact_closer as CC  # noqa: E402
from robot_server_package import sort_manager as SM  # noqa: E402
from robot_server_package.track_stream_tracker import TrackStreamTracker  # noqa: E402

NEW = base.NEW
SEC = base.SEC
ros = rec.ros          # rclpy context fixture for the receiver tests


# ---------------------------------------------------------------- 가: moving close capped, watched while settling

class SettlingTrajectory:
    """Trajectory action client whose goal ends at once; the joints then reach the last point only after
    `spins` node spins (the settle wait in pick_bolt_demo Arm.follow)."""

    def __init__(self, arm, spins):
        self.arm, self.spins, self.target, self.left = arm, spins, None, 0

    def send_goal_async(self, goal):
        self.target = np.asarray(goal.trajectory.points[-1].positions, dtype=float)
        self.left = self.spins
        return base.FakeFuture(base.FakeHandle(self.arm, "trajectory"))

    def step(self):
        """One spin: the joints move linearly to the target and get there at the last spin."""
        if self.target is None or self.left <= 0:
            return
        q = np.array([self.arm.state[j] for j in self.arm.demo_joints])
        q = q + (self.target - q) / self.left
        self.left -= 1
        self.arm.state.update(zip(self.arm.demo_joints, q))


def demo_arm_with_settle(ex, world, monkeypatch, spins=10):
    """Replace the fake arm by the real pick_bolt_demo Arm class (its follow and settle loop) on a
    settling trajectory client; the arm is connected through the executor as in Gazebo."""
    demo = ex.demo
    arm = demo.Arm.__new__(demo.Arm)
    arm.node, arm.demo_joints = ex.node, list(demo.JOINTS)
    arm.state = dict(zip(demo.JOINTS, ex.arm.q))
    arm.state[demo.GRIPPER_JOINT] = .745            # M3 fingers stopped on the bolt (contact)
    arm.trajectory = SettlingTrajectory(arm, spins)

    def spin_once(node, timeout_sec=0):
        arm.trajectory.step()
        world.advance(.05)

    fake = SimpleNamespace(spin_once=spin_once, spin_until_future_complete=lambda node, future, timeout_sec=0: None)
    monkeypatch.setattr(demo, "rclpy", fake)
    monkeypatch.setattr(NEW, "rclpy", fake)
    monkeypatch.setattr(demo, "Arm", lambda node: arm)
    ex.arm = None
    ex._ensure_arm_home()
    return arm


def test_ga_watch_runs_while_the_arm_settles(monkeypatch):
    """가 (#410 track 8): the moving-close watch keeps running in the settle wait after a follow, so a
    contact stall is re-commanded there (before #503 the wait spun without the watch, nothing was sent)."""
    ex, world = base.make(NEW, moving=True, monkeypatch=monkeypatch)
    arm = demo_arm_with_settle(ex, world, monkeypatch)
    sent = []
    ex._start_grip = lambda position=None: sent.append(position)
    ex._grip_watch = (ex._closer("BOLT_A"), None)
    target = arm.trajectory.arm.state.copy()
    path = [np.array([target[j] for j in ex.demo.JOINTS]) + .01]
    ex._follow(path, .32)
    assert sent == [pytest.approx(.750)]
    assert ex._grip_watch is None and ex.grip_outcome["trigger"] == "stall"


def test_ga_moving_pick_first_close_is_the_cap(monkeypatch):
    """가: in a whole moving-belt pick the first close command is the M6 cap 0.663, never 0.8."""
    ex, world = base.make(NEW, moving=True, track=True, world_kw={"belt_y_mps": .01}, monkeypatch=monkeypatch)
    widths = []
    start = ex._start_grip
    ex._start_grip = lambda position=None: (widths.append(position), start(position))[1]
    result, _ = base.run_pick(ex, world, base.goal(world))
    assert result[0] == "ok", result
    assert CC.CLOSE_TARGET not in widths
    assert pytest.approx(CC.cap_for(6.)) in widths


# ---------------------------------------------------------------- 다: stuck after the release over the bin

def stuck_pick(monkeypatch, *, track=True):
    """Moving pick whose bolt stays in the fingers when they open (#346/#410): (executor, world, result)."""
    ex, world = base.make(NEW, moving=True, track=track, world_kw={"belt_y_mps": .01}, monkeypatch=monkeypatch)
    world.release = lambda: None
    result, _ = base.run_pick(ex, world, base.goal(world))
    return ex, world, result


@pytest.mark.parametrize("track", [True, False])
def test_da_part_left_in_the_fingers_is_stuck_not_released(monkeypatch, track):
    """다: the release opened but the part is still at the fingertips over the bin: PART_STUCK_IN_GRIPPER
    and the hand still counts as holding (before #503: BIN_ARRIVAL_UNCONFIRMED and holding cleared)."""
    ex, world, result = stuck_pick(monkeypatch, track=track)
    assert result == ("SortFailure", "PART_STUCK_IN_GRIPPER")
    assert ex.holding_object and not ex._released_empty


def test_da_stuck_part_is_not_opened_on_the_way_home(monkeypatch):
    """다: after the stuck failure the arm goes home with the gripper as it is (no opening at home)."""
    ex, world, result = stuck_pick(monkeypatch)
    assert result[1] == "PART_STUCK_IN_GRIPPER"
    release = max(i for i, e in enumerate(ex.arm.log) if e == ("grip", NEW.RELEASE_OPEN_RAD))
    assert ex.arm.log[-1] == base.home_entry(ex)
    assert not [e for e in ex.arm.log[release + 1:] if e[0] in ("grip", "start_grip")]


def test_da_part_that_fell_outside_the_bin_stays_unconfirmed(monkeypatch):
    """다: a part that left the fingers but missed the bin is still BIN_ARRIVAL_UNCONFIRMED (not stuck)."""
    ex, world = base.make(NEW, moving=True, track=True, world_kw={"belt_y_mps": .01}, monkeypatch=monkeypatch)

    def release():
        world.attached = None
        world.dropped = np.array([.60, .17, .03])     # on the floor beside the bin, far from the fingers
    world.release = release
    result, _ = base.run_pick(ex, world, base.goal(world))
    assert result == ("SortFailure", "BIN_ARRIVAL_UNCONFIRMED")
    assert not ex.holding_object


# ---------------------------------------------------------------- 나: latch after a failure while holding

class Feeder:
    """Part feeder stand-in: records belt commands; tick returns or raises what the test sets."""

    def __init__(self):
        self.belt, self.ticks, self.report, self.error = [], 0, None, None

    def set_running(self, running):
        self.belt.append(running)

    def tick(self, spawn_enabled=True):
        self.ticks += 1
        if self.error is not None:
            raise self.error
        return self.report


def managed(backend, tmp_path, feeder=None):
    """Managed receiver with a recording event log and an optional feeder; run started."""
    from std_srvs.srv import Trigger
    events = rec.Records()
    node = SM.SortGoalReceiver(f"/sort_part_test_503_{rec.uuid.uuid4().hex[:8]}", backend,
                               tmp_path / "run.sqlite", feeder, events)
    node._start_timer.cancel()
    node._home_checked = True
    assert node._start_run(None, Trigger.Response()).message == "RUN_STARTED"
    return node, events


def failing_plan(backend, reason, holding):
    """Backend plan: the goal fails with `reason`, leaving holding_object as given."""
    def plan(cancel, home_after_cancel, *rest):
        backend.holding_object = holding
        raise SM.SortFailure(reason)
    return plan


@pytest.mark.parametrize("reason", ["PART_STUCK_IN_GRIPPER", "ARM_TRACKING_ERROR", "PART_LEFT_PICK_REGION"])
def test_na_failure_while_holding_latches_and_stops_the_belt(ros, tmp_path, reason):
    """나 (#410 tracks 5·8·9): a failed goal that ends holding a part latches like an e-stop, stops the belt
    and rejects the next goal (before #503 only cancel, stop_run and the start check latched)."""
    from rclpy.action import GoalResponse
    backend, feeder = rec.FakeBackend(), Feeder()
    node, events = managed(backend, tmp_path, feeder)
    try:
        backend.plan = failing_plan(backend, reason, holding=True)
        result = node._execute(rec.FakeHandle(rec.managed_request(node)))
        assert (result.status, result.reason) == ("FAILED", reason)
        assert node._estop_latched and node._run_paused and feeder.belt[-1] is False
        assert node._goal_request(rec.managed_request(node)) == GoalResponse.REJECT
        assert [r["reason"] for r in events.rows if r["event"] == "holding_latched"] == [f"failure:{reason}"]
    finally:
        node.destroy_node()


def test_na_failure_with_empty_hand_does_not_latch(ros, tmp_path):
    """나: a failure with an empty hand keeps the run going (no latch, belt untouched)."""
    backend, feeder = rec.FakeBackend(), Feeder()
    node, _ = managed(backend, tmp_path, feeder)
    try:
        belt = list(feeder.belt)
        backend.plan = failing_plan(backend, "MISSED", holding=False)
        assert node._execute(rec.FakeHandle(rec.managed_request(node))).reason == "MISSED"
        assert not node._estop_latched and not node._run_paused and feeder.belt == belt
    finally:
        node.destroy_node()


# ---------------------------------------------------------------- ③: ~/recover checks the hand is empty

def part_at_fingertips(ex, name="part_supply_x_3", offset=(0., 0., .005)):
    """Simulation poses with one part kept at the fingertips wherever the arm goes (a stuck bolt)."""
    def poses():
        tip = ex.demo.forward(ex.chain, ex.arm.q)[:3, 3] - [0., 0., ex.demo.FINGER_REACH]
        return {name: (tip + offset, base.AXIS_X), "part_00": (np.array([.40, -.30, .10]), base.AXIS_X)}
    return poses


def test_recover_fails_while_a_part_is_still_in_the_gripper(monkeypatch):
    """③: recover_home with a part still at the fingertips at home raises PART_STILL_IN_GRIPPER and keeps
    holding_object (before #503 it returned and the receiver answered OBJECT_RELEASED...)."""
    ex, world = base.make(NEW, track=True, monkeypatch=monkeypatch)
    ex.sim_poses = part_at_fingertips(ex)
    with pytest.raises(NEW.SortFailure, match="PART_STILL_IN_GRIPPER"):
        ex.recover_home()
    assert ex.holding_object and np.allclose(ex.arm.q, NEW.HOME_JOINTS)


def test_recover_succeeds_with_an_empty_hand(monkeypatch):
    """③: no part near the fingertips at home: recover_home ends normally."""
    ex, world = base.make(NEW, track=True, monkeypatch=monkeypatch)
    ex.recover_home()
    assert np.allclose(ex.arm.q, NEW.HOME_JOINTS) and not ex.holding_object


def test_receiver_recover_does_not_report_a_release_when_stuck(ros, tmp_path, monkeypatch):
    """③: through the receiver, a stuck part makes ~/recover answer failure and keep the latch."""
    from std_srvs.srv import Trigger
    ex, world = base.make(NEW, track=True, monkeypatch=monkeypatch)
    ex.sim_poses = part_at_fingertips(ex)
    node = SM.SortGoalReceiver(f"/sort_part_test_503_{rec.uuid.uuid4().hex[:8]}", ex, tmp_path / "run.sqlite")
    try:
        node._start_timer.cancel()
        node._estop_latched = True
        node._discard_vision_detections = lambda reason: (True, "ok")
        reply = node._recover_run(None, Trigger.Response())
        assert not reply.success and "PART_STILL_IN_GRIPPER" in reply.message
        assert node._estop_latched and node._recovery_required
    finally:
        node.destroy_node()


# ---------------------------------------------------------------- ④: simulation-only stuck part removal

class StuckBackend(rec.FakeBackend):
    """Fake backend with simulation poses: a stuck part that can be removed."""

    def __init__(self, stuck=("part_supply_x_3", .004)):
        super().__init__()
        self.sim_poses, self.stuck, self.removed = (lambda: {}), stuck, []

    def stuck_part(self):
        return self.stuck

    def remove_sim_part(self, name):
        self.removed.append(name)
        self.stuck = None


def test_sim_remove_service_only_with_simulation_poses(ros, tmp_path):
    """④: the removal service exists only when the backend has simulation poses (never on a real robot)."""
    with_sim, _ = managed(StuckBackend(), tmp_path / "a")
    without, _ = managed(rec.FakeBackend(), tmp_path / "b")
    try:
        assert any(s.srv_name.endswith("/sim_remove_stuck_part") for s in with_sim.services)
        assert not any(s.srv_name.endswith("/sim_remove_stuck_part") for s in without.services)
    finally:
        with_sim.destroy_node()
        without.destroy_node()


def test_sim_remove_needs_the_latch_and_records_a_human_recovery(ros, tmp_path):
    """④: refused unless latched; when latched it removes the stuck part, records a human recovery and
    keeps the latch (~/recover still needed); a second call finds nothing."""
    from std_srvs.srv import Trigger
    backend = StuckBackend()
    node, events = managed(backend, tmp_path)
    try:
        assert node._sim_remove_stuck_part(None, Trigger.Response()).message == "E_STOP_REQUIRED"
        assert backend.removed == []
        node._estop_latched = True
        reply = node._sim_remove_stuck_part(None, Trigger.Response())
        assert (reply.success, reply.message) == (True, "SIM_STUCK_PART_REMOVED_USE_RECOVER")
        assert backend.removed == ["part_supply_x_3"] and node._estop_latched
        row = next(r for r in events.rows if r["event"] == "sim_stuck_part_removed")
        assert row["recovery_kind"] == "human" and row["sim_only"] and row["part"] == "part_supply_x_3"
        assert node._sim_remove_stuck_part(None, Trigger.Response()).message == "NO_STUCK_PART"
    finally:
        node.destroy_node()


def test_executor_removes_the_part_and_forgets_its_pose(monkeypatch):
    """④: remove_sim_part calls Gazebo's remove service with an argument list and drops the cached pose, so
    the ③ check does not see the removed part again; a refused removal raises."""
    calls = []
    poses = NEW.SimPoses.__new__(NEW.SimPoses)
    from threading import Lock
    poses._lock, poses._poses = Lock(), {"part_supply_x_3": (np.zeros(3), (1., 0., 0., 0.))}
    ex, _ = base.make(NEW, track=True, monkeypatch=monkeypatch)
    ex.sim_poses = poses
    reply = ["data: true"]
    monkeypatch.setattr(NEW.subprocess, "run",
                        lambda args, **kw: (calls.append((args, kw)), SimpleNamespace(stdout=reply[0]))[1])
    ex.remove_sim_part("part_supply_x_3")
    assert calls[0][0][:3] == ["gz", "service", "-s"] and 'name: "part_supply_x_3" type: MODEL' in calls[0][0]
    assert "shell" not in calls[0][1] and poses() == {}
    reply[0] = "data: false"
    with pytest.raises(NEW.SortFailure, match="SIM_REMOVE_REFUSED"):
        ex.remove_sim_part("part_00")


def test_stuck_part_found_after_removal_is_gone(monkeypatch):
    """④→③: with the stuck part removed from the simulation poses, recover_home succeeds."""
    ex, world = base.make(NEW, track=True, monkeypatch=monkeypatch)
    stuck = part_at_fingertips(ex)
    removed = set()
    ex.sim_poses = lambda: {k: v for k, v in stuck().items() if k not in removed}
    assert ex.stuck_part()[0] == "part_supply_x_3"
    removed.add("part_supply_x_3")
    ex.recover_home()
    assert ex.stuck_part() is None


# ---------------------------------------------------------------- P3: stale cached message at goal start

def stale_first(monkeypatch, stale_track, gap_s):
    """Track-mode goal whose cached message (captured gap_s before the goal) is `stale_track`."""
    ex, world = base.make(NEW, track=True, monkeypatch=monkeypatch)
    world.advance(.05)
    ex._last_track_message = base.frame(world.ns, [stale_track(world)])
    world.idle(gap_s)
    return ex, world, base.goal(world)


def test_p3_stale_other_class_frame_does_not_fail_the_goal(monkeypatch):
    """P3 (#482 F3/F4): a cached frame from before the capture where A briefly called the track BOLT_A does
    not end a BOLT_B goal with TRACK_CLASS_MISMATCH; frames from the capture on decide."""
    ex, world, g = stale_first(monkeypatch, lambda w: base.track(cls="BOLT_A", pos=tuple(w.part() * 1000.)), .4)
    result = ex.execute(g, lambda stage: None, lambda: False)
    assert result > g.capture_stamp_ns


def test_p3_stale_far_frame_does_not_jump(monkeypatch):
    """P3 (#482 F8): a cached frame 3 s before the capture and 34 mm away is not compared for a jump."""
    def far(w):
        return base.track(pos=tuple((w.part() - [0., .034, 0.]) * 1000.))
    ex, world, g = stale_first(monkeypatch, far, 3.)
    result = ex.execute(g, lambda stage: None, lambda: False)
    assert result > g.capture_stamp_ns


def test_p3_other_class_after_the_capture_still_fails():
    """P3: a different class in a frame at or after the goal capture is still TRACK_CLASS_MISMATCH."""
    clock = base.Clock()
    t = TrackStreamTracker("7", "BOLT_B", clock, judge_from_ns=clock.ns)
    t.on_message(base.frame(clock.ns - SEC, [base.track(cls="BOLT_A")]))
    assert not t.failed
    t.on_message(base.frame(clock.ns, [base.track(cls="BOLT_A")]))
    assert base.reason(t.pose) == "TRACK_CLASS_MISMATCH"


@pytest.mark.parametrize("gap_s, failed", [(.6, False), (.4, True)])
def test_p3_jump_reference_restarts_after_a_long_gap(gap_s, failed):
    """P3: two frames more than 0.5 s apart restart the jump reference; within 0.5 s a 30 mm step is still
    TRACK_JUMP."""
    clock = base.Clock()
    t = TrackStreamTracker("7", "BOLT_B", clock)
    t.on_message(base.frame(clock.ns, [base.track(pos=(550., 100., 100.))]))
    clock.ns += int(gap_s * SEC)
    t.on_message(base.frame(clock.ns, [base.track(pos=(550., 130., 100.))]))
    assert t.failed is failed
    if not failed:
        assert np.allclose(t.pose()[0], [.55, .13, .10])


# ---------------------------------------------------------------- P6: part supply failure keeps the run

feeder_module = pytest.importorskip("robot_server_package.gazebo_part_feeder")


def bare_feeder(monkeypatch, fail):
    """GazeboPartFeeder without Gazebo: inlet always clear, gz create fails while `fail[0]` is true."""
    F = feeder_module
    feeder = F.GazeboPartFeeder.__new__(F.GazeboPartFeeder)
    feeder.models = base.ROOT / "simulation" / "models"
    feeder.inlet = SimpleNamespace(snapshot=dict, snapshot_stamped=lambda: ({}, None), clear=lambda previous: True)
    feeder.run, feeder.index, feeder.previous, feeder.next_spawn = "r", 0, None, 0.
    feeder.interval, feeder.bin_entered, feeder.spawn_failures = 20., {}, 0
    feeder.spawned, feeder.nut_counted, feeder.nut_arrivals = {}, set(), []   # #515 너트 개수 상태
    feeder.inlet.sim_now_ns = lambda: 0             # #690 공급 시계: 시뮬 시각 0에 멈춰 있음
    feeder.last_sim_s, feeder.waiting_for_clock = None, False

    def gz(*args):
        if fail[0]:
            raise subprocess.CalledProcessError(1, ["gz", *args], stderr="Host unreachable")
        return "data: true"
    monkeypatch.setattr(F, "gz", gz)
    return feeder


def test_p6_failed_spawn_is_retried_then_skipped(monkeypatch):
    """P6: the first failed create is retried soon at the same index; the third failure skips that part
    (next index, the inlet no longer waits for it) and the next create goes on (before #503: raised)."""
    F = feeder_module
    fail = [True]
    feeder = bare_feeder(monkeypatch, fail)
    first = feeder.tick()
    assert (first["attempt"], first["skipped"], feeder.index) == (1, False, 0)
    assert "CalledProcessError" in first["error"] and first["name"] == "part_supply_r_0"
    feeder.next_spawn = 0.
    assert feeder.tick()["attempt"] == 2
    feeder.next_spawn = 0.
    third = feeder.tick()
    assert (third["attempt"], third["skipped"], feeder.index, feeder.previous) == (F.SPAWN_ATTEMPTS, True, 1, None)
    fail[0] = False
    feeder.next_spawn = 0.
    assert feeder.tick() is None and feeder.index == 2 and feeder.previous == "part_supply_r_1"


def test_p6_one_failure_then_success_keeps_the_part(monkeypatch):
    """P6: a create that fails once and then works keeps the same part (index) and resets the count."""
    fail = [True]
    feeder = bare_feeder(monkeypatch, fail)
    assert feeder.tick()["attempt"] == 1
    fail[0] = False
    feeder.next_spawn = 0.
    assert feeder.tick() is None and feeder.index == 1 and feeder.spawn_failures == 0


@pytest.mark.parametrize("mode", ["report", "raise"])
def test_p6_supply_failure_does_not_stop_the_run(ros, tmp_path, mode):
    """P6 (#482 ④): a failed spawn (reported or raised by the feeder) is logged and recorded; the run is not
    stopped and no e-stop is latched (before #503 any feeder exception called stop_run)."""
    feeder = Feeder()
    node, events = managed(rec.FakeBackend(), tmp_path, feeder)
    try:
        if mode == "report":
            feeder.report = {"index": 4, "model": "bolt_m6x40", "attempt": 1, "skipped": False, "error": "x"}
        else:
            feeder.error = RuntimeError("Gazebo create failed: timed out")
        job = node._job_id
        node._feed()
        assert node._job_id == job and not node._run_paused and not node._estop_latched
        assert not node._recovery_required and feeder.belt[-1] is True
        row = next(r for r in events.rows if r["event"] == "part_supply_error")
        assert ("model" in row) if mode == "report" else ("timed out" in row["error"])
    finally:
        node.destroy_node()
