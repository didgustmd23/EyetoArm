"""Track stream tracker and executor pose source tests (no Gazebo, no controllers).

Tracker tests use fake TrackStateArray objects and need no ROS. Executor tests need
rclpy and the robot model (xacro) and run the real kinematics against a fake arm,
fake clock and fake world; they are skipped without ROS.
"""
from __future__ import annotations

import importlib.util
import io
import json
import math
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parents[2]
sys.path.insert(0, str(PACKAGE))

from robot_server_package.track_stream_tracker import (  # noqa: E402
    SimExecutionFeedback, SimTruthLog, TrackFailure, TrackStreamTracker, yaw_quaternion)

SEC = 1_000_000_000


# ---------------------------------------------------------------- fake messages

def track(tid="7", cls="BOLT_B", pos=(550., 100., 100.), vel=(0., 0., 0.), yaw=0., state="VISIBLE",
          camera="link", source="TRACK"):
    """Fake TrackState (mm, deg)."""
    return SimpleNamespace(part_track_id=tid, part_class=cls, state=state, position_mm=list(pos),
                           velocity_mm_per_s=list(vel), velocity_source=source, axis_yaw_deg=yaw,
                           length_mm=40., last_hit_camera=camera, confirmed=True)


def frame(stamp_ns, tracks, *, kind="frame", run="run-A", epoch=1, belt=0., handoff=True):
    """Fake TrackStateArray."""
    return SimpleNamespace(kind=kind, run_id=run, tracker_epoch=epoch, capture_stamp_ns=stamp_ns,
                           belt_velocity_mm_per_s=belt, handoff_on=handoff, tracks=list(tracks))


class Clock:
    """Settable SIM clock (ns)."""

    def __init__(self, ns=10 * SEC):
        self.ns = ns

    def __call__(self):
        return self.ns


def tracker(clock, tid="7", cls="BOLT_B"):
    return TrackStreamTracker(tid, cls, clock)


def reason(call):
    """Failure reason of a call."""
    with pytest.raises(TrackFailure) as err:
        call()
    return str(err.value)


# ---------------------------------------------------------------- tracker

def test_selects_by_track_id_among_same_class():
    """Two BOLT_B tracks: the goal's part_track_id decides, not the class."""
    clock = Clock()
    t = tracker(clock, "8")
    t.on_message(frame(clock.ns, [track("7", pos=(500., 0., 100.)), track("8", pos=(600., 50., 100.))]))
    assert np.allclose(t.pose()[0], [.6, .05, .1])


@pytest.mark.parametrize("tid", ["", None])
def test_missing_track_id(tid):
    """Empty part_track_id is TRACK_ID_MISSING."""
    assert reason(lambda: TrackStreamTracker(tid, "BOLT_B", Clock())) == "TRACK_ID_MISSING"


def test_not_found_and_lost():
    """Never seen is TRACK_NOT_FOUND; seen then missing from a frame is TRACK_LOST."""
    clock = Clock()
    t = tracker(clock)
    t.on_message(frame(clock.ns, [track("9")]))
    assert reason(t.pose) == "TRACK_NOT_FOUND"
    t.on_message(frame(clock.ns + 1, [track("7")]))
    t.on_message(frame(clock.ns + 2, [track("9")]))
    assert reason(t.pose) == "TRACK_LOST"


def test_class_mismatch_and_unknown_class():
    """A known different class fails; an empty class (A unknown) is accepted."""
    clock = Clock()
    t = tracker(clock)
    t.on_message(frame(clock.ns, [track(cls="BOLT_A")]))
    assert reason(t.pose) == "TRACK_CLASS_MISMATCH"
    u = tracker(clock)
    u.on_message(frame(clock.ns, [track(cls="")]))
    assert np.allclose(u.pose()[0], [.55, .1, .1])


@pytest.mark.parametrize("message", [
    frame(0, [], kind="reset"),
    frame(0, [], kind="marker"),
    frame(10 * SEC + 1, [track()], epoch=2),
    frame(10 * SEC + 1, [track()], run="run-B"),
])
def test_reset_marker_epoch_run_change_lose_track(message):
    """reset, run end, tracker_epoch change or run change after use: TRACK_LOST."""
    clock = Clock()
    t = tracker(clock)
    t.on_message(frame(clock.ns, [track()]))
    t.on_message(message)
    assert reason(t.pose) == "TRACK_LOST"


def test_prediction_to_now_and_velocity_none():
    """Position is predicted to now from the track velocity; velocity_source NONE predicts nothing."""
    clock = Clock()
    t = tracker(clock)
    t.on_message(frame(clock.ns, [track(vel=(0., 20., 0.))]))
    clock.ns += SEC // 4
    xyz, _, now = t.pose()
    assert now == clock.ns and np.allclose(xyz, [.55, .105, .1])
    assert np.allclose(t.recent_motion()[1], [0., .02])
    u = tracker(clock)
    u.on_message(frame(clock.ns, [track(vel=(0., 20., 0.), source="NONE")]))
    clock.ns += SEC // 4
    assert np.allclose(u.velocity(), 0.) and np.allclose(u.pose()[0], [.55, .1, .1])


def test_stale():
    """Capture older than 500 ms is TRACK_STALE (500 ms itself is not)."""
    clock = Clock()
    t = tracker(clock)
    t.on_message(frame(clock.ns, [track()]))
    clock.ns += SEC // 2
    t.pose()
    clock.ns += 1
    assert reason(t.pose) == "TRACK_STALE"


def test_jump():
    """New position more than 25 mm from the previous prediction is TRACK_JUMP."""
    clock = Clock()
    t = tracker(clock)
    t.on_message(frame(clock.ns, [track(pos=(550., 100., 100.))]))
    t.on_message(frame(clock.ns + 1, [track(pos=(550., 124.9, 100.))]))
    t.pose()
    t.on_message(frame(clock.ns + 2, [track(pos=(550., 150.1, 100.))]))
    assert reason(t.pose) == "TRACK_JUMP"


def test_old_frame_ignored():
    """A frame not newer than the last one is ignored."""
    clock = Clock()
    t = tracker(clock)
    t.on_message(frame(clock.ns, [track(pos=(550., 100., 100.))]))
    t.on_message(frame(clock.ns - 1, [track(pos=(550., 110., 100.))]))
    assert np.allclose(t.pose()[0], [.55, .1, .1])


def test_invalid_values():
    """Non-finite position is TRACK_INVALID."""
    clock = Clock()
    t = tracker(clock)
    t.on_message(frame(clock.ns, [track(pos=(float("nan"), 0., 100.))]))
    assert reason(t.pose) == "TRACK_INVALID"


def test_unknown_axis():
    """NaN yaw (A does not know the axis): position still usable, axis from the last known yaw;
    with none, a static pose has no orientation and the moving calls fail TRACK_AXIS_UNKNOWN."""
    clock = Clock()
    t = tracker(clock)
    t.on_message(frame(clock.ns, [track(yaw=float("nan"))]))
    xyz, q, _ = t.pose()
    assert q is None and np.allclose(xyz, [.55, .1, .1])
    assert reason(lambda: t.pose(require_axis=True)) == "TRACK_AXIS_UNKNOWN"
    assert reason(t.recent_motion) == "TRACK_AXIS_UNKNOWN"
    t.on_message(frame(clock.ns + 1, [track(yaw=30.)]))
    t.on_message(frame(clock.ns + 2, [track(yaw=float("nan"))]))
    assert t.recent_motion()[0][1] == yaw_quaternion(math.radians(30.))


@pytest.mark.parametrize("dy, ok", [(24.9, True), (25.1, False)])
def test_observation_boundary(dy, ok):
    """Goal observation vs track predicted to the goal capture time: 25 mm limit."""
    clock = Clock()
    t = tracker(clock)
    t.on_message(frame(clock.ns, [track(pos=(550., 100., 100.), vel=(0., 20., 0.))]))
    capture = clock.ns - SEC   # 20 mm earlier along +y
    observed = [.55, .080 + dy / 1000., .1]
    if ok:
        t.check_observation(observed, capture)
    else:
        assert reason(lambda: t.check_observation(observed, capture)) == "PART_NOT_AT_OBSERVATION"


def test_quaternion_axis_and_fold():
    """Quaternion z axis is the bolt axis; a 180 degree flip is folded back to the first yaw."""
    def axis(q):
        w, x, y, z = q
        return np.array([2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)])

    for deg in (-89., 0., 30., 89.):
        a = axis(yaw_quaternion(math.radians(deg)))
        assert np.allclose(a, [math.cos(math.radians(deg)), math.sin(math.radians(deg)), 0.], atol=1e-9)
    clock = Clock()
    t = tracker(clock)
    t.on_message(frame(clock.ns, [track(yaw=-89.)]))
    first = axis(t.pose()[1])
    t.on_message(frame(clock.ns + 1, [track(yaw=89.)]))
    second = axis(t.pose()[1])
    assert np.dot(first, second) > .99


def test_stationary_uses_measured_track_only():
    """Track mode stationary check: 3 mm on the measured position; A belt speed noise is ignored."""
    clock = Clock()
    t = tracker(clock)
    t.on_message(frame(clock.ns, [track(pos=(550., 100., 100.))]))
    still = t.measured_position()
    t.on_message(frame(clock.ns + 1, [track(pos=(550., 102.9, 100.))]))
    t.check_stationary(still)
    t.on_message(frame(clock.ns + 2, [track(pos=(550., 103.1, 100.))]))
    assert reason(lambda: t.check_stationary(still)) == "PART_MOVED"
    u = tracker(clock)
    u.on_message(frame(clock.ns, [track()], belt=7.9))   # p99 of A belt speed while stopped (#314)
    u.check_stationary(u.measured_position())


def test_prefer_gripper_sample():
    """At grasp height a fresh gripper sample is used before a newer link sample."""
    clock = Clock()
    t = tracker(clock)
    t.on_message(frame(clock.ns, [track(pos=(550., 100., 100.), state="GRIPPER", camera="gripper")]))
    t.on_message(frame(clock.ns + 1, [track(pos=(550., 101., 100.))]))
    sample, _ = t.recent_motion(prefer_gripper=True)
    assert (t.grasp_source, round(sample[0][1], 4)) == ("gripper", .1)
    clock.ns += SEC
    t.on_message(frame(clock.ns, [track(pos=(550., 101., 100.))]))
    t.recent_motion(prefer_gripper=True)
    assert t.grasp_source == "link_pred"


def test_handoff_flag():
    """handoff_on follows the latest frame."""
    clock = Clock()
    t = tracker(clock)
    assert t.handoff_on() is None
    t.on_message(frame(clock.ns, [track()], handoff=False))
    assert t.handoff_on() is False


def test_execution_feedback_nearest_part():
    """Feedback binds the simulation part nearest the fingers; none within 30 mm is MISSED."""
    poses = {"part_00": (np.array([.5, 0., .1]), (1., 0., 0., 0.)),
             "part_01": (np.array([.55, .1, .1]), (1., 0., 0., 0.))}
    f = SimExecutionFeedback(lambda: poses)
    assert f.bind([.551, .101, .1])[0][1] == .1 and f.part == "part_01"
    g = SimExecutionFeedback(lambda: poses)
    assert reason(lambda: g.bind([.9, .9, .1])) == "MISSED"


def test_truth_log_never_raises_or_returns():
    """The evaluation log returns nothing and swallows bad truth input."""
    out = io.StringIO()
    log = SimTruthLog(lambda: {"part_01": (np.array([.56, .1, .1]), (1., 0., 0., 0.))}, out)
    assert log.record("planning", "g", "7", np.array([.55, .1, .1]), 1) is None
    assert json.loads(out.getvalue())["error_xy_mm"] == 10.0
    bad = SimTruthLog(lambda: {"part_01": "garbage"}, out)
    assert bad.record("planning", "g", "7", np.array([.55, .1, .1]), 1) is None


def test_tracker_holds_no_simulation_reference():
    """The track tracker has no simulation pose source among its attributes."""
    t = tracker(Clock())
    assert not any(isinstance(v, (SimExecutionFeedback, SimTruthLog)) or callable(v) and v.__class__.__name__ == "SimPoses"
                   for v in vars(t).values())


# ---------------------------------------------------------------- executor (ROS)

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("action_msgs.msg")
try:
    subprocess.run(["xacro", "--help"], capture_output=True, check=False)
except FileNotFoundError:
    pytest.skip("xacro not available", allow_module_level=True)

_SEED = None


# Baseline executor before the pose source change (commit 5099e65), pinned as a test fixture.
BASELINE = Path(__file__).resolve().parent / "fixtures" / "gazebo_sort_executor_5099e65.py"
BASELINE_SHA256 = "7bf00cf602d95a5f5362b592aedf1f3915ee90b8e33613b3ad1042b9a008576f"


def load_executor_modules():
    """(current module, pinned baseline module). The baseline sha256 is checked so it cannot drift."""
    import hashlib

    import robot_server_package.gazebo_sort_executor as new

    baseline_bytes = BASELINE.read_bytes().replace(b"\r\n", b"\n").replace(b"\r", b"\n")
    digest = hashlib.sha256(baseline_bytes).hexdigest()
    if digest != BASELINE_SHA256:
        raise RuntimeError(f"baseline executor fixture changed: sha256 {digest}")
    spec = importlib.util.spec_from_file_location("baseline_gazebo_sort_executor", BASELINE)
    old = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(old)
    return new, old


NEW, OLD = load_executor_modules()
CLOSE_GRAB_RAD = .663            # fake world: a close at or above this grabs (#503 가, M6 cap)
AXIS_X = (math.cos(math.pi / 4), 0., math.sin(math.pi / 4), 0.)   # part z axis along +x


class World:
    """Fake sort cell: one BOLT_B on the belt, a fake arm, SIM clock and the A track stream."""

    def __init__(self, demo, chain, *, belt_y_mps=0., truth_shift=(0., 0.), track_error_m=(0., 0.)):
        self.demo, self.chain = demo, chain
        self.ns = 20 * SEC
        self.node_ns = self.ns          # executor node clock: moves only when the node is spun
        self.t0 = self.ns
        self.base = np.array([.55, .10, .10])
        self.belt = np.array([0., belt_y_mps, 0.])
        self.truth_shift = np.r_[truth_shift, 0.]
        self.track_error = np.r_[track_error_m, 0.]
        self.attached = None
        self.dropped = None
        self.executor = None
        self.no_attach = False          # closing grabs nothing (MISSED after the lift)
        self.contact_rad = .645         # #380: gripper joint where the fingers stop on the bolt (M6 contact)
        self.roll = None                # roll(seconds since start) -> extra xyz m of the free part
        self.kick = np.zeros(3)         # extra step of the free part set by a test
        self.offset = demo.FINGER_REACH + demo.TIP_CLEARANCE - .003

    def part(self):
        """True part position."""
        if self.dropped is not None:
            return self.dropped
        if self.attached is not None:
            return self.demo.forward(self.chain, self.arm.q)[:3, 3] - [0., 0., self.offset] + self.attached
        dt = (self.ns - self.t0) / 1e9
        return self.base + self.belt * dt + (0. if self.roll is None else self.roll(dt)) + self.kick

    def velocity(self):
        """Velocity of the free part (belt plus roll), as A would estimate it."""
        if self.roll is None or self.attached is not None or self.dropped is not None:
            return self.belt
        t = (self.ns - self.t0) / 1e9
        return self.belt + (self.roll(t) - self.roll(t - .01)) / .01

    def sim_poses(self):
        return {"part_01": (self.part() + self.truth_shift, AXIS_X),
                "part_00": (np.array([.40, -.30, .10]), AXIS_X)}

    def idle(self, seconds):
        """Time passes without spinning the executor node: its clock and track messages fall behind."""
        self.ns += int(seconds * 1e9)

    def advance(self, seconds):
        """SIM time passes while the node spins; in track mode A publishes a frame at least every 0.1 s."""
        end = self.ns + int(seconds * 1e9)
        while True:
            self.ns = min(end, self.ns + SEC // 10)
            self.node_ns = self.ns
            self._publish()
            if self.ns >= end:
                return

    def _publish(self):
        if self.executor is not None and getattr(self.executor, "pose_source", "sim") == "track":
            # The error starts after planning: a constant offset cancels in the relative moving correction
            p = self.part() + (self.track_error if self.ns - self.t0 > SEC else 0.)
            self.executor._on_track_message(frame(self.ns, [track(pos=tuple(p * 1000.), vel=tuple(self.velocity() * 1000.))],
                                                  belt=self.belt[1] * 1000.))

    def attach(self):
        if self.no_attach:
            return
        tool = self.demo.forward(self.chain, self.arm.q)[:3, 3] - [0., 0., self.offset]
        if np.linalg.norm(self.part()[:2] - tool[:2]) < .01:
            self.attached = self.part() - tool

    def release(self):
        if self.attached is not None:
            p = self.part()
            self.attached = None
            self.dropped = np.r_[p[:2], .03]


class FakeArm:
    def __init__(self, world, demo, q):
        self.world, self.demo, self.q = world, demo, np.asarray(q, dtype=float)
        self.state = {demo.GRIPPER_JOINT: demo.GRIP_OPEN}
        self.log = []
        self.fail = None                # fail(path, follow count) -> exception to raise, or None
        world.arm = self

    def joints(self):
        return self.q.copy()

    def follow(self, path, seconds):
        error = None if self.fail is None else self.fail(path, sum(1 for e in self.log if e[0] == "follow"))
        if error is not None:
            raise error
        self.q = np.asarray(path[-1], dtype=float)
        self.log.append(("follow", len(path), seconds, tuple(np.round(self.q, 5))))
        self.world.advance(seconds)
        return 0.

    def grip(self, position, settle=.5):
        self.log.append(("grip", position))
        self.state[self.demo.GRIPPER_JOINT] = position
        if position == self.demo.GRIP_CLOSED:
            self.world.attach()
        elif position <= getattr(NEW, "RELEASE_OPEN_RAD", self.demo.GRIP_OPEN) + 1e-9:
            self.world.release()        # #463 Q2: opening to the release angle lets the bolt go like a full open
        self.wait(settle)

    def wait(self, seconds):
        self.world.advance(seconds)


class FakeFuture:
    """A future that is already done."""

    def __init__(self, value):
        self.value = value

    def done(self):
        return True

    def result(self):
        return self.value


class FakeHandle:
    """Accepted controller goal; its result is already there, a cancel is logged (#463 Q6)."""

    def __init__(self, arm, kind):
        self.arm, self.kind, self.accepted = arm, kind, True
        self.finished = True

    def get_result_async(self):
        if not self.finished:
            return SimpleNamespace(done=lambda: False)
        return FakeFuture(SimpleNamespace(status=4, result=SimpleNamespace(stalled=False)))

    def cancel_goal_async(self):
        self.arm.log.append(("cancel", self.kind))
        self.finished = True
        return FakeFuture(None)


class FakeClient:
    """Trajectory / gripper action client stand-in for commands the executor sends without waiting
    (#463 Q6). A trajectory is logged with its points and times and the arm ends at its last point;
    `hold` keeps the next goals running (not finished) so a test can cancel them."""

    def __init__(self, arm, kind):
        self.arm, self.kind, self.hold = arm, kind, False

    def send_goal_async(self, goal):
        handle = FakeHandle(self.arm, self.kind)
        handle.finished = not self.hold
        if self.kind == "trajectory":
            points = goal.trajectory.points
            times = [pt.time_from_start.sec + pt.time_from_start.nanosec / 1e9 for pt in points]
            self.arm.q = np.asarray(points[-1].positions, dtype=float)
            self.arm.log.append(("send_trajectory", len(points), round(times[-1], 4), tuple(np.round(self.arm.q, 5))))
        else:
            position = goal.command.position[0]
            self.arm.state[self.arm.demo.GRIPPER_JOINT] = position
            self.arm.log.append(("send_grip", position))
        return FakeFuture(handle)


class FakeNode:
    def __init__(self, world):
        self.world = world
        self.logs = []

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=getattr(self.world, "node_ns", self.world.ns)))

    def get_logger(self):
        return SimpleNamespace(info=self.logs.append, error=self.logs.append, warning=self.logs.append)

    def create_subscription(self, *args):
        return None


class SimTracker:
    """Simulation pose tracker stand-in (sim mode only)."""

    def __init__(self, world):
        self.world = world

    def pose(self):
        return self.world.part(), AXIS_X, self.world.ns

    def recent_motion(self, prefer_gripper=False):
        return self.pose(), self.world.belt[:2]

    def close(self):
        pass


def goal(world, **over):
    from types import SimpleNamespace as N
    down = (1., 0., 0., 0.)
    g = N(goal_id="g-1", goal_kind="PICK_PLACE", part_class="BOLT_B", place_bin="BOLT_B", frame_id="base_link",
          timestamp_base="SIM_TIME", part_track_id="7",
          observed_position_mm=list(world.part() * 1000.), place_position_mm=[720., 170., 150.],
          place_orientation_xyzw=down, approach_height_mm=200., lift_height_mm=250., opening_width_mm=20.,
          capture_stamp_ns=world.ns, valid_until_ns=world.ns + 600 * SEC,
          grasp_pose_candidates=[N(position_mm=list(world.part() * 1000.), orientation_xyzw=down)])
    vars(g).update(over)
    return g


def make(module, *, moving=False, track=False, world_kw=None, truth_out=None, monkeypatch=None):
    """Executor of `module` in a fake world. Track mode is set after construction (no msg import, no gz)."""
    global _SEED
    world_kw = world_kw or {}
    root = ROOT
    dummy = World.__new__(World)
    dummy.ns = 0
    node = FakeNode(dummy)
    ex = module.GazeboSortExecutor(node, root, moving=moving)
    world = World(ex.demo, ex.chain, **world_kw)
    node.world = world
    if _SEED is None:
        R = ex.demo.quaternion_matrix(0, 1, 0, 0)
        _SEED = ex.demo.solve_ik(ex.chain, ex.demo.transform(R, [.55, .1, .3]), [0, -1.57, 1.57, -1.57, -1.57, 0])
    ex.arm = FakeArm(world, ex.demo, _SEED)
    # The fake starts a close (#380: always toward 0.8) and stops on the bolt at world.contact_rad, or
    # closes fully when nothing is grabbed; an opening start just opens.
    def start_grip(position=None):
        ex.arm.log.append(("start_grip",))
        target = ex.demo.GRIP_CLOSED if position is None else float(position)
        if target <= ex.demo.GRIP_OPEN + 1e-6:
            ex.arm.state[ex.demo.GRIPPER_JOINT] = target
            world.release()
            return None
        # #463 Q1: only a real close grabs; narrowing to the pick width (0.62 / 0.55) does not. #503 가: the
        # moving close now starts at the bolt cap (M6 0.663, M3 0.756), so any close from the M6 cap up grabs.
        if target >= CLOSE_GRAB_RAD - 1e-6:
            world.attach()
        ex.arm.state[ex.demo.GRIPPER_JOINT] = target if world.attached is None else min(target, world.contact_rad)
        return None
    ex._start_grip = start_grip
    ex.arm.trajectory = FakeClient(ex.arm, "trajectory")
    ex.arm.gripper = FakeClient(ex.arm, "gripper")
    ex._confirm_stopped = lambda: None
    world.executor = ex
    if track:
        ex.pose_source = "track"
        ex.sim_poses = world.sim_poses
        ex._track = None
        ex._last_track_message = None
        ex.truth_log = None if truth_out is None else module.SimTruthLog(world.sim_poses, truth_out)
    def spin_once(node, timeout_sec=0):
        # The executor waits on real time; keep SIM and real time in step (50 ms each).
        time.sleep(.05)
        world.advance(.05)

    fake_rclpy = SimpleNamespace(spin_once=spin_once,
                                 spin_until_future_complete=lambda node, future, timeout_sec=0: None)
    monkeypatch.setattr(module, "rclpy", fake_rclpy)
    return ex, world


def run_pick(ex, world, g):
    """Run one goal; (result or reason, arm log)."""
    radius = .003
    place = np.asarray(g.place_position_mm) / 1000.
    heights = np.array([g.approach_height_mm, g.lift_height_mm]) / 1000.
    try:
        if getattr(ex, "pose_source", "sim") == "track":
            world.advance(.05)
            out = ex.execute(g, lambda stage: None, lambda: False)
        else:
            out = ex._pick_and_place(g, lambda stage: None, SimTracker(world), np.asarray(g.observed_position_mm) / 1000.,
                                     place, ex._rotation(g.place_orientation_xyzw), heights, radius, (0.72, 0.17))
        return ("ok", out - world.t0), ex.arm.log
    except Exception as exc:  # the reason is the result under test
        return (type(exc).__name__, str(exc)), ex.arm.log


def closes(log):
    """Closing gripper commands in an arm log: a started close or a grip above open (the #463 release to
    RELEASE_OPEN_RAD opens, so it is not a close)."""
    release = getattr(NEW, "RELEASE_OPEN_RAD", None)
    return [e for e in log if e[0] == "start_grip"
            or (e[0] == "grip" and e[1] > 1e-6 and (release is None or abs(e[1] - release) > 1e-9))]


def arm_moves(log):
    """Arm commands only (gripper commands left out)."""
    return [e for e in log if e[0] == "follow"]


def arm_s(nominal_s):
    """Arm move time the executor sends for a nominal time: divided by the Gazebo speed multiplier
    (e751c07), read at call time so a test that pins the multiplier gets the matching value."""
    return nominal_s / NEW.ARM_SPEED_MULTIPLIER


def home_entry(ex):
    """Arm log entry of the home return move."""
    return ("follow", 1, arm_s(3.), tuple(np.round(ex.home, 5)))


def same_path(new, old, atol=.01):
    """Same arm moves (points, seconds) to joints within atol rad: #463 Q1 starts the moving grasp 0.1 s
    earlier, so its belt-following targets differ by that much belt travel (about 1 mm)."""
    return len(new) == len(old) and all(
        a[:3] == b[:3] and np.allclose(a[3], b[3], atol=atol) for a, b in zip(new, old))


def tool_z(ex, entry):
    """Tool height after a logged follow."""
    return ex.demo.forward(ex.chain, np.asarray(entry[3]))[2, 3]


@pytest.mark.parametrize("moving", [False, True])
def test_sim_mode_same_as_baseline(monkeypatch, moving):
    """sim mode: same result and arm commands as the pinned 5099e65 executor in the same fake world,
    except the home return added after placing (one final move to the saved home joints)."""
    # The 5099e65 baseline has nominal arm times; pin the multiplier to 1 so only the gripper and home
    # differences are compared (the multiplier itself is checked in test_arm_speed_multiplier_divides_times).
    monkeypatch.setattr(NEW, "ARM_SPEED_MULTIPLIER", 1.)
    world_kw = {"belt_y_mps": .01} if moving else {}
    results = []
    for module in (NEW, OLD):
        ex, world = make(module, moving=moving, world_kw=world_kw, monkeypatch=monkeypatch)
        results.append(run_pick(ex, world, goal(world)))
        if module is NEW:
            new_ex = ex
    (new_result, new_log), (old_result, old_log) = results
    assert new_result[0] == old_result[0] == "ok"
    # #463 Q2/Q3 (and Q1 on the moving belt): no 0.5 s wait after the release, no 0.25 s rest window in the
    # bin and no 0.1 s wait after the pre-close, so the arrival comes earlier by at most those waits plus
    # polling (the #380 stationary close still adds up to 0.2 s, which this bound covers).
    assert 0 <= old_result[1] - new_result[1] <= 1_200_000_000
    new_arm, old_arm = arm_moves(new_log), arm_moves(old_log)
    if moving:
        # #463 Q4/Q6: the baseline's rise over the bin is replaced by one rise+home trajectory sent without
        # waiting; Q1 starts the moving grasp 0.1 s earlier, so its targets differ by that belt travel.
        assert same_path(new_arm, old_arm[:-1])
        assert new_log[-2][:3] == ("send_trajectory", 2, pytest.approx(NEW.HOME_LIFT_S + 3., abs=1e-3))
        assert new_log[-2][3] == tuple(np.round(new_ex.home, 5)) and new_log[-1] == ("send_grip", 0.)
    else:
        # #380 (A request a): only the gripper commands may differ; the arm path is exactly the baseline's.
        assert new_arm[:-1] == old_arm
        assert new_log[-1] == home_entry(new_ex)
    # #463 Q2: the release opens to RELEASE_OPEN_RAD instead of fully.
    opens = lambda log: [e for e in log if e[0] == "grip" and e[1] <= 1e-6]
    assert opens(old_log) == [("grip", 0.)] and opens(new_log) == []
    assert [e for e in new_log if e == ("grip", NEW.RELEASE_OPEN_RAD)] == [("grip", NEW.RELEASE_OPEN_RAD)]
    if moving:      # #463 Q1: the pick-width command is started before the approach instead of grip(0.55) after
        assert closes(old_log)[0] == ("grip", NEW.PICK_WIDTH_RAD["BOLT_B"])
        assert closes(new_log) == [("start_grip",)] + closes(old_log)[1:]
    else:           # baseline grip(0.8); new: start toward 0.8, then contact + 0.005 within the M6 cap
        assert closes(old_log) == [("grip", new_ex.demo.GRIP_CLOSED)]
        assert closes(new_log) == [("start_grip",), ("grip", pytest.approx(world.contact_rad + .005))]


@pytest.mark.parametrize("over", [{"observed_position_mm": [550., 140., 100.]}, {"grasp_pose_candidates": []}])
def test_sim_mode_failure_same_as_baseline(monkeypatch, over):
    """sim mode failures before any arm motion (observation 40 mm away, no usable candidate): same
    reason and arm commands as the pinned 5099e65 executor; no home return because the arm never moved."""
    results = []
    for module in (NEW, OLD):
        ex, world = make(module, monkeypatch=monkeypatch)
        results.append(run_pick(ex, world, goal(world, **over)))
    assert results[0] == results[1]


@pytest.mark.parametrize("moving", [False, True])
def test_track_mode_succeeds_and_truth_does_not_steer(monkeypatch, moving):
    """track mode picks from the A track. Shifting the simulation truth by 15 mm changes the
    truth log but not a single arm command: truth only feeds the result check and the log."""
    runs = []
    world_kw = {"belt_y_mps": .01} if moving else {}
    for shift in ((0., 0.), (.015, -.015)):
        out = io.StringIO()
        ex, world = make(NEW, moving=moving, track=True, truth_out=out,
                         world_kw={**world_kw, "truth_shift": shift}, monkeypatch=monkeypatch)
        runs.append((run_pick(ex, world, goal(world)), out.getvalue()))
    (first, log_a), (second, log_b) = runs
    assert first[0][0] == "ok", first
    assert first == second
    assert log_a != log_b and log_a


def test_track_mode_follows_track_not_truth(monkeypatch):
    """Moving pick (the track steers the arm; a static pick uses B's point and the track only checks it):
    a 2 mm A track change after planning moves the arm path, a 2 mm truth shift does not."""
    logs = {}
    for name, kw in (("base", {}), ("track_err", {"track_error_m": (0., .002)}), ("truth", {"truth_shift": (0., .002)})):
        ex, world = make(NEW, moving=True, track=True, world_kw={"belt_y_mps": .01, **kw}, monkeypatch=monkeypatch)
        logs[name] = run_pick(ex, world, goal(world))   # goal stays at the true position
    assert logs["truth"] == logs["base"]
    assert logs["track_err"][1] != logs["base"][1]


def test_track_mode_moving_requires_handoff(monkeypatch):
    """Moving pick in track mode needs handoff_on: TRACK_HANDOFF_OFF before any arm motion."""
    ex, world = make(NEW, moving=True, track=True, world_kw={"belt_y_mps": .01}, monkeypatch=monkeypatch)
    real = world.advance

    def advance(seconds):
        world.ns += int(seconds * 1e9)
        world.node_ns = world.ns
        p = world.part()
        ex._on_track_message(frame(world.ns, [track(pos=tuple(p * 1000.), vel=(0., 10., 0.))], belt=10., handoff=False))

    world.advance = advance
    result, log = run_pick(ex, world, goal(world))
    world.advance = real
    assert result == ("SortFailure", "TRACK_HANDOFF_OFF")
    assert not any(entry[0] == "follow" for entry in log)


def test_stillness_window():
    """Still only when every sample since the last one at or before (latest - window) is within 3 mm of
    the latest; without a sample that old the window is not covered."""
    clock = Clock()
    t = tracker(clock)
    t.on_message(frame(clock.ns, [track(pos=(550., 100., 100.))]))
    assert t.stillness(SEC)[0] is False                      # one sample: window not covered

    for y in (104., 108., 110., 110.5, 111., 111.5):          # every 0.25 s; latest at 1.5 s
        clock.ns += SEC // 4
        t.on_message(frame(clock.ns, [track(pos=(550., y, 100.))]))
    still, spread, position, orientation, stamp = t.stillness(SEC)
    assert not still and spread == pytest.approx(.0035)     # reference: the 0.5 s sample (108 mm)
    assert np.allclose(position, [.55, .1115, .1]) and stamp == clock.ns and orientation is not None

    clock.ns += SEC // 4
    t.on_message(frame(clock.ns, [track(pos=(550., 111.5, 100.))]))
    still, spread = t.stillness(SEC)[:2]
    assert still and spread == pytest.approx(.0015)         # reference: the 0.75 s sample (110 mm)
    assert not t.stillness(SEC, threshold_m=.001)[0]


def test_track_mode_reasons(monkeypatch):
    """Track mode: missing id, wrong id and observation mismatch reasons."""
    cases = [({"part_track_id": ""}, "TRACK_ID_MISSING"), ({"part_track_id": "99"}, "TRACK_NOT_FOUND"),
             ({"observed_position_mm": [550., 140., 100.]}, "PART_NOT_AT_OBSERVATION")]
    for over, expected in cases:
        ex, world = make(NEW, track=True, monkeypatch=monkeypatch)
        assert run_pick(ex, world, goal(world, **over))[0] == ("SortFailure", expected)


def test_track_mode_missed_when_no_part_near_fingers(monkeypatch):
    """Execution feedback: no simulation part within 30 mm of the closed fingers is MISSED."""
    ex, world = make(NEW, track=True, world_kw={"truth_shift": (.05, 0.)}, monkeypatch=monkeypatch)
    assert run_pick(ex, world, goal(world))[0] == ("SortFailure", "MISSED")


# ---------------------------------------------------------------- home return

@pytest.mark.parametrize("moving", [False, True])
def test_failure_after_motion_returns_home(monkeypatch, moving):
    """MISSED after the arm moved: same commands as the 5099e65 executor up to the failure, then home.
    Static MISSED happens at lift height (above the approach height, so no retreat); moving MISSED
    happens after the probe, so the arm first rises to the approach height."""
    monkeypatch.setattr(NEW, "ARM_SPEED_MULTIPLIER", 1.)    # baseline times are nominal (see above)
    world_kw = {"belt_y_mps": .01} if moving else {}
    results = []
    for module in (NEW, OLD):
        ex, world = make(module, moving=moving, world_kw=world_kw, monkeypatch=monkeypatch)
        world.no_attach = True
        results.append((ex, run_pick(ex, world, goal(world))))
    (new_ex, (new_result, new_log)), (_, (old_result, old_log)) = results
    assert new_result == old_result == ("SortFailure", "MISSED")
    # #380: arm path the same as the baseline up to the failure; the stationary close commands differ
    # (start toward 0.8; nothing grabbed, so the fingers pass the M6 cap and are re-commanded to it).
    new_arm, old_arm = arm_moves(new_log), arm_moves(old_log)
    if not moving:
        assert new_arm[:len(old_arm)] == old_arm
        assert closes(old_log) == [("grip", new_ex.demo.GRIP_CLOSED)]
        assert closes(new_log) == [("start_grip",), ("grip", pytest.approx(.849 - .031 * 6))]
    else:           # #463 Q1: pre-close started before the approach, so the grasp targets shift by 0.1 s of belt
        assert same_path(new_arm[:len(old_arm)], old_arm)
        assert closes(new_log) == [("start_grip",)] + closes(old_log)[1:]
    extra = new_arm[len(old_arm):]
    assert extra[-1] == home_entry(new_ex)
    if moving:
        assert [e[:3] for e in extra] == [("follow", 20, arm_s(1.5)), ("follow", 1, arm_s(3.))]
        assert tool_z(new_ex, extra[0]) == pytest.approx(new_ex._retreat_z, abs=1e-3)
    else:
        assert extra == [home_entry(new_ex)]


def test_arm_speed_multiplier_divides_times(monkeypatch):
    """Stationary pick: every arm move goes to the same joints as with multiplier 1, in the nominal time
    divided by ARM_SPEED_MULTIPLIER (e751c07), and the result is the same."""
    runs = []
    for multiplier in (1., NEW.ARM_SPEED_MULTIPLIER):
        monkeypatch.setattr(NEW, "ARM_SPEED_MULTIPLIER", multiplier)
        ex, world = make(NEW, monkeypatch=monkeypatch)
        result, log = run_pick(ex, world, goal(world))
        runs.append((result[0], arm_moves(log)))
    (nominal_result, nominal), (fast_result, fast) = runs
    assert nominal_result == fast_result == "ok"
    assert len(fast) == len(nominal) and len(fast) > 3
    for slow, quick in zip(nominal, fast):
        assert quick[:2] == slow[:2] and quick[3] == slow[3]
        assert quick[2] == pytest.approx(slow[2] / NEW.ARM_SPEED_MULTIPLIER)


def test_track_failure_during_moving_returns_home(monkeypatch):
    """track mode: a reset in the middle of the moving grasp is TRACK_LOST, and the arm returns home."""
    ex, world = make(NEW, moving=True, track=True, world_kw={"belt_y_mps": .01}, monkeypatch=monkeypatch)

    def fail(path, count):
        if count == 3:
            ex._on_track_message(frame(0, [], kind="reset", epoch=2))
        return None

    ex.arm.fail = fail
    result, log = run_pick(ex, world, goal(world))
    assert result == ("SortFailure", "TRACK_LOST")
    assert log[-1] == home_entry(ex)
    assert any("HOME_RETURN done" in str(line) for line in ex.node.logs)


def test_cancel_and_unconfirmed_stop_do_not_return_home(monkeypatch):
    """A cancel (SortCanceled) and STOP_UNCONFIRMED keep the current stop rule: no automatic home move."""
    ex, world = make(NEW, moving=True, world_kw={"belt_y_mps": .01}, monkeypatch=monkeypatch)
    ex.cancel_requested = lambda: sum(1 for e in ex.arm.log if e[0] == "follow") >= 3
    result, log = run_pick(ex, world, goal(world))
    assert result[0] == "SortCanceled" and log[-1] != home_entry(ex)

    ex, world = make(NEW, moving=True, world_kw={"belt_y_mps": .01}, monkeypatch=monkeypatch)
    ex.arm.fail = lambda path, count: NEW.SortFailure("STOP_UNCONFIRMED") if count == 3 else None
    result, log = run_pick(ex, world, goal(world))
    assert result == ("SortFailure", "STOP_UNCONFIRMED") and log[-1] != home_entry(ex)
    assert not any("HOME_RETURN" in str(line) for line in ex.node.logs)


@pytest.mark.parametrize("missed", [False, True])
def test_home_return_failure_keeps_result(monkeypatch, missed):
    """A failing home move only logs a warning: success stays success, MISSED stays MISSED."""
    ex, world = make(NEW, monkeypatch=monkeypatch)
    world.no_attach = missed
    home = None

    def fail(path, count):
        return NEW.SortFailure("ARM_TRACKING_ERROR") if home is not None and np.allclose(path[-1], home) else None

    ex.arm.fail = fail
    home = np.asarray(ex.home)   # #394: home is the fixed HOME_JOINTS, no longer the arm's start joints
    result, _ = run_pick(ex, world, goal(world))
    assert result[0] == ("SortFailure" if missed else "ok")
    if missed:
        assert result[1] == "MISSED"
    assert any("HOME_RETURN failed" in str(line) for line in ex.node.logs)


# ---------------------------------------------------------------- node clock between goals

def test_track_clock_refreshed_before_deadline(monkeypatch):
    """The executor node is spun only while a goal runs. Between goals its SIM clock and the cached
    track message stop. A second goal for the same track, captured 5 s later, must refresh the clock
    (spin until a frame at or after its capture) instead of failing CAPTURE_IN_FUTURE on the stale clock."""
    ex, world = make(NEW, track=True, monkeypatch=monkeypatch)
    world.advance(.05)
    with pytest.raises(NEW.SortFailure) as err:   # first goal: fails at planning, leaves the cache with track 7
        ex.execute(goal(world, observed_position_mm=[550., 140., 100.]), lambda stage: None, lambda: False)
    assert str(err.value) == "PART_NOT_AT_OBSERVATION"
    world.idle(5.)
    assert world.ns - world.node_ns == 5 * SEC
    g = goal(world)
    result = ex.execute(g, lambda stage: None, lambda: False)
    assert result > g.capture_stamp_ns
    planning = [line for line in ex.node.logs if "SortPart track planning" in str(line)]
    assert planning and f"capture={g.capture_stamp_ns}" in str(planning[-1])


def test_track_no_new_frame_is_stale(monkeypatch):
    """If no frame at or after the goal capture arrives within 0.5 s, the stale cached sample is TRACK_STALE."""
    ex, world = make(NEW, track=True, monkeypatch=monkeypatch)
    world.advance(.05)
    world.idle(5.)
    g = goal(world)
    real = world.advance

    def advance(seconds):   # clock moves, but A publishes nothing
        world.ns += int(seconds * 1e9)
        world.node_ns = world.ns

    world.advance = advance
    with pytest.raises(NEW.SortFailure) as err:
        ex.execute(g, lambda stage: None, lambda: False)
    world.advance = real
    assert str(err.value) == "TRACK_STALE"


def test_frames_with_and_without_optional_fields():
    """Extra message fields (e.g. publish_stamp_ns) are ignored; the tracker reads only the fields it needs."""
    clock = Clock()
    t = tracker(clock)
    m = frame(clock.ns, [track()])
    m.publish_stamp_ns = clock.ns + 5
    m.some_future_field = "x"
    t.on_message(m)
    assert t.last_frame_ns == clock.ns and np.allclose(t.pose()[0], [.55, .1, .1])


# ---------------------------------------------------------------- static track pick: wait until still

def follows(log):
    """Arm log follow entries."""
    return [entry for entry in log if entry[0] == "follow"]


def rolling(start_s, stop_s, speed_mps):
    """Part offset rolling along +y from start_s to stop_s (None: never stops)."""
    def roll(t):
        end = t if stop_s is None else min(t, stop_s)
        return np.array([0., speed_mps * max(0., end - start_s), 0.])
    return roll


def logged(ex, key):
    """Executor log lines containing key."""
    return [str(line) for line in ex.node.logs if key in str(line)]


def is_descent(ex, path):
    """A 20 point path ending low over the belt (not over the bins)."""
    tip = ex.demo.forward(ex.chain, np.asarray(path[-1]))[:3, 3]
    return len(path) == 20 and tip[0] < .65 and tip[2] < .15 + world_offset(ex)


def world_offset(ex):
    return ex.demo.FINGER_REACH + ex.demo.TIP_CLEARANCE - .003


def test_static_track_follows_rolling_part_then_picks(monkeypatch):
    """A part rolling 40 mm after planning: the arm follows at the approach height, waits until it has
    been still for 1 s and picks at the settled position (the fake grasp needs the fingers within 10 mm)."""
    ex, world = make(NEW, track=True, monkeypatch=monkeypatch)
    world.roll = rolling(1., 5., .01)
    result, log = run_pick(ex, world, goal(world))
    assert result[0] == "ok", result
    assert world.dropped is not None and abs(world.dropped[0] - .72) < .05     # placed in the bin

    z_above = .2 + world_offset(ex)
    at_height = [e for e in follows(log)[1:] if e[1] == 20
                 and abs(ex.demo.forward(ex.chain, np.asarray(e[3]))[2, 3] - z_above) < 1e-3]
    assert len(at_height) >= 2                                  # followed at the approach height
    done = logged(ex, "STILL_WAIT done")
    assert len(done) == 1 and "replanned=True" in done[0] and "redescents=0" in done[0]
    assert float(done[0].split("followed_mm=")[1].split()[0]) > 30.
    assert logged(ex, "HOME_RETURN done")


def test_static_track_still_part_unchanged(monkeypatch):
    """A part that does not move: no extra arm command, the wait ends at once and the planned paths are kept."""
    ex, world = make(NEW, track=True, monkeypatch=monkeypatch)
    result, log = run_pick(ex, world, goal(world))
    assert result[0] == "ok"
    assert [e[:3] for e in follows(log)[:2]] == [("follow", 1, arm_s(3.)), ("follow", 20, arm_s(2.))]   # approach, descent
    assert "replanned=False" in logged(ex, "STILL_WAIT done")[0]


def test_static_track_never_still_is_part_moved(monkeypatch):
    """A part that keeps rolling: PART_MOVED after 10 s of SIM time waiting, then home."""
    ex, world = make(NEW, track=True, monkeypatch=monkeypatch)
    world.roll = rolling(1., None, .015)
    result, log = run_pick(ex, world, goal(world))
    assert result == ("SortFailure", "PART_MOVED")
    assert log[-1] == home_entry(ex)
    timeout = logged(ex, "STILL_WAIT timeout")
    assert len(timeout) == 1
    assert NEW.STILL_WAIT_MAX_S < float(timeout[0].split("waited_s=")[1].split()[0]) < NEW.STILL_WAIT_MAX_S + 1.
    assert not closes(log)


@pytest.mark.parametrize("kicks, expected", [(1, "ok"), (3, "PART_MOVED")])
def test_static_track_moves_during_descent(monkeypatch, kicks, expected):
    """The part steps 6 mm during the descent: rise, wait, re-aim and descend again. One step succeeds
    after one re-descent; a step on every descent fails PART_MOVED after REDESCEND_MAX re-descents."""
    ex, world = make(NEW, track=True, monkeypatch=monkeypatch)
    descents = []

    def fail(path, count):
        if is_descent(ex, path):
            descents.append(count)
            if len(descents) <= kicks:
                world.kick = world.kick + [0., .006, 0.]
        return None

    ex.arm.fail = fail
    result, log = run_pick(ex, world, goal(world))
    redescend = logged(ex, "SortPart REDESCEND")
    if expected == "ok":
        assert result[0] == "ok", result
        assert len(descents) == 2 and len(redescend) == 1
        assert "replanned=True" in logged(ex, "STILL_WAIT done")[-1]
    else:
        assert result == ("SortFailure", "PART_MOVED")
        assert len(descents) == NEW.REDESCEND_MAX + 1 and len(redescend) == NEW.REDESCEND_MAX + 1
        assert log[-1] == home_entry(ex)
        assert not closes(log)


def test_static_track_lost_while_waiting(monkeypatch):
    """A reset while following the rolling part is TRACK_LOST, and the arm returns home."""
    ex, world = make(NEW, track=True, monkeypatch=monkeypatch)
    world.roll = rolling(1., None, .015)

    def fail(path, count):
        if count == 3:
            ex._on_track_message(frame(0, [], kind="reset", epoch=2))
        return None

    ex.arm.fail = fail
    result, log = run_pick(ex, world, goal(world))
    assert result == ("SortFailure", "TRACK_LOST")
    assert logged(ex, "STILL_WAIT start") and not logged(ex, "STILL_WAIT done")
    assert log[-1] == home_entry(ex)


# ---------------------------------------------------------------- BA-21 ②: capture 전 메시지의 키는 임시 기준

def capture_tracker(clock, capture_ns):
    """목표 capture 시각을 준 추적기(executor와 같은 judge_from_ns)."""
    return TrackStreamTracker("7", "BOLT_B", clock, judge_from_ns=capture_ns)


def test_old_epoch_before_capture_then_new_epoch_tracks_normally():
    """capture 전 옛 epoch 메시지 뒤 capture 뒤 새 epoch 메시지가 와도 TRACK_LOST가 아니고 새 표본으로 추적한다."""
    clock = Clock()
    t = capture_tracker(clock, clock.ns)

    t.on_message(frame(clock.ns - 2 * SEC, [track(pos=(400., 0., 100.))], epoch=1))   # 앞 목표 때 받아 둔 것
    t.on_message(frame(clock.ns, [track(pos=(550., 100., 100.))], epoch=2))

    xyz, _, _ = t.pose()
    assert not t.failed
    assert xyz == pytest.approx([.55, .1, .1])


def test_epoch_change_after_capture_still_loses_track():
    """capture 뒤 메시지로 기준이 정해진 다음 epoch가 바뀌면 지금처럼 TRACK_LOST."""
    clock = Clock()
    t = capture_tracker(clock, clock.ns)

    t.on_message(frame(clock.ns - 2 * SEC, [track()], epoch=1))
    t.on_message(frame(clock.ns, [track()], epoch=2))
    t.on_message(frame(clock.ns + 1, [track()], epoch=3))

    assert reason(t.pose) == "TRACK_LOST"


def test_same_epoch_before_and_after_capture_then_change_loses_track():
    """capture 전·뒤 같은 epoch로 이어지면 capture 뒤 메시지에서 기준이 굳고, 그 뒤 바뀌면 TRACK_LOST."""
    clock = Clock()
    t = capture_tracker(clock, clock.ns)

    t.on_message(frame(clock.ns - SEC, [track()], epoch=1))
    t.on_message(frame(clock.ns, [track()], epoch=1))
    assert not t.failed
    t.on_message(frame(clock.ns + 1, [track()], epoch=2))

    assert reason(t.pose) == "TRACK_LOST"


def test_rebase_drops_old_epoch_sample():
    """기준을 옮기면 옛 epoch 표본은 버린다: 새 epoch에 그 번호가 없으면 옛 위치 대신 TRACK_NOT_FOUND."""
    clock = Clock()
    t = capture_tracker(clock, clock.ns)

    t.on_message(frame(clock.ns - SEC, [track()], epoch=1))
    t.on_message(frame(clock.ns, [track(tid="9")], epoch=2))

    assert reason(t.pose) == "TRACK_NOT_FOUND"


def test_epochs_change_twice_before_capture():
    """capture 전에 epoch가 두 번 바뀌어도 마지막 키로 옮겨 가고, capture 뒤 그 키로 정상 추적한다."""
    clock = Clock()
    t = capture_tracker(clock, clock.ns)

    t.on_message(frame(clock.ns - 3 * SEC, [track()], epoch=1))
    t.on_message(frame(clock.ns - SEC, [track()], epoch=2))
    t.on_message(frame(clock.ns, [track()], epoch=2))

    assert not t.failed
    assert t.pose()[0] == pytest.approx([.55, .1, .1])


def test_without_capture_time_first_key_is_fixed():
    """judge_from_ns가 없으면 예전처럼 첫 메시지 키가 바로 기준이다(epoch 바뀌면 TRACK_LOST)."""
    clock = Clock()
    t = tracker(clock)

    t.on_message(frame(clock.ns - 2 * SEC, [track()], epoch=1))
    t.on_message(frame(clock.ns, [track()], epoch=2))

    assert reason(t.pose) == "TRACK_LOST"
