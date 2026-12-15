"""Execute B sort goals in the DART sort_cell simulation."""
from __future__ import annotations

import importlib.util
import math
import subprocess
from collections import deque
from collections.abc import Callable
from pathlib import Path
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from sensor_msgs.msg import JointState

from .bin_layout import FIXED_LAYOUT, BinLayout, BinSpot, real_bin_spot
from .contact_closer import CLOSE_LIMIT_NS, CLOSE_REAL_FACTOR, CLOSE_TARGET, ContactCloser, k_min_for
from .stop_detector import STOP_LIMIT_NS, STOP_REAL_FACTOR, StopDetector
from .track_stream_tracker import STILL_M, SimExecutionFeedback, SimTruthLog, TrackStreamTracker

# 종류별 (시뮬 부품 이름, 반지름 m). 놓을 상자 자리는 #534부터 bin_layout 표(기본 FIXED_LAYOUT = 예전 고정 자리)로 받는다.
PARTS = {"BOLT_A": ("part_00", 0.0015),
         "BOLT_B": ("part_01", 0.003)}
FIXED_BIN_SIZE_M = (.12, .16, .08)     # 상자 크기만 아는 xy(시험 등)를 바닥 0 고정 상자로 볼 때 쓰는 월드 크기
RISE_FIRST_S = 1.2                     # #534: 놓는 높이까지 먼저 올리는 동작의 명목 시간(시뮬 = / ARM_SPEED_MULTIPLIER)
# Grasp height offset per part (m), kept in the executor (#380, A decision 1). pick_bolt_demo.GRASP_HEIGHT_OFFSET
# (C demo) is no longer read here and still has BOLT_A at -2 mm.
# BOLT_A (M3x20) is -1 mm (A decision 2026-11-25, was -2 mm). At -2 mm the fingertips have 0.5 mm or less to the
# belt; when they touch it the arm cannot settle and the grasp waits 20-30 s before failing. In the 30 min
# three-part supply runs that wait happened in 4 of 15 M3 grasps at -2 mm and 0 of 16 at -1 mm, and all 16 M3
# goals at -1 mm reached the bin. In 4 single runs the carried bolt tilted 6-14 deg at -1 mm against 22-63 deg.
GRASP_HEIGHT_OFFSET_M = {"BOLT_A": -.001, "BOLT_B": 0.}
DOWN = np.array([0., 0., -1.])
POSE_SOURCES = ("sim", "track")
NO_HOME_AFTER = ("STOP_UNCONFIRMED",)   # stop not confirmed: recovery first, no automatic motion
# Fixed home = the simulation model's initial_positions (simulation/models/ur5e_2f85/ur5e_2f85.urdf.xacro).
# It used to be the joints seen first, so a restart in a carry pose made that pose "home" (A #374, #394).
HOME_JOINTS = (0.0, -1.57, 1.57, -1.57, -1.57, 0.0)
ARM_SPEED_MULTIPLIER = 2.0             # Gazebo arm trajectory speed relative to nominal timing
GRIP_SHORT_RAD = .003                  # #394: closed short of the command by more than this = something is held
EMPTY_NEAR_M = .030                    # #380 (a): no simulation part this close to the fingertips = empty hand
EMPTY_CLOSED_RAD = .1                  # gripper joint above this counts as closed (not DETACHED)
OPEN_GRACE_MAX_NS = 2_500_000_000      # #380 (b): goal-start opening time added to the deadline, at most this
START_OPEN_SETTLE_S = .1               # A decision 4: wait after the goal-start opening (placing keeps 0.5 s)
# #463 (A decision 2026-11-30, toward 8 SIM s per bolt):
PICK_WIDTH_RAD = {"BOLT_A": .62, "BOLT_B": .55}   # moving grasp: gripper narrowed to this before the descent
RELEASE_OPEN_RAD = .40                # Q2: open only this far to release (about 42 mm, wider than any bolt head).
                                       # Same controller speed as a full open, so the opening that could kick the
                                       # bolt (pick_bolt_demo RELEASE_STEP note) is unchanged; it just stops earlier.
RELEASE_DONE_MARGIN_RAD = .02          # Q2: joint within this of the release target = the fingers let go
PLACE_WAIT_POLL_S = .1                 # #787: 쥔 채 HOME에서 새 놓을 곳을 다시 묻는 간격(SIM 초)
BIN_ARRIVAL_POLL_S = .02               # Q3: bin arrival = two consecutive samples inside the bin below its rim
HOME_LIFT_M = .03                      # Q4: rise this much over the bin, then home, in one trajectory
HOME_LIFT_S = .6                       # Q4: nominal seconds for the rise (HOME keeps its 3 s), both / ARM_SPEED_MULTIPLIER
CLOCK_CATCHUP_NS = 50_000_000         # #463 (A decision): planning waits until the node clock >= capture - 0.05 s
DEFER_HOME_AFTER_SUCCESS = True        # Q6: report success at bin arrival; the home move runs on and the next
                                       # goal's first arm command replaces it (the trajectory controller preempts)
BLOCKED_RISE_M = .001                  # #380 (A decision 2): rise this much and close once more after a belt block
ARM_SETTLE_MAX_S = 30.                 # pick_bolt_demo Arm.follow: wall wait for the joints to settle after a move
ARM_SETTLE_RAD = .003                  # settled: every arm joint within this of the last waypoint
# #753c: 움직이는 부품을 따라 잡는 단계(손 높이 줄이기 반복)에서만 쓰는 정착 대기 SIM 초 상한. 752 기록의 이 단계
# 「도착 보고 → 다음 명령」(정착 + 다음 단계 계산)은 nodes 259개·shadow 257개 최대 65·60 ms, step2 360개 중 99%
# 72 ms이고 넘은 것은 244 ms(49f13a10)와 7416 ms(2f67f5c2, 부품이 지나가 MISSED) 둘. 정상 최대의 약 4.6배.
# 넘으면 경고를 남기고 다음 단계로 간다(오차가 0.015 rad를 넘으면 _follow가 예전처럼 ARM_TRACKING_ERROR).
MOVING_SETTLE_MAX_S = .3
# #503 (#410 다, #477 ①): simulation part this close to the fingertips after an opening = stuck in the gripper.
# Checked over the bin after the release (a free part falls to the floor, more than 0.1 m below) and at home
# after ~/recover, never at the belt, where a free part lies at fingertip height. Simulation truth only.
STUCK_NEAR_M = .05
REMOVE_TIMEOUT_S = 10.                 # #503 ④: gz remove service call (wall)
TRACK_TOPIC = "/a/track_states"
PICK_X_M = (.46, .64)                  # pick region in base_link
PICK_ABS_Y_M = .53

# Static track pick: wait above the part until it settles (test values, logged at start).
STILL_WINDOW_S = 1.0                   # settled: measured track within STILL_M for this long
STILL_WAIT_MAX_S = 10.0                # SIM time; longer is PART_MOVED
STILL_WAIT_REAL_FACTOR = 3.            # real-time guard against a stopped SIM clock
REDESCEND_MAX = 2                      # rises after the part moved during the descent
FOLLOW_PERIOD_S = .2                   # wait between checks when the arm does not move
FOLLOW_DEADBAND_M = .002               # follow the track only beyond this xy change
FOLLOW_SPEED_MPS = .10                 # follow move duration = distance / speed
FOLLOW_MIN_S = .2
FOLLOW_TURN_S = 1.                     # minimum duration of a move that also turns the grasp
YAW_DEADBAND_RAD = np.radians(2.)      # re-aim the grasp only beyond this axis change


def as_bin_spot(value):
    """놓을 상자. BinSpot은 그대로, (x, y)만 주면 바닥 0·고정 상자 크기로 본다(#534 전 호출·시험과 같은 판정)."""
    if isinstance(value, BinSpot):
        return value
    x, y = (float(v) for v in value)
    return BinSpot("bin_xy", "BOLT_A", (x, y), 0., FIXED_BIN_SIZE_M)


class SortFailure(RuntimeError):
    """A failure that can be returned to B as a reason code."""


class SortCanceled(RuntimeError):
    """Controller goals ended and subsequent joint feedback confirmed a stop."""


class SimPoses:
    """Latest simulation poses of all sort_cell parts (execution feedback and evaluation log only).

    #852: 같은 메시지의 파레트 모델(`pallet_` 이름) 자세도 따로 모은다. 상자 도착 판정을 실제 상자 자리로 하는 데만 쓴다.
    """

    def __init__(self, world="sort_cell"):
        from threading import Lock
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node
        self._lock, self._poses, self._pallets, self._node = Lock(), {}, {}, Node()
        self._topic = f"/world/{world}/pose/info"
        if not self._node.subscribe(Pose_V, self._topic, self._on_poses):
            raise RuntimeError(f"cannot subscribe to {self._topic}")

    def _on_poses(self, message):
        poses, pallets = {}, {}
        for pose in message.pose:
            p, q = pose.position, pose.orientation
            if pose.name.startswith("part_"):
                poses[pose.name] = (np.array([p.x, p.y, p.z]), (q.w, q.x, q.y, q.z))
            elif pose.name.startswith("pallet_"):
                # #852: 파레트는 월드 (x, y, yaw)만 쓴다(상자는 파레트와 한 몸)
                yaw = math.atan2(2. * (q.w * q.z + q.x * q.y), 1. - 2. * (q.y * q.y + q.z * q.z))
                pallets[pose.name] = (p.x, p.y, yaw)
        with self._lock:
            self._poses.update(poses)
            self._pallets.update(pallets)

    def __call__(self):
        with self._lock:
            return dict(self._poses)

    def pallets(self):
        """#852: 파레트 모델 이름 → 마지막으로 받은 월드 (x, y, yaw)."""
        with self._lock:
            return dict(self._pallets)

    def forget(self, name):
        """Drop a removed part: later pose messages no longer carry it, so its last pose would stay (#503 ④)."""
        with self._lock:
            self._poses.pop(name, None)

    def close(self):
        self._node.unsubscribe(self._topic)


class GazeboSortExecutor:
    """Use B's static pick target and verify it against the simulation."""

    def __init__(self, node, project_root: Path, *, moving=False, pose_source="sim",
                 track_topic=TRACK_TOPIC, sim_truth_log=None, grasp_height_offset_m=None,
                 bin_layout: BinLayout | None = None, moving_settle_max_s: float = MOVING_SETTLE_MAX_S):
        if pose_source not in POSE_SOURCES:
            raise ValueError(f"pose_source must be one of {POSE_SOURCES}: {pose_source!r}")
        if not np.isfinite(moving_settle_max_s) or moving_settle_max_s < 0:
            raise ValueError(f"moving_settle_max_s must be finite and >= 0: {moving_settle_max_s!r}")

        # #753c: 따라 잡기 단계의 정착 대기 SIM 상한과, 그 단계를 도는 동안만 정해 두는 (목표, 상한 ns)
        self.moving_settle_max_ns = int(round(moving_settle_max_s * 1e9))
        self._settle_limit = None
        self.node = node
        path = project_root / "scripts" / "pick_bolt_demo.py"
        spec = importlib.util.spec_from_file_location("c_pick_bolt_kinematics", path)
        self.demo = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.demo)
        self.chain = self.demo.load_chain()
        self.grasp_height_offset = dict(GRASP_HEIGHT_OFFSET_M)
        for part, value in (grasp_height_offset_m or {}).items():
            if part not in PARTS or not np.isfinite(value) or abs(value) > .005:
                raise ValueError(f"grasp height offset must be a part in {tuple(PARTS)} within 5 mm: {part}={value}")
            self.grasp_height_offset[part] = float(value)
        self.arm = None
        self.moving = moving
        # #534: 종류별 상자 목록. 없으면 1~3주차 고정 상자 표
        self.bin_layout = FIXED_LAYOUT if bin_layout is None else bin_layout
        self.placed_bin_id = None              # #534: 마지막 목표가 도착을 확인한 상자 이름(BinCount bin_id)
        self._lift_z = None                    # #534: 이 목표의 B lift 높이(먼저 올림 auto 판정)
        self.cancel_requested = lambda: False
        self.home_after_cancel = lambda: False   # #394: set per goal; a cancel from A/B ends at home
        self.place_table_current = lambda: True  # #535: 놓기 직전 표 세대 확인(목표마다 받음, 설계 §5.4 D7)
        self.place_retarget = lambda: None       # #739: 세대가 다를 때 새 표의 놓을 곳(PlaceRetarget, 못 정하면 None)
        self.place_wait = lambda: None           # #787: 못 정했을 때 기다릴지(PlaceWait, 안 기다리면 None)
        self._active_grip_target = None
        self._contact_seen = False             # #380: the last close stopped on contact (fingers on a part)
        self._grip_watch = None                # #380: (closer, first result future) watched while the arm moves
        self.grip_outcome = None               # #380: last close decision, for the event log
        self._goal_tracker = None              # #380 (a): sim-mode pose tracker of the running goal
        self.stop_detector = StopDetector(self.demo.JOINTS)   # arm joints only, SIM-time window (#394)
        self.active_grip = None
        self._active_grip_revision = 0
        self._grip_command_revision = 0
        self.holding_object = False
        self.home = np.array(HOME_JOINTS)
        self._home_logged = False
        self._arm_moved = False
        self._retreat_z = None
        self._deferred_arm = None              # #463 Q6: home trajectory sent after a success, not awaited
        self._deferred_home_end_ns = 0         # #753c: 그 HOME 궤적이 끝날 SIM 시각(보낸 시각 + 궤적 시간, 모르면 0)
        self._deferred_grip = None             # #463 Q6: full-open gripper command sent with it, not awaited
        self._released_empty = False           # #463 Q2: last release let the part go (bin arrival confirmed)
        self.event_log = None
        self.node.create_subscription(JointState, "/joint_states", self._observe_velocity, 10)
        self.pose_source = pose_source
        self.sim_poses = None
        self.truth_log = None
        self._track = None
        self._last_track_message = None
        if pose_source == "track":
            from eyetoarm_interfaces.msg import TrackStateArray
            self.node.create_subscription(TrackStateArray, track_topic, self._on_track_message, 10)
            self.sim_poses = SimPoses()
            if sim_truth_log is not None:
                self.truth_log = SimTruthLog(self.sim_poses, open(sim_truth_log, "a", encoding="utf-8"))
        self.node.get_logger().info(f"SortPart executor pose_source={pose_source} moving={moving} "
                                    f"grasp_height_offset_mm={ {k: v * 1000. for k, v in self.grasp_height_offset.items()} }")
        self.node.get_logger().info(f"SortPart bin layout {self.bin_layout.summary()} rise_first_s={RISE_FIRST_S}")
        self.node.get_logger().info(f"SortPart moving settle max_s={moving_settle_max_s:g} (SIM, follow steps only)")
        if pose_source == "track" and not moving:
            self.node.get_logger().info(
                f"SortPart static settle window_s={STILL_WINDOW_S} still_mm={STILL_M * 1000.:g} "
                f"wait_max_s={STILL_WAIT_MAX_S} redescend_max={REDESCEND_MAX} follow_period_s={FOLLOW_PERIOD_S} "
                f"follow_deadband_mm={FOLLOW_DEADBAND_M * 1000.:g} follow_speed_mps={FOLLOW_SPEED_MPS} "
                f"yaw_deadband_deg={np.degrees(YAW_DEADBAND_RAD):g}")

    def _on_track_message(self, message):
        self._last_track_message = message
        if self._track is not None:
            self._track.on_message(message)

    def _now_ns(self):
        return self.node.get_clock().now().nanoseconds

    def _record_truth(self, stage, goal, xyz):
        if self.truth_log is not None:
            self.truth_log.record(stage, goal.goal_id, goal.part_track_id, xyz, self._now_ns())

    def _event(self, goal, event, **fields):
        if self.event_log is not None:
            self.event_log.record(event, goal_id=goal.goal_id, part_class=goal.part_class,
                                  track_id=goal.part_track_id, pose_source=self.pose_source, **fields)

    def _observe_velocity(self, message):
        """Feed arm joint positions with their SIM stamp to the stop detector. The gripper joint is not
        used: while it holds a small bolt its velocity keeps jittering (A #354 D-13, #358)."""
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        self.stop_detector.add(stamp or self._now_ns(), dict(zip(message.name, message.position)))

    def _confirm_stopped(self):
        """팔 관절이 판정 창 동안 멈춰 있을 때까지 기다린다. SIM 상한은 노드 시계가 아니라 관절 표본의 도장으로
        잰다(쉰 뒤 노드 시계는 낡음, #394 H-ES). SIM 시계가 멈춘 경우는 벽시계 상한이 막는다.
        확인을 시작하기 전(목표 사이 쉬는 동안보다 앞)의 표본은 판정기가 끊김 규칙으로 버린다(#776)."""
        self.stop_detector.reset()
        wall_end = time.monotonic() + STOP_LIMIT_NS / 1e9 * STOP_REAL_FACTOR
        while not self.stop_detector.stopped() and time.monotonic() < wall_end:
            if self.stop_detector.span_ns() >= STOP_LIMIT_NS:
                break
            rclpy.spin_once(self.node, timeout_sec=.05)
        if not self.stop_detector.stopped():
            raise SortFailure("STOP_UNCONFIRMED")

    def _connect_arm(self):
        """Create the demo arm once; its controller calls go through _dispatch and its follow through
        _arm_follow (#503 가: the moving close is watched while the joints settle too)."""
        if self.arm is None:
            self.arm = self.demo.Arm(self.node)
            self.arm._call = self._dispatch
            self.arm.follow = self._arm_follow

    def _ensure_arm_home(self):
        self._connect_arm()
        self._log_home()

    def _arm_follow(self, waypoints, seconds):
        """pick_bolt_demo Arm.follow (same goal, same limits) with the moving-close watch also run while the
        joints settle after the controller reports success (#503 가, #410: the watch stopped during this wait
        and the first close command was left running). Returns the max joint error to the last waypoint."""
        times = [seconds * k / len(waypoints) for k in range(1, len(waypoints) + 1)]
        self._dispatch(self.arm.trajectory, self._trajectory_goal(waypoints, times), seconds * 25 + 30)
        target = np.asarray(waypoints[-1], dtype=float)
        end = time.monotonic() + ARM_SETTLE_MAX_S

        # #753c: 따라 잡기 단계면 SIM 시간 상한도 둔다(SIM 시각을 모르면 벽시계 상한만)
        limit = self._settle_limit
        settle_from = self._now_ns() if limit is not None else 0
        capped = False
        while time.monotonic() < end and np.max(np.abs(self.arm.joints() - target)) > ARM_SETTLE_RAD:
            if limit is not None and settle_from > 0 and self._now_ns() - settle_from >= limit[1]:
                capped = True
                break
            rclpy.spin_once(self.node, timeout_sec=.05)
            if self._grip_watch is not None:
                self._watch_grip()
        error = float(np.max(np.abs(self.arm.joints() - target)))

        if capped:
            waited_ms = (self._now_ns() - settle_from) / 1e6
            self.node.get_logger().warning(
                f"SortPart MOVING_SETTLE_LIMIT goal={limit[0].goal_id} limit_ms={limit[1] / 1e6:.0f} "
                f"waited_ms={waited_ms:.0f} error_rad={error:.6f}: not settled, going on")
            self._event(limit[0], "moving_settle_limit", limit_ns=limit[1], waited_ms=waited_ms, error_rad=error)
        return error

    def _log_home(self):
        """Log the fixed home and the joints seen first, once."""
        if not self._home_logged:
            self._home_logged = True
            self.node.get_logger().info(f"SortPart HOME fixed joints={np.round(self.home, 4).tolist()} "
                                        f"current={np.round(self.arm.joints(), 4).tolist()}")

    def refresh_hold_from_joint(self):
        """HOME 확인 뒤 쥠 여부를 정한다. holding_object를 돌려준다.

        재시작 직후(이 실행에서 그리퍼 명령을 한 번도 내지 않음)에는 근거가 관절값뿐이므로 열림 + 0.05 rad를 넘게 닫혀
        있으면 쥠으로 본다(그리퍼 목표가 성공하지 않았을 때 C가 쓰는 대체 판단과 같음).
        그리퍼 명령을 낸 적이 있으면 그 결과로 이미 정한 판단(stalled·접촉 감시·접촉 하한, #380·#700)을 그대로 둔다.
        #851: 목표 실패 뒤 HOME 복귀에서 빈 그리퍼 열기가 0.086 rad에서 취소되어 「접촉 전 취소, 쥔 것 없음」으로
        판단했는데, 6초 뒤 교대 구역 반납의 HOME 확인이 관절값만 보고 쥠으로 덮어써 E-STOP(HOLDING_AT_HOME)이 걸렸다."""
        self._ensure_arm_home()
        joint = self.arm.state.get(self.demo.GRIPPER_JOINT, self.demo.GRIP_OPEN)
        closed = joint > self.demo.GRIP_OPEN + .05

        # 이 실행에서 그리퍼 명령을 낸 적이 있으면 명령 결과로 정한 판단을 관절값으로 덮지 않는다
        if self._grip_command_revision > 0:
            if closed and not self.holding_object:
                self.node.get_logger().info(f"SortPart hold check keeps not holding joint={joint:.3f}: "
                                            "decided by the last gripper command")
            return self.holding_object

        # 재시작 직후: 관절값만으로 판단
        if closed:
            self.holding_object = True
        return self.holding_object

    def at_home(self, tolerance=.01):
        """모든 팔 관절이 고정 HOME에서 `tolerance` rad 안이면 참(먼저 팔에 연결한다).

        #776: 성공 뒤 기다리지 않고 보낸 HOME 궤적(#463 Q6)이 남아 있으면 먼저 그 결과를 받고 관절값을 새로 받은
        뒤에 본다. 목표 사이에는 팔 노드를 아무도 spin하지 않아 관절값이 HOME 궤적을 보내던 때(놓기 자세)에 멈춰
        있기 때문이다. 결과를 제한 시간 안에 받지 못하거나 정지를 확인하지 못하면 SortFailure(STOP_UNCONFIRMED)."""
        self._ensure_arm_home()
        if self._deferred_arm is not None:
            self._settle_deferred_home()
        return bool(np.max(np.abs(self.arm.joints() - self.home)) <= tolerance)

    def _settle_deferred_home(self):
        """#776: 미뤄 둔 HOME 궤적(과 함께 보낸 그리퍼 열기)이 끝나기를 기다리고, 정지 확인으로 관절값을 새로 받는다.

        그리퍼 열기도 기다리는 까닭: HOME 확인 뒤 refresh_hold_from_joint가 그리퍼 관절을 보는데, 열리는 도중
        값(놓기 각 0.40 rad 등)을 보면 빈손을 쥠으로 잘못 본다. #851부터는 그리퍼 명령을 낸 뒤에는 관절값으로 쥠을
        새로 켜지 않아 이 위험이 없지만, 다음 목표가 열린 그리퍼로 시작하도록 기다리기는 그대로 둔다.
        궤적이 성공으로 끝났는지와 상관없이 판단은 새로 받은 관절값으로 한다(at_home이 HOME과 비교).
        성공이 아니면 기록만 남긴다. 그때는 관절값이 HOME이 아니어서 부르는 쪽이 move_home으로 간다."""
        limit_s = STOP_LIMIT_NS / 1e9 * STOP_REAL_FACTOR
        for kind in ("arm", "grip"):
            handle = self._deferred_arm if kind == "arm" else self._deferred_grip
            if handle is None:
                continue
            result = handle.get_result_async()

            # 아직 도는 중이면 끝나기를 기다린다(HOME 궤적은 수 초, 상한은 정지 확인의 벽시계 상한과 같음)
            if not result.done():
                rclpy.spin_until_future_complete(self.node, result, timeout_sec=limit_s)
            if not result.done():
                raise SortFailure("STOP_UNCONFIRMED")

            # 끝난 명령은 더 멈출 것이 없으므로 잊는다(halt_deferred가 취소하려 하지 않게)
            if kind == "arm" and self._deferred_arm is handle:
                self._deferred_arm = None
            elif kind == "grip" and self._deferred_grip is handle:
                self._deferred_grip = None
            status = getattr(result.result(), "status", None)
            if status != GoalStatus.STATUS_SUCCEEDED:
                self.node.get_logger().warning(f"SortPart deferred {kind} ended status={status}; checking joints")

        # 정지 확인이 spin하는 동안 관절값(Arm 구독)도 새로 받는다
        self._confirm_stopped()

    def last_seen_at_home(self, tolerance=.01):
        """#514 B1(get_run의 in_handover_zone): 마지막으로 받은 팔 관절값이 고정 HOME에서 `tolerance` rad 안이면
        참. 읽기만 하므로(연결·spin 없음) 다른 스레드에서 불러도 된다. 팔이 아직 연결되지 않았거나 받지 못한
        관절이 있으면, 그리고 기다리지 않고 보낸 HOME 이동(#463 Q6)이 아직 돌 수 있으면 거짓."""
        arm = self.arm
        if arm is None or self._deferred_arm is not None:
            return False
        try:
            joints = arm.joints()
        except KeyError:            # 아직 받지 못한 관절
            return False
        return bool(np.max(np.abs(joints - self.home)) <= tolerance)

    def deferred_home_end_ns(self):
        """#753c: 성공 뒤 기다리지 않고 보낸 HOME 궤적(#463 Q6)이 아직 남아 있으면 그 궤적이 끝날 SIM 시각, 없으면 0.
        읽기만 하므로 다른 스레드에서 불러도 된다. 끝 시각이 지났어도 다른 명령이 대신하기 전까지는 그 값을 돌려준다."""
        return self._deferred_home_end_ns if self._deferred_arm is not None else 0

    def move_home(self):
        """Move the arm to its saved initial pose without touching the gripper."""
        if self.active_grip is not None:
            raise SortFailure("GRIPPER_ACTION_ACTIVE")
        self._ensure_arm_home()
        self.cancel_requested = lambda: False
        self._confirm_stopped()
        self.node.get_logger().info("SortPart HOME start; gripper and conveyor unchanged")
        error = self.arm.follow([self.home], 3. / ARM_SPEED_MULTIPLIER)
        if error > .015:
            raise SortFailure(f"HOME_TRACKING_ERROR: {error:.6f} rad")
        self._confirm_stopped()
        self.node.get_logger().info("SortPart HOME done")

    def recover_home(self):
        """If grasp feedback says an object is held, release it here, then home the arm."""
        if self.active_grip is not None:
            raise SortFailure("GRIPPER_ACTION_ACTIVE")
        self._ensure_arm_home()
        self.cancel_requested = lambda: False
        self._confirm_stopped()
        if self.holding_object:
            self.node.get_logger().info("SortPart RECOVER releasing held object at current pose")
            current = self.arm.joints()
            pose = self.demo.forward(self.chain, current)
            x, y, z = pose[:3, 3]
            if np.linalg.norm(pose[:3, 2] - DOWN) > .02:
                raise SortFailure("RECOVERY_TOOL_NOT_VERTICAL")
            bin_surface = self.bin_layout.recover_surface_z((x, y))
            if .47 <= x <= .63 and abs(y) <= .60:
                surface = .100  # sort_cell conveyor top, with clearance from the edges
            elif bin_surface is not None:
                surface = bin_surface  # #534: 표의 볼트 상자 바닥 + 0.004(벽에서 충분히 안쪽)
            else:
                raise SortFailure("RECOVERY_NO_KNOWN_SUPPORT")
            release_z = surface + self.demo.FINGER_REACH + self.demo.TIP_CLEARANCE
            if z < release_z - .002:
                raise SortFailure("RECOVERY_BELOW_RELEASE_HEIGHT")
            self._move_vertical(release_z, 2.)
            self._grip(self.demo.GRIP_OPEN)
            self._move_vertical(max(z, release_z + .09), 1.5)
        self.move_home()
        # #503 ③ (#477): opening does not free a bolt stuck in the fingers (#346, #410); do not report a release
        # while a part is still at the fingertips. Without simulation poses this cannot be checked (logged).
        stuck = self.stuck_part()
        if stuck is None and self._part_positions() is None:
            self.node.get_logger().warning("SortPart RECOVER release not verified: no simulation part poses")
        if stuck is not None:
            self.holding_object = True
            self.node.get_logger().error(f"SortPart RECOVER part still in the gripper part={stuck[0]} "
                                         f"distance_mm={stuck[1] * 1000.:.1f}")
            raise SortFailure("PART_STILL_IN_GRIPPER")

    def _fingertip(self):
        """Fingertip point (tool minus FINGER_REACH) at the current joints."""
        return self.demo.forward(self.chain, self.arm.joints())[:3, 3] - [0., 0., self.demo.FINGER_REACH]

    def held_part_at_home(self):
        """#858 고침 1: HOME에서 손끝 STUCK_NEAR_M 안에 시뮬 부품이 있으면 쥔 것으로 보고 (이름, 거리 m)를
        돌려준다. 이때 쥠 판단도 참으로 두어 ~/recover가 그 자리에서 놓게 한다(거짓이면 놓지 않고 HOME으로
        가 PART_STILL_IN_GRIPPER로 실패함). HOME 손끝은 벨트 윗면보다 약 0.32 m 위라 손끝 가까운 부품은 쥔
        부품뿐이다. 시뮬 정답 위치가 없으면(실기) 늘 None."""
        if self.sim_poses is None:
            return None
        held = self.stuck_part()
        if held is not None:
            self.holding_object = True
            self.node.get_logger().error(f"SortPart part at the fingertips at home part={held[0]} "
                                         f"distance_mm={held[1] * 1000.:.1f}: holding")
        return held

    def stuck_part(self, radius=STUCK_NEAR_M):
        """(name, distance m) of the simulation part nearest the fingertips within `radius`, else None.
        Simulation truth only (#503); None as well when no part poses are known (sim mode outside a goal)."""
        self._connect_arm()
        if self.sim_poses is not None:
            parts = {name: np.asarray(p) for name, (p, _) in self.sim_poses().items()}
        elif self._goal_tracker is not None:
            parts = {"goal": np.asarray(self._goal_tracker.pose()[0])}
        else:
            return None
        tip = self._fingertip()
        near = [(float(np.linalg.norm(p - tip)), name) for name, p in parts.items()]
        near = [(d, name) for d, name in near if d <= radius]
        if not near:
            return None
        distance, name = min(near)
        return name, distance

    def remove_sim_part(self, name):
        """#503 ④: remove one simulation model (the stuck part) through Gazebo's remove service, the call the
        part feeder uses. Raises SortFailure on any failure. Only for the simulation stand-in of a person
        freeing the gripper; the receiver offers it only with simulation poses."""
        if self.sim_poses is None:
            raise SortFailure("SIM_POSES_UNAVAILABLE")
        try:
            reply = subprocess.run(
                ["gz", "service", "-s", "/world/sort_cell/remove", "--reqtype", "gz.msgs.Entity",
                 "--reptype", "gz.msgs.Boolean", "--timeout", "5000", "--req", f'name: "{name}" type: MODEL'],
                capture_output=True, text=True, timeout=REMOVE_TIMEOUT_S, check=True).stdout
        except (subprocess.SubprocessError, OSError) as exc:
            raise SortFailure(f"SIM_REMOVE_FAILED: {type(exc).__name__}: {exc}") from exc
        if "data: true" not in reply:
            raise SortFailure(f"SIM_REMOVE_REFUSED: {reply.strip()}")
        self.sim_poses.forget(name)

    def _move_vertical(self, z, seconds):
        current = self.arm.joints()
        pose = self.demo.forward(self.chain, current)
        start = pose[:3, 3]
        if abs(z - start[2]) > .001:
            self._follow(self._line(start, np.r_[start[:2], z], pose[:3, :3], current), seconds)

    def _check_cancel(self):
        if self.cancel_requested():
            self._finish_grip()
            self._confirm_stopped()
            raise SortCanceled()

    _goal_part = None   # 실행 중인 목표의 부품 종류(#700). 목표 밖(재시작·복구)에서는 None

    def _finish_grip(self):
        self._grip_watch = None
        if self.active_grip is None:
            return
        handle, self.active_grip = self.active_grip, None
        result = handle.get_result_async()
        if not result.done():
            handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self.node, result, timeout_sec=5.)
        if not result.done():
            raise SortFailure("STOP_UNCONFIRMED")
        reply = result.result()
        if self._active_grip_revision == self._grip_command_revision:
            if getattr(reply, "status", None) == GoalStatus.STATUS_SUCCEEDED:
                self.holding_object = (bool(getattr(reply.result, "stalled", False))
                                       or self._closed_short(self._active_grip_target)
                                       or self._closing_contact(self._active_grip_target))
            else:
                self.holding_object = self._holding_after_unfinished_grip(reply)

    def _holding_after_unfinished_grip(self, reply):
        """성공으로 끝나지 않은(취소 등) 그리퍼 명령 뒤에 쥐고 있다고 볼지.

        관절이 열림 + 0.05 rad를 넘으면 쥠으로 보되, 실행 중인 목표의 부품 종류를 알고 접촉이 한 번도 없었으며(결과의
        stalled·접촉 감시 모두) 관절이 그 볼트의 접촉 하한(`k_min_for`) 아래이면 쥠이 아니다. 손가락이 아직 볼트보다
        넓게 벌어져 있다. 이동 집기는 접근 전에 이미 좁혀 두므로(PICK_WIDTH_RAD 0.62·0.55) 관절값만 보면 닫는 도중의
        취소는 빈손이어도 늘 쥠이 되어 E-STOP이 걸렸다(#699·#700, A 결정 2026-12-10).
        """
        if self.arm is None:
            return False
        joint = self.arm.state.get(self.demo.GRIPPER_JOINT, self.demo.GRIP_OPEN)
        if joint <= self.demo.GRIP_OPEN + .05:
            return False
        part = self._goal_part
        if part is None or self._contact_seen or getattr(getattr(reply, "result", None), "stalled", False):
            return True
        k_min = k_min_for(PARTS[part][1] * 2000.)
        if joint >= k_min:
            return True
        self.node.get_logger().info(f"SortPart grip canceled before contact part={part} joint={joint:.3f} "
                                    f"below={k_min:.3f}: not holding")
        return False

    def _grip(self, position, settle=0.5):
        """Command the gripper and retain its controller's stalled/holding indication."""
        self._grip_command_revision += 1
        try:
            result = self.arm.grip(position, settle=settle)
        except SortCanceled:
            joint = self.arm.state.get(self.demo.GRIPPER_JOINT)
            if joint is not None:
                if float(position) <= self.demo.GRIP_OPEN + 1e-6:
                    self.holding_object = self.holding_object and joint > self.demo.GRIP_OPEN + .015
                elif float(position) >= self.demo.GRIP_CLOSED - .01:
                    self.holding_object = joint > self.demo.GRIP_OPEN + .05 and self._closed_short(position)
            raise
        if float(position) <= self.demo.GRIP_OPEN + 1e-6:
            self.holding_object = False
            self._contact_seen = False
        else:
            self.holding_object = (bool(getattr(result, "stalled", False)) or self._closed_short(position)
                                   or self._closing_contact(position))
        return result

    def _closing_contact(self, target):
        """#380: a closing command after the fingers stopped on contact (ContactCloser "stall") holds a
        part even when the re-command is reached exactly (contact + 0.005 leaves no shortfall)."""
        return self._contact_seen and target is not None and float(target) > self.demo.GRIP_OPEN + 1e-6

    def _closed_short(self, target):
        """#394: the gripper stopped short of a closing command, so a part is between the fingers. The
        controller's `stalled` is not reported while a small bolt makes the joint velocity jitter (A #358)."""
        if target is None or self.arm is None or float(target) <= self.demo.GRIP_OPEN + 1e-6:
            return False
        joint = self.arm.state.get(self.demo.GRIPPER_JOINT)
        return joint is not None and float(target) - joint > GRIP_SHORT_RAD

    def _dispatch(self, client, goal, limit):
        self._check_cancel()
        send = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, send, timeout_sec=5.)
        if not send.done():
            raise SortFailure("STOP_UNCONFIRMED")
        handle = send.result()
        if not handle.accepted:
            raise SortFailure("CONTROLLER_REJECTED_GOAL")
        self._forget_deferred(client)
        result = handle.get_result_async()
        end = time.monotonic() + limit
        while not result.done() and not self.cancel_requested() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.05)
            if self._grip_watch is not None:
                self._watch_grip()
        if not result.done():
            handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self.node, result, timeout_sec=5.)
            if not result.done():
                raise SortFailure("STOP_UNCONFIRMED")
            self._confirm_stopped()
            if not self.cancel_requested():
                raise SortFailure("CONTROLLER_TIMEOUT")
        self._check_cancel()
        response = result.result()
        if response.status != GoalStatus.STATUS_SUCCEEDED and not getattr(response.result, "stalled", False):
            raise SortFailure("CONTROLLER_FAILED")
        return response.result

    def _forget_deferred(self, client):
        """#463 Q6: an accepted new command on a controller has replaced the deferred one there."""
        if self.arm is not None and client is self.arm.trajectory:
            self._deferred_arm = None
        elif self.arm is not None and client is self.arm.gripper:
            self._deferred_grip = None

    def _send_async(self, client, goal):
        """Send a controller goal and return its handle without waiting for the result (#463 Q6)."""
        send = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, send, timeout_sec=5.)
        if not send.done():
            raise SortFailure("STOP_UNCONFIRMED")
        handle = send.result()
        if not handle.accepted:
            raise SortFailure("CONTROLLER_REJECTED_GOAL")
        self._forget_deferred(client)
        return handle

    def _trajectory_goal(self, points, times):
        """FollowJointTrajectory goal through `points` reached at `times` (seconds from start, increasing)."""
        from builtin_interfaces.msg import Duration
        from control_msgs.action import FollowJointTrajectory
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = JointTrajectory(joint_names=list(self.demo.JOINTS))
        for q, t in zip(points, times):
            goal.trajectory.points.append(JointTrajectoryPoint(
                positions=[float(v) for v in q], time_from_start=Duration(sec=int(t), nanosec=int((t % 1) * 1e9))))
        return goal

    def _gripper_goal(self, position):
        """ParallelGripperCommand goal for the gripper joint."""
        from control_msgs.action import ParallelGripperCommand
        goal = ParallelGripperCommand.Goal()
        goal.command = JointState(name=[self.demo.GRIPPER_JOINT], position=[float(position)])
        return goal

    def halt_deferred(self):
        """#463 Q6: cancel a home trajectory / gripper opening still running after a success and confirm the
        arm stopped (e-stop and run stop must not leave it moving). True when nothing was running."""
        handles = [h for h in (self._deferred_arm, self._deferred_grip) if h is not None]
        self._deferred_arm = self._deferred_grip = None
        if not handles:
            return True
        for handle in handles:
            result = handle.get_result_async()
            if not result.done():
                cancel = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self.node, cancel, timeout_sec=5.)
                if not cancel.done():
                    raise SortFailure("STOP_UNCONFIRMED")
        self.node.get_logger().info("SortPart deferred home halted")
        self._confirm_stopped()
        return False

    def _rotation(self, xyzw):
        q = np.asarray(xyzw)
        if not np.all(np.isfinite(q)) or not .99 <= np.linalg.norm(q) <= 1.01:
            raise SortFailure("INVALID_ORIENTATION")
        x, y, z, w = q / np.linalg.norm(q)
        rotation = self.demo.quaternion_matrix(w, x, y, z)
        if np.linalg.norm(rotation[:, 2] - DOWN) > .02:
            raise SortFailure("UNSUPPORTED_GRIPPER_ORIENTATION")
        return rotation

    def _solve(self, xyz, rotation, seed):
        joints = self.demo.solve_ik(self.chain, self.demo.transform(rotation, xyz), seed)
        if np.max(np.abs(joints)) >= 6.2 or abs(joints[2]) >= 3.1:
            raise SortFailure("JOINT_LIMIT")
        return joints

    def _line(self, start, target, rotation, seed):
        path = []
        for t in np.linspace(.05, 1., 20):
            seed = self._solve(start + (target - start) * t, rotation, seed)
            path.append(seed)
        return path

    def _follow(self, path, seconds):
        self._arm_moved = True
        error = self.arm.follow(path, seconds / ARM_SPEED_MULTIPLIER)
        if error > .015:
            target = np.asarray(path[-1], dtype=float)
            actual = self.arm.joints()
            self.node.get_logger().error(
                f"ARM_TRACKING_ERROR max_error={error:.6f} rad "
                f"target={np.round(target, 4).tolist()} actual={np.round(actual, 4).tolist()}")
            raise SortFailure("ARM_TRACKING_ERROR")

    def _check_stationary(self, tracker, initial):
        if self.pose_source == "track":
            tracker.check_stationary(initial)
        elif np.linalg.norm(tracker.pose()[0] - initial) > .002:
            raise SortFailure("PART_MOVED")

    def execute(self, goal, feedback: Callable[[str], None], cancel_requested: Callable[[], bool],
                home_after_cancel: Callable[[], bool] = lambda: False,
                *, wait_for_resume: Callable[[], bool] = lambda: False,
                place_table_current: Callable[[], bool] = lambda: True,
                place_retarget: Callable[[], object] = lambda: None,
                place_wait: Callable[[], object] = lambda: None,
                on_target: Callable[[float, float, float, float], None] | None = None):
        """on_target(x_m, y_m, closing_x, closing_y): 그리퍼 관측을 반영해 팔이 향하는 집기 좌표와 손가락이 닫히는
        방향이 정해질 때마다 부른다(화면 표시용).
        place_retarget()(#739): 놓기 직전 세대가 다를 때 부른다. 새 표의 같은 종류 놓을 곳(PlaceRetarget)을 돌려주면
        그 상자에 놓고, None이면 예전처럼 PLACE_TABLE_STALE로 실패한다.
        place_wait()(#787): place_retarget()가 None일 때 부른다. PlaceWait를 돌려주면 쥔 채 HOME에서 정한 시간까지 새
        놓을 곳을 다시 묻고, None이면 기다리지 않는다."""
        self.on_target = on_target
        self.cancel_requested = cancel_requested
        self.home_after_cancel = home_after_cancel
        self.place_table_current = place_table_current
        self.place_retarget = place_retarget
        self.place_wait = place_wait
        self._check_cancel()
        if goal.goal_kind != "PICK_PLACE" or goal.part_class not in PARTS:
            raise SortFailure("UNSUPPORTED_GOAL_KIND")
        if goal.place_bin != goal.part_class:
            raise SortFailure("INVALID_BIN")
        if goal.frame_id != "base_link" or goal.timestamp_base != "SIM_TIME":
            raise SortFailure("UNSUPPORTED_FRAME_OR_CLOCK")

        name, radius = PARTS[goal.part_class]
        observed = np.asarray(goal.observed_position_mm) / 1000.
        place = np.asarray(goal.place_position_mm) / 1000.
        heights = np.array([goal.approach_height_mm, goal.lift_height_mm]) / 1000.
        width = goal.opening_width_mm / 1000.
        self.placed_bin_id = None
        if not np.all(np.isfinite(np.r_[observed, place, heights, width])) or not 2 * radius < width <= .030:
            raise SortFailure("INVALID_TARGET")
        # #534: 놓는 점(xy·바닥 기준 높이)이 이 종류의 상자 가운데 하나에 맞아야 함. 맞는 상자가 판정 상자
        bin_spot = self.bin_layout.match_place(goal.part_class, place)
        if bin_spot is None:
            raise SortFailure("INVALID_TARGET")
        place_rotation = self._rotation(goal.place_orientation_xyzw)

        demo = self.demo

        class PoseTracker(demo.PartTracker):
            def __init__(self, world, part):
                self.history = deque(maxlen=600)
                super().__init__(world, part)

            def _on_poses(self, message):
                stamp = message.header.stamp
                for pose in message.pose:
                    if pose.name == self._part:
                        p, q = pose.position, pose.orientation
                        with self._lock:
                            self._pose = (np.array([p.x, p.y, p.z]), (q.w, q.x, q.y, q.z),
                                          stamp.sec * 1_000_000_000 + stamp.nsec)
                            self.history.append(self._pose)
                        break

            def recent_motion(self, prefer_gripper=False):
                with self._lock:
                    sample = self._pose
                    old = next((pose for pose in reversed(self.history)
                                if pose[2] <= sample[2] - 250_000_000), None)
                if old is None or sample[2] - old[2] > 500_000_000:
                    raise SortFailure("SIM_POSE_STALE")
                return sample, (sample[0][:2] - old[0][:2]) / ((sample[2] - old[2]) / 1e9)

            def close(self):
                self._node.unsubscribe("/world/sort_cell/pose/info")

        if self.pose_source == "track":
            # #503 P3: the cached message is from before this goal (the node is not spun between goals); frames
            # captured before the goal give position only, the class and jump are judged from the capture on.
            tracker = TrackStreamTracker(goal.part_track_id, goal.part_class, self._now_ns, failure=SortFailure,
                                         judge_from_ns=goal.capture_stamp_ns)
            if self._last_track_message is not None:
                tracker.on_message(self._last_track_message)
            self._track = tracker
        else:
            tracker = PoseTracker("sort_cell", name)
        self._goal_tracker = tracker
        self._goal_part = goal.part_class
        try:
            return self._pick_and_place(goal, feedback, tracker, observed,
                                        place, place_rotation, heights, radius, bin_spot, wait_for_resume)
        finally:
            self._goal_tracker = None
            self._track = None
            self.place_table_current = lambda: True
            self.place_retarget = lambda: None
            self.place_wait = lambda: None
            tracker.close()
            try:
                self._finish_grip()
            finally:
                self._goal_part = None

    def _report_target(self, tracker, target_xy, closing_of):
        """그리퍼 관측을 쓴 목표면 on_target에 알린다. 표시용이라 예외가 목표를 멈추지 않는다."""
        on_target = getattr(self, "on_target", None)
        if on_target is None or not getattr(tracker, "used_gripper", False):
            return

        try:
            closing = closing_of()
            on_target(float(target_xy[0]), float(target_xy[1]), float(closing[0]), float(closing[1]))
        except Exception as exc:   # noqa: BLE001
            self.node.get_logger().warning(f"SortPart target report failed: {type(exc).__name__}: {exc}")

    def _deadline(self, goal, grace_ns=0):
        """GOAL_EXPIRED when the SIM clock reached valid_until_ns (+ grace_ns, #380 (b))."""
        if goal.valid_until_ns:
            now = self.node.get_clock().now().nanoseconds
            if now <= 0:
                raise SortFailure("SIM_CLOCK_UNAVAILABLE")
            if goal.capture_stamp_ns > now + 50_000_000:
                raise SortFailure("CAPTURE_IN_FUTURE")
            if now >= goal.valid_until_ns + grace_ns:
                raise SortFailure("GOAL_EXPIRED")

    def _pick_and_place(self, goal, feedback, tracker, observed, place,
                        place_rotation, heights, radius, bin_xy, wait_for_resume=lambda: False):
        """Run one goal. After a failure once the arm has moved, return home (not after a cancel
        or an unconfirmed stop); the failure reason is raised unchanged."""
        self._arm_moved = False
        self._retreat_z = None
        checkpoint = {}
        while True:
            try:
                if self.holding_object and "part" not in checkpoint and "bind_part" in checkpoint:
                    checkpoint["part"] = checkpoint["bind_part"]()
                if "part" in checkpoint and (self.holding_object or checkpoint.get("release_started")):
                    return self._place_part(goal, feedback, checkpoint, place, place_rotation, bin_xy, resuming=True)
                if self._retreat_z is not None:
                    self._deadline(goal)
                    self._move_vertical(max(self._retreat_z, self.demo.forward(self.chain, self.arm.joints())[2, 3]), 1.5)
                checkpoint.clear()
                return self._pick_and_place_steps(goal, feedback, tracker, observed, place,
                                                  place_rotation, heights, radius, bin_xy, checkpoint)
            except SortFailure as exc:
                if self._arm_moved and str(exc) not in NO_HOME_AFTER:
                    self._return_home(goal, f"failure:{exc}", retreat=True)
                raise
            except SortCanceled:
                if wait_for_resume():
                    continue
                if self._arm_moved and self.home_after_cancel():
                    self._home_after_cancel(goal)
                raise

    def _home_after_cancel(self, goal):
        """#394 (A decision, C item 10): after a confirmed cancel from A/B, rise straight up if low and
        use C's move_home (gripper untouched), so the link camera sees the belt again. Run stop and
        e-stop are left to C (stop_run homes afterwards, e-stop stays in place). A failed move only logs."""
        log = self.node.get_logger()
        log.info(f"SortPart CANCEL_HOME start goal={goal.goal_id} holding={self.holding_object}")
        self.cancel_requested = lambda: False
        try:
            self._finish_grip()
            if self._retreat_z is not None:
                current = self.arm.joints()
                pose = self.demo.forward(self.chain, current)
                start = pose[:3, 3]
                if start[2] < self._retreat_z:
                    try:
                        self._follow(self._line(start, np.r_[start[:2], self._retreat_z], pose[:3, :3], current), 1.5)
                    except SortFailure:
                        raise
                    except RuntimeError:
                        log.warning(f"SortPart CANCEL_HOME no straight retreat path goal={goal.goal_id}")
            self.move_home()
        except RuntimeError as exc:
            log.warning(f"SortPart CANCEL_HOME failed goal={goal.goal_id}: {type(exc).__name__}: {exc}")
            return
        log.info(f"SortPart CANCEL_HOME done goal={goal.goal_id} holding={self.holding_object}")

    def _pick_and_place_steps(self, goal, feedback, tracker, observed, place,
                              place_rotation, heights, radius, bin_xy, checkpoint):
        feedback("PLANNING")
        if self.pose_source == "track":
            initial, initial_orientation, still, velocity, correction = self._plan_from_track(goal, tracker, observed)
        else:
            start = tracker.pose()
            self._spin_for(.5)
            initial, initial_orientation, stamp = tracker.pose()
            dt = (stamp - start[2]) / 1e9
            if dt <= 0:
                raise SortFailure("SIM_POSE_STALE")
            self._deadline(goal)
            velocity = (initial - start[0]) / dt
            age = (stamp - goal.capture_stamp_ns) / 1e9
            correction = np.r_[velocity[:2] * max(0., age), 0.] if self.moving else np.zeros(3)
            if np.linalg.norm(initial - observed - correction) > .025:
                raise SortFailure("PART_NOT_AT_OBSERVATION")
            still = initial
            if not self.moving:
                self._check_stationary(tracker, start[0])
        self._connect_arm()
        self._log_home()
        current = self.arm.joints()
        offset = self.demo.FINGER_REACH + self.demo.TIP_CLEARANCE - radius
        self._retreat_z = heights[0] + offset
        self._lift_z = float(heights[1])
        candidates = []
        # Moving grasps apply the per-part correction incrementally in _moving_grasp.
        # Stationary grasps use the planned descent path, so apply it to that path's
        # pick height here. This also covers the stopped-belt track-settle path.
        grasp_height_offset = (0.0 if self.moving else
                               self.grasp_height_offset[goal.part_class])
        for candidate in goal.grasp_pose_candidates:
            pick = np.asarray(candidate.position_mm) / 1000.
            if (not np.all(np.isfinite(pick)) or np.linalg.norm(pick - observed) > .035
                    or not .097 <= pick[2] <= .115
                    or not np.all((heights >= pick[2] + .05) & (heights <= .35))):
                continue
            try:
                rotation = self._rotation(candidate.orientation_xyzw)
                pick_xy = pick[:2] + correction[:2]
                lead = velocity[:2] * (2. / ARM_SPEED_MULTIPLIER) if self.moving else 0
                approach, descent, lift, carry, lowering, at_pick, raised = self._paths(
                    pick_xy, pick[2] + grasp_height_offset + offset, lead, rotation, heights, offset,
                    place, place_rotation, current)
            except RuntimeError:
                continue
            cost = np.max(np.abs(approach - current))
            candidates.append((cost, approach, descent, lift, carry, lowering, rotation, at_pick, raised))
        if not candidates:
            raise SortFailure("IK_NO_SOLUTION")
        _, approach, descent, lift, carry, lowering, rotation, at_pick, raised = min(
            candidates, key=lambda plan: plan[0])
        self._deadline(goal)
        self._event(goal, "pick_plan", observed_position_m=observed.tolist(),
                    part_position_m=initial.tolist(), correction_m=correction.tolist(),
                    candidate_count=len(goal.grasp_pose_candidates), valid_candidate_count=len(candidates),
                    tool_pick_position_m=at_pick.tolist(), finger_offset_m=offset,
                    target_heights_m=heights.tolist(), grasp_height_offset_m=grasp_height_offset,
                    gripper_opening_mm=goal.opening_width_mm, bin_id=as_bin_spot(bin_xy).bin_id)
        feedback("EXECUTING")
        # #380 (b): check the deadline before opening a gripper left closed; the opening time does not
        # count against the goal (at most OPEN_GRACE_MAX_NS), and the wait after it is 0.1 s.
        self._deadline(goal)
        # #463 Q1/Q2: after a confirmed release the gripper is empty and at most partly open (or still
        # opening); the moving grasp narrows it to the pick width anyway, so it is not opened fully first.
        empty_after_release = self.moving and self._released_empty and not self.holding_object
        if (abs(self.arm.state[self.demo.GRIPPER_JOINT] - self.demo.GRIP_OPEN) > .015
                and not (empty_after_release and self.arm.state[self.demo.GRIPPER_JOINT]
                         <= RELEASE_OPEN_RAD + RELEASE_DONE_MARGIN_RAD)):
            opened_from = self._now_ns()
            self._grip(self.demo.GRIP_OPEN, settle=START_OPEN_SETTLE_S)
            spent = min(max(0, self._now_ns() - opened_from), OPEN_GRACE_MAX_NS)
            self._event(goal, "start_open", spent_ns=spent)
            self._deadline(goal, spent)
        if self.moving:
            # #463 Q1: narrow the gripper to the pick width while the arm approaches (was after it).
            self._start_grip(PICK_WIDTH_RAD[goal.part_class])
        self._follow([approach], 3.)
        if self.moving:
            self._await_grip()
            result, base_z = self._moving_grasp(tracker, initial, initial_orientation, at_pick, raised,
                                                rotation, goal, offset, checkpoint, prenarrowed=True)
            # 운반 끝점은 B 놓을 곳에서 구한 계획 값이고, 역기구학 시작점만 잡아 든 실제 자세로 바꾼다(#862: 실패하면 폴백).
            over_pose = self.demo.forward(self.chain, carry)
            release_pose = self.demo.forward(self.chain, lowering[-1])
            carry, lowering = self._carry_after_moving_grasp(goal, over_pose[:3,3], release_pose[:3,3],
                                                             place_rotation, carry)
        elif self.pose_source == "track":
            plan = (still, initial_orientation)
            lift, carry, lowering = self._settle_and_descend(
                goal, tracker, plan, (approach, descent, lift, carry, lowering, rotation, at_pick),
                heights, offset, place, place_rotation)
            checkpoint["bind_part"] = lambda: self._result_source(tracker, initial, offset)[0]
            self._close_on_part(goal)
            result, base_z = self._result_source(tracker, initial, offset)
            checkpoint["part"] = result
            self._follow(lift, 2.)
        else:
            self._check_stationary(tracker, still)
            self._follow(descent, 2.)
            try:
                self._check_stationary(tracker, still)
            except SortFailure:
                self._follow(list(reversed(descent[:-1])) + [approach], 2.)
                raise
            checkpoint["bind_part"] = lambda: self._result_source(tracker, initial, offset)[0]
            self._close_on_part(goal)
            result, base_z = self._result_source(tracker, initial, offset)
            checkpoint["part"] = result
            self._follow(lift, 2.)
        lifted_pose = result.pose()[0]
        lift_delta_m = float(lifted_pose[2] - base_z)
        self._event(goal, "lift_check", before_position_m=[float(v) for v in initial],
                    after_position_m=lifted_pose.tolist(), lift_delta_m=lift_delta_m,
                    required_lift_m=.025)
        if lift_delta_m < .025:
            self._grip(self.demo.GRIP_OPEN)
            raise SortFailure("MISSED")
        self.holding_object = True             # #380: the part came up with the fingers (simulation feedback)
        self._contact_seen = True              # kept until the gripper opens (a later grip result cannot clear it)
        checkpoint["part"] = result
        return self._place_part(goal, feedback, checkpoint, place, place_rotation, bin_xy,
                                planned=(carry, lowering))

    def _place_part(self, goal, feedback, checkpoint, place, place_rotation, bin_xy,
                    *, planned=None, resuming=False):
        """쥔 부품을 상자에 놓는다. bin_xy는 BinSpot(#534) 또는 예전처럼 (x, y)."""
        spot = as_bin_spot(bin_xy)
        if "retarget" in checkpoint:
            # #739: 앞서 새 상자로 바꿨음(E-STOP 뒤 다시 이어 놓을 때도 새 상자로)
            place, spot = checkpoint["retarget"]
        result = checkpoint["part"]
        if "arrival" not in checkpoint and not checkpoint.get("release_started") and not self.place_table_current():
            # #535(설계 §5.4 D7): 놓기 직전 그 종류의 표 세대가 목표와 다름 → 옛 상자에는 놓지 않음.
            # #739: 새 표의 같은 종류 상자를 정할 수 있으면 그곳에 놓고 계속, 못 정하면 실패(든 부품은 지금 실패 경로)
            place, spot = self._retarget_place(goal, checkpoint, place, spot)
            planned = None
        feedback("PLACING")
        release_z = place[2] + self.demo.FINGER_REACH
        clearance = max(release_z, self._retreat_z or release_z)
        if resuming and "arrival" not in checkpoint and not checkpoint.get("release_started"):
            tool = self.demo.forward(self.chain, self.arm.joints())[:3, 3]
            if np.linalg.norm(result.pose()[0] - (tool - [0., 0., self.demo.FINGER_REACH])) > .025:
                raise SortFailure("PART_LOST_BEFORE_RESUME")
        if "arrival" not in checkpoint and (not checkpoint.get("release_started") or self.holding_object):
            if planned is None:
                tool_z = self.demo.forward(self.chain, self.arm.joints())[2, 3]
                clearance = max(clearance, tool_z)
                self._move_vertical(clearance, 1.5)
                above = np.r_[place[:2], clearance]
                carry = self._solve(above, place_rotation, self.arm.joints())
                lowering = self._line(above, np.r_[place[:2], release_z], place_rotation, carry)
            else:
                carry, lowering = planned
                if self._lift_z is not None and self.bin_layout.needs_rise(spot, self._lift_z):
                    carry, lowering = self._rise_before_carry(goal, place, place_rotation)
            self._follow([carry], 3.)
            self._follow(lowering, 1.5)
            held = result.pose()[0]

            # #852: 놓기 직전 확인과 도착 판정은 실제 파레트 자세로 구한 같은 상자로 한다
            if not self._judge_spot(goal, checkpoint, spot).held_over(held):
                raise SortFailure("PART_LOST_BEFORE_RELEASE")
            checkpoint["release_started"] = True
            self._release()
        if "arrival" not in checkpoint:
            try:
                arrival = self._wait_for_bin(result, self._judge_spot(goal, checkpoint, spot))
            except SortFailure as exc:
                if str(exc) == "BIN_ARRIVAL_UNCONFIRMED":
                    self._raise_if_stuck(goal, result)
                raise
            checkpoint["arrival"] = arrival
            self._event(goal, "bin_arrival", arrived_stamp_ns=arrival, final_part_position_m=result.pose()[0].tolist(),
                        bin_id=spot.bin_id)
        self.placed_bin_id = spot.bin_id
        self._released_empty = not self.holding_object
        if planned is None:
            self._move_vertical(max(clearance, self.demo.forward(self.chain, self.arm.joints())[2, 3]), 1.5)
            self._return_home(goal, "success")
        elif not self.moving:
            self._follow([carry], 1.5)
            self._return_home(goal, "success")
        else:
            self._home_after_success(goal)      # #463 Q4/Q6: moving-belt runs only
        return checkpoint["arrival"]

    def _retarget_place(self, goal, checkpoint, place, spot):
        """#739: 쥔 부품을 놓을 곳을 새 표의 같은 종류 상자로 바꾼다. (새 놓는 점, 새 BinSpot)을 돌려준다.

        새 놓을 곳을 받지 못했거나, 그 xy가 이 종류의 어느 상자 판정에도 맞지 않으면 PLACE_TABLE_STALE로 실패한다.
        교대 구역을 바꿔야 하면 쥔 채 HOME(구역 밖)으로 빠진 뒤 바꾼다. 경로는 부르는 쪽이 지금 자세에서 다시 푼다.
        #787·#794: 새 놓을 곳이 없거나 새 구역을 이동 로봇이 쥐고 있으면(기다리면 풀릴 이유) HOME에서 기다린다.
        """
        # 1) 새 놓을 곳과 구역 바꾸기(구역은 HOME에서). 이동 로봇이 쥐고 있어 못 받으면 아래에서 기다림
        target, new, failure = self.place_retarget(), None, None
        if target is not None:
            new = self._retarget_spot(goal, target, place, spot)
            if target.switch_zone is not None:
                failure = self._switch_zone_at_home(target)
                if failure is not None:
                    target = None

        # 2) #787·#794: 기다리면 풀릴 이유면 쥔 채 HOME에서 기다린다(못 받으면 target은 None 그대로)
        if target is None:
            wait = self.place_wait()
            if wait is None and failure is not None:
                raise failure
            if wait is not None:
                target, new, failure = self._wait_for_place(goal, wait, spot, place, failure)
        if target is None:
            if failure is not None:
                raise failure
            self._event(goal, "place_retarget_refused", from_bin_id=spot.bin_id, why="no_target")
            raise SortFailure("PLACE_TABLE_STALE")

        new_place, new_spot = new
        checkpoint["retarget"] = (new_place, new_spot)
        self.node.get_logger().warning(
            f"SortPart PLACE_RETARGET goal={goal.goal_id} part={goal.part_class} {spot.bin_id} -> {new_spot.bin_id} "
            f"(table bin={target.bin_id} generation={target.generation} zone_switched={target.switch_zone is not None})")
        self._event(goal, "place_retarget", reason="표 바뀜 → 새 상자", from_bin_id=spot.bin_id,
                    to_bin_id=new_spot.bin_id, table_bin_id=target.bin_id, place_table_generation=target.generation,
                    slot_id=target.slot_id, from_place_m=np.asarray(place).tolist(), to_place_m=new_place.tolist(),
                    zone_switched=target.switch_zone is not None)
        return new_place, new_spot

    def _judge_spot(self, goal, checkpoint, spot):
        """#852: 놓기 직전 확인·도착 판정에 쓸 상자. 목표의 상자마다 한 번 구해 checkpoint에 둔다.

        파레트 표에서는 Gazebo 파레트 실제 자세로 구한 실제 상자(위치·회전)를 쓴다. 자세를 못 읽었거나 실제 상자가 표 자리에서
        크게 벗어났으면 표 상자를 그대로 쓰고 경고를 한 번 남긴다. 고정 상자 표는 표 상자 그대로다.
        놓는 동안 파레트는 팔 구역 잠금(#578)으로 움직이지 않으므로 도착 대기 중에 다시 읽지 않는다.
        """
        cached = checkpoint.get("judge_spot")
        if cached is not None and cached[0] == spot.bin_id:
            return cached[1]

        # 1) 실제 상자 구하기(고정 상자 표는 하지 않음)
        if self.bin_layout == FIXED_LAYOUT:
            judged, why = spot, None
        elif getattr(self.sim_poses, "pallets", None) is None:
            judged, why = spot, "no_pallet_poses"       # sim 모드처럼 Gazebo 자세 구독이 없음
        else:
            judged, why = real_bin_spot(spot, self.sim_poses.pallets())

        # 2) 기록: 표 상자로 돌아가면 경고 한 번, 실제 상자면 차이를 사건으로
        if why is not None:
            self.node.get_logger().warning(
                f"SortPart bin judge uses the table bin {spot.bin_id} goal={goal.goal_id}: {why}")
        if judged is not spot or why is not None:
            self._event(goal, "bin_judge", bin_id=spot.bin_id, source="table" if why else "pallet_pose",
                        reason=why, table_center_m=list(spot.center_xy_m), judge_center_m=list(judged.center_xy_m),
                        judge_yaw_deg=math.degrees(judged.yaw_rad))

        checkpoint["judge_spot"] = (spot.bin_id, judged)
        return judged

    def _retarget_spot(self, goal, target, place, spot):
        """#739: 새 놓을 곳의 (새 놓는 점, 새 BinSpot). 그 xy가 이 종류의 어느 상자에도 맞지 않으면 PLACE_TABLE_STALE.

        xy는 새 상자 기준값, 높이는 옛 상자 바닥 위 높이를 새 상자 바닥에 그대로 둔다.
        """
        xy = np.asarray(target.center_xy_m, dtype=float)
        new_spot = next((s for s in self.bin_layout.for_part(goal.part_class) if s.accepts_place_xy(xy)), None)
        new_place = None if new_spot is None else np.r_[xy, place[2] - spot.floor_z_m + new_spot.floor_z_m]
        if new_spot is None or not new_spot.accepts_place_z(new_place[2]):
            self._event(goal, "place_retarget_refused", from_bin_id=spot.bin_id, why="no_bin_at_target",
                        table_bin_id=target.bin_id, slot_id=target.slot_id, target_xy_m=xy.tolist())
            self.node.get_logger().error(f"SortPart PLACE_RETARGET refused goal={goal.goal_id}: no {goal.part_class} "
                                         f"bin at {np.round(xy, 3).tolist()} (table bin={target.bin_id})")
            raise SortFailure("PLACE_TABLE_STALE")
        return new_place, new_spot

    def _switch_zone_at_home(self, target, retreat=True):
        """#739: 쥔 채 구역 밖(HOME)으로 빠진 뒤 옛 구역 반납·새 구역 받기. 받으면 None, 못 받으면 그 SortFailure.

        #794: 못 받은 실패는 돌려주기만 한다. 기다리면 풀릴 이유인지는 부르는 쪽이 place_wait()로 묻는다.
        HOME에서 기다리는 중에는 이미 HOME이므로 retreat=False로 부른다.
        """
        self._check_cancel()
        if retreat:
            self._retreat_home_holding()
        try:
            target.switch_zone()
        except SortFailure as exc:
            return exc
        return None

    def _retreat_home_holding(self):
        """#739·#787: 쥔 채 위로 빠진 뒤 HOME(교대 구역 밖)으로 간다. 손은 건드리지 않는다."""
        if self._retreat_z is not None:
            self._move_vertical(max(self._retreat_z, self.demo.forward(self.chain, self.arm.joints())[2, 3]), 1.5)
        self._follow([self.home], 3.)

    def _wait_for_place(self, goal, wait, spot, place, failure=None):
        """#787: 쥔 채 HOME에서 새 놓을 곳을 기다린다. (PlaceRetarget 또는 None, (새 놓는 점, 새 BinSpot) 또는 None,
        마지막 구역 거절 SortFailure 또는 None)을 돌려준다. target이 None이면 부르는 쪽이 실패한다.

        SIM 시계로 ``wait.wait_s``까지 PLACE_WAIT_POLL_S마다 ``place_retarget()``를 다시 묻는다. SIM 시계가 멈춘 경우는
        벽시계 상한(wait_s × STOP_REAL_FACTOR)이 막는다. 취소·STOP(cancel_requested)·비상 정지·종료(wait.interrupted)가
        오면 바로 그만둔다. 시작·끝을 사건 기록(place_wait_start·place_wait_end)과 로그에 한 줄씩 남긴다.
        #794: 새 놓을 곳이 구역을 바꿔야 하면 여기서 바꾼다(받은 뒤 돌려준 target의 구역은 이미 바뀜). 이동 로봇이
        쥐고 있으면 계속 기다리고, 다시 물을 수 없는 거절이면 그 실패를 낸다(끝 기록은 refused). 기다리는 중 표가 다시
        바뀌면 매번 새 표로 다시 정한다.
        """
        self._check_cancel()
        self._retreat_home_holding()

        # 1) 시작: 벨트 멈춤, 기록
        wait.begin()
        start_ns = self._now_ns()
        deadline_ns = start_ns + int(wait.wait_s * 1e9)
        wall_end = time.monotonic() + wait.wait_s * STOP_REAL_FACTOR
        self.node.get_logger().info(f"SortPart PLACE_WAIT start goal={goal.goal_id} part={goal.part_class} "
                                    f"why={wait.why} wait_s={wait.wait_s:g} from_bin={spot.bin_id}")
        self._event(goal, "place_wait_start", why=wait.why, wait_s=wait.wait_s, from_bin_id=spot.bin_id)

        # 2) 다시 묻기: 받거나, 멈춤이 오거나, 시간이 다 될 때까지
        target, new, result = None, None, "stopped"      # 예외로 끝나면 멈춤으로 본다
        try:
            while True:
                self.arm.wait(PLACE_WAIT_POLL_S)
                if self.cancel_requested() or wait.interrupted():
                    break
                target = self.place_retarget()
                if target is None:
                    failure = None            # 지금 이유는 놓을 곳 없음(끝나면 PLACE_TABLE_STALE)
                else:
                    target, new, failure = self._try_wait_target(goal, target, place, spot, failure)
                    if target is not None:
                        result = "retargeted"
                        break
                if self._now_ns() >= deadline_ns or time.monotonic() >= wall_end:
                    result = "timeout"
                    break
        except SortFailure:
            result = "refused"
            raise
        finally:
            # 3) 끝: 벨트(받았으면 다시 돎), 기록. 예외로 끝나도 벨트·공급 표시는 돌려 둔다
            waited_s = max(0, self._now_ns() - start_ns) / 1e9
            wait.end(result)
            self.node.get_logger().info(f"SortPart PLACE_WAIT end goal={goal.goal_id} part={goal.part_class} "
                                        f"result={result} waited_s={waited_s:.2f}")
            self._event(goal, "place_wait_end", result=result, why=wait.why, waited_s=round(waited_s, 3))
        return target, new, failure

    def _try_wait_target(self, goal, target, place, spot, failure):
        """#794: 기다리는 중 받은 새 놓을 곳으로 놓는 점을 정하고, 구역을 바꿔야 하면 바꾼다.
        (target 또는 None, 놓는 점 또는 None, 마지막 구역 거절)을 돌려준다. 이동 로봇이 쥐고 있으면(다시 물을 거절)
        target None, 다시 물을 수 없는 거절이면 그 SortFailure를 낸다."""
        new = self._retarget_spot(goal, target, place, spot)
        if target.switch_zone is None:
            return target, new, failure

        refused = self._switch_zone_at_home(target, retreat=False)
        if refused is None:
            return target, new, None
        if self.place_wait() is None:
            raise refused
        return None, None, refused

    def _rise_before_carry(self, goal, place, place_rotation):
        """#534(#526 rise_first): 들어 올린 자리에서 놓는 높이(공구 = 놓는 점 + 손끝 길이)까지 같은 xy로 곧게 올린 뒤,
        상자 위 자세와 내려가는 경로를 지금 관절에서 다시 푼다. 파레트 윗면이 0.22 m일 때는 바로 옮기면 손끝(약 0.25 m)이
        상자 윗면(0.30 m)보다 낮은 채 옆 상자 위를 지났다. 윗면 0.100 m(#542)에서는 상자 윗면 0.18 m라 auto에서는 부르지 않는다.
        (carry, lowering)을 돌려준다."""
        release_z = place[2] + self.demo.FINGER_REACH
        current = self.arm.joints()
        pose = self.demo.forward(self.chain, current)
        start = pose[:3, 3]
        over_z = max(float(start[2]), release_z)       # _paths의 over_bin 높이와 같음
        started_ns = self._now_ns()
        if over_z - start[2] > .001:
            self._follow(self._line(start, np.r_[start[:2], over_z], pose[:3, :3], current), RISE_FIRST_S)
        over = np.r_[place[:2], over_z]
        carry = self._solve(over, place_rotation, self.arm.joints())
        lowering = self._line(over, np.r_[place[:2], release_z], place_rotation, carry)
        self._event(goal, "rise_first", from_tool_z_m=float(start[2]), to_tool_z_m=over_z,
                    nominal_s=RISE_FIRST_S, sim_spent_ns=max(0, self._now_ns() - started_ns))
        return carry, lowering

    def _raise_if_stuck(self, goal, result):
        """#503 다 (#410, #477 ①): the release opened the fingers but the bound part is still at the fingertips
        over the bin: it is stuck, not released. Keep holding_object (so the receiver latches at home, #503 나)
        and fail with PART_STUCK_IN_GRIPPER instead of BIN_ARRIVAL_UNCONFIRMED. Simulation truth only."""
        try:
            part = np.asarray(result.pose()[0])
        except SortFailure:
            return                              # the part pose is gone: not known to be stuck
        distance = float(np.linalg.norm(part - self._fingertip()))
        if distance > STUCK_NEAR_M:
            return
        self.holding_object = True
        self._released_empty = False
        self._event(goal, "part_stuck", part=getattr(result, "part", None), distance_m=distance,
                    gripper_joint_rad=float(self.arm.state.get(self.demo.GRIPPER_JOINT, float("nan"))))
        self.node.get_logger().error(f"SortPart PART_STUCK_IN_GRIPPER goal={goal.goal_id} "
                                     f"distance_mm={distance * 1000.:.1f}")
        raise SortFailure("PART_STUCK_IN_GRIPPER")

    def _release(self):
        """#463 Q2: open only to RELEASE_OPEN_RAD (no settle; Q3 watches the part). Reaching the target means
        nothing is between the fingers any more, as after a full open."""
        joint = self.arm.state.get(self.demo.GRIPPER_JOINT, self.demo.GRIP_OPEN)
        target = min(RELEASE_OPEN_RAD, joint)
        self._grip(target, settle=0.)
        reached = self.arm.state.get(self.demo.GRIPPER_JOINT, joint) <= target + RELEASE_DONE_MARGIN_RAD
        if reached:
            self.holding_object = False
            self._contact_seen = False

    def _home_after_success(self, goal):
        """#463 Q4/Q6: rise HOME_LIFT_M over the bin and go home in one trajectory, opening the gripper on the
        way. With DEFER_HOME_AFTER_SUCCESS the commands are only sent (the result goes out now and the next
        goal's first arm command replaces the trajectory); otherwise they are awaited like _return_home.
        The HOME_RETURN log lines are kept for the cycle tools."""
        log = self.node.get_logger()
        deferred = DEFER_HOME_AFTER_SUCCESS
        log.info(f"SortPart HOME_RETURN start goal={goal.goal_id} after={'success_deferred' if deferred else 'success'}")
        try:
            self._finish_grip()
            current = self.arm.joints()
            pose = self.demo.forward(self.chain, current)
            try:
                up = [self._solve(pose[:3, 3] + [0., 0., HOME_LIFT_M], pose[:3, :3], current)]
            except RuntimeError:
                up = []
                log.warning(f"SortPart HOME_RETURN no straight rise over the bin goal={goal.goal_id}")
            lift_s, home_s = HOME_LIFT_S / ARM_SPEED_MULTIPLIER, 3. / ARM_SPEED_MULTIPLIER
            times = ([lift_s] if up else []) + [(lift_s if up else 0.) + home_s]
            trajectory = self._trajectory_goal(up + [self.home], times)
            if deferred:
                self._arm_moved = True
                self._deferred_arm = self._send_async(self.arm.trajectory, trajectory)
                sent_ns = self._now_ns()
                self._deferred_home_end_ns = sent_ns + int(times[-1] * 1e9) if sent_ns > 0 else 0
                if not self.holding_object:
                    self._grip_command_revision += 1
                    self._deferred_grip = self._send_async(self.arm.gripper, self._gripper_goal(self.demo.GRIP_OPEN))
                self._event(goal, "home_deferred", lift_m=HOME_LIFT_M if up else 0., seconds=times[-1])
                return
            if not self.holding_object:
                self._start_grip(self.demo.GRIP_OPEN)
            self._arm_moved = True
            self._dispatch(self.arm.trajectory, trajectory, times[-1] * 25 + 30)
            end = time.monotonic() + 30.
            while time.monotonic() < end and np.max(np.abs(self.arm.joints() - self.home)) > .003:
                rclpy.spin_once(self.node, timeout_sec=.05)
            self._finish_grip()
        except SortCanceled:
            raise
        except RuntimeError as exc:
            log.warning(f"SortPart HOME_RETURN failed goal={goal.goal_id} after=success: {type(exc).__name__}: {exc}")
            return
        log.info(f"SortPart HOME_RETURN done goal={goal.goal_id}")

    def _paths(self, pick_xy, z, lead, rotation, heights, offset, place, place_rotation, seed):
        """Joint paths for one grasp point: (approach, descent, lift, carry, lowering, at_pick, raised).
        Raises RuntimeError (SortFailure included) when IK has no solution."""
        above = np.r_[pick_xy + lead, heights[0] + offset]
        at_pick = np.r_[pick_xy, z]
        raised = np.r_[pick_xy, heights[1] + offset]
        release_z = place[2] + self.demo.FINGER_REACH
        over_bin = np.r_[place[:2], max(raised[2], release_z)]
        release = np.r_[place[:2], release_z]
        approach = self._solve(above, rotation, seed)
        descent = self._line(above, at_pick, rotation, approach)
        lift = self._line(at_pick, raised, rotation, descent[-1])
        carry = self._solve(over_bin, place_rotation, lift[-1])
        lowering = self._line(over_bin, release, place_rotation, carry)
        return approach, descent, lift, carry, lowering, at_pick, raised

    def _settle_and_descend(self, goal, tracker, plan, paths, heights, offset, place, place_rotation):
        """Static track pick from the approach height: wait until the track settles, following it at
        the approach height, then descend to the settled position. If the part moves during the
        descent, rise and wait again (at most REDESCEND_MAX times). Returns (lift, carry, lowering)
        with the fingers at the part.

        plan is (measured xyz at planning, track orientation at planning or None); paths are the
        planned (approach, descent, lift, carry, lowering, rotation, at_pick)."""
        log = self.node.get_logger()
        plan_position, plan_orientation = plan
        approach, descent, lift, carry, lowering, base_rotation, at_pick = paths
        pick_xy, z = at_pick[:2].copy(), at_pick[2]
        z_above = heights[0] + offset
        arm_xy, rotation = pick_xy.copy(), base_rotation    # where the arm waits now
        followed_m, redescents = 0., 0

        while True:
            log.info(f"SortPart STILL_WAIT start goal={goal.goal_id} redescents={redescents}")
            started_ns, started_real = self._now_ns(), time.monotonic()
            while True:
                self._check_cancel()
                still, spread, position, orientation, _ = tracker.stillness(int(STILL_WINDOW_S * 1e9))
                target_xy = pick_xy + (position[:2] - plan_position[:2])
                if not (PICK_X_M[0] <= target_xy[0] <= PICK_X_M[1] and abs(target_xy[1]) <= PICK_ABS_Y_M):
                    raise SortFailure("PART_LEFT_PICK_REGION")
                self._report_target(
                    tracker, target_xy,
                    lambda: self._turned(base_rotation, plan_orientation, orientation)[:2, 0])
                if still:
                    break

                waited_s = (self._now_ns() - started_ns) / 1e9
                if (waited_s > STILL_WAIT_MAX_S
                        or time.monotonic() - started_real > STILL_WAIT_MAX_S * STILL_WAIT_REAL_FACTOR):
                    log.warning(f"SortPart STILL_WAIT timeout goal={goal.goal_id} waited_s={waited_s:.2f} "
                                f"spread_mm={spread * 1000.:.1f} followed_mm={followed_m * 1000.:.1f} "
                                f"redescents={redescents}")
                    raise SortFailure("PART_MOVED")

                step = float(np.linalg.norm(target_xy - arm_xy))
                if step > FOLLOW_DEADBAND_M:
                    self._move_above(arm_xy, target_xy, z_above, rotation, rotation, step)
                    arm_xy, followed_m = target_xy, followed_m + step
                else:
                    self._spin_for(FOLLOW_PERIOD_S)

            # Settled: re-aim the grasp at the settled position and axis.
            new_rotation = self._turned(base_rotation, plan_orientation, orientation)
            # Keep the planned paths when the part is still where they aim and the arm waits there.
            planned = (np.linalg.norm(target_xy - pick_xy) <= FOLLOW_DEADBAND_M
                       and np.linalg.norm(arm_xy - pick_xy) <= FOLLOW_DEADBAND_M
                       and new_rotation is base_rotation and rotation is base_rotation)
            if not planned:
                step = float(np.linalg.norm(target_xy - arm_xy))
                self._move_above(arm_xy, target_xy, z_above, rotation, new_rotation, step)
                arm_xy, rotation, followed_m = target_xy, new_rotation, followed_m + step
                try:
                    approach, descent, lift, carry, lowering, _, _ = self._paths(
                        target_xy, z, 0, rotation, heights, offset, place, place_rotation, self.arm.joints())
                except SortFailure:
                    raise
                except RuntimeError:
                    raise SortFailure("IK_NO_SOLUTION")
                pick_xy, plan_position = target_xy, position
                base_rotation, plan_orientation = rotation, orientation
            log.info(f"SortPart STILL_WAIT done goal={goal.goal_id} "
                     f"waited_s={(self._now_ns() - started_ns) / 1e9:.2f} spread_mm={spread * 1000.:.1f} "
                     f"followed_mm={followed_m * 1000.:.1f} redescents={redescents} "
                     f"pick_mm={np.round(target_xy * 1000., 1).tolist()} replanned={not planned}")

            self._follow(descent, 2.)
            try:
                tracker.check_stationary(position)
            except SortFailure as exc:
                if str(exc) != "PART_MOVED":
                    raise
                self._follow(list(reversed(descent[:-1])) + [approach], 2.)
                redescents += 1
                log.info(f"SortPart REDESCEND goal={goal.goal_id} redescents={redescents} max={REDESCEND_MAX}")
                if redescents > REDESCEND_MAX:
                    raise
                continue
            return lift, carry, lowering

    def _move_above(self, start_xy, target_xy, z, rotation, target_rotation, distance):
        """Move the tool at height z from start_xy to target_xy; the last point takes target_rotation."""
        current = self.arm.joints()
        try:
            path = self._line(np.r_[start_xy, z], np.r_[target_xy, z], rotation, current)
            if target_rotation is not rotation:
                path.append(self._solve(np.r_[target_xy, z], target_rotation, path[-1]))
        except SortFailure:
            raise
        except RuntimeError:
            raise SortFailure("IK_NO_SOLUTION")
        seconds = max(FOLLOW_MIN_S, distance / FOLLOW_SPEED_MPS)
        self._follow(path, seconds if target_rotation is rotation else max(seconds, FOLLOW_TURN_S))

    def _turned(self, rotation, reference, orientation):
        """B's grasp rotation turned about the vertical by the track axis change from reference to
        orientation. The same object when either axis is unknown or the change is within the deadband."""
        if reference is None or orientation is None:
            return rotation
        a = self.demo.quaternion_matrix(*reference)[:2, 2]
        b = self.demo.quaternion_matrix(*orientation)[:2, 2]
        angle = float(np.arctan2(a[0] * b[1] - a[1] * b[0], np.dot(a, b)))
        if abs(angle) <= YAW_DEADBAND_RAD:
            return rotation
        c, s = np.cos(angle), np.sin(angle)
        closing = np.r_[np.array([[c, -s], [s, c]]) @ rotation[:2, 0], 0.]
        closing /= np.linalg.norm(closing)
        return np.column_stack([closing, np.cross(DOWN, closing), DOWN])

    def _return_home(self, goal, why, retreat=False):
        """Move back to the saved home joints. After a failure first rise to the approach
        height where possible. A failed return only logs a warning; the goal result is unchanged."""
        log = self.node.get_logger()
        log.info(f"SortPart HOME_RETURN start goal={goal.goal_id} after={why}")
        try:
            self._finish_grip()
            opening = retreat and self._empty_and_closed()
            if opening:      # #380 (a): open on the way home so the next goal starts open
                log.info(f"SortPart HOME_RETURN opening empty gripper goal={goal.goal_id}")
                self._start_grip(self.demo.GRIP_OPEN)
            if retreat and self._retreat_z is not None:
                current = self.arm.joints()
                pose = self.demo.forward(self.chain, current)
                start = pose[:3, 3]
                if start[2] < self._retreat_z:
                    try:
                        up = self._line(start, np.r_[start[:2], self._retreat_z], pose[:3, :3], current)
                    except RuntimeError:
                        up = None
                        log.warning(f"SortPart HOME_RETURN no straight retreat path goal={goal.goal_id}")
                    if up is not None:
                        self._follow(up, 1.5)
            self._follow([self.home], 3.)
            if opening:
                self._finish_grip()
        except SortCanceled:
            if why == "success":
                raise
            return
        except RuntimeError as exc:
            log.warning(f"SortPart HOME_RETURN failed goal={goal.goal_id} after={why}: {type(exc).__name__}: {exc}")
            return
        log.info(f"SortPart HOME_RETURN done goal={goal.goal_id}")

    def _part_positions(self):
        """Simulation part positions near which the fingers may hold something: all parts in track mode,
        the goal part in sim mode, None when unknown (#380 (a); simulation truth, no real-robot sensor)."""
        if self.sim_poses is not None:
            return [np.asarray(p) for p, _ in self.sim_poses().values()]
        if self._goal_tracker is not None:
            return [np.asarray(self._goal_tracker.pose()[0])]
        return None

    def _empty_and_closed(self):
        """#380 (a): the gripper is closed (not DETACHED) and no part is within EMPTY_NEAR_M of the
        fingertips. Unknown parts or a failed check keep it closed (a held part is never dropped)."""
        joint = self.arm.state.get(self.demo.GRIPPER_JOINT, self.demo.GRIP_OPEN)
        if joint <= EMPTY_CLOSED_RAD:
            return False
        try:
            parts = self._part_positions()
            if parts is None:
                return False
            tip = self.demo.forward(self.chain, self.arm.joints())[:3, 3] - [0., 0., self.demo.FINGER_REACH]
        except Exception as exc:   # noqa: BLE001 - a missing pose keeps the gripper as it is
            self.node.get_logger().warning(f"SortPart empty-hand check skipped: {type(exc).__name__}: {exc}")
            return False
        return all(np.linalg.norm(p - tip) > EMPTY_NEAR_M for p in parts)

    def _plan_from_track(self, goal, tracker, observed):
        """Track mode planning: position, motion and identity all come from the A track.

        The node is spun only while a goal runs, so its SIM clock and the cached track message are
        as old as the previous goal. Spin (at least once, at most 0.5 s) until a frame at or after
        this goal's capture arrives and (#463, A decision) the node clock has caught up to the capture
        (CLOCK_CATCHUP_NS); without them the cached sample or the old clock gives TRACK_STALE."""
        started = time.monotonic()
        self._spin_until(lambda: tracker.failed or ((tracker.last_frame_ns or 0) >= goal.capture_stamp_ns
                                                    and self._now_ns() >= goal.capture_stamp_ns - CLOCK_CATCHUP_NS), .5)
        self.node.get_logger().info(
            f"SortPart track planning goal={goal.goal_id} now={self._now_ns()} capture={goal.capture_stamp_ns} "
            f"frame={tracker.last_frame_ns} waited_ms={(time.monotonic() - started) * 1000.:.0f}")
        initial, initial_orientation, stamp = tracker.pose(require_axis=self.moving)
        if self.moving and not tracker.handoff_on():
            raise SortFailure("TRACK_HANDOFF_OFF")
        self._deadline(goal)
        velocity = tracker.velocity()
        tracker.check_observation(observed, goal.capture_stamp_ns)
        age = (stamp - goal.capture_stamp_ns) / 1e9
        correction = np.r_[velocity[:2] * max(0., age), 0.] if self.moving else np.zeros(3)
        still = tracker.measured_position()
        if not self.moving:
            tracker.check_stationary(still)
        self._record_truth("planning", goal, initial)
        return initial, initial_orientation, still, velocity, correction

    def _result_source(self, tracker, initial, offset):
        """Lift, hold and arrival feedback after closing: the tracker itself in sim mode,
        the simulation part nearest the fingers in track mode."""
        if self.pose_source != "track":
            return tracker, initial[2]
        tool = self.demo.forward(self.chain, self.arm.joints())[:3, 3]
        result = SimExecutionFeedback(self.sim_poses, failure=SortFailure)
        bound = result.bind(tool - np.array([0., 0., offset]))
        self.node.get_logger().info(f"SortPart execution feedback part={result.part}")
        return result, bound[0][2]

    def _spin_until(self, done, seconds):
        stop = time.monotonic() + seconds
        rclpy.spin_once(self.node, timeout_sec=.05)   # always once: pending /clock and track messages
        while not done() and time.monotonic() < stop:
            rclpy.spin_once(self.node, timeout_sec=.05)

    def _await_grip(self, limit_s=5.):
        """#463 Q1: wait (at most limit_s wall) for the running gripper command to end, then record it."""
        handle = self.active_grip
        if handle is not None:
            result = handle.get_result_async()
            end = time.monotonic() + limit_s
            while not result.done() and time.monotonic() < end:
                self._check_cancel()
                rclpy.spin_once(self.node, timeout_sec=.02)
        self._finish_grip()

    def _moving_grasp(self, tracker, initial, initial_orientation, at_pick, raised, rotation, goal, offset, checkpoint,
                      prenarrowed=False):
        # B's candidate sets the point and direction. Pose increments (Gazebo in sim
        # mode, the A track in track mode) supply relative XY corrections while a goal
        # is already executing.
        part = goal.part_class
        track = self.pose_source == "track"
        if not prenarrowed:
            self._grip(PICK_WIDTH_RAD[part], settle=.1)
        self._released_empty = False
        grasp_goal = None
        reference = self.demo.quaternion_matrix(*initial_orientation)[:2, 2]
        base_rotation = rotation
        for clearance in (.05, .035, .023, .014, .007, 0., 0., 0., 0., 0.):
            self._check_cancel()
            sample, velocity = tracker.recent_motion(prefer_gripper=track and not clearance)
            if track:
                self._record_truth(f"follow:{clearance:.3f}", goal, sample[0])
                if not clearance:
                    self.node.get_logger().info(f"SortPart grasp_source={tracker.grasp_source} goal={goal.goal_id}")
            age = self.node.get_clock().now().nanoseconds - sample[2]
            if not -250_000_000 <= age <= 250_000_000:
                raise SortFailure("SIM_POSE_STALE")
            current = self.arm.joints()
            start = self.demo.forward(self.chain, current)[:3,3]
            axis = self.demo.quaternion_matrix(*sample[1])[:2, 2]
            if np.linalg.norm(axis) < .7:
                raise SortFailure("PART_TILTED")
            angle = np.arctan2(reference[0] * axis[1] - reference[1] * axis[0], np.dot(reference, axis))
            c, s = np.cos(angle), np.sin(angle)
            yaw = np.array([[c, -s], [s, c]])
            target = at_pick.copy()
            lead_seconds = .36 / ARM_SPEED_MULTIPLIER
            target[:2] = (sample[0][:2] + yaw @ (at_pick[:2] - initial[:2])
                          + np.clip(velocity, -.05, .05) * lead_seconds)
            target[2] += clearance + self.grasp_height_offset[part]
            if not clearance:
                self._event(goal, "final_grasp_target", target_tool_position_m=target.tolist(),
                            clearance_m=clearance,
                            height_offset_m=self.grasp_height_offset[part],
                            part_position_m=sample[0].tolist(), part_velocity_mps=velocity.tolist())
            # Track z is the A projection plane, not the simulation part origin; only xy is checked there.
            if not (PICK_X_M[0] <= target[0] <= PICK_X_M[1] and abs(target[1]) <= PICK_ABS_Y_M
                    and (track or .097 <= sample[0][2] <= .12)):
                raise SortFailure("PART_LEFT_PICK_REGION")
            closing = yaw @ base_rotation[:2, 0]
            self._report_target(tracker, target[:2], lambda: closing)
            closing = np.r_[closing, 0.]
            if np.dot(closing, rotation[:, 0]) < 0.:
                closing = -closing
            rotation = np.column_stack([closing, np.cross(DOWN, closing), DOWN])
            # #753c: 부품이 계속 움직이므로 이 단계의 정착 대기만 SIM 상한(MOVING_SETTLE_MAX_S)을 둔다
            self._settle_limit = (goal, self.moving_settle_max_ns)
            try:
                self._follow(self._line(start, target, rotation, current), .32)
            finally:
                self._settle_limit = None
            if not clearance and grasp_goal is None:
                checkpoint["bind_part"] = lambda: self._result_source(tracker, initial, offset)[0]
                grasp_goal = self._start_watched_close(part)
        self._check_cancel()
        result, _ = self._result_source(tracker, initial, offset)
        checkpoint["part"] = result
        grasping_position = result.pose()[0]
        current = self.arm.joints()
        start = self.demo.forward(self.chain, current)[:3,3]
        probe = start + np.array([0., 0., .020])
        self._follow(self._line(start, probe, rotation, current), .55)
        moved = result.pose()[0] - grasping_position
        self._event(goal, "gripper_closed", joint_position_rad=float(self.arm.state[self.demo.GRIPPER_JOINT]),
                    **(self.grip_outcome or {"trigger": "pending"}))
        if moved[2] < .014 or np.linalg.norm(moved - [0., 0., .020]) > .008:
            self._finish_grip()
            self._grip(self.demo.GRIP_OPEN)
            raise SortFailure("MISSED")
        self.holding_object = True             # #380: the probe lift moved the part with the fingers
        self._contact_seen = True              # kept until the gripper opens (a later grip result cannot clear it)
        current = self.arm.joints()
        probe = self.demo.forward(self.chain, current)[:3,3]
        target = np.r_[probe[:2], raised[2]]
        self._follow(self._line(probe, target, rotation, current), 1.2)
        return result, initial[2] if not track else grasping_position[2]

    def _carry_after_moving_grasp(self, goal, over, release, place_rotation, planned_carry):
        """#862: 움직이는 부품을 잡아 든 뒤 운반 자세(상자 위 over)와 내려놓는 직선을 푼다. (carry, lowering)을 돌려준다.

        먼저 지금 팔 관절에서 푼다. 잡는 방향과 놓는 방향이 거의 반대면 이 풀이가 수렴하지 못할 수 있어(#862),
        실패하면 계획 때 풀린 운반 자세를 시작점으로 한 번 더 푼다(경고 1줄 + 사건 `carry_fallback`).
        그것도 실패하면 SortFailure("IK_NO_SOLUTION")으로 올려 기존 실패 경로(쥔 채 홈 복귀, 수신기 잠금)를 탄다."""
        try:
            carry = self._solve(over, place_rotation, self.arm.joints())
            return carry, self._line(over, release, place_rotation, carry)
        except SortCanceled:
            raise
        except RuntimeError as exc:
            first_error = f"{type(exc).__name__}: {exc}"

        self.node.get_logger().warning(f"SortPart CARRY_IK_FALLBACK goal={goal.goal_id} seed=planned_carry "
                                       f"after={first_error}")
        self._event(goal, "carry_fallback", stage="carry_after_moving_grasp", fallback="planned_carry_seed",
                    error=first_error)

        try:
            carry = self._solve(over, place_rotation, planned_carry)
            return carry, self._line(over, release, place_rotation, carry)
        except SortCanceled:
            raise
        except RuntimeError as exc:
            self.node.get_logger().error(f"SortPart CARRY_IK_FALLBACK failed goal={goal.goal_id}: "
                                         f"{type(exc).__name__}: {exc}")
            raise SortFailure("IK_NO_SOLUTION") from exc

    def _closer(self, part_class):
        return ContactCloser(PARTS[part_class][1] * 2000.)

    def _grip_sample(self, closer):
        joint = self.arm.state.get(self.demo.GRIPPER_JOINT)
        closer.add(self._now_ns(), joint)

    def _close_on_part(self, goal):
        """Stationary close (#380, A decision 2): close on contact; after a belt block open, rise
        BLOCKED_RISE_M and close once more; blocked again is GRIPPER_BLOCKED_LOW."""
        for attempt in (0, 1):
            outcome = self._close_once(goal.part_class)
            if outcome["trigger"] != "blocked_low":
                break
            self._event(goal, "gripper_blocked_low", attempt=attempt, **outcome)
            self.node.get_logger().warning(f"SortPart GRIPPER_BLOCKED_LOW goal={goal.goal_id} attempt={attempt} "
                                           f"joint={outcome['joint_rad']}")
            self._grip(self.demo.GRIP_OPEN, settle=.1)
            if attempt:
                raise SortFailure("GRIPPER_BLOCKED_LOW")
            self._rise(BLOCKED_RISE_M)
        self._event(goal, "gripper_closed", joint_position_rad=float(self.arm.state[self.demo.GRIPPER_JOINT]),
                    attempts=attempt + 1, **outcome)

    def _close_once(self, part_class):
        """Start toward CLOSE_TARGET and re-command on the ContactCloser decision. Returns the outcome
        record; GRIP_TIMEOUT after CLOSE_LIMIT_NS of samples (wall guard x CLOSE_REAL_FACTOR)."""
        closer = self._closer(part_class)
        self._contact_seen = False
        handle = self._start_grip(CLOSE_TARGET)
        first = handle.get_result_async() if handle is not None else None
        wall_end = time.monotonic() + CLOSE_LIMIT_NS / 1e9 * CLOSE_REAL_FACTOR
        while True:
            self._check_cancel()
            self._grip_sample(closer)
            action, value, trigger = closer.decide(first is not None and first.done())
            if action == "wait" and time.monotonic() >= wall_end:
                action, value, trigger = "timeout", closer.latest(), "timeout"
            if action != "wait":
                break
            rclpy.spin_once(self.node, timeout_sec=.01)
        outcome = {"trigger": trigger, "contact_rad": closer.contact, "joint_rad": value if action != "recommand"
                   else closer.latest(), "cap_rad": round(closer.cap, 4), "k_min_rad": round(closer.k_min, 4),
                   "ignored_stalls_rad": closer.ignored_stalls}
        if action == "recommand":
            self.active_grip = None                 # preempted by the re-command; its end is not a failure
            self._contact_seen = trigger == "stall"
            outcome["target_rad"] = round(value, 4)
            self._grip(value, settle=.1)
        elif action == "no_contact":
            self._finish_grip()
        elif action == "blocked":
            self.active_grip = None                 # the caller opens, which preempts it
        else:
            self._finish_grip()
            self._grip(self.demo.GRIP_OPEN, settle=.1)
            raise SortFailure("GRIP_TIMEOUT")
        self.grip_outcome = outcome
        return outcome

    def _start_watched_close(self, part_class):
        """Moving close (#380): start toward the bolt's cap (#503 가: M3 0.756, M6 0.663; was CLOSE_TARGET 0.8)
        and let _dispatch / _arm_follow re-command on contact while the arm keeps moving. If the watch does
        not decide in time the fingers stop at the cap, not at 0.8 where an M3 turns and stays stuck (#346)."""
        closer = self._closer(part_class)
        self._contact_seen = False
        self.grip_outcome = None
        handle = self._start_grip(closer.cap)
        self._grip_watch = (closer, handle.get_result_async() if handle is not None else None)
        return handle

    def _watch_grip(self):
        """One check of the moving close; a decision ends the watch. Re-command asynchronously (the arm
        is moving); a belt block or no contact is left to the lift probe (MISSED)."""
        if self._grip_watch is None:
            return
        closer, first = self._grip_watch
        self._grip_sample(closer)
        action, value, trigger = closer.decide(first is not None and first.done())
        if action == "wait":
            return
        self._grip_watch = None
        self.grip_outcome = {"trigger": trigger, "contact_rad": closer.contact, "cap_rad": round(closer.cap, 4),
                             "k_min_rad": round(closer.k_min, 4), "ignored_stalls_rad": closer.ignored_stalls,
                             "joint_rad": closer.latest()}
        if action == "recommand":
            self._contact_seen = trigger == "stall"
            self.grip_outcome["target_rad"] = round(value, 4)
            self._start_grip(value)

    def _rise(self, dz):
        """Straight up by dz from the current tool pose (same orientation)."""
        current = self.arm.joints()
        pose = self.demo.forward(self.chain, current)
        start = pose[:3, 3]
        try:
            path = self._line(start, start + [0., 0., dz], pose[:3, :3], current)
        except SortFailure:
            raise
        except RuntimeError:
            raise SortFailure("IK_NO_SOLUTION")
        self._follow(path, .3)

    def _start_grip(self, position=None):
        from control_msgs.action import ParallelGripperCommand
        goal = ParallelGripperCommand.Goal()
        goal.command = JointState(name=[self.demo.GRIPPER_JOINT], position=[self.demo.GRIP_CLOSED if position is None else position])
        future = self.arm.gripper.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.)
        if not future.done():
            raise SortFailure("STOP_UNCONFIRMED")
        handle = future.result()
        if not handle.accepted:
            raise SortFailure("CONTROLLER_REJECTED_GOAL")
        self._forget_deferred(self.arm.gripper)
        self._grip_command_revision += 1
        self._active_grip_revision = self._grip_command_revision
        self._active_grip_target = goal.command.position[0]
        self.active_grip = handle
        return handle

    def _spin_for(self, seconds):
        stop = time.monotonic() + seconds
        while time.monotonic() < stop:
            rclpy.spin_once(self.node, timeout_sec=.05)

    def _wait_for_bin(self, tracker, bin_xy):
        """부품이 상자 안(바닥 위·벽 위 끝 아래)에 들어온 시각. bin_xy는 BinSpot(#534) 또는 예전처럼 (x, y)."""
        spot = as_bin_spot(bin_xy)
        deadline = self.node.get_clock().now().nanoseconds + 3_000_000_000
        wall_end = time.monotonic() + 15.      # the old 150 polls x 0.1 s: guard against a stopped SIM clock
        previous = False
        # #463 Q3: the part is in the bin as soon as two consecutive samples are inside it below the rim
        # (it cannot leave over the 75 mm walls from there); no 250 ms rest window any more.
        while True:
            self.arm.wait(BIN_ARRIVAL_POLL_S)
            self._check_cancel()
            p = tracker.pose()[0]
            now = self.node.get_clock().now().nanoseconds
            inside = bool(spot.arrived(p))     # #534: 그 상자 바닥 z 기준(고정 상자는 예전 .002 < z < .07과 같음)
            if inside and previous:
                return now
            previous = inside
            if now >= deadline or time.monotonic() >= wall_end:
                break
        raise SortFailure("BIN_ARRIVAL_UNCONFIRMED")
