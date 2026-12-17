"""Receive B's /sort_part goals with optional Gazebo execution."""
from __future__ import annotations

import argparse
import math
from pathlib import Path
import sqlite3
import signal
import sys
import time
from threading import Condition, Event, Lock, Thread
import uuid

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from eyetoarm_interfaces.action import SortPart
from eyetoarm_interfaces.msg import BinCount, PlaceTable, ZoneLockState
from eyetoarm_interfaces.msg import ArmStatus
from eyetoarm_interfaces.srv import GetSortRun, RecoverRun, SetSortPlan
from .gazebo_sort_executor import (MOVING_SETTLE_MAX_S, POSE_SOURCES, TRACK_TOPIC, GazeboSortExecutor,
                                   SortCanceled, SortFailure)
from .action_server_guard import ActionServerConflict, acquire_action_server_guard
from .arm_status import (ARM_STATUS_DEPTH, ARM_STATUS_TOPIC, ArmStatusReporter, grasp_theta_deg,
                         target_fields)
from .sort_event_log import SortEventLog
from .bin_count import DEFAULT_BIN_IDS, BinCounter
from .bin_layout import BinLayoutError, load_layout
from .place_table import PLACE_TABLE_TOPIC, PlaceTableError, PlaceTableView
from .place_retarget import (RETARGET_REASON, WAITABLE_WHYS, ZONE_REFUSED_WHY, ZONE_WAIT_WHYS, PlaceRetarget,
                             PlaceWait, SlotBinError, load_slot_bins)
from .sim_clock import SimClock
from .arm_zone_lock import (WAIT_REASONS, ZONE_LOCK_STATE_TOPIC, ArmZoneLock, ArmZoneLockTiming,
                            RosArmZoneLockCall, ZoneTableError, load_zone_table)


ACTION_NAME = "/sort_part"
STOP_CONFIRM_TIMEOUT_S = 35.0
VISION_DISCARD_TIMEOUT_S = 8.0
SHUTDOWN_WAIT_S = 20.0       # #394: on SIGINT/SIGTERM, wait this long (wall) for the running goal to send its result
SHUTDOWN_FLUSH_S = 1.0       # then keep spinning so the client's get_result request is answered (#374 G-C1b)
START_CHECK_PERIOD_S = 2.0   # #394: retry the start home check while the controllers are not up yet
BIN_COUNT_TOPIC = "~/bin_count"            # /c_sort_goal_receiver/bin_count. 이름은 미정(설계 §9.3)
BIN_COUNT_DEPTH = len(DEFAULT_BIN_IDS)     # QoS 깊이는 미정(「상자 수 이상」, 설계 §9.3). 기본값 = 상자 수
BIN_COUNTED_CLASSES = ("BOLT_A", "BOLT_B")  # 볼트는 C의 상자 도착 확인에서, 너트는 공급기에서 셈(#515)
PLACE_TABLE_CHECK_PERIOD_S = 0.5           # #538: 놓을 상자 표가 오래됐는지 보는 주기(실행 기록용)
ZONE_LOCK_SETTLE_PERIOD_S = 0.5            # #578: 진행 중 목표가 없을 때 넘김 요청을 처리하는 주기(가안)
ZONE_LOCK_LAYOUT = "config/logistics/layout.yaml"   # #578: 구역 표(D slots[].zone_id), --gazebo-project-root 기준
# #753c: 팔이 HOME이 아닐 때 구역을 넘기는 데 드는 SIM 시간 추정. HOME 궤적 3 s / ARM_SPEED_MULTIPLIER 2 = 1.5 s에
# 도착 뒤 정착·정지 확인 0.3 s를 더함. 측정 근거: 752 step2 0896df11의 「HOME start」→「HOME done」이 SIM 1.80 s.
# 남은 유효 시간이 이보다 짧으면 HOME·반납·새 구역 잡기를 하기 전에 GOAL_EXPIRED로 바로 거절한다.
ZONE_SWITCH_HOME_S = 1.8
# #787: 쥔 부품의 놓을 곳이 사라졌을 때 HOME에서 새 놓을 곳을 기다리는 SIM 초(0 = 안 기다림).
# #794: 이동 로봇이 구역을 한 번에 쥐는 최대 약 SIM 95 s + 여유로 30 → 120. 벽시계 보호 상한은 ×3 = 360 s.
PLACE_RETARGET_WAIT_S = 120.

# #514 B1(EA-01, 로봇 실행 설계 §9.1): get_run이 알리는 잠금 원인(E가 정한 이름, A 결정 2026-12-01).
LOCK_USER_E_STOP = "USER_E_STOP"            # 사용자 ~/e_stop
LOCK_HOLDING_AT_HOME = "HOLDING_AT_HOME"    # _latch_if_holding: HOME에서 부품을 아직 쥐고 있음
LOCK_PURGE_FAILED = "PURGE_FAILED"          # A/B 검출 자료 비우기 실패
LOCK_STOP_UNCONFIRMED = "STOP_UNCONFIRMED"  # 로봇(또는 벨트) 정지를 확인하지 못함
LOCK_HOME_FAILED = "HOME_FAILED"            # HOME 이동 실패(stop_run, 시작·첫 목표의 HOME 확인)
LOCK_GRIPPER_JAMMED = "GRIPPER_JAMMED"      # #503 PART_STUCK_IN_GRIPPER / PART_STILL_IN_GRIPPER(그리퍼 끼임)
JAM_REASONS = ("PART_STUCK_IN_GRIPPER", "PART_STILL_IN_GRIPPER")
# §5.2 표 「자동 허용 후보」. HOLDING_AT_HOME은 놓은 뒤 확인이 될 때만(#503 ③ recover_home이 손끝에 남은 부품을
# 찾음), 곧 실행기에 시뮬 정답 위치가 있을 때만이다. _auto_recovery_allowed 참고.
AUTO_RECOVERY_CAUSES = frozenset({LOCK_HOLDING_AT_HOME, LOCK_PURGE_FAILED})

# #514 B3(EA-02, §9.2 D3·D4): 복구·계획 변경을 누가 시작했는지와 부품 종류별 분류 계획.
# 서비스·거부 사유 이름은 12/2 회의까지 임시(E 제안).
INITIATORS = (RecoverRun.Request.INITIATOR_USER, RecoverRun.Request.INITIATOR_AGENT)
PLAN_CLASSES = ("BOLT_A", "BOLT_B", "NUT")      # SortPart.part_class 값
PLAN_ACTIONS = ("PLACE", "HOLD")                # SortPlanEntry.ACTION_PLACE / ACTION_HOLD 값


def next_epoch(path: Path) -> int:
    path.parent.mkdir(parents=True, exist_ok=True)
    with sqlite3.connect(path, isolation_level=None) as database:
        database.execute("BEGIN IMMEDIATE")
        database.execute("CREATE TABLE IF NOT EXISTS sort_epoch (id INTEGER PRIMARY KEY, value INTEGER)")
        database.execute("INSERT OR IGNORE INTO sort_epoch VALUES (1, 0)")
        database.execute("UPDATE sort_epoch SET value = value + 1 WHERE id = 1")
        epoch = database.execute("SELECT value FROM sort_epoch WHERE id = 1").fetchone()[0]
        database.commit()
    return epoch


def finish_goal(goal_handle, state, logger):
    """#394: send the terminal state (succeed/canceled/abort); sending can fail once the ROS context is
    closing (RCLError "feedback publisher is invalid", C item 1). Reported instead of raised. True if sent."""
    try:
        getattr(goal_handle, state)()
        return True
    except Exception as exc:
        logger.error(f"SortPart result not sent state={state}: {type(exc).__name__}: {exc}")
        return False


def _goal_summary(goal) -> str:
    candidates = [
        {
            "position_mm": list(candidate.position_mm),
            "orientation_xyzw": list(candidate.orientation_xyzw),
            "closing_yaw_deg": candidate.closing_yaw_deg,
        }
        for candidate in goal.grasp_pose_candidates
    ]
    return (
        f"goal_id={goal.goal_id} kind={goal.goal_kind} sort_job_id={goal.sort_job_id} "
        f"run_epoch={goal.run_epoch} part={goal.part_class} track={goal.part_track_id} "
        f"source_id={goal.source_id} image_seq={goal.image_seq} capture_generation={goal.capture_generation} "
        f"generation={goal.generation} job_seq={goal.job_seq} capture_stamp_ns={goal.capture_stamp_ns} "
        f"timestamp_base={goal.timestamp_base} frame_id={goal.frame_id} "
        f"observed_position_mm={list(goal.observed_position_mm)} candidates={candidates} "
        f"opening_width_mm={goal.opening_width_mm} approach_height_mm={goal.approach_height_mm} "
        f"lift_height_mm={goal.lift_height_mm} place_bin={goal.place_bin} "
        f"place_position_mm={list(goal.place_position_mm)} calibration_id={goal.calibration_id} "
        f"valid_until_ns={goal.valid_until_ns}"
    )


def executor_bin_pallet(bin_id):
    """실행기 상자 이름의 파레트 부분(``P1-A`` → ``P1``). 이름이 없거나 ``-`` 앞이 비면(고정 판 이름) None(#551)."""
    if not isinstance(bin_id, str) or "-" not in bin_id:
        return None
    return bin_id.split("-", 1)[0] or None


def table_bin_pallet(bin_id):
    """표 상자 이름의 파레트 부분(``P1/sort_bin_bolt_a`` → ``P1``). ``/``가 없거나 앞이 비면(고정 판 이름) None(#551)."""
    if not isinstance(bin_id, str) or "/" not in bin_id:
        return None
    return bin_id.split("/", 1)[0] or None

class SortGoalReceiver(Node):
    """Validate goals and dispatch them to the configured executor."""

    def __init__(self, action_name: str = ACTION_NAME, backend=None, epoch_file=None, feeder=None, event_log=None,
                 bin_counter=None, bin_count_depth: int = BIN_COUNT_DEPTH,
                 require_place_table_generation: bool = False, logistics: bool = False,
                 zone_lock_enabled: bool = False, zone_of_slot=None, zone_lock_call=None,
                 zone_lock_timing=None, slot_bins=None, table_clock=None,
                 zone_switch_home_s: float = ZONE_SWITCH_HOME_S,
                 place_retarget_wait_s: float = PLACE_RETARGET_WAIT_S) -> None:
        """zone_lock_enabled(#578): 교대 구역 잠금을 쓸지(기본 꺼짐, 이동 로봇 연결부와 같음). 물류 연동(logistics)을
        끈 실행에서는 켜도 무시한다(§5.6). zone_of_slot: slot_id → zone_id(D layout.yaml). zone_lock_call: 시험용
        서비스 대체(없으면 ROS 서비스). slot_bins(#739): {slot_id: {part_class: (x, y)}}(D layout.yaml 상자 기준값).
        있으면 쥔 부품을 놓기 직전 표가 바뀌었을 때 새 표의 같은 종류 상자로 옮겨 놓는다.
        table_clock(#749): 표 오래됨·교대 구역 임대 갱신을 재는 SIM 시계 `() -> ns`(0 이하는 시각 모름). 목표 사이에도
        흘러야 한다(`sim_clock.SimClock.now_ns`). 없으면 예전처럼 실행기 시계, 그것도 없으면 이 노드 시계.
        zone_switch_home_s(#753c): 팔이 HOME이 아닐 때 구역 넘김에 드는 SIM 초 추정(0 이상 유한). 남은 유효 시간이
        이보다 짧은 목표는 넘김을 하기 전에 GOAL_EXPIRED로 거절한다.
        place_retarget_wait_s(#787): 쥔 부품의 놓을 곳이 기다리면 풀릴 이유로 사라졌을 때 HOME에서 새 놓을 곳을 기다리는
        SIM 초(0 이상 유한, 0이면 기다리지 않고 예전처럼 바로 실패)."""
        if not math.isfinite(zone_switch_home_s) or zone_switch_home_s < 0:
            raise ValueError(f"zone_switch_home_s must be finite and >= 0: {zone_switch_home_s!r}")
        if not math.isfinite(place_retarget_wait_s) or place_retarget_wait_s < 0:
            raise ValueError(f"place_retarget_wait_s must be finite and >= 0: {place_retarget_wait_s!r}")

        super().__init__("c_sort_goal_receiver")
        self._table_clock = table_clock
        self._zone_switch_home_ns = int(round(zone_switch_home_s * 1e9))
        self._switch_time_refused_zone = None   # #753c: 시간 부족으로 거절한 넘김의 새 구역(같은 넘김은 한 번만 거절)
        # #538(설계 §5.6): 물류 연동을 켠 실행만 E의 놓을 상자 표를 받아 쓴다. 끈 실행은 표가 없을 때와 같음
        self._place_table = PlaceTableView() if logistics else None
        # #535 r1(A 결정 2026-12-02): 참이면 세대 0(모름)인 목표도 실패. 지도·좌표 기능이 목표에 세대를 채우면 켬
        self._require_place_table_generation = require_place_table_generation
        # #739: 자리별 볼트 상자 기준값. 비면 놓기 직전 표가 바뀌었을 때 예전처럼 실패
        self._slot_bins = {slot: dict(bins) for slot, bins in (slot_bins or {}).items()}

        # #787: 놓을 곳을 기다리는 SIM 초, 기다리는 중인지(그동안 부품 공급도 멈춤)
        self._place_retarget_wait_s = float(place_retarget_wait_s)
        self._place_waiting = False
        self._feeder = feeder
        self._bin_counter = bin_counter
        self._bin_count_pub = None
        self._bin_count_lock = Lock()   # 세기와 내기를 한 번에 해서 메시지가 seq 순서대로 나감
        self._counted_bin_id = None     # 마지막으로 센 BinCount의 상자 이름(§14.11 last_result.bin_id)
        self._stop_run_requested = Event()
        self._backend = backend
        self._event_log = event_log
        self._execution_lock = Lock()
        self._control_lock = Lock()
        self._epoch_file = epoch_file
        self._managed = epoch_file is not None
        self._epoch = next_epoch(epoch_file) if epoch_file is not None else 0
        self._job_id = ""
        self._run_paused = True
        self._estop_latched = False
        self._paused_goal = None
        self._has_started = False
        self._purge_required = False
        self._seen = set()
        self._seen_lock = Lock()
        self._recovery_required = False
        # #514 B1: get_run에 낼 잠금 한 단위(번호, 원인, 시도한 복구 수). 목표 스레드와 서비스 콜백이 함께
        # 쓰므로 읽고 쓸 때마다 _lock_state를 잡는다.
        self._lock_state = Lock()
        self._lock_seq = 0            # 이 프로세스에서 마지막으로 준 잠금 번호
        self._lock_id = 0             # 지금 잠금 번호, 잠기지 않았으면 0
        self._lock_cause = ""
        self._recovery_attempts = 0
        # #514 B3: 부품 종류별 분류 계획 {part_class: (action, place_table_generation)}. 없는 종류는 PLACE.
        # 목표 진행 중에 온 계획은 그 목표가 끝날 때까지 _pending_plan에서 기다린다. _plan_lock으로 보호.
        self._plan_lock = Lock()
        self._sort_plan = {}
        self._pending_plan = None
        self._shutdown = Event()      # #394: set by the first SIGINT/SIGTERM
        self._active = 0
        self._active_cond = Condition()
        self._home_checked = False   # #394: set by the first finished home check (node start or first goal)
        self._vision_discard_client = (self.create_client(
            Trigger, "/eyetoarm_live_sort_part/discard_detections",
            callback_group=ReentrantCallbackGroup()) if epoch_file is not None else None)
        self._server_guard = acquire_action_server_guard(self, action_name)
        try:
            self._server = ActionServer(
                self,
                SortPart,
                action_name,
                execute_callback=self._execute,
                goal_callback=self._goal_request,
                cancel_callback=self._cancel_request,
                callback_group=ReentrantCallbackGroup(),
                result_timeout=3600,
            )
        except Exception:
            self._server_guard.close()
            self.destroy_node()
            raise
        if epoch_file is not None:
            # STOP/RECOVER can wait on the active execution lock and controller actions.
            # Keep status queries in a reentrant group so GET_RUN remains responsive while
            # a control service is waiting. Mutating services still serialize on _control_lock.
            run_control_group = ReentrantCallbackGroup()
            self.create_service(Trigger, "~/start_run", self._start_run,
                                callback_group=run_control_group)
            self.create_service(Trigger, "~/stop_run", self._stop_run,
                                callback_group=run_control_group)
            self.create_service(Trigger, "~/e_stop", self._e_stop_run,
                                callback_group=run_control_group)
            self.create_service(Trigger, "~/recover", self._recover_run,
                                callback_group=run_control_group)
            # #514 B3: 누가 시작했는지 받는 복구와 부품 종류별 분류 계획(이름은 임시)
            self.create_service(RecoverRun, "~/recover_run", self._recover_run_with_initiator,
                                callback_group=run_control_group)
            self.create_service(SetSortPlan, "~/set_sort_plan", self._set_sort_plan,
                                callback_group=run_control_group)
            if getattr(backend, "sim_poses", None) is not None:
                # #503 ④: simulation only (Gazebo poses known); a real-robot run has no such service.
                self.create_service(Trigger, "~/sim_remove_stuck_part", self._sim_remove_stuck_part)
            if feeder is not None:
                # A managed run always starts with the belt stopped. START is the
                # only operation that enables both movement and part generation.
                feeder.set_running(False)
                self.create_timer(0.25, self._feed)
            self.create_service(GetSortRun, "~/get_run", self._get_run,
                                callback_group=run_control_group)
        if bin_counter is not None:
            self._start_bin_count(bin_count_depth)
        if self._place_table is not None:
            # QoS는 E 발행자와 같음(central_agent agent_node._latched: RELIABLE, TRANSIENT_LOCAL, 깊이 1)
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(PlaceTable, PLACE_TABLE_TOPIC, self._on_place_table, qos,
                                     callback_group=ReentrantCallbackGroup())
            self.create_timer(PLACE_TABLE_CHECK_PERIOD_S, self._check_place_table_stale)
        self._zone_lock = None
        self._zone_lock_call = None
        # TCP 명세 §14.11 ARM_STATUS의 내용: 관리 실행일 때만 토픽으로 낸다(보낼지는 TCP 서버 설정)
        self._arm_status = None
        if self._managed:
            self._start_arm_status(zone_lock_enabled and logistics)
        if zone_lock_enabled:
            self._start_zone_lock(logistics, zone_of_slot, zone_lock_call, zone_lock_timing)
        self._start_timer = (self.create_timer(START_CHECK_PERIOD_S, self._start_check)
                             if backend is not None else None)
        self.get_logger().info(
            f"B→C SortPart {action_name}; mode={'gazebo' if backend is not None else 'receive-only'}"
        )

    def _start_arm_status(self, zone_enabled):
        """분류 팔 진행 상태 발행자(RELIABLE, TRANSIENT_LOCAL)와 처음 상태."""
        qos = QoSProfile(depth=ARM_STATUS_DEPTH, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        publisher = self.create_publisher(ArmStatus, ARM_STATUS_TOPIC, qos)
        self._arm_status = ArmStatusReporter(lambda state: publisher.publish(ArmStatus(**state)),
                                             zone_enabled=zone_enabled, log=self.get_logger().error)

    @staticmethod
    def _goal_target(request):
        """목표를 받을 때 B가 준 집기 좌표(후보 둘은 위치가 같고 방향만 180° 다름). 후보가 없으면 None."""
        if not request.grasp_pose_candidates:
            return None

        candidate = request.grasp_pose_candidates[0]
        return target_fields(candidate.position_mm[0], candidate.position_mm[1],
                             grasp_theta_deg(candidate.closing_yaw_deg), "B")

    def _start_bin_count(self, depth):
        """#515(설계 §5.3·§9.3, EA-03): BinCount 발행자(RELIABLE, TRANSIENT_LOCAL)와 저장된 개수의 시작 보고.
        파일이 없거나 깨졌으면 경고와 실행 기록을 남기고 0부터 시작한다."""
        qos = QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._bin_count_pub = self.create_publisher(BinCount, BIN_COUNT_TOPIC, qos)
        report = self._bin_counter.load_report
        message = (f"BinCount file {self._bin_counter.path} {report.status}: {report.detail}"
                   + (f" (kept as {report.moved_to})" if report.moved_to else ""))
        if report.status == "RESTORED":
            self.get_logger().info(message)
        else:
            self.get_logger().warning(message + "; counts start from 0")
        if self._event_log:
            self._event_log.record("bin_count_loaded", path=str(self._bin_counter.path), status=report.status,
                                   detail=report.detail, moved_to=report.moved_to)

    def _send_bin_count(self, record, save_error, why):
        """BinCount 기록 하나를 낸다. 저장이 실패하면 로그·실행 기록에 남기지만, 부품은 실제로 도착했으므로 그래도
        세고 낸다. seq가 겹칠 수 있는 것은 다음 저장 전에 C를 다시 켰을 때뿐이다."""
        if save_error is not None:
            self.get_logger().error(f"BinCount save failed ({why}): {type(save_error).__name__}: {save_error}")
            if self._event_log:
                self._event_log.record("bin_count_save_failed", reason=why,
                                       error=f"{type(save_error).__name__}: {save_error}")
        msg = BinCount()
        msg.bin_id, msg.part_class, msg.count, msg.seq = record.bin_id, record.part_class, record.count, record.seq
        msg.place_table_generation, msg.stamp_ns = record.place_table_generation, record.stamp_ns
        msg.sort_job_id, msg.run_epoch = record.sort_job_id, record.run_epoch
        self._bin_count_pub.publish(msg)
        self.get_logger().info(f"BIN_COUNT {why} part={record.part_class} bin={record.bin_id} count={record.count} "
                               f"seq={record.seq} generation={record.place_table_generation} stamp={record.stamp_ns}")
        if self._event_log:
            self._event_log.record("bin_count", reason=why, bin_id=record.bin_id, part_class=record.part_class,
                                   count=record.count, seq=record.seq,
                                   place_table_generation=record.place_table_generation, stamp_ns=record.stamp_ns,
                                   sort_job_id=record.sort_job_id, run_epoch=record.run_epoch)

    def count_bin_arrival(self, part_class, stamp_ns, why, bin_id=None):
        """부품 하나가 제 상자에 들어간 것을 확인함: 세고 BinCount를 낸다. 예외를 내지 않는다(세기 때문에 목표가
        실패하거나 공급기 타이머가 멈추면 안 됨). 실패는 로그·실행 기록에 남긴다. 냈으면 참.
        ``bin_id``(#534)는 실행기가 판정한 상자 이름이다. 지금 매긴 상자와 다르면 그 상자로 바꾸고 0부터 센다."""
        if self._bin_counter is None:
            return False
        try:
            with self._bin_count_lock:
                entry = self._table_entry(part_class)
                if entry is not None and entry.active:
                    # #538(§9.3, A 결정 2026-12-02 가): 표가 있으면 표의 bin_id·세대를 그대로 쓴다. 상자나 세대가
                    # 바뀌었으면 assign이 0부터 센다(#515 규칙). 실행기가 판정한 자리 이름은 쓰지 않는다
                    self._check_bin_pallet(part_class, bin_id, entry, why)
                    self._assign_bin(entry, why)
                    bin_id = None
                record, save_error = self._bin_counter.record(part_class, stamp_ns, self._job_id, self._epoch,
                                                              bin_id=bin_id)
                self._counted_bin_id = record.bin_id
                self._send_bin_count(record, save_error, why)
            return True
        except Exception as exc:   # noqa: BLE001 - 아래에서 알림. 세기 때문에 목표나 공급기가 끝나지 않음
            self.get_logger().error(f"BinCount not sent ({why} part={part_class}): {type(exc).__name__}: {exc}")
            if self._event_log:
                self._event_log.record("bin_count_error", reason=why, part_class=part_class,
                                       error=f"{type(exc).__name__}: {exc}")
            return False

    def reset_bin_count(self, part_class, stamp_ns):
        """부품 종류 하나의 「개수 0으로 되돌리기」(12/2 회의 안건 7, 너트 안 N3·21). 아직 서비스로 두지 않음
        (12/2 뒤). 다음 seq로 개수 0을 낸다. 모르는 종류면 BinCountError를 낸다."""
        if self._bin_counter is None:
            raise RuntimeError("BinCount is not enabled (managed run only)")
        with self._bin_count_lock:
            record, save_error = self._bin_counter.reset_count(part_class, stamp_ns, self._job_id, self._epoch)
            self._send_bin_count(record, save_error, "reset")
        return record

    def _note_lock(self, cause):
        """#514 B1: `cause` 때문에 잠금 표시(_estop_latched / _recovery_required / _purge_required) 하나가 방금 켜짐.
        전에 잠기지 않았으면 새 잠금(다음 lock_id, 이 원인, 복구 0회). 이미 잠겨 있으면 lock_id는 그대로이고,
        원인은 더 엄격한 쪽으로만 바뀐다(나중에 드러난 GRIPPER_JAMMED, 또는 자동 허용 후보를 대신하는 사용자
        전용 원인). 그래서 두 번째 일 때문에 잠금이 자동 복구 대상이 되는 일은 없다."""
        with self._lock_state:

            # 새 잠금의 첫 표시
            if self._lock_id == 0:
                self._lock_seq += 1
                self._lock_id, self._lock_cause, self._recovery_attempts = self._lock_seq, cause, 0
                changed = "new"

            # 같은 잠금: 더 엄격한 원인만 지금 원인을 대신함
            elif cause != self._lock_cause and (
                    cause == LOCK_GRIPPER_JAMMED
                    or (self._lock_cause in AUTO_RECOVERY_CAUSES and cause not in AUTO_RECOVERY_CAUSES)):
                self._lock_cause = cause
                changed = "cause"
            else:
                return
            lock_id, lock_cause = self._lock_id, self._lock_cause
        if self._event_log:
            self._event_log.record("lock_noted", lock_id=lock_id, lock_cause=lock_cause, change=changed)

    def _release_lock_if_clear(self):
        """#514 B1: 잠금 표시가 하나도 켜져 있지 않으면 잠금이 끝난 것(lock_id 0, 원인·시도 횟수 초기화)."""
        with self._lock_state:
            if self._estop_latched or self._recovery_required or self._purge_required:
                return
            self._lock_id, self._lock_cause, self._recovery_attempts = 0, "", 0

    def _latch_if_holding(self, why, cause=LOCK_HOLDING_AT_HOME, at_home=False):
        """#394 (A decision 2, separable): at home with a part still held, latch like an e-stop and pause,
        so the part is released only through C's ~/recover after a person checks (no automatic opening at
        the next goal). Returns True when it latched. #514 B1: 잠금 원인은 `cause`.
        #858 고침 1: HOME에서 부르면(`at_home`) 쥠 판단이 거짓이어도 시뮬 정답 위치로 손끝에 부품이 있는지
        한 번 더 본다. 쥠 판단은 그리퍼 명령 결과로만 정해져 쥐었는데 거짓일 수 있다. 목표 취소·실패에서는
        팔이 벨트 위 볼트 바로 위일 수 있어 보지 않는다(쥐지 않은 부품도 손끝 가까이 있음)."""
        truth = None
        if not getattr(self._backend, "holding_object", False):
            truth = self._held_part_at_home() if at_home else None
            if truth is None:
                return False
        self._estop_latched = True
        self._note_lock(cause)
        self._run_paused = True
        self.get_logger().warning(f"SortPart holding a part after {why}: E-STOP latched, use ~/recover")
        if self._event_log:
            if truth is None:
                self._event_log.record("holding_latched", reason=why)
            else:
                self._event_log.record("holding_latched", reason=why, source="sim_truth", part=truth[0],
                                       distance_mm=round(truth[1] * 1000., 1))
        return True

    def _held_part_at_home(self):
        """#858 고침 1: HOME에서 손끝에 남은 시뮬 부품 (이름, 거리 m), 없거나 알 수 없으면 None.
        실행기에 정답 위치가 없으면(실기) 늘 None이라 지금과 같다. 조회가 실패하면 기록만 하고 None으로
        본다(발표 전 새 거짓 잠금을 만들지 않기 위함, 그 경우 쥠 거짓 음성은 남음)."""
        probe = getattr(self._backend, "held_part_at_home", None)
        if probe is None:
            return None
        try:
            return probe()
        except Exception as exc:
            self.get_logger().error(f"SortPart held part check at home failed: {type(exc).__name__}: {exc}")
            return None

    def _latch_after_failure(self, reason):
        """#503 나 (#410, #477 ②): a failed goal that ended with a part still held (or stuck in the fingers,
        #503 다) latches like the cancel / stop_run / start paths, and the belt stops like an e-stop, so the
        next goal does not open the hand at home and carry on with a part in the fingers."""
        cause = LOCK_GRIPPER_JAMMED if reason in JAM_REASONS else LOCK_HOLDING_AT_HOME
        if not self._latch_if_holding(f"failure:{reason}", cause):
            return False
        if self._feeder is not None:
            try:
                self._feeder.set_running(False)
            except Exception as exc:   # noqa: BLE001 - the latch already holds; report the belt
                self._recovery_required = True
                self._note_lock(LOCK_STOP_UNCONFIRMED)
                self.get_logger().error(f"Belt stop after a holding failure failed: {type(exc).__name__}: {exc}")
        return True

    def _sim_remove_stuck_part(self, _request, response):
        """#503 ④ (#477 §3): simulation stand-in for a person freeing the gripper. Only while latched (a
        person called it after seeing the latch); removes the part nearest the fingertips and records it as a
        human recovery. The latch stays: ~/recover (which checks the hand is empty, #503 ③) is still needed."""
        with self._control_lock:
            if not self._estop_latched:
                response.message = "E_STOP_REQUIRED"
                return response
            if not self._execution_lock.acquire(blocking=False):
                response.message = "BUSY"
                return response
            try:
                try:
                    stuck = self._backend.stuck_part()
                    if stuck is None:
                        response.message = "NO_STUCK_PART"
                        return response
                    self._backend.remove_sim_part(stuck[0])
                except Exception as exc:   # noqa: BLE001 - service reply carries the reason
                    response.message = f"SIM_REMOVE_FAILED: {type(exc).__name__}: {exc}"
                    return response
                self.get_logger().warning(f"SortPart SIM stuck part removed part={stuck[0]} "
                                          f"distance_mm={stuck[1] * 1000.:.1f}; use ~/recover")
                if self._event_log:
                    self._event_log.record("sim_stuck_part_removed", part=stuck[0], distance_m=stuck[1],
                                           recovery_kind="human", sim_only=True)
                response.success = True
                response.message = "SIM_STUCK_PART_REMOVED_USE_RECOVER"
                return response
            finally:
                self._execution_lock.release()

    def _home_check(self, why):
        """#394 (C item 9②): after a (re)start the arm may be in a carry pose where the link camera cannot
        see the belt. If it is not at the fixed home, use C's move_home (gripper untouched). A failed move
        locks like C's stop_run home failure. Raises RuntimeError while the controllers are not up."""
        if self._backend.at_home():
            self.get_logger().info(f"SortPart home check ({why}) AT_HOME")
        else:
            try:
                self._backend.move_home()
            except SortFailure as exc:
                self._recovery_required = True
                self._note_lock(LOCK_HOME_FAILED)
                self.get_logger().error(f"SortPart home check ({why}) HOME_FAILED: {exc}")
                self._home_checked = True
                return False
            self.get_logger().info(f"SortPart home check ({why}) MOVED_HOME")
        self._home_checked = True
        self._backend.refresh_hold_from_joint()
        self._latch_if_holding(f"home check ({why})", at_home=True)
        if self._start_timer is not None:
            self._start_timer.cancel()
        return True

    def _start_check(self):
        """Once after start (retried until the controllers answer); skipped while a goal or control call runs."""
        if self._home_checked:
            self._start_timer.cancel()
            return
        if not self._execution_lock.acquire(blocking=False):
            return
        try:
            self._home_check("node start")
        except SortFailure as exc:    # e.g. STOP_UNCONFIRMED from at_home's arm check: lock like a HOME failure
            self._recovery_required = True
            self._note_lock(LOCK_HOME_FAILED)
            self._home_checked = True
            self._start_timer.cancel()
            self.get_logger().error(f"SortPart start home check failed: {exc}")
        except RuntimeError as exc:   # controllers not available yet: try again
            self.get_logger().info(f"SortPart start home check waiting: {exc}")
        finally:
            self._execution_lock.release()

    def destroy_node(self):
        try:
            self._close_zone_lock()
            return super().destroy_node()
        finally:
            guard = getattr(self, "_server_guard", None)
            if guard is not None:
                guard.close()
                self._server_guard = None

    def _feed(self):
        """Supply timer. #503 P6 (#482): a supply failure never stops the run or latches an e-stop; the
        feeder retries a failed spawn and skips that part after SPAWN_ATTEMPTS. Failures are logged and
        recorded; sorting goes on with the parts already on the belt."""
        if self._feeder is None:
            return
        spawn_enabled = bool(self._job_id and not self._run_paused and not self._recovery_required
                             and not self._place_waiting)   # #787: 벨트를 멈추고 기다리는 동안은 내보내지 않음
        try:
            # Keep bin cleanup running while paused, but only spawn during an active run.
            report = self._feeder.tick(spawn_enabled=spawn_enabled)
        except Exception as exc:   # noqa: BLE001 - timer callback: report and keep the run going (P6)
            self.get_logger().error(f"Part supply tick failed: {type(exc).__name__}: {exc}")
            if self._event_log:
                self._event_log.record("part_supply_error", error=f"{type(exc).__name__}: {exc}")
            report = None
        self._count_nuts()
        if report:
            self.get_logger().warning(f"Part supply spawn failed: {report}")
            if self._event_log:
                self._event_log.record("part_supply_error", **report)

    def _count_nuts(self):
        """#515(설계 §9.3 후보 ①, 시뮬에서만): 공급기가 주황 상자 안에서 확인한 너트를 여기, 같은 프로세스에서
        센다. 그래서 볼트와 같은 seq를 쓴다."""
        take = getattr(self._feeder, "take_nut_arrivals", None)
        if take is None:
            return
        for name, stamp_ns in take():
            if stamp_ns is None:
                self.get_logger().warning(f"Nut {name} counted without a SIM stamp (no pose message time)")
            self.count_bin_arrival("NUT", stamp_ns or 0, f"nut_in_bin:{name}")

    def _stop_run(self, request, response):
        with self._control_lock:
            stopped, reason = self._pause_run()
            if not stopped:
                self._estop_latched = True
                response.success = False
                response.message = reason
                return response
            self._paused_goal = None
            try:
                if self._backend is None:
                    raise SortFailure("EXECUTION_NOT_CONFIGURED")
                self._backend.move_home()
            except Exception as exc:
                self._recovery_required = True
                self._estop_latched = True
                self._note_lock(LOCK_HOME_FAILED)
                response.success = False
                response.message = f"HOME_FAILED: {type(exc).__name__}: {exc}"
                return response
            if self._latch_if_holding("stop_run", at_home=True):
                response.success = False
                response.message = "HOLDING_OBJECT_AT_HOME: E_STOP_LATCHED_USE_RECOVER"
                return response
            discarded, detail = self._discard_vision_detections("STOP")
            if not discarded:
                self._purge_required = True
                self._note_lock(LOCK_PURGE_FAILED)
                response.success = False
                response.message = f"A_B_DISCARD_FAILED: {detail}"
                return response
            self._job_id = ""
            self._estop_latched = False
            self._recovery_required = False
            self._purge_required = False
            self._release_lock_if_clear()
            self._run_paused = True
            response.success = True
            response.message = "STOPPED_HOME_DATA_DISCARDED"
            return response

    def _e_stop_run(self, _request, response):
        with self._control_lock:
            self._estop_latched = True
            self._note_lock(LOCK_USER_E_STOP)
            stopped, reason = self._pause_run()
            response.success = stopped
            response.message = "E_STOPPED_IN_PLACE" if stopped else reason
            return response

    def _pause_run(self):
        """Stop part spawning/belt and wait for the current robot goal to stop in place."""
        self._stop_run_requested.set()
        self._run_paused = True
        if self._feeder is not None:
            try:
                self._feeder.set_running(False)
            except Exception as exc:
                self._recovery_required = True
                self._note_lock(LOCK_STOP_UNCONFIRMED)   # 벨트 정지를 확인하지 못함
                return False, f"BELT_STOP_FAILED: {type(exc).__name__}: {exc}"
        acquired = self._execution_lock.acquire(timeout=STOP_CONFIRM_TIMEOUT_S)
        if not acquired:
            self._recovery_required = True
            self._note_lock(LOCK_STOP_UNCONFIRMED)
            return False, "STOP_UNCONFIRMED"
        try:
            # #463 Q6: a home move sent after the last success may still be running; stop it in place too.
            halt = getattr(self._backend, "halt_deferred", None)
            if halt is not None:
                halt()
        except Exception as exc:
            self._recovery_required = True
            self._note_lock(LOCK_STOP_UNCONFIRMED)
            self.get_logger().error(f"Deferred home stop failed: {type(exc).__name__}: {exc}")
            return False, "STOP_UNCONFIRMED"
        finally:
            self._execution_lock.release()
        if self._recovery_required:
            return False, "STOP_UNCONFIRMED"
        return True, "STOPPED_IN_PLACE"

    def _discard_vision_detections(self, reason):
        client = self._vision_discard_client
        if client is None or not client.wait_for_service(timeout_sec=2.0):
            return False, "A/B discard service unavailable"
        future = client.call_async(Trigger.Request())
        completed = Event()
        future.add_done_callback(lambda _future: completed.set())
        if not completed.wait(VISION_DISCARD_TIMEOUT_S):
            return False, "A/B discard timed out"
        try:
            reply = future.result()
        except Exception as exc:
            return False, f"{type(exc).__name__}: {exc}"
        if reply is None or not reply.success:
            return False, "A/B discard refused" if reply is None else reply.message
        self.get_logger().info(f"A/B detections discarded reason={reason}: {reply.message}")
        return True, reply.message

    def _start_run(self, request, response):
        with self._control_lock:
            response.success, response.message = self._start_locked()
            return response

    def _start_locked(self):
        """실행 시작·재개 본체. 부르는 쪽이 _control_lock을 잡고 있어야 한다. (성공 여부, 메시지)를 돌려준다.
        #784: ~/start_run과 중앙 에이전트 복구 뒤 다시 시작이 함께 쓴다(두 잠금은 재진입이 안 됨)."""
        if not self._execution_lock.acquire(blocking=False):
            return False, "BUSY"
        try:
            if self._recovery_required:
                return False, "RECOVERY_REQUIRED"
            if self._purge_required:
                return False, "A_B_DISCARD_REQUIRED"
            if (self._estop_latched and self._paused_goal is None
                    and getattr(self._backend, "holding_object", False)):
                return False, "HOLDING_OBJECT_USE_RECOVER"
            if self._job_id and not self._run_paused:
                return True, "ALREADY_RUNNING"
            resuming = bool(self._job_id)
            if self._feeder is not None:
                self._feeder.set_running(True)
            self._stop_run_requested.clear()
            if not self._job_id:
                if self._has_started or self._seen:
                    self._epoch = next_epoch(self._epoch_file)
                self._job_id = str(uuid.uuid4())
                with self._seen_lock:
                    self._seen.clear()
                self._has_started = True
            self._run_paused = False
            self._estop_latched = False
            self._release_lock_if_clear()
            return True, "RUN_RESUMED" if resuming else "RUN_STARTED"
        finally:
            self._execution_lock.release()

    def _recover_run(self, _request, response):
        """비상 정지 복구(Trigger, TCP 서버가 씀): 시작한 쪽 USER로 ~/recover_run과 같은 경로
        (#514 B3, §9.2 D3). 성공해도 실행을 다시 시작하지 않는다(TCP 명세서 부록 A.2 RECOVER 「성공은 분류 자동
        재개가 아니며 사용자가 다시 START」, 2026-12-17 안 1에서도 그대로)."""
        with self._control_lock:
            response.success, response.message = self._recover_locked(INITIATORS[0], None)
            return response

    def _recover_run_with_initiator(self, request, response):
        """#514 B3(EA-02, §9.2 D3): 잠금 하나에 대한 복구. 잠금이 바뀌었으면(LOCK_CHANGED), 또는 중앙 에이전트가
        요청했는데 C가 자동 복구를 허용하지 않으면(AUTO_RECOVERY_NOT_ALLOWED) 거부한다. 그 밖에는 ~/recover
        경로를 탄다. accepted는 복구가 성공했을 때만 참."""
        with self._control_lock:

            # 누가 어느 잠금에 대해 요청하는지(제어 잠금 안에서 보므로 그 사이 잠금이 바뀌지 않음)
            if request.initiator not in INITIATORS:
                response.accepted, response.reason = False, "INVALID_INITIATOR"
                return response
            self._release_lock_if_clear()
            with self._lock_state:
                lock_id, cause, attempts = self._lock_id, self._lock_cause, self._recovery_attempts
            if request.lock_id != lock_id:
                response.accepted, response.reason = False, "LOCK_CHANGED"
                return response
            if (request.initiator == RecoverRun.Request.INITIATOR_AGENT
                    and not (lock_id and self._auto_recovery_allowed(cause, attempts))):
                response.accepted, response.reason = False, "AUTO_RECOVERY_NOT_ALLOWED"
                if self._event_log:
                    self._event_log.record("recovery_refused", lock_id=lock_id, lock_cause=cause,
                                           initiator=request.initiator,
                                           auto_recovery_switch=request.auto_recovery_switch,
                                           reason=response.reason)
                return response

            # 복구 전 실행 상태를 봐 둔다(복구가 _job_id를 비우고 _stop_run_requested를 스스로 켜므로)
            was_running = bool(self._job_id)
            stop_requested = self._stop_run_requested.is_set()

            # ~/recover 경로
            response.accepted, response.reason = self._recover_locked(request.initiator,
                                                                      request.auto_recovery_switch)

            # #784, 2026-12-17 사용자 결정 안 1(E-16): 이 서비스로 한 복구가 성공하면 시작한 쪽(AGENT·USER)과
            # 상관없이 실행을 바로 다시 시작한다. 응답은 복구 결과 그대로. ~/recover(Trigger, TCP RECOVER)는
            # 다시 시작하지 않는다(TCP 명세서 부록 A.2 RECOVER 「성공은 분류 자동 재개가 아님」)
            if response.accepted:
                self._restart_after_recovery(lock_id, request.initiator, was_running, stop_requested)
            return response

    def _restart_after_recovery(self, lock_id, initiator, was_running, stop_requested):
        """#784: ~/recover_run 복구 성공 뒤 새 실행으로 다시 시작한다(2026-12-17 사용자 결정 안 1로 USER도).
        부르는 쪽이 _control_lock을 잡고 있어야 한다. 복구 전에 실행 중이었고 사용자 정지 요청이 없었을 때만
        시작한다. 시작하지 않거나 실패하면 STOPPED 그대로 두고, 결과는 시작한 쪽과 함께 실행 기록과 노드
        로그에 남긴다."""

        # 다시 시작할지 판단
        if not was_running:
            started, result = False, "NOT_RUNNING_BEFORE_RECOVERY"
        elif stop_requested:
            started, result = False, "STOP_REQUESTED_BEFORE_RECOVERY"
        else:
            try:
                started, result = self._start_locked()
            except Exception as exc:   # noqa: BLE001 - 복구는 이미 성공함. 실패를 로그·기록으로 알린다
                started, result = False, f"START_FAILED: {type(exc).__name__}: {exc}"
            started = started and result == "RUN_STARTED"

        # 결과 남기기
        who = initiator.lower()
        if started:
            self.get_logger().info(f"SortPart auto restart after {who} recovery lock_id={lock_id}: "
                                   f"{result} sort_job_id={self._job_id} run_epoch={self._epoch}")
        elif was_running and not stop_requested:
            self.get_logger().warning(f"SortPart auto restart after {who} recovery lock_id={lock_id} "
                                      f"failed: {result}; run stays stopped")
        else:
            self.get_logger().info(f"SortPart no auto restart after {who} recovery lock_id={lock_id}: {result}")
        if self._event_log:
            self._event_log.record("auto_restart", started=started, result=result, lock_id=lock_id,
                                   initiator=initiator,
                                   sort_job_id=self._job_id if started else "",
                                   run_epoch=self._epoch if started else None)

    def _recover_locked(self, initiator, switch):
        """비상 정지 복구: 지금 자세에서 쥔 물체를 놓고 HOME으로 간 뒤 A/B 자료를 비운다. 부르는 쪽이
        _control_lock을 잡고 있어야 한다. (성공 여부, 메시지)를 돌려준다. #514 B3: 시작한 복구마다 §5.2 필드
        (원인, 시작한 쪽, 시도 번호, 스위치, 결과. 시각은 기록이 붙임)를 남긴다.
        #514 r1: A/B 비우기만 남은 잠금(비상 정지 잠금 없음, 로봇 복구 필요 없음)은 팔을 움직이지 않고
        다시 시도한다(§5.2 「팔이 움직이지 않는 재시도」)."""
        purge_only = (not self._estop_latched and self._purge_required and not self._recovery_required)
        if not self._estop_latched and not purge_only:
            return False, "E_STOP_REQUIRED"
        if self._backend is None and not purge_only:
            return False, "EXECUTION_NOT_CONFIGURED"
        if not self._execution_lock.acquire(blocking=False):
            return False, "BUSY"
        try:
            # #514 B1: 이 잠금에서 시도한 복구 하나 더(사용자와 에이전트 합)
            with self._lock_state:
                self._recovery_attempts += 1
                started = {"lock_id": self._lock_id, "lock_cause": self._lock_cause,
                           "attempt": self._recovery_attempts}
            success, message = self._retry_purge() if purge_only else self._recover_steps()
            if self._event_log:
                self._event_log.record("recovery", initiator=initiator, auto_recovery_switch=switch,
                                       success=success, result=message, **started)
            return success, message
        finally:
            self._execution_lock.release()

    def _retry_purge(self):
        """#514 r1: A/B 비우기만 다시 한다(~/stop_run처럼 실패 전에 팔은 이미 HOME에 왔음). 성공하면
        ~/stop_run 성공처럼 실행을 끝내고, 실패하면 잠금과 그 원인을 그대로 둔다."""
        discarded, detail = self._discard_vision_detections("RECOVER")
        if not discarded:
            return False, f"A_B_DISCARD_FAILED: {detail}"
        self._job_id = ""
        self._purge_required = False
        self._run_paused = True
        self._release_lock_if_clear()
        return True, "A_B_DATA_DISCARDED"

    def _recover_steps(self):
        """복구 자체(부르는 쪽이 두 잠금을 다 잡고 있음): recover_home, A/B 비우기, 그다음 잠금 풀기."""
        self._paused_goal = None
        self._stop_run_requested.set()
        try:
            self._backend.recover_home()
        except Exception as exc:
            # A 결정 2026-12-01: RECOVERY_FAILED는 잠금 원인을 그대로 둔다(시도는 이미 +1). 손가락 사이에
            # 부품이 아직 있으면(#503 ③) 그 잠금은 끼임이다
            self._recovery_required = True
            if any(r in str(exc) for r in JAM_REASONS):
                self._note_lock(LOCK_GRIPPER_JAMMED)
            return False, f"RECOVERY_FAILED: {type(exc).__name__}: {exc}"
        discarded, detail = self._discard_vision_detections("RECOVER")
        if not discarded:
            self._purge_required = True
            self._note_lock(LOCK_PURGE_FAILED)
            return False, f"A_B_DISCARD_FAILED: {detail}"
        self._job_id = ""
        self._recovery_required = False
        self._run_paused = True
        self._estop_latched = False
        self._purge_required = False
        self._release_lock_if_clear()
        return True, "OBJECT_RELEASED_HOME_REACHED_DATA_DISCARDED"

    def _set_sort_plan(self, request, response):
        """#514 B3(EA-02, §5.7·§9.2 D4): 부품 종류별 PLACE / HOLD와 그 종류의 놓을 상자 표 세대.
        진행 중인 목표가 있으면 그것이 끝난 뒤 적용한다. 그 뒤 HOLD 종류의 새 목표는 PART_CLASS_ON_HOLD로
        실패한다. 벨트는 건드리지 않는다(너트 HOLD 때 벨트 처리는 미정)."""

        # 요청 전체를 먼저 검사한다. 항목 하나라도 틀리면 아무것도 바꾸지 않는다
        reason = self._plan_error(request)
        if reason:
            response.accepted, response.reason = False, reason
            return response
        entries = {e.part_class: (e.action, int(e.place_table_generation)) for e in request.entries}

        # 대기열에 넣고, 목표가 실행 잠금을 잡고 있지 않으면 바로 적용한다(잡고 있으면 그 목표가 끝날 때 적용)
        with self._plan_lock:
            self._pending_plan = {**(self._pending_plan or {}), **entries}
        applied = self._execution_lock.acquire(blocking=False)
        if applied:
            try:
                self._apply_pending_plan()
            finally:
                self._execution_lock.release()
        if self._event_log:
            self._event_log.record("sort_plan_set", initiator=request.initiator, applied=applied,
                                   entries={k: {"action": a, "place_table_generation": g}
                                            for k, (a, g) in entries.items()})
        response.accepted = True
        response.reason = "SORT_PLAN_APPLIED" if applied else "SORT_PLAN_PENDING_CURRENT_PART"
        return response

    @staticmethod
    def _plan_error(request):
        """SetSortPlan 요청의 거부 사유. 올바르면 ""(이름은 임시)."""
        if request.initiator not in INITIATORS:
            return "INVALID_INITIATOR"
        if not request.entries:
            return "EMPTY_PLAN"
        seen = set()
        for entry in request.entries:
            if entry.part_class not in PLAN_CLASSES:
                return f"UNKNOWN_PART_CLASS: {entry.part_class}"
            if entry.action not in PLAN_ACTIONS:
                return f"UNKNOWN_ACTION: {entry.action}"
            if entry.place_table_generation < 0:
                return f"NEGATIVE_GENERATION: {entry.part_class}"
            if entry.part_class in seen:
                return f"DUPLICATE_PART_CLASS: {entry.part_class}"
            seen.add(entry.part_class)
        return ""

    def _apply_pending_plan(self):
        """대기 중인 계획을 지금 계획으로 만든다(부르는 쪽이 실행 잠금을 잡고 있으므로 진행 중인 목표가 없음)."""
        with self._plan_lock:
            if self._pending_plan is None:
                return
            self._sort_plan.update(self._pending_plan)
            self._pending_plan = None
            plan = dict(self._sort_plan)
        self.get_logger().info(f"Sort plan applied: {plan}")
        if self._event_log:
            self._event_log.record("sort_plan_applied",
                                   plan={k: {"action": a, "place_table_generation": g} for k, (a, g) in plan.items()})

    def _class_on_hold(self, part_class):
        """지금 분류 계획이 이 부품 종류를 HOLD하고 있으면 참(#514 B3). #538: 놓을 상자 표에서 그 종류가
        active = false(활성 상자 없음)여도 참(PlaceTableEntry.msg 「set_sort_plan HOLD와 같음」, §9.6)."""
        entry = self._table_entry(part_class)
        if entry is not None and not entry.active:
            return True
        with self._plan_lock:
            return self._sort_plan.get(part_class, ("PLACE", 0))[0] == "HOLD"

    # ---------------------------------------------------------------- #538 놓을 상자 표

    def _table_now_ns(self):
        """표 받은 시각·오래됨과 교대 구역 임대 갱신을 재는 시계(E 발행 주기·임대도 SIM 시계).

        #749: table_clock(늘 도는 SIM 시계)이 있으면 그것. 팔 노드 시계는 목표를 실행할 때만 돌아 목표 사이에 멈추므로
        main은 Gazebo 실행에서 table_clock을 준다. 없으면 예전처럼 팔 노드(실행기) 시계, 그것도 없으면 이 노드 시계.
        0 이하는 시각 모름이다(표는 오래됨, 임대는 갱신)."""
        if self._table_clock is not None:
            return int(self._table_clock())

        now_ns = getattr(self._backend, "_now_ns", None)
        return now_ns() if now_ns is not None else self.get_clock().now().nanoseconds

    def _table_entry(self, part_class):
        """물류 연동을 켰고 표를 받았으면 그 종류의 항목, 아니면 None."""
        return None if self._place_table is None else self._place_table.entry(part_class)

    def _record(self, event, **fields):
        """실행 기록이 있으면 남긴다."""
        if self._event_log:
            self._event_log.record(event, **fields)

    def _check_bin_pallet(self, part_class, executor_bin_id, entry, why):
        """#551(§9.3, A 결정 2026-12-02 가): 실행기가 판정한 상자와 표 상자의 파레트가 다르면 경고·사건 기록
        ``bin_mismatch``. 세기는 부르는 쪽이 표 상자로 계속한다. 어느 쪽이든 파레트 부분이 없으면(고정 판) 비교하지 않는다."""
        executor_pallet = executor_bin_pallet(executor_bin_id)
        table_pallet = table_bin_pallet(entry.bin_id)
        if executor_pallet is None or table_pallet is None or executor_pallet == table_pallet:
            return
        self.get_logger().warning(f"BinCount pallet mismatch ({why}) part={part_class}: executor bin={executor_bin_id} "
                                  f"table bin={entry.bin_id} generation={entry.generation}; counting the table bin")
        self._record("bin_mismatch", reason=why, part_class=part_class, executor_bin_id=executor_bin_id,
                     table_bin_id=entry.bin_id, place_table_generation=entry.generation)

    def _assign_bin(self, entry, why):
        """표 항목의 상자·세대를 개수 세기에 매긴다(부르는 쪽이 _bin_count_lock을 잡음). 바뀌었으면 0부터."""
        reset, save_error = self._bin_counter.assign(entry.part_class, entry.bin_id, entry.generation)
        if reset:
            self.get_logger().info(f"BinCount {entry.part_class} -> bin={entry.bin_id} "
                                   f"generation={entry.generation}: count starts from 0 ({why})")
            self._record("bin_count_assigned", part_class=entry.part_class, bin_id=entry.bin_id,
                         place_table_generation=entry.generation, reason=why)
        if save_error is not None:
            self.get_logger().error(f"BinCount save failed (assign {entry.part_class}): {save_error}")
            self._record("bin_count_save_failed", reason=f"assign:{why}", error=str(save_error))

    def _on_place_table(self, msg):
        """E의 놓을 상자 표를 받음. 틀린 표는 버리고 앞 표를 그대로 둔다(받은 시각도 바꾸지 않음)."""
        now_ns = self._table_now_ns()
        try:
            update = self._place_table.update(msg.publish_stamp_ns, msg.entries, now_ns)
        except PlaceTableError as exc:
            self.get_logger().error(f"PlaceTable rejected: {exc}")
            self._record("place_table_rejected", error=str(exc), publish_stamp_ns=msg.publish_stamp_ns)
            return
        if update.first or update.recovered:
            self.get_logger().info(f"PlaceTable received (first={update.first}, recovered={update.recovered})")
            self._record("place_table_received", first=update.first, recovered=update.recovered,
                         publish_stamp_ns=msg.publish_stamp_ns, received_ns=now_ns)
        if not update.changed:
            return
        rows = {c: vars(self._place_table.entry(c)) for c in update.changed}
        self.get_logger().info(f"PlaceTable changed: {rows}")
        self._record("place_table_changed", entries=rows, publish_stamp_ns=msg.publish_stamp_ns, received_ns=now_ns)
        if self._bin_counter is None:
            return
        with self._bin_count_lock:
            for part_class in update.changed:
                entry = self._place_table.entry(part_class)
                if entry.active:
                    self._assign_bin(entry, "place_table")

    def _check_place_table_stale(self):
        """표가 방금 오래됐으면 한 번 경고하고 기록한다(목표 거부는 받을 때 따로 확인함)."""
        now_ns = self._table_now_ns()
        if self._place_table.became_stale(now_ns):
            age = self._place_table.age_ns(now_ns)
            self.get_logger().warning(f"PlaceTable stale (age_ns={age}): new goals are refused")
            self._record("place_table_stale", age_ns=age, now_ns=now_ns)

    # ---------------------------------------------------------------- #578 교대 구역 잠금

    def _start_zone_lock(self, logistics, zone_of_slot, call, timing):
        """#578(§5.5·§9.6 D9, EA-07 ①): 교대 구역 잠금을 켠다. 물류 연동을 끈 실행은 교대 구역을 팔 전용으로 보므로
        (§5.6) 켜도 무시하고 경고한다. 구역 표가 없으면 켜지 않고 ValueError(조용히 잠금 없이 돌지 않게)."""
        if not logistics:
            self.get_logger().warning("zone_lock_enabled ignored: logistics is off (handover zone is arm-only, §5.6)")
            self._record("zone_lock_ignored", reason="logistics_off")
            return
        if not zone_of_slot:
            raise ValueError("zone_lock_enabled needs a slot_id -> zone_id table (D layout.yaml slots)")

        # 서비스는 시험이 가짜를 주지 않으면 E 서비스(전용 노드·실행기로 응답을 받음)
        if call is None:
            call = self._zone_lock_call = RosArmZoneLockCall()
        self._zone_lock = ArmZoneLock(call, self._table_now_ns, zone_of_slot, self._zone_go_home,
                                      timing=timing or ArmZoneLockTiming(), log=self._zone_log,
                                      on_status=self._arm_status.zone if self._arm_status else None,
                                      record=self._record)

        # 상태 토픽 QoS는 E 발행자와 같음(RELIABLE, TRANSIENT_LOCAL, 구역마다 하나)
        zones = {z for z in zone_of_slot.values() if z}
        qos = QoSProfile(depth=max(1, len(zones)), reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(ZoneLockState, ZONE_LOCK_STATE_TOPIC, self._on_zone_lock_state, qos,
                                 callback_group=ReentrantCallbackGroup())
        self.create_timer(ZONE_LOCK_SETTLE_PERIOD_S, self._zone_lock_settle)
        self._zone_lock.start()
        self.get_logger().info(f"Zone lock enabled: zones={sorted(zones)} slots={zone_of_slot}")
        self._record("zone_lock_enabled", zone_of_slot=dict(zone_of_slot))

    def _close_zone_lock(self):
        """갱신 스레드와 전용 서비스 노드를 닫는다(반납하지 않음: 팔이 구역 안일 수 있음). 실패는 남기고 넘어감."""
        try:
            if getattr(self, "_zone_lock", None) is not None:
                self._zone_lock.close()
            if getattr(self, "_zone_lock_call", None) is not None:
                self._zone_lock_call.close()
        except Exception as exc:   # noqa: BLE001 - 노드 정리를 막지 않음
            self.get_logger().error(f"Zone lock close failed: {type(exc).__name__}: {exc}")

    def _zone_log(self, level, text):
        """잠금 모듈의 글을 노드 로그로. rclpy는 한 호출 자리에서 심각도가 바뀌면 ValueError를 내므로 심각도마다
        호출 자리를 따로 둔다."""
        if level == "info":
            self.get_logger().info(text)
        elif level == "warn":
            self.get_logger().warning(text)
        else:
            self.get_logger().error(text)

    def _on_zone_lock_state(self, msg):
        """E zone_lock_state 하나를 받음(넘김 요청을 잠금 모듈에 알림)."""
        self._zone_lock.on_state(msg.zone_id, msg.holder, msg.handover_requested)

    def _zone_go_home(self):
        """넘기기·반납 전 HOME(교대 구역 밖) 확인. 기존 홈 확인 경로(_home_check)로 필요하면 HOME으로 간다.
        잠금(E-STOP·복구 필요) 중에는 팔을 움직이지 않고, 이미 HOME일 때만 참. 실행기가 없으면(받기만) 팔이 움직이지
        않으므로 참."""
        if self._backend is None:
            return True
        try:
            if self._estop_latched or self._recovery_required:
                return bool(self._backend.at_home())
            return self._home_check("zone release")
        except (SortFailure, RuntimeError) as exc:
            self.get_logger().error(f"Zone release home check failed: {type(exc).__name__}: {exc}")
            return False

    def _zone_lock_settle(self):
        """진행 중 목표가 없을 때만 넘김 요청을 처리한다(실행 잠금을 못 잡으면 다음 주기에)."""
        if not self._zone_lock.handover_pending() or not self._execution_lock.acquire(blocking=False):
            return
        try:
            self._zone_lock.settle()
        finally:
            self._execution_lock.release()

    def _zone_lock_check(self, request):
        """#578: 목표를 실행하기 전에 그 종류 표 항목의 slot_id 구역 잠금을 쥔다. 못 쥐면 SortFailure(거부 사유).
        부르는 쪽이 실행 잠금을 잡고 있다(진행 중 목표 없음). 꺼졌으면 아무것도 하지 않는다."""
        if self._zone_lock is None or request.goal_kind != "PICK_PLACE":
            return
        entry = self._table_entry(request.part_class)
        slot_id = entry.slot_id if entry is not None else ""

        # #753c: HOME·반납·새 구역 잡기를 하기 전에 남은 유효 시간으로 끝낼 수 있는지 본다
        self._refuse_switch_without_time(request, slot_id)

        result = self._zone_lock.ensure(slot_id)
        if result.ok:
            self._switch_time_refused_zone = None
            return
        self.get_logger().warning(f"SortPart goal={request.goal_id} part={request.part_class} slot={slot_id!r}: "
                                  f"{result.reason} {result.detail}")
        self._record("zone_lock_goal_refused", goal_id=request.goal_id, part_class=request.part_class,
                     slot_id=slot_id, zone_id=result.zone_id, reason=result.reason, detail=result.detail)
        failure = SortFailure(result.reason)
        failure.detail = result.detail
        raise failure

    def _refuse_switch_without_time(self, request, slot_id):
        """#753c: 구역 넘김(HOME 확인 → 옛 구역 반납 → 새 구역 잡기)에 HOME 이동이 필요하고, 목표의 남은 유효 시간이
        그 추정 시간보다 짧으면 넘김을 하지 않고 GOAL_EXPIRED로 거절한다(결과 상태 EXPIRED).

        추정 = 성공 뒤 보낸 HOME 궤적이 아직 돌고 있으면 그 남은 시간 + zone_switch_home_s(멈춤 확인 뒤 HOME 궤적을 한 번
        더 보냄, 0896df11). 넘김이 필요 없거나, 팔이 HOME이거나(그 HOME 궤적이 끝났거나 관절이 HOME), 유효 기한·SIM
        시각을 모르면 아무것도 하지 않는다(예전 동작). 같은 새 구역으로의 넘김은 한 번만 거절한다: 팔이 HOME이 아닌
        채 멈춰 있으면 다음 목표도 넘김을 해야 하므로(계속 거절하면 그 구역 목표를 영영 받지 못함)."""
        if request.valid_until_ns <= 0 or not self._zone_lock.needs_leave(slot_id):
            return

        now_ns = self._table_now_ns()
        if now_ns <= 0:
            return

        need_ns = self._switch_home_need_ns(now_ns)
        if need_ns <= 0:
            return

        _known, zone = self._zone_lock.zone_for_slot(slot_id)
        left_ns = int(request.valid_until_ns) - int(now_ns)
        if left_ns >= need_ns:
            return
        if self._switch_time_refused_zone == zone:
            # 같은 넘김을 이미 한 번 거절함: 이번에는 예전처럼 넘김을 한다(만료되면 실행기가 GOAL_EXPIRED)
            self.get_logger().warning(f"SortPart goal={request.goal_id} part={request.part_class} slot={slot_id!r}: "
                                      f"zone switch to {zone} already refused once for time, switching now "
                                      f"(left {left_ns / 1e6:.0f} ms, need {need_ns / 1e6:.0f} ms)")
            self._switch_time_refused_zone = None
            return

        self._switch_time_refused_zone = zone
        held = self._zone_lock.held()
        detail = f"zone switch needs HOME (~{need_ns / 1e6:.0f} ms SIM), goal valid for {left_ns / 1e6:.0f} ms more"
        self.get_logger().warning(f"SortPart goal={request.goal_id} part={request.part_class} slot={slot_id!r}: "
                                  f"GOAL_EXPIRED before zone switch {held[0] if held else '-'} -> {zone}: {detail}")
        self._record("zone_switch_time_refused", goal_id=request.goal_id, part_class=request.part_class,
                     slot_id=slot_id, zone_id=zone, held_zone_id=held[0] if held else "",
                     left_ns=left_ns, need_ns=need_ns)
        failure = SortFailure("GOAL_EXPIRED")
        failure.detail = detail
        raise failure

    def _switch_home_need_ns(self, now_ns):
        """#753c: 지금 구역 넘김의 HOME 확인에 드는 SIM ns 추정. 0이면 HOME 이동이 없거나 모름(거절하지 않음).

        성공 뒤 보낸 HOME 궤적이 남아 있으면: 끝났으면 0(HOME 확인이 관절로 바로 통과), 아직이면 남은 시간 +
        zone_switch_home_s. 그런 궤적이 없으면 관절 기준 HOME이면 0, 아니면 zone_switch_home_s. 실행기가 이 조회를
        못 하면 0."""
        deferred_end = getattr(self._backend, "deferred_home_end_ns", None)
        end_ns = deferred_end() if deferred_end is not None else 0
        if end_ns > 0:
            return 0 if now_ns >= end_ns else end_ns - now_ns + self._zone_switch_home_ns

        seen_home = getattr(self._backend, "last_seen_at_home", None)
        if seen_home is None or seen_home():
            return 0
        return self._zone_switch_home_ns

    def _place_table_current(self, request, generation=None):
        """#535(설계 §5.4 D7): 목표의 place_table_generation이 C가 아는 지금 표의 같은 종류 세대와 같으면 참.
        generation(#739)을 주면 목표 값 대신 그 세대와 비교한다(놓기 직전 새 상자로 바꾼 뒤의 세대).
        지금 세대는 ~/set_sort_plan으로 받은 그 종류의 세대(§9.2)이고, 계획이 없는 종류는 0(표 없음).
        목표 진행 중에 받아 아직 적용하지 않은 계획의 세대도 지금 표로 본다(놓기 직전 확인용).
        r1(A 결정 2026-12-02): 목표 세대 0은 「세대를 모름」으로 보고 참. 엄격 설정이 켜져 있으면 거짓."""
        generation = int(request.place_table_generation if generation is None else generation)
        if generation == 0:
            return not self._require_place_table_generation
        table = self._table_entry(request.part_class)
        if table is not None:
            # #538(§5.4 D7 「지금 표의 같은 종류 세대」): 표를 받았으면 표의 세대가 기준. 계획의 세대는 보지 않음
            return generation == table.generation
        with self._plan_lock:
            entry = (self._pending_plan or {}).get(request.part_class) or self._sort_plan.get(request.part_class)
        return generation == (entry[1] if entry else 0)

    def _place_retarget(self, request, place_state):
        """#739(설계 §5.4 D7): 놓기 직전 그 종류의 세대가 바뀌었을 때 새 표의 같은 종류 놓을 곳(PlaceRetarget).

        물류 연동 표가 있고, 표가 오래되지 않았고, 그 종류가 active이고, 그 자리의 상자 기준값을 알 때만 정한다.
        못 정하면 None(실행기가 예전처럼 PLACE_TABLE_STALE로 실패). 정하면 place_state의 세대를 새 세대로 바꾼다.
        교대 구역 잠금을 켰고 새 자리의 구역이 쥔 구역과 다르면 switch_zone(실행기가 HOME에서 부름)을 붙인다.
        """
        part_class = request.part_class
        entry = self._table_entry(part_class)
        why = ""
        if entry is None:
            why = "no_table"
        elif self._place_table.is_stale(self._table_now_ns()):
            why = "table_stale"
        elif self._class_on_hold(part_class):
            why = "class_on_hold"
        elif int(request.place_table_generation) == 0:
            why = "goal_generation_unknown"
        center = None if why else self._slot_bins.get(entry.slot_id, {}).get(part_class)
        if not why and center is None:
            why = "no_bin_for_slot"

        switch = None
        if not why and self._zone_lock is not None:
            known, zone = self._zone_lock.zone_for_slot(entry.slot_id)
            held = self._zone_lock.held()
            if not known:
                why = "unknown_zone_slot"
            elif zone and (held is None or held[0] != zone):
                switch = lambda: self._switch_zone_holding(request, entry.slot_id, place_state)  # noqa: E731

        if why:
            # #787: HOME에서 기다리며 다시 물을 때 같은 이유를 0.1 s마다 남기지 않도록 이유가 바뀔 때만 기록
            if place_state.get("refused_why") != why:
                self.get_logger().error(f"SortPart goal={request.goal_id} part={part_class}: place table changed "
                                        f"while holding, no new bin ({why})")
                self._record("place_retarget_refused", goal_id=request.goal_id, part_class=part_class, why=why,
                             goal_generation=int(request.place_table_generation),
                             table=None if entry is None else vars(entry))
            place_state["refused_why"] = why
            self._handover_while_waiting(request, place_state, why)
            return None

        place_state.pop("refused_why", None)
        place_state["generation"] = entry.generation
        # #794: 구역을 기다리며 같은 자리를 되풀이해 정할 때는 한 번만 기록
        key = (entry.generation, entry.bin_id, entry.slot_id)
        if place_state.get("retarget_key") != key:
            self._record("place_retarget", goal_id=request.goal_id, part_class=part_class, reason=RETARGET_REASON,
                         goal_generation=int(request.place_table_generation), table_bin_id=entry.bin_id,
                         place_table_generation=entry.generation, pallet_id=entry.pallet_id, slot_id=entry.slot_id,
                         center_xy_m=list(center), zone_switch=switch is not None)
        place_state["retarget_key"] = key
        return PlaceRetarget(part_class, entry.generation, entry.bin_id, entry.pallet_id, entry.slot_id,
                             center, switch)

    def _handover_while_waiting(self, request, place_state, why):
        """#856: 쥔 채 HOME에서 새 놓을 곳을 기다리는 동안 쥔 구역에 넘김 요청이 오면 먼저 반납한다. 기다림은 이어진다.

        12-15 통합 실행에서 팔은 새 상자를 기다리며 HZ_CELL_1을 쥐고, E는 이동 로봇이 HZ_CELL_2를 놓아야 새 파레트를
        올리고, 이동 로봇은 HZ_CELL_1을 받아야 HZ_CELL_2를 떠나 서로 막혔다(120 s 뒤 실패·든 채 잠금). 놓을 곳 자체가
        없는 이유(WAITABLE_WHYS: 표 없음·표 오래됨·그 종류 HOLD)로 기다릴 때만 한다. 새 구역을 기다리는 이유(ZONE_WAIT_WHYS)는
        _switch_zone_holding → ensure의 1단계가 이미 넘김을 먼저 처리한다.

        HOME 확인은 관절로만 한다(기본 확인은 HOME에서 쥐고 있으면 잠금). 확인하지 못하면 반납하지 않고 지금처럼 쥔 채
        기다린다(보류 기록은 구역 모듈이 임대마다 한 번 남김). 반납 뒤에는 쥔 구역이 없으므로, 새 놓을 곳이 생기면
        _place_retarget의 「쥔 구역과 다르면(없으면 포함) 구역 바꾸기」가 그 구역(같은 셀이어도)을 다시 잡는다. 넘김 요청은
        쥔 구역에만 걸리므로 반납 뒤에는 다시 부르지 않는다. 부르는 쪽은 목표 스레드이고 실행 잠금을 쥐고 있어 타이머의
        _zone_lock_settle과 겹치지 않는다.
        """
        if (not place_state.get("waiting") or why not in WAITABLE_WHYS or self._zone_lock is None
                or not self._zone_lock.handover_pending()):
            return

        held = self._zone_lock.held()

        def joints_at_home():
            """관절로만 HOME 확인. 확인 중 오류는 HOME 아님으로 보고 기다림을 이어 간다(첫 오류만 로그)."""
            try:
                return bool(self._backend.at_home())
            except (SortFailure, RuntimeError) as exc:
                if not place_state.get("handover_home_error"):
                    self.get_logger().error(f"SortPart goal={request.goal_id}: home check for the zone handover "
                                            f"while waiting failed: {type(exc).__name__}: {exc}")
                place_state["handover_home_error"] = True
                return False

        self._zone_lock.settle(go_home=joints_at_home)
        if held is None or self._zone_lock.held() is not None:
            return

        self.get_logger().info(f"SortPart goal={request.goal_id} part={request.part_class}: handed over zone "
                               f"{held[0]} while holding at HOME (waiting for a new bin, {why})")
        self._record("place_wait_zone_handover", goal_id=request.goal_id, part_class=request.part_class,
                     zone_id=held[0], lease_id=held[1], why=why)

    def _place_wait(self, request, place_state):
        """#787: 방금 새 놓을 곳을 못 정한 이유가 기다리면 풀릴 것(WAITABLE_WHYS)이고 기다리는 시간이 0보다 크면
        PlaceWait, 아니면 None(실행기가 예전처럼 바로 PLACE_TABLE_STALE로 실패).
        #794: 쥔 채 구역을 바꾸다 이동 로봇이 쥐고 있어 못 받은 경우(ZONE_WAIT_WHYS)도 같은 상한까지 기다린다."""
        why = place_state.get("refused_why")
        if (why not in WAITABLE_WHYS and why not in ZONE_WAIT_WHYS) or self._place_retarget_wait_s <= 0:
            return None

        # #794: 기다리는 동안 구역은 한 번씩만 묻는다(_switch_zone_holding이 이 표시를 봄)
        def begin():
            place_state["waiting"] = True
            self._place_wait_begin()

        def end(result):
            place_state.pop("waiting", None)
            self._place_wait_end(result)

        return PlaceWait(why, self._place_retarget_wait_s, begin=begin, end=end,
                         interrupted=lambda: self._estop_latched or self._shutdown.is_set())

    def _place_wait_begin(self):
        """#787: 쥔 채 놓을 곳을 기다리기 시작. 부품 공급과 피더 벨트를 멈춘다(벨트 끝 부품이 너트 슈트로 가지 않게).
        벨트 멈춤이 실패해도 기다림은 계속한다(실패하면 잠금 경로가 다시 멈춤)."""
        self._place_waiting = True
        if self._feeder is None:
            return

        try:
            self._feeder.set_running(False)
        except Exception as exc:   # noqa: BLE001 - 기다림은 이어 가고 벨트 실패만 알림
            self.get_logger().error(f"Belt stop for the place wait failed: {type(exc).__name__}: {exc}")

    def _place_wait_end(self, result):
        """#787: 기다림 끝. 새 놓을 곳을 받았고(retargeted) 분류 실행이 그대로 돌고 있으면 벨트를 다시 돌린다.
        시간 초과·멈춤이면 벨트는 멈춘 채 둔다(곧 든 채 잠금 경로가 벨트를 멈춤)."""
        self._place_waiting = False
        running = (self._job_id and not self._run_paused and not self._estop_latched
                   and not self._stop_run_requested.is_set() and not self._shutdown.is_set())
        if result != "retargeted" or not running or self._feeder is None:
            return

        try:
            self._feeder.set_running(True)
        except Exception as exc:   # noqa: BLE001 - 놓기는 이어 가고 벨트 실패만 알림
            self.get_logger().error(f"Belt restart after the place wait failed: {type(exc).__name__}: {exc}")

    def _switch_zone_holding(self, request, slot_id, place_state):
        """#739: 쥔 채 HOME에 온 실행기가 새 자리의 교대 구역으로 바꾼다. 옛 구역 반납 전 HOME 확인은 팔 관절로만
        한다(기본 확인은 HOME에서 부품을 쥐고 있으면 잠그므로 쓰지 않음). 못 받으면 그 사유로 SortFailure.

        #794: 못 받은 이유를 place_state["refused_why"]에 둔다. 이동 로봇이 쥐고 있어서(기다림 상한에 걸린 QUEUED·
        HELD_BY_OTHER)면 ZONE_WAIT_WHYS의 이유라 실행기가 HOME에서 기다리며 다시 부른다. 기다리는 중(place_state
        ["waiting"])에는 구역 모듈의 다시 묻는 간격마다 한 번만 묻고(그 사이 부르면 묻지 않고 같은 거절), 이유가 바뀔
        때만 로그·사건 기록을 남긴다.
        """
        waiting = bool(place_state.get("waiting"))
        failure = place_state.get("zone_failure")
        now = time.monotonic()
        if waiting and failure is not None and now - place_state.get("zone_asked", 0.) < self._zone_lock.retry_interval_s:
            place_state["refused_why"] = place_state["zone_refused_why"]   # 새 놓을 곳을 정하며 지워졌을 수 있음
            raise failure

        result = self._zone_lock.ensure(slot_id, go_home=lambda: bool(self._backend.at_home()),
                                        max_wait_s=0. if waiting else None, quiet=waiting)
        place_state["zone_asked"] = time.monotonic()      # 물은 뒤부터 간격을 센다(첫 요청은 상한까지 기다림)
        if result.ok:
            for key in ("refused_why", "zone_refused_why", "zone_failure", "zone_asked"):
                place_state.pop(key, None)
            return

        # 1) 이유: 기다리면 풀릴 것(이동 로봇이 쥠·차례 기다림)과 그 밖(AGENT_OFF·UNKNOWN_ZONE·LEASE_MISMATCH 등)
        if result.code == "WAIT_TIMEOUT" and result.last_wait in WAIT_REASONS:
            why = f"zone_lock_{result.last_wait.lower()}"
        else:
            why = ZONE_REFUSED_WHY

        # 2) 기록: 이유가 바뀔 때만
        if place_state.get("zone_refused_why") != why:
            self.get_logger().warning(f"SortPart goal={request.goal_id} part={request.part_class} slot={slot_id!r}: "
                                      f"zone switch while holding failed: {result.reason} {result.detail}")
            self._record("zone_lock_goal_refused", goal_id=request.goal_id, part_class=request.part_class,
                         slot_id=slot_id, zone_id=result.zone_id, reason=result.reason, detail=result.detail,
                         holding=True, why=why)
        place_state["zone_refused_why"] = why
        place_state["refused_why"] = why

        failure = SortFailure(result.reason)
        failure.detail = result.detail
        place_state["zone_failure"] = failure
        raise failure

    def _auto_recovery_allowed(self, cause, attempts):
        """#514 B1(§5.2 표): 자동 허용 후보 원인이고 이 잠금에서 아직 복구를 시도하지 않았으면 참.
        HOLDING_AT_HOME은 ~/recover가 놓은 뒤 손이 비었는지 확인할 때만(#503 ③) 센다. 그 확인에는 시뮬
        정답 위치가 필요하다."""
        if cause not in AUTO_RECOVERY_CAUSES or attempts != 0:
            return False
        if cause == LOCK_HOLDING_AT_HOME:
            return getattr(self._backend, "sim_poses", None) is not None
        return True

    def _in_handover_zone(self):
        """#514 B1, 가안(교대 구역 범위가 정해질 때까지 §9.1, ED-01): 실행 잠금을 잡은 목표가 없고 팔이
        마지막으로 HOME에서 보였을 때만 거짓. 그 밖과 판단할 수 없을 때는 참."""
        seen_at_home = getattr(self._backend, "last_seen_at_home", None)
        if seen_at_home is None or not self._execution_lock.acquire(blocking=False):
            return True
        try:
            return not seen_at_home()
        finally:
            self._execution_lock.release()

    def _get_run(self, request, response):
        response.sort_job_id = self._job_id
        response.run_epoch = self._epoch
        response.active = bool(response.sort_job_id) and not self._run_paused and not self._recovery_required
        response.purge_required = self._purge_required

        # #514 B1(EA-01): 잠금 상태를 한 번에 읽음
        self._release_lock_if_clear()
        with self._lock_state:
            response.e_stop_latched = self._estop_latched
            response.recovery_required = self._recovery_required
            response.locked = self._estop_latched or self._recovery_required or self._purge_required
            response.lock_id = self._lock_id
            response.lock_cause = self._lock_cause
            response.recovery_attempts = self._recovery_attempts
        response.auto_recovery_allowed = bool(response.locked) and self._auto_recovery_allowed(
            response.lock_cause, response.recovery_attempts)

        # 팔이 어디 있는지, 부품을 쥐고 있는지
        response.in_handover_zone = self._in_handover_zone()
        response.holding_part = bool(getattr(self._backend, "holding_object", False))
        return response

    def _goal_request(self, request) -> GoalResponse:
        if self._shutdown.is_set():
            self.get_logger().warning("goal 거부: shutting down")
            return GoalResponse.REJECT
        if self._managed and (self._run_paused or self._recovery_required or not self._job_id):
            self.get_logger().warning("goal 거부: managed sort run is not active")
            return GoalResponse.REJECT
        if request.goal_kind not in ("PICK_PLACE", "PASS_THROUGH"):
            self.get_logger().warning(f"goal 거부: unsupported goal_kind={request.goal_kind!r}")
            return GoalResponse.REJECT
        if not request.goal_id:
            self.get_logger().warning("goal 거부: goal_id가 비어 있습니다")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_request(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def begin_shutdown(self, executor, wait_s=SHUTDOWN_WAIT_S, flush_s=SHUTDOWN_FLUSH_S):
        """#394 (C items 1·9①): first signal: block new goals, stop the belt, let the running goal stop
        in place (C's pause flag) and send its result, then stop the executor. No home move here: the
        restart home check does it. A goal still running after wait_s is only logged."""
        if self._shutdown.is_set():
            return
        self._shutdown.set()
        self._stop_run_requested.set()
        self._run_paused = True
        if self._feeder is not None:
            try:
                self._feeder.set_running(False)
            except Exception as exc:
                self.get_logger().error(f"Belt stop on shutdown failed: {exc}")
        self.get_logger().info("SortPart shutdown requested: finishing the running goal")

        def wait_then_stop():
            with self._active_cond:
                finished = self._active_cond.wait_for(lambda: self._active == 0, timeout=wait_s)
            if not finished:
                self.get_logger().error(f"SortPart shutdown: goal still running after {wait_s:g} s")
            time.sleep(flush_s)   # the result reaches the client only when its get_result is answered
            executor.shutdown()

        Thread(target=wait_then_stop, daemon=True).start()

    def _wait_for_estop_resume(self, goal_handle, publish):
        if (not self._estop_latched or not self._stop_run_requested.is_set()
                or self._shutdown.is_set() or goal_handle.is_cancel_requested):
            return False
        token = object()
        self._paused_goal = token
        self._execution_lock.release()
        try:
            publish("PAUSED")
            while (self._paused_goal is token and self._estop_latched
                   and not self._shutdown.is_set() and not goal_handle.is_cancel_requested):
                self._shutdown.wait(.05)
        finally:
            self._execution_lock.acquire()
            resumed = (self._paused_goal is token and not self._estop_latched
                       and not self._stop_run_requested.is_set() and not self._shutdown.is_set()
                       and not goal_handle.is_cancel_requested)
            if self._paused_goal is token:
                self._paused_goal = None
        return resumed

    def _execute(self, goal_handle):
        """Count running goals for the shutdown wait (#394), then run the C goal callback."""
        with self._active_cond:
            self._active += 1
        try:
            return self._execute_goal(goal_handle)
        finally:
            with self._active_cond:
                self._active -= 1
                self._active_cond.notify_all()

    def _execute_goal(self, goal_handle):
        request = goal_handle.request
        try:
            ros_goal_id = str(uuid.UUID(bytes=bytes(goal_handle.goal_id.uuid)))
        except (ValueError, AttributeError):
            ros_goal_id = "<invalid>"
        self.get_logger().info(f"B_GOAL_RECEIVED ros_goal_id={ros_goal_id} {_goal_summary(request)}")
        if self._event_log:
            self._event_log.record("goal_received", goal_id=request.goal_id, ros_goal_id=ros_goal_id,
                                   part_class=request.part_class, goal_kind=request.goal_kind,
                                   track_id=request.part_track_id, frame_id=request.frame_id,
                                   timestamp_base=request.timestamp_base,
                                   observed_position_mm=list(request.observed_position_mm),
                                   grasp_candidates=[{"position_mm": list(c.position_mm),
                                                      "orientation_xyzw": list(c.orientation_xyzw),
                                                      "closing_yaw_deg": c.closing_yaw_deg}
                                                     for c in request.grasp_pose_candidates],
                                   opening_width_mm=request.opening_width_mm,
                                   approach_height_mm=request.approach_height_mm,
                                   lift_height_mm=request.lift_height_mm, place_bin=request.place_bin,
                                   place_position_mm=list(request.place_position_mm),
                                   calibration_id=request.calibration_id,
                                   place_table_generation=request.place_table_generation)   # #535

        arm_note = {"detail": "", "bin_id": None}   # 화면 알림에만 쓰는 설명과 상자 이름

        def record_result(status, reason="", **fields):
            if self._arm_status:
                self._arm_status.goal_finished(request.goal_id, status, reason,
                                               arm_note["detail"] or fields.get("exception", ""), arm_note["bin_id"])
            if self._event_log:
                self._event_log.record("goal_result", goal_id=request.goal_id, part_class=request.part_class,
                                       status=status, reason=reason, **fields)

        feedback = SortPart.Feedback()
        feedback.stage = "ACCEPTED"
        goal_handle.publish_feedback(feedback)
        result = SortPart.Result()
        result.arrived_stamp_ns = 0

        if goal_handle.is_cancel_requested:
            finish_goal(goal_handle, "canceled", self.get_logger())
            result.status = "CANCELED"
            result.reason = "CANCELED_BEFORE_EXECUTION"
            record_result(result.status, result.reason)
            return result

        if request.goal_id != ros_goal_id:
            finish_goal(goal_handle, "abort", self.get_logger())
            result.status = "FAILED"
            result.reason = "GOAL_ID_MISMATCH"
            self.get_logger().error(
                f"B goal_id와 ROS goal UUID가 다릅니다: payload={request.goal_id!r} ros={ros_goal_id}"
            )
            record_result(result.status, result.reason, ros_goal_id=ros_goal_id)
            return result

        if self._backend is None:
            result.status, result.reason = "FAILED", "EXECUTION_NOT_CONFIGURED"
        elif not self._execution_lock.acquire(blocking=False):
            result.status, result.reason = "FAILED", "BUSY"
        else:
            def publish(stage):
                goal_handle.publish_feedback(SortPart.Feedback(stage=stage))
                if self._arm_status:
                    self._arm_status.stage(request.goal_id, stage)

            # 팔이 맡은 목표만 화면에 알린다. 비상 정지로 멈춘 목표가 있으면 새 목표는 곧 거절되므로 바꾸지 않음
            if self._arm_status and request.goal_kind == "PICK_PLACE" and self._paused_goal is None:
                self._arm_status.goal_started(request.goal_id, request.part_class, self._goal_target(request))

            try:
                if self._managed and (self._run_paused or self._paused_goal is not None or not self._job_id):
                    raise SortFailure("SORT_RUN_PAUSED")
                if self._recovery_required:
                    raise SortFailure("RECOVERY_REQUIRED")
                if not self._home_checked:
                    # A goal can arrive 0.1 s after start, before the start timer's check (#374 G-X3b).
                    try:
                        if not self._home_check("first goal"):
                            raise SortFailure("RECOVERY_REQUIRED")
                    except RuntimeError as exc:
                        if isinstance(exc, SortFailure):
                            raise
                        raise SortFailure("CONTROLLERS_UNAVAILABLE") from exc
                if self._managed:
                    if not self._job_id or request.sort_job_id != self._job_id or request.run_epoch != self._epoch:
                        raise SortFailure("SORT_RUN_MISMATCH")
                    if request.timestamp_base != "SIM_TIME" or not 0 < request.capture_stamp_ns < request.valid_until_ns:
                        raise SortFailure("INVALID_GOAL_TIME")
                if self._place_table is not None and self._place_table.is_stale(self._table_now_ns()):
                    # #538(§5.6): 물류 연동을 켰는데 표를 3 s 넘게 못 받음(또는 아직 못 받음)
                    raise SortFailure("PLACE_TABLE_TIMEOUT")
                if self._class_on_hold(request.part_class):
                    # #514 B3: 분류 계획이 이 종류를 HOLD하고 있음(예: 그 파레트를 바꾸는 중)
                    raise SortFailure("PART_CLASS_ON_HOLD")
                if not self._place_table_current(request):
                    # #535(§5.4 D7): 받을 때 그 종류의 놓을 상자 표 세대가 다름(엄격 설정이면 0도)
                    raise SortFailure("PLACE_TABLE_STALE")
                # #578: 교대 구역 잠금(켰을 때만). 못 받으면 ZONE_LOCK_NOT_GRANTED 등으로 이 목표를 받지 않음
                self._zone_lock_check(request)
                if request.place_table_generation == 0:
                    # #535 r1: 세대를 모르는 목표는 확인 없이 실행하되 경고와 기록을 남김
                    self.get_logger().warning(f"SortPart goal={request.goal_id} part={request.part_class} "
                                              "place_table_generation=0: table generation not checked")
                    if self._event_log:
                        self._event_log.record("place_table_generation_unknown", goal_id=request.goal_id,
                                               part_class=request.part_class)
                with self._seen_lock:
                    if request.goal_id in self._seen:
                        raise SortFailure("DUPLICATE_GOAL")
                    self._seen.add(request.goal_id)
                # #739: 놓기 직전 새 상자로 바꾸면 그 뒤 확인은 새 세대와 비교
                place_state = {"generation": int(request.place_table_generation)}
                resume = {}
                if isinstance(self._backend, GazeboSortExecutor):
                    resume["wait_for_resume"] = lambda: self._wait_for_estop_resume(goal_handle, publish)

                    if self._arm_status:
                        resume["on_target"] = lambda x, y, cx, cy: self._arm_status.target(
                            request.goal_id, x * 1000.0, y * 1000.0,
                            grasp_theta_deg(math.degrees(math.atan2(cy, cx))), "GRIPPER")
                result.arrived_stamp_ns = self._backend.execute(
                    request, publish, lambda: goal_handle.is_cancel_requested or self._stop_run_requested.is_set(),
                    # #394: only a cancel from A/B ends at home here; stop_run homes in C's _stop_run, e-stop stays
                    lambda: (goal_handle.is_cancel_requested and not self._stop_run_requested.is_set()
                             and not self._estop_latched),
                    place_table_current=lambda: self._place_table_current(request, place_state["generation"]),
                    place_retarget=lambda: self._place_retarget(request, place_state),
                    place_wait=lambda: self._place_wait(request, place_state), **resume)
                result.status = "SUCCEEDED"
                self._counted_bin_id = None
                if request.goal_kind == "PICK_PLACE" and request.part_class in BIN_COUNTED_CLASSES:
                    # #515: 상자 도착을 확인함(execute가 그 시각을 돌려줌). 결과를 보내기 전에 센다.
                    # #534: 실행기가 판정한 상자 이름(파레트 판 P1-A 등, 고정 상자 판 sort_bin_bolt_a 등)
                    self.count_bin_arrival(request.part_class, result.arrived_stamp_ns, f"goal:{request.goal_id}",
                                           bin_id=getattr(self._backend, "placed_bin_id", None))
                    arm_note["bin_id"] = self._counted_bin_id or getattr(self._backend, "placed_bin_id", None)
                sent = finish_goal(goal_handle, "succeed", self.get_logger())
                record_result(result.status, arrived_stamp_ns=result.arrived_stamp_ns, result_sent=sent)
                self.get_logger().info(f"B_GOAL_ARRIVED goal_id={request.goal_id} stamp={result.arrived_stamp_ns}")
                return result
            except SortCanceled:
                result.status, result.reason = "CANCELED", "ROBOT_STOP_CONFIRMED"
                self._latch_if_holding("cancel")
                if self._shutdown.is_set() and not goal_handle.is_cancel_requested:
                    result.reason = "SHUTDOWN"
                sent = finish_goal(goal_handle, "canceled" if goal_handle.is_cancel_requested else "abort",
                                   self.get_logger())
                self.get_logger().warning(f"SortPart goal={request.goal_id} status={result.status} reason={result.reason}")
                record_result(result.status, result.reason, result_sent=sent)   # #394: this path had no record
                return result
            except SortFailure as exc:
                result.reason = str(exc)
                result.status = "EXPIRED" if result.reason == "GOAL_EXPIRED" else "FAILED"
                arm_note["detail"] = getattr(exc, "detail", "")
                if result.reason != "STOP_UNCONFIRMED":
                    self._latch_after_failure(result.reason)
                if result.reason == "STOP_UNCONFIRMED":
                    self._recovery_required = True
                    self._note_lock(LOCK_STOP_UNCONFIRMED)
                    self._run_paused = True
                    self._stop_run_requested.set()
                    if self._feeder is not None:
                        try:
                            self._feeder.set_running(False)
                        except Exception as belt_exc:
                            self.get_logger().error(f"Belt stop after unconfirmed robot stop failed: {belt_exc}")
                    if goal_handle.is_cancel_requested:
                        sent = finish_goal(goal_handle, "abort", self.get_logger())
                        self.get_logger().warning(f"SortPart goal={request.goal_id} status={result.status} reason={result.reason}")
                        record_result(result.status, result.reason, result_sent=sent)   # #394: had no record
                        return result
            except Exception as exc:
                self.get_logger().error(f"SortPart execution error: {type(exc).__name__}: {exc}")
                result.status, result.reason = "FAILED", "EXECUTION_ERROR"
                record_result(result.status, result.reason, exception=f"{type(exc).__name__}: {exc}")
            finally:
                # #514 B3: 이 목표가 도는 동안 온 계획을 목표가 끝난 지금 적용함
                self._apply_pending_plan()
                self._execution_lock.release()
        sent = finish_goal(goal_handle, "abort", self.get_logger())
        self.get_logger().warning(f"SortPart goal={request.goal_id} status={result.status} reason={result.reason}")
        record_result(result.status, result.reason, result_sent=sent)
        return result


def main(args=None) -> int:
    parser = argparse.ArgumentParser(description="Receive B SortPart goals")
    parser.add_argument("--action", default=ACTION_NAME)
    parser.add_argument("--gazebo-project-root", type=Path,
                        help="Enable sort_cell simulation execution using this EyetoArm checkout")
    parser.add_argument("--run-state", type=Path,
                        help="Enable managed sort runs and persist the execution epoch in this SQLite file")
    parser.add_argument("--feed-parts", action="store_true", help="Drive the Gazebo belt and supply parts during a managed run")
    parser.add_argument("--moving-belt", action="store_true",
                        help="Enable moving target prediction in managed runs")
    parser.add_argument("--pose-source", choices=POSE_SOURCES, default="sim",
                        help="Target position source: sim (Gazebo poses) or track (A track stream)")
    parser.add_argument("--track-topic", default=TRACK_TOPIC,
                        help="A TrackStateArray topic for --pose-source track")
    parser.add_argument("--sim-truth-log", type=Path,
                        help="With --pose-source track, append track minus simulation pose lines (evaluation only)")
    parser.add_argument("--m3-grasp-offset-mm", type=float, default=None,
                        help="BOLT_A (M3) grasp height offset in mm (default -2, executor constant; #380 comparison)")
    parser.add_argument("--execution-log", type=Path,
                        help="JSONL runtime log (default: <gazebo-project-root>/logs/sort_runs.jsonl)")
    parser.add_argument("--bin-count-file", type=Path,
                        help="Managed runs: saved per-bin counts and BinCount seq "
                             "(default: bin_counts.json next to the runtime log)")
    parser.add_argument("--logistics", action="store_true",
                        help="Logistics run (#538): use the central agent place table (bin_id, generation, active); "
                             "refuse new goals while the table is stale (3 s). Requires --run-state")
    parser.add_argument("--require-place-table-generation", action="store_true",
                        help="Fail goals whose place_table_generation is 0 (unknown) with PLACE_TABLE_STALE "
                             "(#535; turn on once the map/coordinate side fills the generation)")
    parser.add_argument("--zone-lock-enabled", action="store_true",
                        help="#578: hold the handover zone lock (E /central_agent/zone_lock) of the place table slot "
                             "before each goal. Ignored with a warning unless --logistics")
    parser.add_argument("--zone-lock-layout", default=ZONE_LOCK_LAYOUT,
                        help="D layout YAML with slots[].zone_id for --zone-lock-enabled and slots[].bins[].ref_center_m "
                             "for the place retarget of --logistics (#739). Relative paths are under "
                             f"--gazebo-project-root (default {ZONE_LOCK_LAYOUT})")
    parser.add_argument("--zone-switch-home-s", type=float, default=ZONE_SWITCH_HOME_S,
                        help="#753c: SIM 초 추정, 팔이 HOME이 아닐 때 구역 넘김(HOME·반납·잡기)에 드는 시간. 남은 유효 "
                             f"시간이 이보다 짧으면 넘김 전에 GOAL_EXPIRED로 거절(기본 {ZONE_SWITCH_HOME_S})")
    parser.add_argument("--place-retarget-wait-s", type=float, default=PLACE_RETARGET_WAIT_S,
                        help="#787·#794: SIM 초, 쥔 부품의 놓을 곳이 사라졌거나(그 종류 active=false·표 오래됨·표에 없음) "
                             "새 구역을 이동 로봇이 쥐고 있을 때 "
                             f"HOME에서 새 놓을 곳을 기다리는 시간. 0이면 바로 실패(기본 {PLACE_RETARGET_WAIT_S:g})")
    parser.add_argument("--moving-settle-max-s", type=float, default=MOVING_SETTLE_MAX_S,
                        help="#753c: 움직이는 부품을 따라 잡는 단계의 궤적마다 관절 정착을 기다리는 SIM 초 상한. 넘으면 "
                             f"경고를 남기고 다음 단계로 감(기본 {MOVING_SETTLE_MAX_S}, 다른 동작은 벽시계 30 s 그대로)")
    parser.add_argument("--single-clock", action="store_true",
                        help="#752b: subscribe /clock once in this process (SIM clock node with a public rclpy "
                             "TimeSource; the arm node clock is attached to it). Needs --logistics and "
                             "--gazebo-project-root; default off = the SIM clock node and the arm node each subscribe")
    parser.add_argument("--bin-count-depth", type=int, default=BIN_COUNT_DEPTH,
                        help=f"BinCount QoS depth (not decided; default {BIN_COUNT_DEPTH} = number of bins)")
    parser.add_argument("--bin-layout", default="",
                        help="C 상자 자리 표 YAML(#534, 예: config/robot/bin_layout_pallets.yaml). 상대 경로는 "
                             "--gazebo-project-root 기준. 비우면 실행기 안의 고정 상자 표(1~3주차)")
    parsed, ros_args = parser.parse_known_args(args)
    if parsed.feed_parts and (not parsed.moving_belt or parsed.pose_source != 'track'):
        parser.error('--feed-parts requires --moving-belt --pose-source track')
    if parsed.single_clock and not (parsed.logistics and parsed.gazebo_project_root):
        parser.error("--single-clock requires --logistics and --gazebo-project-root")
    if parsed.run_state and not parsed.gazebo_project_root:
        parser.error("--run-state requires --gazebo-project-root")
    if parsed.moving_belt and not parsed.run_state:
        parser.error("--moving-belt requires --run-state")
    if parsed.pose_source == "track" and not parsed.gazebo_project_root:
        parser.error("--pose-source track requires --gazebo-project-root")
    if parsed.sim_truth_log and parsed.pose_source != "track":
        parser.error("--sim-truth-log requires --pose-source track")
    if parsed.logistics and not parsed.run_state:
        parser.error("--logistics requires --run-state")
    if parsed.bin_count_file and not parsed.run_state:
        parser.error("--bin-count-file requires --run-state")
    if parsed.bin_count_depth < 1:
        parser.error("--bin-count-depth must be at least 1")
    for option, value in (("--zone-switch-home-s", parsed.zone_switch_home_s),
                          ("--place-retarget-wait-s", parsed.place_retarget_wait_s),
                          ("--moving-settle-max-s", parsed.moving_settle_max_s)):
        if not math.isfinite(value) or value < 0:
            parser.error(f"{option} must be finite and >= 0")
    bin_layout = None
    if parsed.bin_layout:
        if not parsed.gazebo_project_root:
            parser.error("--bin-layout requires --gazebo-project-root")
        layout_path = Path(parsed.bin_layout)
        if not layout_path.is_absolute():
            layout_path = parsed.gazebo_project_root / layout_path
        try:
            bin_layout = load_layout(layout_path)
        except (OSError, BinLayoutError) as exc:
            parser.error(f"--bin-layout {layout_path}: {type(exc).__name__}: {exc}")
    slot_bins = None
    if parsed.logistics and parsed.gazebo_project_root:
        # #739: 놓기 직전 표가 바뀌면 새 표의 같은 종류 상자로 옮겨 놓는다. 상자 기준값은 구역 표와 같은 D 파일
        slot_layout = Path(parsed.zone_lock_layout)
        if not slot_layout.is_absolute():
            slot_layout = parsed.gazebo_project_root / slot_layout
        try:
            slot_bins = load_slot_bins(slot_layout)
        except SlotBinError as exc:
            parser.error(f"--zone-lock-layout (slot bins): {exc}")
    zone_of_slot = None
    if parsed.zone_lock_enabled and parsed.logistics:
        zone_layout = Path(parsed.zone_lock_layout)
        if not zone_layout.is_absolute():
            zone_layout = parsed.gazebo_project_root / zone_layout
        try:
            zone_of_slot = load_zone_table(zone_layout)
        except ZoneTableError as exc:
            parser.error(f"--zone-lock-layout: {exc}")
    # #394: own SIGINT/SIGTERM handling; rclpy's default handler closes the context first, so a running
    # goal could not send its result (C items 1·9①).
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    arm_node = None
    sim_clock = None
    node = None
    # A blocking STOP can wait for the action execution callback while GET_RUN
    # must remain serviceable. Reserve executor capacity for both plus ROS work.
    executor = MultiThreadedExecutor(num_threads=4)
    try:
        backend = None
        log_path = parsed.execution_log or ((parsed.gazebo_project_root / "logs" / "sort_runs.jsonl")
                                            if parsed.gazebo_project_root else
                                            (Path.cwd() / "logs" / "sort_runs.jsonl"))
        event_log = SortEventLog(log_path)
        if parsed.gazebo_project_root is not None:
            # #752b --single-clock: 팔 노드는 /clock을 따로 구독하지 않고 아래 SIM 시계에 시계를 붙인다
            arm_node = Node("c_sort_gazebo_arm", parameter_overrides=[
                Parameter("use_sim_time", value=not parsed.single_clock),
            ])
            backend = GazeboSortExecutor(arm_node, parsed.gazebo_project_root.resolve(),
                                         moving=parsed.moving_belt, pose_source=parsed.pose_source,
                                         track_topic=parsed.track_topic, sim_truth_log=parsed.sim_truth_log,
                                         grasp_height_offset_m=(None if parsed.m3_grasp_offset_mm is None else
                                                                {"BOLT_A": parsed.m3_grasp_offset_mm / 1000.}),
                                         bin_layout=bin_layout, moving_settle_max_s=parsed.moving_settle_max_s)
            backend.event_log = event_log
            if parsed.logistics:
                # #749: 표 오래됨·구역 임대 갱신은 목표 사이에도 도는 SIM 시계로 잰다(팔 노드 시계는 목표 중에만 돎)
                if parsed.single_clock:
                    # #752b: /clock 구독 하나(SIM 시계 노드)로 팔 노드 시계까지 맞춘다
                    sim_clock = SimClock(share_clock=True)
                    sim_clock.attach_clock(arm_node.get_clock())
                else:
                    sim_clock = SimClock()
        feeder = None
        if parsed.feed_parts:
            from .gazebo_part_feeder import GazeboPartFeeder
            # 실행기와 같은 상자 자리 표로 정리 영역을 만든다(#551, 없으면 고정 판).
            feeder = GazeboPartFeeder(parsed.gazebo_project_root, bin_layout=bin_layout)
        bin_counter = None
        if parsed.run_state:
            bin_counter = BinCounter(parsed.bin_count_file or (event_log.path.parent / "bin_counts.json"))
        node = SortGoalReceiver(parsed.action, backend, parsed.run_state, feeder, event_log,
                                bin_counter, parsed.bin_count_depth,
                                require_place_table_generation=parsed.require_place_table_generation,
                                logistics=parsed.logistics, zone_lock_enabled=parsed.zone_lock_enabled,
                                zone_of_slot=zone_of_slot, slot_bins=slot_bins,
                                table_clock=sim_clock.now_ns if sim_clock is not None else None,
                                zone_switch_home_s=parsed.zone_switch_home_s,
                                place_retarget_wait_s=parsed.place_retarget_wait_s)
        node.get_logger().info(f"SortPart runtime log: {event_log.path}")
        executor.add_node(node)

        def on_signal(_signum, _frame):
            if node._shutdown.is_set():          # second signal: stop now
                Thread(target=executor.shutdown, daemon=True).start()
                return
            node.begin_shutdown(executor)

        signal.signal(signal.SIGINT, on_signal)
        signal.signal(signal.SIGTERM, on_signal)
        executor.spin()
    except ActionServerConflict as exc:
        print(f"sort_goal_receiver: {exc}", file=sys.stderr)
        return 2
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None and node._feeder is not None:
            node._stop_run_requested.set()
            node._feeder.set_running(False)
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        if arm_node is not None:
            arm_node.destroy_node()
        if sim_clock is not None:
            sim_clock.close()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
