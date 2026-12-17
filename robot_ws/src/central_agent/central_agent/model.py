"""세계 상태 자료 구조 (E 상세설계 §4). ROS 의존 없음.

- E가 주인인 것: 파레트 등록부(Pallet·Bin), 자리 점유·예약(Slot), 놓을 상자 표(PlaceEntry),
  교대 구역 잠금(ZoneLock), 운전 상태(AgentState).
- 남의 것을 비춘 사본(읽기 전용): 분류 팔(ArmView, C get_run), 이동 로봇(AmrView, VDA state).
  사본에는 마지막 수신 시각(SIM_TIME ns)을 두고 오래되면 판단에 쓰지 않는다.

상태·종류 값은 메시지(eyetoarm_interfaces)와 같은 문자열을 쓴다.
"""

from __future__ import annotations

from dataclasses import dataclass, field

# ---- 값 이름 (메시지 문자열과 같음) ----

PART_CLASSES = ('BOLT_A', 'BOLT_B', 'NUT')


class PalletState:
    EMPTY_READY = 'EMPTY_READY'
    STAGED = 'STAGED'
    ACTIVE = 'ACTIVE'
    FULL_WAITING = 'FULL_WAITING'
    IN_TRANSIT = 'IN_TRANSIT'
    AT_DRAIN = 'AT_DRAIN'
    EMPTIED = 'EMPTIED'
    ALL = (EMPTY_READY, STAGED, ACTIVE, FULL_WAITING, IN_TRANSIT, AT_DRAIN, EMPTIED)


class Fill:
    NORMAL = 'NORMAL'
    NEAR_FULL = 'NEAR_FULL'
    FULL = 'FULL'
    ORDER = {NORMAL: 0, NEAR_FULL: 1, FULL: 2}


class SlotKind:
    CELL = 'CELL'
    STAGE = 'STAGE'
    STORE = 'STORE'
    DRAIN = 'DRAIN'
    CHARGER = 'CHARGER'
    PARK = 'PARK'


class AgentMode:
    OFF = 'OFF'
    RUNNING = 'RUNNING'
    PAUSED = 'PAUSED'
    STOPPING = 'STOPPING'


class Holder:
    NONE = 'NONE'
    ARM = 'ARM'
    AMR = 'AMR'


class TaskKind:
    MOVE_PALLET = 'MOVE_PALLET'
    CHARGE = 'CHARGE'
    GO_TO = 'GO_TO'


class TaskState:
    PENDING = 'PENDING'
    ASSIGNED = 'ASSIGNED'
    WAIT_LOCK = 'WAIT_LOCK'
    DISPATCHED = 'DISPATCHED'
    RUNNING = 'RUNNING'
    SUCCEEDED = 'SUCCEEDED'
    FAILED = 'FAILED'
    BLOCKED = 'BLOCKED'
    CANCELED = 'CANCELED'
    ON_ROBOT = (ASSIGNED, WAIT_LOCK, DISPATCHED, RUNNING)   # 로봇이 맡고 있음(BUSY)
    OPEN = ON_ROBOT + (PENDING, FAILED, BLOCKED)              # 아직 끝나지 않음
    DONE = (SUCCEEDED, CANCELED)


class Priority:
    """§6.2. 작을수록 먼저."""
    RECOVERY = 0        # P0 복구 작업
    SWAP = 1            # P1 꽉 찬 파레트 빼기·빈 파레트 넣기
    URGENT_CHARGE = 2   # P2 긴급 충전
    STAGE_EMPTY = 3     # P3 빈 파레트 미리 가져다 두기
    CHARGE = 4          # P4 충전
    RETURN_EMPTY = 5    # P5 비운 파레트 되돌리기
    PARK = 6            # P6 대기 자리로


class SortPlan:
    """C ~/set_sort_plan의 부품 종류별 처리 (EA-02 회신)."""
    PLACE = 'PLACE'
    HOLD = 'HOLD'


# ---- E가 주인인 것 ----

@dataclass
class Threshold:
    """상자 교체 기준 (§4.4). max_count = 꽉 참(대시보드), near_full_count = 담당자 D 또는 임시값."""
    part_class: str
    max_count: int
    near_full_count: int
    near_full_from_d: bool = False
    upper_limit: int | None = None
    d_near_full: int | None = None   # 담당자 D가 준 원래 값(E-04). near_full_count는 여기서 계산


@dataclass
class Bin:
    bin_id: str                     # <pallet_id>/<gazebo bin model>
    part_class: str
    color: str
    count: int = 0                  # C BinCount의 누적값(덮어씀)
    count_seq: int = 0              # 이 상자에 마지막으로 반영한 seq
    place_table_generation: int = 0  # 이 상자가 ACTIVE가 될 때의 그 종류 세대


@dataclass
class Pallet:
    """파레트 하나에 상자 여럿 (12/2 팀 회의: 볼트 A·B 둘, A 상세설계 §12.3 ⓒ).

    상태는 파레트 하나에 하나: 쓰는 파레트(ACTIVE)면 상자 모두가 놓을 상자 표에 오르고,
    상자 하나라도 꽉 차면 파레트째 바꾼다(덜 찬 상자도 함께 나감, ⓑ).
    너트 상자는 옮기지 않는 자리(transport: false)에 놓인 상자 하나짜리 파레트로 다룬다(N3).
    """
    pallet_id: str
    state: str
    bins: dict[str, Bin]            # part_class -> Bin (설정 순서)
    slot_id: str | None = None      # 자리 위. 로봇 위면 None
    on_robot: str | None = None     # 로봇 serial. 자리 위면 None
    load_id: str = ''               # VDA loadId = Gazebo 파레트 모델 이름. 비면 pallet_id
    home_cell: str = ''             # 처음 놓인 셀(EA-14: 셀마다 파레트 방향이 달라 이 셀로만 되돌림). '' = 아무 셀

    @property
    def part_classes(self) -> tuple[str, ...]:
        return tuple(self.bins)

    @property
    def empty(self) -> bool:
        return all(b.count == 0 for b in self.bins.values())


@dataclass
class Slot:
    slot_id: str
    kind: str
    vda_node_id: str
    zone_id: str = ''               # 교대 구역(D layout). '' = 구역 밖
    transport: bool = True          # False: 이동 로봇이 들어가지 않음(너트 셀, N3)
    part_class: str | None = None   # 옮기지 않는 자리에 놓인 상자의 종류. 나머지 None
    x: float = 0.0                  # 지도 좌표 m (배터리 어림, D layout pose)
    y: float = 0.0
    passes_through: tuple[str, ...] = ()   # 들고 나올 때 지나는 자리(비어 있어야 함)
    occupied_by: str | None = None  # pallet_id
    reserved_by: str | None = None  # task_id

    @property
    def in_handover_zone(self) -> bool:
        return bool(self.zone_id)


@dataclass
class PlaceEntry:
    """놓을 상자 표의 한 줄. 세대는 부품 종류별 (§4.7)."""
    part_class: str
    generation: int = 0
    active: bool = False
    bin_id: str = ''
    pallet_id: str = ''
    slot_id: str = ''
    color: str = ''


@dataclass
class ZoneLock:
    """교대 구역 잠금 (§4.6). 허가·반납 규칙은 12/4 이후 lock 모듈에서."""
    zone_id: str
    holder: str = Holder.NONE
    holder_serial: str = ''
    lease_id: str = ''
    granted_ns: int = 0
    lease_until_ns: int = 0
    priority: str = Holder.ARM
    handover_requested: bool = False
    handover_to: str = ''
    waiting: list[str] = field(default_factory=list)
    released_lease_id: str = ''     # E가 만료·일 끝으로 푼 마지막 임대(E-24: 그 번호로 온 갱신은 거절)


@dataclass
class AgentState:
    """운전 상태 (§4.1)."""
    mode: str = AgentMode.OFF
    auto_recovery: bool = False
    # 실행 전체 상한에 쓴 자동 복구 수(E-28): 실패한 것 + 결과를 기다리는 것. 성공하면 되돌린다.
    auto_recovery_used: int = 0
    run_id: str = ''


@dataclass
class Task:
    """작업 하나 = VDA order 하나 (§5.1). 상태 전이는 tasks 모듈에서만 바꾼다."""
    task_id: str
    kind: str
    priority: int
    created_ns: int
    pallet_id: str = ''
    from_slot: str = ''
    to_slot: str = ''
    target_state: str = ''          # MOVE_PALLET 내린 뒤 파레트 상태(계획이 정함)
    zone_id: str = ''               # 교대 구역 자리를 지나면 그 구역, 아니면 ''
    plan_id: str = ''               # 같은 교체 계획이면 같은 값(예: SWAP/BOLT_A/2)
    robot: str = ''                 # 맡은 로봇 serial
    state: str = TaskState.PENDING
    order_id: str = ''              # VDA orderId = task_id#attempt (재시도마다 새로)
    attempts: int = 0
    attached: bool = False          # 파레트를 붙였는지(VDA loads)
    dropped: bool = False           # 내렸는지(도착 node에서 drop 시작 뒤 loads에서 빠짐). 위치만 자리로, 상태는 끝날 때
    # 든 채 도착 자리(출하장)에서 기다림(BA-24 안 2): order에 도착 자리 drop을 넣지 않고, 성공해도 파레트는 로봇 위에 둔다
    keep_load: bool = False
    # 배터리 부족으로 이 작업을 거절한 로봇(E-29 8번). 그 로봇은 충전 회복 기준까지 이 작업을 다시 맡지 않는다
    battery_refused: str = ''
    fail_reason: str = ''
    # 자동 재시도 결과를 기다리는 중(E-28): 이 재시도로 실행 전체 상한 1을 잡아 둠. 성공하면 되돌린다.
    auto_retry_held: bool = False
    dispatched_ns: int = 0
    finished_ns: int = 0

    @property
    def needs_zone_lock(self) -> bool:
        return bool(self.zone_id)


# ---- 읽기 전용 사본 ----

def _stale(last_seen_ns: int | None, now_ns: int, limit_ns: int) -> bool:
    return last_seen_ns is None or now_ns - last_seen_ns > limit_ns


@dataclass
class ArmView:
    """분류 팔 사본: C get_run 응답 (§4.2, EA-01 회신 필드)."""
    active: bool = False
    sort_job_id: str = ''
    run_epoch: int = 0
    purge_required: bool = False
    e_stop_latched: bool = False
    recovery_required: bool = False
    locked: bool = False
    lock_id: int = 0
    lock_cause: str = ''
    auto_recovery_allowed: bool = False
    recovery_attempts: int = 0
    in_handover_zone: bool = False
    holding_part: bool = False
    last_seen_ns: int | None = None

    def is_stale(self, now_ns: int, limit_ns: int) -> bool:
        return _stale(self.last_seen_ns, now_ns, limit_ns)


@dataclass
class AmrView:
    """이동 로봇 사본: VDA 5050 state·connection (§4.3)."""
    serial: str
    connection: str = 'OFFLINE'        # ONLINE | OFFLINE | CONNECTIONBROKEN
    order_id: str = ''
    order_update_id: int = 0
    last_node_id: str = ''
    driving: bool = False
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0
    map_id: str = ''
    localized: bool = False
    soc: float = 0.0                   # 배터리 %
    charging: bool = False
    action_states: dict[str, str] = field(default_factory=dict)  # actionId -> actionStatus
    # instantActionStates: E가 보낸 instantActions(cancelOrder)의 진행. EA-08
    instant_states: dict[str, str] = field(default_factory=dict)  # actionId -> actionStatus
    errors: list[tuple[str, str]] = field(default_factory=list)  # (errorType, errorLevel)
    # 거부(WARNING) 오류가 참조하는 orderId. 거부해도 state.orderId는 예전 order 그대로라 이것으로 안다.
    rejected_orders: dict[str, str] = field(default_factory=dict)  # orderId -> errorType
    estop: bool = False
    loads: list[str] = field(default_factory=list)               # loadId = pallet_id
    last_seen_ns: int | None = None

    def is_stale(self, now_ns: int, limit_ns: int) -> bool:
        return _stale(self.last_seen_ns, now_ns, limit_ns)


# ---- 입력 ----

@dataclass(frozen=True)
class CountUpdate:
    """C BinCount 한 건 (EA-03 회신 필드)."""
    bin_id: str
    part_class: str
    count: int
    seq: int
    place_table_generation: int
    stamp_ns: int = 0
    sort_job_id: str = ''
    run_epoch: int = 0


# ---- 세계 상태 ----

@dataclass
class World:
    agent: AgentState
    pallets: dict[str, Pallet]
    slots: dict[str, Slot]
    place_table: dict[str, PlaceEntry]   # part_class -> entry
    thresholds: dict[str, Threshold]     # part_class -> threshold
    zone_locks: dict[str, ZoneLock]
    arm: ArmView = field(default_factory=ArmView)
    amrs: dict[str, AmrView] = field(default_factory=dict)
    near_full_margin: int = 3
    tasks: dict[str, Task] = field(default_factory=dict)
    task_seq: int = 0
    sort_plan: dict[str, str] = field(
        default_factory=lambda: {pc: SortPlan.PLACE for pc in PART_CLASSES})
    amr_low: dict[str, bool] = field(default_factory=dict)   # 배터리 낮음 히스테리시스 상태
    lease_seq: int = 0
    # 개수 seq는 C 실행 관리자 하나가 이어서 센다. C가 다시 시작해도 count·seq를 복원해
    # 이어서 내므로(A 결정 2026-12-01, E-08) 실행이 바뀌어도 seq를 되돌리지 않는다.
    # run_epoch는 C가 실행마다 1씩 늘리는 값: 받은 것 중 가장 큰 값보다 작으면 옛 실행(E-01).
    count_run_epoch: int = 0
    last_count_seq: int = 0
    # 분류 팔 자동 복구(§8.1): 해 본 잠금 "run_epoch/lock_id", 응답을 기다리는 잠금
    arm_recovery_tried: set[str] = field(default_factory=set)
    arm_recovery_pending: str = ''
    arm_recovery_accepted: bool = False   # 받아들임 응답 뒤 새 get_run을 받으면 pending을 푼다
    # 응답을 기다리는 자동 복구가 이번 실행의 상한 1을 잡아 둠(E-28). 성공·LOCK_CHANGED면 되돌린다.
    arm_recovery_held: bool = False
    # BA-24 안 2: 출하장에서 든 채 비우기를 기다리는 파레트 → 기다리기 시작한 시각(ns, keep_load 작업이 끝난 때)
    drain_wait_since: dict[str, int] = field(default_factory=dict)
    # E-26 1번: 대기 자리 GO_TO를 멈추라고(cancelOrder) 이미 정한 작업 번호. 같은 작업에 거듭 내지 않는다.
    # 저장하지 않는다(다시 켜면 비어 있음, 보낸 취소의 진행도 저장하지 않으므로 같음)
    park_preempted: set[str] = field(default_factory=set)

    def pallet_by_bin(self, bin_id: str) -> Pallet | None:
        for p in self.pallets.values():
            if any(b.bin_id == bin_id for b in p.bins.values()):
                return p
        return None

    def open_tasks(self) -> list[Task]:
        return [t for t in self.tasks.values() if t.state in TaskState.OPEN]

    def active_pallet(self, part_class: str) -> Pallet | None:
        for p in self.pallets.values():
            if part_class in p.bins and p.state == PalletState.ACTIVE:
                return p
        return None
