"""#578: 분류 팔(C 실행 관리자)의 교대 구역 잠금(A 로봇 실행 상세설계 §5.5·§5.6·§9.6 D9, E 협업 요청 EA-07 ①).

E 정의(`eyetoarm_interfaces/srv/ZoneLock.srv`·`msg/ZoneLockState.msg`, DRAFT)와 E `central_agent/zonelock.py`를 따른다.
- 팔은 목표를 받기 전에, 그 부품 종류의 놓을 상자 표 항목 `slot_id`가 속한 구역을 쥐고 있어야 한다. 쥐고 있지
  않으면 `ACQUIRE`(requester `ARM`, serial 빈 값). `QUEUED`·`HELD_BY_OTHER`는 간격을 두고 다시 묻고, 상한을 넘거나
  다시 물을 수 없는 사유면 그 목표를 받지 않는다.
- 쥔 동안은 매 건 요청하지 않고 임대가 끝나기 전에 같은 lease_id로 `ACQUIRE`해 갱신한다(SIM_TIME, D9).
- `zone_lock_state`에서 쥔 구역에 `handover_requested`가 오면, 진행 중인 한 건을 마친 뒤 HOME(구역 밖)을 확인하고
  `RELEASE`한다. 다시 받을 때까지 그 구역 목표는 받지 않는다(다음 목표의 `ACQUIRE`가 `QUEUED`로 거절됨).
- 표의 `slot_id`가 바뀌어(파레트 교체) 다음 목표의 구역이 다르면, 옛 구역을 HOME 확인 뒤 반납하고 새 구역을
  잡는다. 두 구역을 동시에 쥐지 않는다(EA-07 「옛 구역은 한 건을 마친 뒤 반납」).
- 갱신 실패·`LEASE_MISMATCH`·`AGENT_OFF`·서비스 없음이면 새 목표를 받지 않는다. 진행 중인 한 건은 부르는 쪽이 끝까지
  한다(든 채 멈추지 않음, §5.5).
- #749: 갱신 응답이 허가여도 응답 lease_id가 쥔 lease_id와 다르면, E가 옛 임대를 만료로 푼 뒤 새 임대를 준 것이다
  (E `zonelock.acquire`는 빈 구역이면 요청 lease_id를 보지 않고 새로 준다). 그래서 임대를 잃은 것으로 본다(`LEASE_REISSUED`).
  응답 lease_id가 빈 값이면 번호를 알려 주지 않는 옛 서버로 보고, 예전처럼 같은 임대의 연장으로 받는다(임대마다 한 번 경고).
- #749: 시계(`now_ns`)가 0 이하면 SIM 시계를 아직 모르는 것이다. 이때 쥔 임대는 끝났을 수 있다고 보고 갱신한다
  (갱신 스레드는 주기마다, 목표 받기 전에는 바로).

이동 로봇 연결부의 `eyetoarm_amr/zone_lock_client.py`와 같은 규칙(다시 묻기·갱신 여유)이지만, 팔은 node 단위가 아니라
구역 하나를 계속 쥐고 넘김 요청을 받는 점이 달라 따로 둔다(robot_server_package가 eyetoarm_amr에 의존하지 않게).
순수 로직(`ArmZoneLock`)은 ROS에 의존하지 않는다. ROS 서비스 호출은 `RosArmZoneLockCall`이 맡는다.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import threading
import time
from typing import Callable

ACQUIRE = "ACQUIRE"
RELEASE = "RELEASE"
REQUESTER_ARM = "ARM"
HOLDER_ARM = "ARM"
WAIT_REASONS = ("QUEUED", "HELD_BY_OTHER")              # 다시 물으면 되는 사유
ZONE_LOCK_SERVICE = "/central_agent/zone_lock"          # E agent.yaml zone_lock_service
ZONE_LOCK_STATE_TOPIC = "/central_agent/zone_lock_state"  # E agent.yaml zone_lock_state_topic

# 목표 거부 사유(SortPart.Result.reason, 기존 거부 사유 양식: 대문자·밑줄)
REFUSE_NOT_GRANTED = "ZONE_LOCK_NOT_GRANTED"            # 잠금을 받지 못함(기다림 상한, AGENT_OFF, 서비스 없음 등)
REFUSE_UNKNOWN_SLOT = "ZONE_LOCK_UNKNOWN_SLOT"          # 표 항목에 slot_id가 없거나 구역 표에 없는 자리

# #749: 갱신 응답이 허가인데 다른 lease_id(옛 임대가 풀린 뒤 새로 발급됨). 사건 기록의 사유이고, 화면 알림(§14.11
# zone.reason)은 기존 코드 RENEW_FAILED에 이 사유를 설명으로 붙인다.
LEASE_REISSUED = "LEASE_REISSUED"


@dataclass(frozen=True)
class LockReply:
    """ZoneLock 응답에서 쓰는 값(필드 이름은 srv 그대로)."""

    granted: bool
    lease_id: str = ""
    lease_until_ns: int = 0
    holder: str = ""
    reason: str = ""
    detail: str = ""                   # 부르지 못했을 때의 설명(srv에는 없음)


class ZoneLockCallError(Exception):
    """서비스를 부르지 못함. `reason`은 SERVICE_UNAVAILABLE 또는 TIMEOUT."""

    def __init__(self, reason: str, detail: str = ""):
        """사유 코드와 설명."""
        super().__init__(f"{reason}: {detail}" if detail else reason)
        self.reason = reason


class ZoneTableError(ValueError):
    """구역 표(D layout.yaml slots)를 읽을 수 없음."""


@dataclass(frozen=True)
class ArmZoneLockTiming:
    """기다림·갱신 시간(모두 가안, 근거 값 없음). 갱신 여유 규칙은 이동 로봇 연결부와 같다."""

    retry_interval_s: float = 0.5      # QUEUED·HELD_BY_OTHER 뒤 다시 묻는 간격(벽시계)
    max_wait_s: float = 2.0            # 목표 하나가 잠금을 기다리는 상한(벽시계). 벨트 위 부품이 지나가므로 짧게
    renew_margin_s: float = 5.0        # 임대 끝 이만큼 전에 갱신(SIM_TIME, 연결부와 같음)
    renew_check_s: float = 0.5         # 갱신이 필요한지 보는 주기(벽시계, 연결부와 같음)

    def __post_init__(self):
        """값 범위 검사(0 이하·유한하지 않은 값 거부)."""
        for name in ("retry_interval_s", "max_wait_s", "renew_margin_s", "renew_check_s"):
            value = getattr(self, name)
            if not (isinstance(value, (int, float)) and not isinstance(value, bool) and 0.0 < value < float("inf")):
                raise ValueError(f"{name}는 0보다 큰 유한한 수: {value!r}")


def load_zone_table(path) -> dict[str, str]:
    """D `config/logistics/layout.yaml`의 `slots[]`에서 slot_id → zone_id 표를 만든다.

    zone_id가 빈 자리(예: `CELL_NUT`)는 잠금이 필요 없는 자리로 ''를 넣는다. 형식이 틀리면 ZoneTableError.
    """
    import yaml

    try:
        data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise ZoneTableError(f"{path}: {type(exc).__name__}: {exc}") from exc

    slots = data.get("slots") if isinstance(data, dict) else None
    if not isinstance(slots, list) or not slots:
        raise ZoneTableError(f"{path}: slots 목록이 없음")

    table = {}
    for row in slots:
        slot_id = row.get("slot_id") if isinstance(row, dict) else None
        zone_id = row.get("zone_id", "") if isinstance(row, dict) else None
        if not isinstance(slot_id, str) or not slot_id:
            raise ZoneTableError(f"{path}: slot_id가 빈 자리: {row!r}")
        if zone_id is None:
            zone_id = ""
        if not isinstance(zone_id, str):
            raise ZoneTableError(f"{path}: {slot_id}의 zone_id가 글자가 아님: {zone_id!r}")
        if slot_id in table:
            raise ZoneTableError(f"{path}: slot_id 중복: {slot_id}")
        table[slot_id] = zone_id
    return table


@dataclass
class _Lease:
    zone_id: str
    lease_id: str
    lease_until_ns: int


@dataclass(frozen=True)
class EnsureResult:
    """목표 하나에 대한 잠금 판단. ok가 거짓이면 reason(거부 사유)과 detail(설명)."""

    ok: bool
    zone_id: str = ""
    reason: str = ""
    detail: str = ""
    code: str = ""          # #794: 화면 알림 사유 코드(WAIT_TIMEOUT·AGENT_OFF 등). 기다리면 풀릴지 가르는 데 쓴다
    last_wait: str = ""     # #794: code가 WAIT_TIMEOUT이면 마지막 기다림 사유(QUEUED·HELD_BY_OTHER)


class ArmZoneLock:
    """분류 팔이 쥐는 교대 구역 임대 하나.

    스레드: `ensure`·`settle`은 C 실행 관리자의 실행 잠금을 잡은 쪽(목표 스레드 또는 타이머)에서만 부른다. 갱신은
    자체 갱신 스레드(`start`), 상태 토픽은 구독 콜백(`on_state`)에서 온다. 쥔 임대·넘김 요청 표·갱신 실패 사유는
    `_lock`으로 보호하고, 서비스 호출과 HOME 이동은 잠금 밖에서 한다.
    """

    def __init__(self, call: Callable[[str, str, str, str, str], LockReply], now_ns: Callable[[], int],
                 zone_of_slot: dict[str, str], go_home: Callable[[], bool],
                 timing: ArmZoneLockTiming | None = None,
                 log: Callable[[str, str], None] | None = None,
                 record: Callable[..., None] | None = None,
                 monotonic: Callable[[], float] = time.monotonic,
                 on_status: Callable[[str, str, str, str, str], None] | None = None):
        """call(zone_id, action, lease_id, requester, serial): 서비스 한 번. zone_of_slot: slot_id → zone_id(''는 잠금
        필요 없음). go_home(): 팔이 HOME(구역 밖)에 있음을 확인(필요하면 이동)하면 참. log(level, 글): info·warn·error.
        record(event, **fields): 사건 기록. on_status(state, zone_id, held_zone_id, reason, detail): 화면에 알릴 잠금
        상태(TCP 명세 §14.11 `zone`)가 정해질 때마다 `_lock` 밖에서 부른다."""
        self._call = call
        self._now_ns = now_ns
        self._zone_of_slot = dict(zone_of_slot)
        self._go_home = go_home
        self._timing = timing or ArmZoneLockTiming()
        self._log = log or (lambda _level, _text: None)
        self._record = record or (lambda _event, **_fields: None)
        self._monotonic = monotonic
        self._on_status = on_status

        self._lock = threading.Lock()
        self._held: _Lease | None = None
        self._renew_error = ""                    # 마지막 갱신 실패 사유(갱신에 성공하면 비움)
        self._handover: dict[str, bool] = {}      # zone_id → 마지막 상태의 handover_requested(쥔 쪽이 ARM일 때)
        self._deferred_lease = ""                 # 반납 보류를 이미 남긴 lease_id(주기마다 같은 기록을 쌓지 않게)
        self._no_id_lease = ""                    # 응답 lease_id 없음(옛 서버)을 이미 경고한 lease_id(#749)
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    # ── 조회 ─────────────────────────────────────────────────────────
    @property
    def retry_interval_s(self) -> float:
        """#794: QUEUED·HELD_BY_OTHER 뒤 다시 묻는 간격(벽시계 초). 쥔 채 HOME에서 기다리는 쪽도 이 간격으로 묻는다."""
        return self._timing.retry_interval_s

    def held(self) -> tuple[str, str, int] | None:
        """쥔 임대 사본 (zone_id, lease_id, lease_until_ns). 없으면 None."""
        with self._lock:
            lease = self._held
            return None if lease is None else (lease.zone_id, lease.lease_id, lease.lease_until_ns)

    def zone_for_slot(self, slot_id: str) -> tuple[bool, str]:
        """(아는 자리인가, zone_id). zone_id ''는 잠금이 필요 없는 자리(예: 너트 자리)."""
        if not slot_id or slot_id not in self._zone_of_slot:
            return False, ""
        return True, self._zone_of_slot[slot_id]

    def handover_pending(self) -> bool:
        """쥔 구역에 넘김 요청이 와 있으면 참."""
        with self._lock:
            return self._held is not None and self._handover.get(self._held.zone_id, False)

    def needs_leave(self, slot_id: str) -> bool:
        """#753c: 이 자리로 ensure()를 부르면 HOME 확인 뒤 쥔 구역을 반납하게 되는지(읽기만, 아무것도 바꾸지 않음).

        넘김 요청이 와 있거나(1단계) 다른 구역을 쥐고 있으면(2단계, 파레트 교체로 slot_id가 바뀜) 참.
        모르는 자리·잠금이 필요 없는 자리는 ensure가 반납 없이 끝나므로 거짓."""
        known, zone = self.zone_for_slot(slot_id)
        if not known or not zone:
            return False

        with self._lock:
            lease = self._held
            pending = lease is not None and self._handover.get(lease.zone_id, False)
        return pending or (lease is not None and lease.zone_id != zone)

    def _status(self, state: str, zone_id: str = "", reason: str = "", detail: str = "") -> None:
        """화면에 알릴 잠금 상태를 전한다. `HELD`의 zone_id는 쥔 구역이다. 예외는 남기고 넘어간다."""
        if self._on_status is None:
            return

        held = self.held()
        held_id = held[0] if held else ""
        try:
            self._on_status(state, zone_id, held_id, reason, detail)
        except Exception as exc:              # noqa: BLE001  표시용 알림이 잠금 처리를 멈추지 않게
            self._log("error", f"교대 구역 상태 알림 오류: {type(exc).__name__}: {exc}")

    # ── 부르기 ───────────────────────────────────────────────────────
    def _request(self, zone_id: str, action: str, lease_id: str) -> LockReply:
        """서비스 한 번. 부르지 못하면 사유를 reason에 담은 거절 응답으로 바꾼다(예외로 목표가 죽지 않게)."""
        try:
            return self._call(zone_id, action, lease_id, REQUESTER_ARM, "")
        except ZoneLockCallError as exc:
            return LockReply(False, reason=exc.reason, detail=str(exc))

    # ── 상태 토픽 ────────────────────────────────────────────────────
    def on_state(self, zone_id: str, holder: str, handover_requested: bool) -> None:
        """ZoneLockState 하나를 받음. 쥔 쪽이 팔일 때의 넘김 요청만 기억한다."""
        requested = bool(handover_requested) and holder == HOLDER_ARM
        with self._lock:
            before = self._handover.get(zone_id, False)
            self._handover[zone_id] = requested
            mine = self._held is not None and self._held.zone_id == zone_id

        if requested and not before and mine:
            self._log("info", f"교대 구역 {zone_id} 넘김 요청: 진행 중인 한 건을 마치면 HOME 확인 뒤 반납")
            self._record("zone_lock_handover_requested", zone_id=zone_id)

    # ── 반납 ─────────────────────────────────────────────────────────
    def _leave_and_release(self, why: str, go_home: Callable[[], bool] | None = None) -> bool:
        """HOME(구역 밖)을 확인한 뒤 쥔 임대를 반납한다. HOME을 확인하지 못하면 반납하지 않고(계속 갱신) 거짓.
        go_home(#739)을 주면 생성 때 받은 확인 대신 그것을 쓴다(목표 도중 부품을 쥔 채 확인할 때).

        반납 응답이 거절이어도 임대는 표에서 뺀다(E가 임대 끝·구역 밖 확인 뒤 푼다, E §4.6).
        """
        with self._lock:
            lease = self._held
        if lease is None:
            return True

        # 1) HOME 확인: 든 채 넘기지 않고 구역 밖으로 빠진 뒤 넘김(§5.5)
        if not (go_home or self._go_home)():
            with self._lock:
                first = self._deferred_lease != lease.lease_id
                self._deferred_lease = lease.lease_id
            if first:
                self._log("error", f"교대 구역 {lease.zone_id} 반납 보류({why}): HOME을 확인하지 못함, 계속 쥠")
                self._record("zone_lock_release_deferred", zone_id=lease.zone_id, lease_id=lease.lease_id, why=why)
            return False

        # 2) 반납
        with self._lock:
            if self._held is not lease:
                return True                       # 그 사이 임대를 잃음
            self._held = None
            self._renew_error = ""
        reply = self._request(lease.zone_id, RELEASE, lease.lease_id)
        self._status("FREE")
        if reply.granted:
            self._log("info", f"교대 구역 {lease.zone_id} 반납({why}) lease={lease.lease_id}")
            self._record("zone_lock_released", zone_id=lease.zone_id, lease_id=lease.lease_id, why=why)
        else:
            self._log("error", f"교대 구역 {lease.zone_id} 반납 실패({why}): {reply.reason} {reply.detail}")
            self._record("zone_lock_release_failed", zone_id=lease.zone_id, lease_id=lease.lease_id, why=why,
                         reason=reply.reason, detail=reply.detail)
        return True

    def settle(self, go_home: Callable[[], bool] | None = None) -> None:
        """진행 중인 목표가 없을 때(실행 잠금을 잡은 쪽이) 부른다. 쥔 구역에 넘김 요청이 있으면 HOME 확인 뒤 반납."""
        if self.handover_pending():
            self._leave_and_release("handover", go_home)

    # ── 목표 받기 전 ─────────────────────────────────────────────────
    def ensure(self, slot_id: str, go_home: Callable[[], bool] | None = None, max_wait_s: float | None = None,
               quiet: bool = False) -> EnsureResult:
        """목표 하나를 받기 전에 그 자리의 구역을 쥐고 있게 한다(실행 잠금을 잡은 쪽에서, 진행 중 목표 없음).

        잠금이 필요 없는 자리면 바로 ok. 못 받으면 ok 거짓과 거부 사유.
        go_home(#739): 옛 구역 반납 전 HOME 확인을 이것으로 한다. 놓기 직전 표가 바뀌어 부품을 쥔 채 HOME으로 빠진
        실행기가 구역을 바꿀 때 쓴다(생성 때 받은 확인은 HOME에서 부품을 쥐고 있으면 잠그므로 쓰지 않음).
        max_wait_s(#794): 새로 요청할 때 QUEUED·HELD_BY_OTHER를 다시 묻는 상한(None이면 설정값, 0이면 한 번만 물음).
        quiet(#794): 참이면 기다림·기다림 상한 거절을 로그·사건 기록에 남기지 않는다(쥔 채 HOME에서 되풀이해 물을 때,
        첫 거절은 이미 남겼으므로). 다른 사유의 거절은 그대로 남긴다.
        """
        known, zone = self.zone_for_slot(slot_id)
        if not known:
            self._status("REFUSED", "", "UNKNOWN_SLOT", f"slot_id {slot_id!r}가 구역 표에 없음")
            return EnsureResult(False, "", REFUSE_UNKNOWN_SLOT, f"slot_id {slot_id!r}가 구역 표에 없음", "UNKNOWN_SLOT")
        if not zone:
            return EnsureResult(True, "")

        # 1) 넘김 요청이 와 있으면 먼저 넘김(한 건을 마친 뒤이므로 지금 함). 넘기지 못했으면 새 목표를 받지 않음
        self.settle(go_home)
        if self.handover_pending():
            return self._refused(zone, "HANDOVER_PENDING", "HOME 미확인으로 반납 보류", "HANDOVER_PENDING")

        # 2) 다른 구역을 쥐고 있으면(파레트 교체로 slot_id가 바뀜) 옛 구역을 반납한 뒤 새 구역을 잡음
        with self._lock:
            lease = self._held
        if lease is not None and lease.zone_id != zone:
            if not self._leave_and_release(f"slot change to {slot_id}", go_home):
                return self._refused(zone, "OLD_ZONE_RELEASE_DEFERRED", f"옛 구역 {lease.zone_id}, HOME 미확인",
                                     "OLD_ZONE_RELEASE_DEFERRED")
            lease = None

        # 3) 같은 구역을 쥐고 있음: 갱신 실패가 남아 있거나 임대가 끝났으면 지금 갱신.
        #    시계를 모르면(0 이하, #749) 끝났을 수 있으므로 갱신해 E에 확인한다
        if lease is not None:
            with self._lock:
                error = self._renew_error
            now_ns = self._now_ns()
            expired = now_ns <= 0 or lease.lease_until_ns <= now_ns
            if not error and not expired:
                self._status("HELD", zone)
                return EnsureResult(True, zone)
            if self._renew(lease):
                return EnsureResult(True, zone)
            with self._lock:
                error = self._renew_error or "LOST"
            # 갱신 실패·LEASE_MISMATCH: 이 목표는 받지 않음(잃은 임대는 다음 목표에서 새로 요청)
            return self._refused(zone, f"RENEW {error}", "", "RENEW_FAILED", error)

        # 4) 새로 요청, 받을 때까지(또는 상한까지) 다시 묻기
        return self._acquire_new(zone, self._timing.max_wait_s if max_wait_s is None else max_wait_s, quiet)

    def _acquire_new(self, zone: str, max_wait_s: float, quiet: bool = False) -> EnsureResult:
        """새 ACQUIRE. QUEUED·HELD_BY_OTHER는 간격을 두고 다시 묻고, 상한을 넘거나 다른 사유면 거부."""
        deadline = self._monotonic() + max_wait_s
        waited_reason = ""
        while True:
            reply = self._request(zone, ACQUIRE, "")
            if reply.granted:
                break

            reason = reply.reason or "NOT_GRANTED"
            if reason not in WAIT_REASONS:
                # 서비스 응답 시간 초과의 알림 코드는 SERVICE_TIMEOUT(§14.11)
                code = "SERVICE_TIMEOUT" if reason == "TIMEOUT" else reason
                return self._refused(zone, reason, reply.detail, code)
            if reason != waited_reason:
                if not quiet:
                    self._log("info", f"교대 구역 {zone} 기다림: {reason}(쥔 쪽 {reply.holder or '?'})")
                self._status("WAITING", zone, reason)
                waited_reason = reason
            if self._monotonic() + self._timing.retry_interval_s > deadline:
                text = f"WAIT_TIMEOUT {max_wait_s:g} s, 마지막 {reason}"
                if quiet:
                    # #794: 쥔 채 HOME에서 되풀이해 묻는 중. 화면은 기다림으로 두고 기록은 남기지 않음
                    return EnsureResult(False, zone, REFUSE_NOT_GRANTED, f"{text} (구역 {zone})", "WAIT_TIMEOUT",
                                        reason)
                return self._refused(zone, text, "", "WAIT_TIMEOUT", f"마지막 {reason}", last_wait=reason)
            if self._stop.wait(self._timing.retry_interval_s):
                return self._refused(zone, "CLIENT_CLOSED", "", "CLIENT_CLOSED")

        with self._lock:
            self._held = _Lease(zone, reply.lease_id, int(reply.lease_until_ns))
            self._renew_error = ""
        self._log("info", f"교대 구역 {zone} 받음 lease={reply.lease_id} until={reply.lease_until_ns}")
        self._record("zone_lock_acquired", zone_id=zone, lease_id=reply.lease_id,
                     lease_until_ns=int(reply.lease_until_ns))
        self._status("HELD", zone)
        return EnsureResult(True, zone)

    def _refused(self, zone: str, reason: str, detail: str, code: str, note: str | None = None,
                 last_wait: str = "") -> EnsureResult:
        """못 받음: 기록하고 거부 결과. code·note는 화면에 알릴 사유 코드와 설명(note가 없으면 detail)."""
        self._status("REFUSED", zone, code, detail if note is None else note)
        text = f"{reason}{f' ({detail})' if detail else ''} (구역 {zone})"
        self._log("warn", f"교대 구역 잠금 못 받음: {text}")
        self._record("zone_lock_not_granted", zone_id=zone, reason=reason, detail=detail)
        return EnsureResult(False, zone, REFUSE_NOT_GRANTED, text, code, last_wait)

    # ── 임대 갱신 ────────────────────────────────────────────────────
    def _renew(self, lease: _Lease) -> bool:
        """같은 lease_id로 ACQUIRE해 갱신. 성공이면 참.

        임대를 잃은 것으로 보고 표에서 빼는 경우(다시 갱신하지 않고, 다음 목표가 새로 요청):
        - 거절 사유가 LEASE_MISMATCH.
        - 허가인데 응답 lease_id가 쥔 lease_id와 다름(#749 LEASE_REISSUED). E가 옛 임대를 풀고 새로 준 것이므로 쥔 번호로는
          더 갱신할 수 없다. 새 번호를 그대로 쓰지 않는 까닭: 풀린 동안 다른 쪽이 구역을 썼을 수 있어 목표 받기 전에 다시
          받는 경로(`_acquire_new`)로 확인한다.
        응답 lease_id가 빈 값이면 옛 서버로 보고 연장으로 받는다(임대마다 한 번 경고·기록).
        """
        reply = self._request(lease.zone_id, ACQUIRE, lease.lease_id)
        reissued = reply.granted and bool(reply.lease_id) and reply.lease_id != lease.lease_id
        reason = LEASE_REISSUED if reissued else (reply.reason or "NOT_GRANTED")
        warn_no_id = False

        with self._lock:
            if self._held is not lease:
                return False                      # 그 사이 반납함
            if reply.granted and not reissued:
                lease.lease_until_ns = int(reply.lease_until_ns)
                self._renew_error = ""
                if not reply.lease_id and self._no_id_lease != lease.lease_id:
                    self._no_id_lease = lease.lease_id
                    warn_no_id = True
            else:
                if reissued or reply.reason == "LEASE_MISMATCH":
                    self._held = None             # 임대를 잃음: 다시 갱신하지 않음
                self._renew_error = reason

        # 성공: 옛 서버(응답 lease_id 없음)면 번호 검사를 못 한다고 한 번 남김
        if reply.granted and not reissued:
            if warn_no_id:
                self._log("warn", f"교대 구역 {lease.zone_id} 갱신 응답에 lease_id 없음: 번호 검사 없이 연장으로 받음 "
                                  f"lease={lease.lease_id}")
                self._record("zone_lock_renew_without_lease_id", zone_id=lease.zone_id, lease_id=lease.lease_id)
            self._status("HELD", lease.zone_id)
            return True

        # 실패·잃음: 화면(zone REFUSED, 코드 RENEW_FAILED)·로그·기록
        if reissued:
            detail = f"응답 lease={reply.lease_id}, 쥔 lease={lease.lease_id}(옛 임대가 풀린 뒤 새로 발급됨)"
            note = f"{reason}: {detail}"
        else:
            detail, note = reply.detail, reason
        self._status("REFUSED", lease.zone_id, "RENEW_FAILED", note)
        self._log("error", f"교대 구역 {lease.zone_id} 임대 갱신 실패: {reason} {detail}")
        self._record("zone_lock_renew_failed", zone_id=lease.zone_id, lease_id=lease.lease_id,
                     reason=reason, detail=detail, reply_lease_id=reply.lease_id)
        return False

    def renew_due(self) -> None:
        """임대 끝이 여유 안으로 들어왔으면 같은 lease_id로 갱신한다(갱신 스레드에서 주기적으로).
        시계를 모르면(0 이하, #749) 여유를 잴 수 없으므로 갱신한다."""
        margin_ns = int(self._timing.renew_margin_s * 1e9)
        with self._lock:
            lease = self._held
        if lease is None:
            return

        now_ns = self._now_ns()
        if now_ns > 0 and lease.lease_until_ns - now_ns > margin_ns:
            return
        self._renew(lease)

    def start(self) -> None:
        """갱신 스레드를 띄운다(한 번만)."""
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._renew_loop, name="arm_zone_lock_renew", daemon=True)
        self._thread.start()

    def close(self) -> None:
        """갱신과 기다림을 멈춘다(반납은 하지 않음: 팔이 구역 안일 수 있어 E가 위치로 판단)."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def _renew_loop(self) -> None:
        """멈출 때까지 renew_check_s마다 갱신."""
        while not self._stop.wait(self._timing.renew_check_s):
            try:
                self.renew_due()
            except Exception as exc:              # noqa: BLE001  스레드 최상단: 남기고 계속(갱신이 멈추면 임대가 끝남)
                self._log("error", f"교대 구역 임대 갱신 오류: {type(exc).__name__}: {exc}")


class RosArmZoneLockCall:
    """ZoneLock 서비스를 rclpy로 부른다. 응답은 이 객체가 만든 전용 노드·실행기(별도 스레드)가 받으므로, 부르는 쪽이
    C 실행 관리자의 실행기 스레드여도 응답 처리를 막지 않는다."""

    def __init__(self, service_name: str = ZONE_LOCK_SERVICE, wait_s: float = 1.0, timeout_s: float = 2.0):
        """service_name: E 서비스 이름. wait_s: 서비스 찾기, timeout_s: 응답 기다림(벽시계)."""
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from eyetoarm_interfaces.srv import ZoneLock

        self._srv = ZoneLock
        self._node = rclpy.create_node("c_sort_zone_lock_client")
        self._client = self._node.create_client(ZoneLock, service_name)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._spin = threading.Thread(target=self._spin_loop, name="arm_zone_lock_spin", daemon=True)
        self._spin.start()
        self._name = service_name
        self._wait_s = wait_s
        self._timeout_s = timeout_s

    def _spin_loop(self) -> None:
        """전용 실행기를 돌린다(닫힐 때까지)."""
        try:
            self._executor.spin()
        except Exception:                         # noqa: BLE001  종료 중 맥락이 먼저 닫힘: 조용히 끝냄
            pass

    def __call__(self, zone_id: str, action: str, lease_id: str, requester: str, serial: str) -> LockReply:
        """요청 하나를 보내고 응답을 기다린다."""
        if not self._client.wait_for_service(timeout_sec=self._wait_s):
            raise ZoneLockCallError("SERVICE_UNAVAILABLE", f"{self._name} 없음({self._wait_s:g} s)")

        request = self._srv.Request(zone_id=zone_id, requester=requester, serial=serial, action=action,
                                    lease_id=lease_id)
        future = self._client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(self._timeout_s) or future.result() is None:
            raise ZoneLockCallError("TIMEOUT", f"{self._name} 응답 없음({self._timeout_s:g} s)")

        res = future.result()
        return LockReply(bool(res.granted), res.lease_id, int(res.lease_until_ns), res.holder, res.reason)

    def close(self) -> None:
        """전용 실행기와 노드를 닫는다."""
        self._executor.shutdown(timeout_sec=1.0)
        self._spin.join(timeout=2.0)
        self._node.destroy_node()


__all__ = ["ACQUIRE", "LEASE_REISSUED", "RELEASE", "REFUSE_NOT_GRANTED", "REFUSE_UNKNOWN_SLOT", "ZONE_LOCK_SERVICE",
           "ZONE_LOCK_STATE_TOPIC", "ArmZoneLock", "ArmZoneLockTiming", "EnsureResult", "LockReply",
           "RosArmZoneLockCall", "ZoneLockCallError", "ZoneTableError", "load_zone_table"]
