"""교대 구역 잠금 클라이언트: 이동 로봇 연결부 → E `ZoneLock` 서비스(A 로봇 실행 상세설계 §6.3·§5.5·D9).

E 정의(`eyetoarm_interfaces/srv/ZoneLock.srv`, DRAFT)와 E 상세설계 §4.6을 따른다.
- 교대 구역 node로 가기 전에 `ACQUIRE`(새 요청은 lease_id 비움). 받을 때까지 그 앞에서 기다린다.
  `QUEUED`·`HELD_BY_OTHER`는 간격을 두고 다시 묻고, 기다림 상한을 넘으면 실패.
- 구역 안에 있는 동안 임대가 끝나기 전에 같은 lease_id로 `ACQUIRE`해 갱신한다(`lease_until_ns`는 SIM_TIME).
- 구역 node를 떠나 다른 구역(또는 구역 밖) node에 도착하면 `RELEASE`.
- `UNKNOWN_ZONE`·`LEASE_MISMATCH`·`AGENT_OFF`·서비스 없음·응답 시간 초과는 그 node 이동 실패(조용히 들어가지 않음).
- 서비스 호출의 예상 밖 예외(`ZoneLockCallError`가 아닌 것, #595)는 구역과 함께 기록한 뒤 부른 쪽으로 다시 올린다.
  반납 중이면 임대를 쥔 것으로 되돌려 갱신을 이어 가고(부른 쪽이 다음에 다시 반납), 갱신 중이면 그 구역만 건너뛴다.
- 갱신 실패(예상 밖 예외·거절·`LEASE_MISMATCH`로 임대를 잃음)는 기록과 함께 구역마다 경고 오류 하나
  (`ZONE_LOCK_RENEW_FAILED`, 가안)를 `errors()`로 내준다(연결부가 state `errors`에 실음). 실패가 이어져도 하나이고,
  그 구역 갱신이 성공하거나, 그 구역을 떠나 반납을 부르거나, 그 구역을 새로 얻으면 지운다. 동작은 바꾸지 않는다
  (order 실패·멈춤·다시 얻기 없음).

순수 로직(`ZoneLockClient`)은 ROS에 의존하지 않는다. ROS 서비스 호출은 `RosZoneLockCall`이 맡는다.
"""
from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Callable, Protocol

from eyetoarm_amr import vda_messages as vm

ACQUIRE = 'ACQUIRE'
RELEASE = 'RELEASE'
REQUESTER_AMR = 'AMR'
WAIT_REASONS = ('QUEUED', 'HELD_BY_OTHER')        # 다시 물으면 되는 사유
DEFAULT_SERVICE = '/central_agent/zone_lock'       # E 제안 이름(12/2 안건 2에서 확정)
LEASE_MISMATCH = 'LEASE_MISMATCH'                  # 갱신 거절 중 임대를 잃은 사유(다시 갱신하지 않음)


@dataclass(frozen=True)
class LockReply:
    """ZoneLock 응답에서 쓰는 값(필드 이름은 srv 그대로)."""

    granted: bool
    lease_id: str = ''
    lease_until_ns: int = 0
    holder: str = ''
    reason: str = ''
    detail: str = ''                   # 부르지 못했을 때의 설명(srv에는 없음)


class ZoneLockCallError(Exception):
    """서비스를 부르지 못함. `reason`은 SERVICE_UNAVAILABLE 또는 TIMEOUT."""

    def __init__(self, reason: str, detail: str = ''):
        """사유 코드와 설명."""
        super().__init__(f'{reason}: {detail}' if detail else reason)
        self.reason = reason


class ZoneLockCall(Protocol):
    """ZoneLock 서비스 한 번 부르기(시험에서는 가짜)."""

    def __call__(self, zone_id: str, action: str, lease_id: str, requester: str, serial: str) -> LockReply:
        """응답을 돌려준다. 부르지 못하면 ZoneLockCallError."""


@dataclass(frozen=True)
class ZoneLockTiming:
    """기다림·갱신 시간(모두 가안, 근거 값 없음 — E 임대 시간은 12/2 계약)."""

    retry_interval_s: float = 1.0      # QUEUED·HELD_BY_OTHER 뒤 다시 묻는 간격(벽시계)
    max_wait_s: float = 120.0          # node 앞 기다림 상한(벽시계). 넘으면 그 node 이동 실패
    renew_margin_s: float = 5.0        # 임대 끝 이만큼 전에 갱신(SIM_TIME)
    renew_check_s: float = 0.5         # 갱신이 필요한지 보는 주기(벽시계)

    def __post_init__(self):
        """값 범위 검사(0 이하·유한하지 않은 값 거부)."""
        for name in ('retry_interval_s', 'max_wait_s', 'renew_margin_s', 'renew_check_s'):
            value = getattr(self, name)
            if not (isinstance(value, (int, float)) and not isinstance(value, bool) and 0.0 < value < float('inf')):
                raise ValueError(f'{name}는 0보다 큰 유한한 수: {value!r}')


@dataclass
class _Lease:
    lease_id: str
    lease_until_ns: int


class ZoneLockClient:
    """order_runner.ZoneLock 자리에 끼우는 실제 클라이언트.

    스레드: `acquire`·`release`는 order 실행 스레드, 갱신은 자체 갱신 스레드(`start`)에서 돈다. 쥔 임대 표
    (`_held`)·마지막 실패 사유·갱신 실패 오류 표는 `_lock`으로 보호한다. 서비스 호출과 `on_change`는 잠금 밖에서 한다.
    """

    def __init__(self, call: ZoneLockCall, now_ns: Callable[[], int], zone_of_node: dict[str, str], serial: str,
                 timing: ZoneLockTiming | None = None, log: Callable[[str, str], None] | None = None,
                 monotonic: Callable[[], float] = time.monotonic, on_change: Callable[[], None] | None = None):
        """zone_of_node: nodeId → zone_id(설정 표). log(level, 글): level은 info·warn·error.

        on_change: 갱신 실패 오류가 생기거나 바뀌거나 지워졌을 때 부름(연결부가 state를 보냄). 잠금 밖에서,
            반납은 호출 뒤에 부른다. 예외를 내도 기록만 하고 얻기·반납·갱신은 그대로 이어 간다.
        """
        self._call = call
        self._now_ns = now_ns
        self._zone_of_node = dict(zone_of_node)
        self._serial = serial
        self._timing = timing or ZoneLockTiming()
        self._log = log or (lambda _level, _text: None)
        self._monotonic = monotonic
        self._lock = threading.Lock()
        self._held: dict[str, _Lease] = {}
        self._target_zone: str | None = None      # 지금 가는(또는 있는) node의 구역
        self._node_of_zone: dict[str, str] = {}   # 구역마다 마지막으로 얻기를 부른 node(오류 참조용)
        self._renew_errors: dict[str, dict] = {}  # 구역 → 갱신 실패 경고 오류(VDA error), 구역마다 하나
        self._on_change = on_change or (lambda: None)
        self._last_failure = ''
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    # ── 조회 ─────────────────────────────────────────────────────────
    @property
    def last_failure(self) -> str:
        """마지막 실패 사유(order 실패 설명에 씀). 없으면 ''."""
        with self._lock:
            return self._last_failure

    def held(self) -> dict[str, tuple[str, int]]:
        """쥔 임대 사본: zone_id → (lease_id, lease_until_ns)."""
        with self._lock:
            return {zone: (lease.lease_id, lease.lease_until_ns) for zone, lease in self._held.items()}

    def zone_of(self, node_id: str) -> str | None:
        """node가 속한 구역(없으면 None)."""
        return self._zone_of_node.get(node_id)

    def errors(self) -> list[dict]:
        """state `errors`에 더할 갱신 실패 경고 오류 사본(구역 이름 순, 구역마다 하나)."""
        with self._lock:
            return [dict(self._renew_errors[zone]) for zone in sorted(self._renew_errors)]

    # ── 갱신 실패 오류(잠금 쥔 채 부름) ───────────────────────────────
    def _set_renew_error(self, zone: str, reason: str, text: str) -> bool:
        """그 구역 오류를 새로 두거나 바꾼다. 내용이 바뀌었으면 True(부른 쪽이 잠금 밖에서 on_change)."""
        refs = [('zoneId', zone)]
        node = self._node_of_zone.get(zone)
        if node:
            refs.append(('nodeId', node))
        refs.append(('reason', reason))
        err = vm.make_error(vm.ZONE_LOCK_RENEW_FAILED, 'WARNING', text, refs)
        if self._renew_errors.get(zone) == err:
            return False
        self._renew_errors[zone] = err
        return True

    def _clear_renew_error(self, zone: str) -> bool:
        """그 구역 오류를 지운다. 있었으면 True."""
        return self._renew_errors.pop(zone, None) is not None

    # ── 부르기 ───────────────────────────────────────────────────────
    def _request(self, zone_id: str, action: str, lease_id: str) -> LockReply:
        """서비스 한 번. 부르지 못하면 사유를 reason에 담은 거절 응답으로 바꾼다(예외로 order가 죽지 않게).

        예상 밖 예외는 구역·종류를 기록하고 다시 올린다(#595, 처리는 부른 쪽).
        """
        try:
            return self._call(zone_id, action, lease_id, REQUESTER_AMR, self._serial)
        except ZoneLockCallError as exc:
            return LockReply(False, reason=exc.reason, detail=str(exc))
        except Exception as exc:
            text = f'{action} {type(exc).__name__}: {exc} (구역 {zone_id})'
            with self._lock:
                self._last_failure = text
            self._log('error', f'교대 구역 잠금 호출 예외: {text}')
            raise

    def _fail(self, node_id: str, zone_id: str, reason: str) -> bool:
        """실패 사유를 남기고 False."""
        text = f'{reason} (node {node_id}, 구역 {zone_id})'
        with self._lock:
            self._last_failure = text
        self._log('error', f'교대 구역 잠금 실패: {text}')
        return False

    # ── order_runner.ZoneLock ────────────────────────────────────────
    def acquire(self, node_id: str) -> bool:
        """node로 가기 전에 부른다. 구역 밖 node는 바로 True, 이미 쥔 구역도 True.

        못 받으면 간격을 두고 다시 묻고, 상한을 넘거나 다시 물을 수 없는 사유면 False(그 node 이동 실패).
        """
        zone = self.zone_of(node_id)
        with self._lock:
            self._target_zone = zone
            self._last_failure = ''
            if zone is not None:
                self._node_of_zone[zone] = node_id
            if zone is None or zone in self._held:
                return True

        # 1) 새로 요청, 받을 때까지(또는 상한까지) 다시 묻기
        deadline = self._monotonic() + self._timing.max_wait_s
        waited_reason = ''
        while True:
            reply = self._request(zone, ACQUIRE, '')
            if reply.granted:
                break
            if reply.reason not in WAIT_REASONS:
                detail = f' ({reply.detail})' if reply.detail else ''
                return self._fail(node_id, zone, f'{reply.reason or "NOT_GRANTED"}{detail}')
            if reply.reason != waited_reason:
                self._log('info', f'교대 구역 {zone} 기다림: {reply.reason}(쥔 쪽 {reply.holder or "?"})')
                waited_reason = reply.reason
            if self._monotonic() + self._timing.retry_interval_s > deadline:
                return self._fail(node_id, zone, f'WAIT_TIMEOUT {self._timing.max_wait_s:g} s, 마지막 {reply.reason}')
            if self._stop.wait(self._timing.retry_interval_s):
                return self._fail(node_id, zone, 'CLIENT_CLOSED')

        # 2) 받음: 임대 기록(임대를 잃은 뒤 새로 얻었으면 그 구역 갱신 실패 오류는 지움)
        with self._lock:
            self._held[zone] = _Lease(reply.lease_id, reply.lease_until_ns)
            cleared = self._clear_renew_error(zone)
        self._log('info', f'교대 구역 {zone} 받음 lease={reply.lease_id} until={reply.lease_until_ns}')
        if cleared:
            self._notify()
        return True

    def release(self, node_id: str) -> None:
        """node를 떠나 다음 node에 도착한 뒤 부른다. 다음 node가 같은 구역이면 쥔 채 둔다."""
        zone = self.zone_of(node_id)
        with self._lock:
            if zone is None or zone == self._target_zone:
                return
            # 구역을 떠남: 그 구역 갱신 실패 오류는 지운다(LEASE_MISMATCH로 임대를 잃어 표에 없어도)
            cleared = self._clear_renew_error(zone)
            lease = self._held.pop(zone, None)

        # 알림(state 발행)은 반납 호출 뒤에: 알림이 실패해도 반납 요청은 나가야 한다
        try:
            if lease is not None:
                self._release_lease(zone, lease)
        finally:
            if cleared:
                self._notify()

    def _release_lease(self, zone: str, lease: _Lease) -> None:
        """표에서 뺀 임대를 반납한다. 예상 밖 예외면 쥔 것으로 되돌리고 다시 올린다."""
        try:
            reply = self._request(zone, RELEASE, lease.lease_id)
        except Exception:
            # 반납했는지 모름: 쥔 것으로 되돌려 갱신을 잇는다(그새 같은 구역을 새로 얻었으면 그것을 둠). 기록은 _request가 함
            with self._lock:
                self._held.setdefault(zone, lease)
            raise
        if reply.granted:
            self._log('info', f'교대 구역 {zone} 반납 lease={lease.lease_id}')
            return
        # 반납 실패: 임대는 이미 표에서 뺐으므로 갱신하지 않는다 → E가 임대 끝·구역 밖 확인 뒤 푼다(E §4.6).
        with self._lock:
            self._last_failure = f'RELEASE {reply.reason} (구역 {zone})'
        self._log('error', f'교대 구역 {zone} 반납 실패: {reply.reason} {reply.detail}')

    # ── 임대 갱신 ────────────────────────────────────────────────────
    def renew_due(self) -> None:
        """임대 끝이 여유 안으로 들어온 구역을 같은 lease_id로 갱신한다(갱신 스레드에서 주기적으로)."""
        now = self._now_ns()
        margin_ns = int(self._timing.renew_margin_s * 1e9)
        with self._lock:
            due = [(zone, lease.lease_id) for zone, lease in self._held.items()
                   if lease.lease_until_ns - now <= margin_ns]

        changed = False
        for zone, lease_id in due:
            try:
                reply = self._request(zone, ACQUIRE, lease_id)
            except Exception as exc:              # 잠금 호출만 감쌈: 임대는 쥔 채 다음 주기에 다시, 다른 구역 갱신은 계속
                text = f'RENEW {type(exc).__name__}: {exc} (구역 {zone})'
                with self._lock:
                    self._last_failure = text
                    if self._held.get(zone, _Lease('', 0)).lease_id == lease_id:     # 그 사이 반납했으면 남기지 않음
                        changed |= self._set_renew_error(
                            zone, type(exc).__name__, f'교대 구역 임대 갱신 예외 {type(exc).__name__}: {exc} '
                            f'(구역 {zone}), 임대는 쥔 채 다음 주기에 다시 갱신')
                continue
            with self._lock:
                current = self._held.get(zone)
                if current is None or current.lease_id != lease_id:
                    continue                      # 그 사이 반납함
                if reply.granted:
                    current.lease_until_ns = reply.lease_until_ns
                    changed |= self._clear_renew_error(zone)
                    continue
                reason = reply.reason or 'NOT_GRANTED'
                if reason == LEASE_MISMATCH:
                    del self._held[zone]          # 임대를 잃음: 다시 갱신하지 않음
                    text = f'교대 구역 임대 잃음 {LEASE_MISMATCH} (구역 {zone}), 다시 갱신하지 않음'
                else:
                    text = f'교대 구역 임대 갱신 거절 {reason} (구역 {zone}), 임대는 쥔 채 다음 주기에 다시 갱신'
                if reply.detail:
                    text += f': {reply.detail}'
                changed |= self._set_renew_error(zone, reason, text)
                self._last_failure = f'RENEW {reply.reason} (구역 {zone})'
            self._log('error', f'교대 구역 {zone} 임대 갱신 실패: {reply.reason} {reply.detail}')

        if changed:
            self._notify()

    def _notify(self) -> None:
        """on_change를 잠금 밖에서 부른다. 실패는 기록만 하고 잠금 흐름(얻기·반납·갱신)은 끊지 않는다."""
        try:
            self._on_change()
        except Exception as exc:                  # noqa: BLE001  알림 실패로 임대 처리가 멈추면 안 됨
            self._log('error', f'교대 구역 갱신 실패 경고 알림 오류: {type(exc).__name__}: {exc}')

    def start(self) -> None:
        """갱신 스레드를 띄운다(한 번만)."""
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._renew_loop, name='zone_lock_renew', daemon=True)
        self._thread.start()

    def close(self) -> None:
        """갱신과 기다림을 멈춘다(반납은 하지 않음: 로봇이 구역 안일 수 있어 E가 위치로 판단)."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def _renew_loop(self) -> None:
        """멈출 때까지 renew_check_s마다 갱신."""
        while not self._stop.wait(self._timing.renew_check_s):
            try:
                self.renew_due()
            except Exception as exc:              # noqa: BLE001  스레드 최상단: 남기고 계속(갱신이 멈추면 임대가 끝남)
                self._log('error', f'교대 구역 임대 갱신 오류: {type(exc).__name__}: {exc}')


class RosZoneLockCall:
    """ZoneLock 서비스를 rclpy로 부른다(연결부 노드 안, 실행기는 다른 스레드에서 돈다)."""

    def __init__(self, node, service_name: str = DEFAULT_SERVICE, wait_s: float = 2.0, timeout_s: float = 5.0,
                 callback_group=None):
        """service_name: 설정(기본 E 제안 이름). wait_s: 서비스 찾기, timeout_s: 응답 기다림."""
        from eyetoarm_interfaces.srv import ZoneLock

        self._srv = ZoneLock
        self._client = node.create_client(ZoneLock, service_name, callback_group=callback_group)
        self._name = service_name
        self._wait_s = wait_s
        self._timeout_s = timeout_s

    def __call__(self, zone_id: str, action: str, lease_id: str, requester: str, serial: str) -> LockReply:
        """요청 하나를 보내고 응답을 기다린다."""
        if not self._client.wait_for_service(timeout_sec=self._wait_s):
            raise ZoneLockCallError('SERVICE_UNAVAILABLE', f'{self._name} 없음({self._wait_s:g} s)')

        request = self._srv.Request(zone_id=zone_id, requester=requester, serial=serial, action=action,
                                    lease_id=lease_id)
        future = self._client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(self._timeout_s) or future.result() is None:
            raise ZoneLockCallError('TIMEOUT', f'{self._name} 응답 없음({self._timeout_s:g} s)')

        res = future.result()
        return LockReply(bool(res.granted), res.lease_id, int(res.lease_until_ns), res.holder, res.reason)
