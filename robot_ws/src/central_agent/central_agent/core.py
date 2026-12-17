"""중앙 에이전트 노드의 ROS·MQTT 밖 부분 (E 상세설계 §3). 단위 시험 대상.

agent_node.py는 받은 메시지를 사전(dict)으로 바꿔 여기 on_*에 넣고, tick의 Outbox를 그대로
보낸다. 콜백(on_*)은 세계 상태에 넣기만 하고, 판단은 tick에서만 한다.

한 tick: VDA 사본으로 작업 판정(vda.update_tasks) → planner.decide → apply → 밖으로 보낼 것.

입력                                   출력
- 화면 명령 JSON(EC-01, MQTT)          - 명령 응답 JSON(EC-01, MQTT)
- VDA state·connection(MQTT)          - VDA order·instantActions(MQTT)
- C BinCount(ROS 토픽)                 - C ~/set_sort_plan 요청(ROS 서비스)
- C get_run 응답(ROS 서비스, 주기 조회)  - 놓을 상자 표·잠금 상태(ROS 토픽), 상태 스냅샷(MQTT)
- 교대 구역 잠금 요청(ROS 서비스)
"""

from __future__ import annotations

import collections
import datetime as dt
import uuid
from collections import OrderedDict
from dataclasses import dataclass, field

from central_agent import advisor as advisor_mod
from central_agent import persistence, planner, recovery, registry, tasks, vda, zonelock
from central_agent.config import AgentConfig
from central_agent.eventlog import EventLog
from central_agent.model import (
    PART_CLASSES, AgentMode as M, AmrView, CountUpdate, TaskState as T, World,
)
from central_agent.planner import D

COMMANDS = ('START', 'PAUSE', 'RESUME', 'STOP', 'SET_AUTO_RECOVERY', 'RETRY', 'CANCEL',
            'SET_MAX_COUNT', 'EMPTY_BIN', 'RECOVER_ARM')
# RECOVER_ARM(E-16): 사람이 분류 팔 잠금을 풀라고 함 → E가 C ~/recover_run(initiator USER)을 부른다.
# 응답의 accepted는 「요청을 보냄」이고, 복구 결과는 사건 기록과 다음 get_run(잠금 풀림)으로 본다.
MAX_ATTEMPTS = recovery.MAX_ATTEMPTS   # 첫 시도 + 자동 재시도 3회(2026-12-11 E 결정)
RECENT_DONE_NS = 10 * 10**9      # 상태 스냅샷에 끝난 작업을 남겨 두는 시간
STOP_CHARGING_RESEND_NS = 3 * 10**9
CANCEL_TIMEOUT_S = 30.0          # config amr.cancel_timeout_s 기본값(EA-08)
REPLY_CACHE = 200                # 같은 request_id 응답을 기억하는 개수
# 화면 명령에서 문자열이어야 하는 필드(#263). 목록·객체가 오면 BAD_COMMAND.
COMMAND_STR_FIELDS = ('request_id', 'command', 'task_id', 'part_class', 'requester')

# C get_run 응답 필드 → ArmView 필드(이름이 같음, EA-01)
GET_RUN_FIELDS = ('active', 'sort_job_id', 'run_epoch', 'purge_required', 'e_stop_latched',
                  'recovery_required', 'locked', 'lock_id', 'lock_cause', 'auto_recovery_allowed',
                  'recovery_attempts', 'in_handover_zone', 'holding_part')


@dataclass
class Outbox:
    """tick 한 번에 밖으로 보낼 것."""
    mqtt: list[tuple[str, dict]] = field(default_factory=list)       # (토픽, JSON)
    sort_plan: list[dict] = field(default_factory=list)              # SortPlanEntry 사전들
    recover_run: list[dict] = field(default_factory=list)            # C ~/recover_run 요청
    events: list[str] = field(default_factory=list)                  # 기록·로그용 한 줄


class AgentCore:
    def __init__(self, cfg: AgentConfig, world: World, log: EventLog | None = None,
                 store: persistence.Store | None = None, advisor=None) -> None:
        self.cfg, self.world = cfg, world
        self._advisor_events: collections.deque[str] = collections.deque()   # 조언자 스레드가 채움
        self.log = log or EventLog()                 # 없으면 기록하지 않음
        self.store = store                           # 없으면 상태 파일을 쓰지 않음
        self._reconcile: set[str] = set()            # 재시작 뒤 아직 맞춰 보지 않은 로봇
        self._boot_ns = 0
        self._task_seen: dict[str, str] = {}         # task_id -> 마지막으로 기록한 상태
        self._avail_seen: dict[str, str] = {}        # serial -> 마지막으로 기록한 이용 가능 상태
        self._now_ns = 0
        self.params = planner.Params.from_config(cfg)
        a = cfg.agent
        # LLM 조언자(E-19). 꺼져 있으면 None이고, 그러면 판단은 규칙 순위만 쓴다.
        self.advisor = advisor if advisor is not None else advisor_mod.from_config(
            a.get('llm') or {}, on_event=self._advisor_event, warmup=True)
        for serial in a['amr']['serials']:
            world.amrs.setdefault(serial, AmrView(serial))
        self.accept_timeout_ns = int(float(a['amr']['order_accept_timeout_s']) * 1e9)
        self.offline_grace_ns = int(float(a['amr']['offline_grace_s']) * 1e9)
        self.cancel_timeout_ns = int(float(a['amr'].get('cancel_timeout_s', CANCEL_TIMEOUT_S)) * 1e9)
        m = a['mqtt']
        self.manufacturer = str(m['manufacturer'])
        self.vda_prefix = f"{m['interface_name']}/{m['major_version']}/{self.manufacturer}"
        agent_prefix = str(m.get('agent_prefix', 'eyetoarm/agent'))      # EC-01 확정
        self.command_topic = f'{agent_prefix}/command'
        self.reply_topic = f'{agent_prefix}/command_reply'
        self.status_topic = f'{agent_prefix}/status'
        self.headers = vda.HeaderIds()
        self.status_seq = 0
        self._replies: OrderedDict[str, dict] = OrderedDict()
        self._last_run_id = ''
        # 사람 복구(RECOVER_ARM) 요청: tick에서 보낼 것, 보내고 응답을 기다리는 잠금 키(E-16)
        self._user_recover: list[dict] = []
        self._user_recover_key = ''
        self._stop_sent_ns: dict[str, int] = {}
        self._stop_seq = 0
        # STOP 때 보낸 cancelOrder(EA-08): serial -> (actionId, 취소하는 orderId, 보낸 시각).
        # 끝날 때까지 그 로봇의 작업은 update_tasks로 판정하지 않는다(취소 중엔 action이 먼저 FAILED로 보임).
        self._cancels: dict[str, tuple[str, str, int]] = {}
        self._cancel_tried: set[str] = set()         # cancelOrder를 이미 보낸 orderId(거듭 안 보냄)
        # 대기 자리 양보로 보낸 cancelOrder(E-26 1번): serial -> 멈추는 GO_TO 작업 번호.
        # 진행은 STOP 때와 같이 _cancels로 보고, 끝나면 그 GO_TO를 PREEMPTED로 판정한다
        self._preempts: dict[str, str] = {}
        self._cancel_seq = 0
        # instant action id 앞에 붙이는 켤 때마다 다른 값(#353). 로봇 연결부는 받은 actionId를 기억해
        # 같은 id를 거부하므로, 중앙 에이전트만 다시 켜도 cancelOrder/1이 옛 것과 겹치지 않게 한다.
        self._boot_tag = uuid.uuid4().hex[:8]

    def _advisor_event(self, text: str) -> None:
        """LLM 조언자 스레드에서 부름. 기록은 다음 tick에 판단 스레드가 내보낸다."""
        self._advisor_events.append(text)

    # ---- 토픽 이름 ----

    def vda_topic(self, serial: str, name: str) -> str:
        return f'{self.vda_prefix}/{serial}/{name}'

    def vda_subscriptions(self) -> list[str]:
        return [self.vda_topic(s, n) for s in sorted(self.world.amrs)
                for n in ('state', 'connection')]

    # ---- 입력: 화면 명령 (EC-01·EC-04) ----

    def on_command(self, msg, now_ns: int, wall_s: float) -> dict:
        """명령 JSON 하나 → 응답 JSON. 같은 request_id는 다시 실행하지 않고 처음 응답을 돌려준다."""
        rid = msg.get('request_id', '') if isinstance(msg, dict) else ''
        well_formed = isinstance(msg, dict) and all(
            isinstance(msg[k], str) for k in COMMAND_STR_FIELDS if k in msg)
        if well_formed and rid and rid in self._replies:
            return self._replies[rid]
        reason = self._run_command(msg, now_ns, wall_s) if well_formed else 'BAD_COMMAND'
        reply = {'request_id': rid, 'accepted': not reason, 'reason': reason,
                 'mode': self.world.agent.mode, 'run_id': self.world.agent.run_id}
        self.log.run_id = self.world.agent.run_id
        m = msg if isinstance(msg, dict) else {}
        self.log.write('command', now_ns, request_id=rid, command=m.get('command', ''),
                       requester=m.get('requester', ''), task_id=m.get('task_id', ''),
                       accepted=not reason, reason=reason, mode=self.world.agent.mode,
                       args={k: m[k] for k in ('flag', 'part_class', 'max_count') if k in m})
        self._log_tasks(now_ns, 'USER_' + str(m.get('command', '')))
        self.save()
        if well_formed and rid:                       # 문자열 request_id만 기억(#263)
            self._replies[rid] = reply
            while len(self._replies) > REPLY_CACHE:
                self._replies.popitem(last=False)
        return reply

    def _run_command(self, msg: dict, now_ns: int, wall_s: float) -> str:
        """실행하고 거절 이유를 돌려준다(받으면 '')."""
        cmd, agent, w = msg.get('command'), self.world.agent, self.world
        if cmd not in COMMANDS:
            return 'BAD_COMMAND'
        if cmd == 'START':
            if agent.mode != M.OFF:
                return 'BAD_STATE'
            agent.mode, agent.run_id, agent.auto_recovery_used = M.RUNNING, self._new_run_id(
                wall_s), 0

            # 새 실행은 0부터 센다. 지난 실행에서 잡아 둔 시도가 나중에 성공해도 이번 수를 줄이지 않게(E-28)
            w.arm_recovery_held = False
            for task in w.tasks.values():
                task.auto_retry_held = False
        elif cmd == 'PAUSE':
            if agent.mode != M.RUNNING:
                return 'BAD_STATE'
            agent.mode = M.PAUSED
        elif cmd == 'RESUME':
            if agent.mode != M.PAUSED:
                return 'BAD_STATE'
            agent.mode = M.RUNNING
        elif cmd == 'STOP':
            if agent.mode not in (M.RUNNING, M.PAUSED):
                return 'BAD_STATE'
            agent.mode = M.STOPPING
        elif cmd == 'SET_AUTO_RECOVERY':
            if not isinstance(msg.get('flag'), bool):
                return 'BAD_COMMAND'
            agent.auto_recovery = msg['flag']
        elif cmd in ('RETRY', 'CANCEL'):
            task = w.tasks.get(msg.get('task_id', ''))
            if task is None:
                return 'UNKNOWN_TASK'
            if task.state not in (T.BLOCKED, T.FAILED) and not (cmd == 'CANCEL'
                                                                and task.state == T.PENDING):
                return 'BAD_STATE'
            try:
                if cmd == 'RETRY':
                    tasks.retry(w, task, now_ns)
                else:
                    tasks.cancel(w, task, now_ns, 'USER_CANCEL')
            except tasks.TaskError:
                return 'BAD_STATE'          # 파레트를 든 작업 CANCEL: 사용자 복구
        elif cmd == 'SET_MAX_COUNT':
            n = msg.get('max_count')
            if not isinstance(n, int) or isinstance(n, bool):
                return 'BAD_COMMAND'
            if msg.get('part_class') not in PART_CLASSES:
                return 'UNKNOWN_PART_CLASS'
            return registry.set_max_count(w, msg['part_class'], n) or ''
        elif cmd == 'EMPTY_BIN':
            # 옮기지 않는 상자(너트, N3)를 사람이 비운 뒤 「개수 0」(회의 #21, 이름은 C와 정할 것)
            pc = msg.get('part_class')
            if pc not in PART_CLASSES:
                return 'UNKNOWN_PART_CLASS'
            p = next((p for p in w.pallets.values() if pc in p.bins and p.slot_id
                      and not w.slots[p.slot_id].transport), None)
            if p is None:
                return 'NOT_FIXED_BIN'      # 옮기는 상자는 파레트 교체로 비움
            try:
                registry.empty_in_place(w, p.pallet_id)
            except registry.RegistryError:
                return 'BAD_STATE'
        elif cmd == 'RECOVER_ARM':
            return self._queue_user_recover(now_ns)
        return ''

    def _queue_user_recover(self, now_ns: int) -> str:
        """사람 복구 명령(E-16): 지금 잠금에 대해 ~/recover_run(initiator USER)을 다음 tick에 보낸다.

        운전 상태와 상관없이 받는다(분류 팔 잠금은 물류 연동이 꺼져 있어도 풀어야 함). 거절 이유:
        - ARM_NOT_LOCKED: 마지막 get_run에서 잠기지 않음.
        - RECOVERY_IN_PROGRESS: 자동 복구나 앞선 사람 복구의 응답을 기다리는 중.
        보낸 잠금은 「해 본 잠금」으로 두어 E가 같은 잠금에 자동 복구를 겹쳐 보내지 않게 한다.
        자동 복구 수(auto_recovery_used)는 바꾸지 않는다.
        복구가 성공한 뒤 다시 시작은 C 실행 관리자가 한다(2026-12-17 사용자 결정 안 1, #784 조건 그대로).
        E는 ~/start_run을 부르지 않는다.
        """
        w = self.world
        if not w.arm.locked:
            return 'ARM_NOT_LOCKED'
        if w.arm_recovery_pending or self._user_recover_key or self._user_recover:
            return 'RECOVERY_IN_PROGRESS'

        # 다음 tick에 보낼 요청(지금 사본의 lock_id. 그새 바뀌었으면 C가 LOCK_CHANGED로 거부)
        key = recovery.arm_lock_key(w)
        w.arm_recovery_tried.add(key)
        self._user_recover.append({'key': key, 'lock_id': w.arm.lock_id, 'initiator': 'USER',
                                   'auto_recovery_switch': w.agent.auto_recovery})
        self.log.write('recovery', now_ns, phase='start', side='ARM', target=key,
                       initiator='USER', reason=w.arm.lock_cause, switch=w.agent.auto_recovery,
                       used=w.agent.auto_recovery_used)
        return ''

    def _new_run_id(self, wall_s: float) -> str:
        """시작 시각을 붙인 실행 번호(이 컴퓨터 시계). 상태 파일 없이 다시 켜도 겹치지 않음(#269).

        같은 초에 다시 시작하면 -2, -3을 붙인다.
        """
        base = 'RUN-' + dt.datetime.fromtimestamp(wall_s).strftime('%Y%m%d-%H%M%S')
        prev = self._last_run_id or self.world.agent.run_id
        tail = prev[len(base) + 1:] if prev.startswith(base + '-') else ''
        if prev == base:
            rid = f'{base}-2'
        elif tail.isdigit():
            rid = f'{base}-{int(tail) + 1}'
        else:
            rid = base
        self._last_run_id = rid
        return rid

    # ---- 입력: VDA·C ----

    def on_vda(self, topic: str, msg, now_ns: int) -> str:
        """VDA state·connection. 쓸 수 없는 메시지면 이유 한 줄(기록용), 아니면 ''."""
        try:
            if topic.endswith('/state'):
                vda.apply_state(self.world, msg, now_ns)
            elif topic.endswith('/connection'):
                vda.apply_connection(self.world, msg, now_ns)
            else:
                return f'모르는 VDA 토픽 {topic}'
        except vda.StateError as e:
            self.log.write('vda_drop', now_ns, topic=topic, problem=str(e))
            return f'VDA 메시지 버림: {e}'
        return ''

    def on_bin_count(self, msg: dict, now_ns: int | None = None) -> registry.CountResult:
        r = registry.apply_count(self.world, CountUpdate(
            bin_id=msg['bin_id'], part_class=msg['part_class'], count=int(msg['count']),
            seq=int(msg['seq']), place_table_generation=int(msg['place_table_generation']),
            stamp_ns=int(msg.get('stamp_ns', 0)), sort_job_id=msg.get('sort_job_id', ''),
            run_epoch=int(msg.get('run_epoch', 0))))
        if r.applied or r.anomaly:                   # 중복 seq처럼 조용히 버린 것은 안 남김
            self.log.write('count', self._now_ns if now_ns is None else now_ns,
                           bin_id=msg['bin_id'], part_class=msg['part_class'],
                           count=int(msg['count']), seq=int(msg['seq']),
                           generation=int(msg['place_table_generation']), applied=r.applied,
                           reason=r.reason, fill_before=r.fill_before, fill_after=r.fill_after,
                           stamp_ns=int(msg.get('stamp_ns', 0)))
        return r

    def on_get_run(self, resp: dict, now_ns: int) -> None:
        arm = self.world.arm
        for name in GET_RUN_FIELDS:
            if name in resp:
                setattr(arm, name, resp[name])
        arm.last_seen_ns = now_ns
        w = self.world
        if not w.arm_recovery_accepted:
            return

        # 복구를 받아들인 뒤 처음 받은 조회: 같은 잠금(run_epoch/lock_id)이 남았는지로 결과를 판정(E-28 2번)
        key = w.arm_recovery_pending
        failed = arm.locked and recovery.arm_lock_key(w) == key
        if not failed:
            self._release_arm_hold()              # 성공: 잡아 둔 상한 1을 되돌림
        w.arm_recovery_held = False               # 실패면 쓴 것으로 남김
        w.arm_recovery_pending, w.arm_recovery_accepted = '', False
        self.log.write('recovery', now_ns, phase='outcome', side='ARM', target=key,
                       initiator='AGENT', succeeded=not failed, lock_cause=arm.lock_cause,
                       used=w.agent.auto_recovery_used)

    def _release_arm_hold(self) -> None:
        """분류 팔 자동 복구가 잡아 둔 상한 1을 되돌린다(이번 실행에서 잡은 것만, 한 번만)."""
        w = self.world
        if w.arm_recovery_held:
            w.agent.auto_recovery_used = max(0, w.agent.auto_recovery_used - 1)
            w.arm_recovery_held = False

    def on_recover_result(self, key: str, accepted: bool, reason: str,
                          initiator: str = 'AGENT') -> str:
        """C ~/recover_run 응답(§8.1). 기록용 한 줄을 돌려준다.

        받아들임: 다음 get_run까지 응답 대기로 둔다(그 전 사본은 아직 잠김이라 화면에
        「사용자 승인 대기」가 잠깐 잘못 켜지지 않게). 그 뒤 같은 잠금이 남으면 실패로 세고 사용자로,
        풀렸으면 성공으로 보고 잡아 둔 상한 1을 되돌린다(on_get_run, E-28).
        LOCK_CHANGED: 그새 잠금이 바뀜 → 이번 시도는 세지 않고 새 잠금으로 다시 판단.
        그 밖의 거부·응답 없음: 실패로 센다. 이 잠금은 해 본 것으로 두어 사용자에게 넘긴다.
        사람 복구(initiator USER, E-16): 기다림만 풀고 자동 복구 수는 건드리지 않는다. 풀렸는지는
        다음 get_run으로 화면에 보인다. 실패하면 사람이 다시 명령할 수 있다.
        """
        w = self.world
        if initiator == 'USER':
            if self._user_recover_key == key:
                self._user_recover_key = ''
            self.log.write('recovery', self._now_ns, phase='result', side='ARM', target=key,
                           initiator='USER', accepted=accepted, reason=reason,
                           lock_cause=w.arm.lock_cause, used=w.agent.auto_recovery_used)
            return f'분류 팔 사람 복구 {key}: {"받아들임" if accepted else "거부 " + reason}'

        if w.arm_recovery_pending == key:
            if accepted:
                w.arm_recovery_accepted = True     # 풀렸는지는 다음 get_run으로 본다
            else:
                if reason == 'LOCK_CHANGED':
                    self._release_arm_hold()       # 세지 않음
                w.arm_recovery_pending, w.arm_recovery_held = '', False
        self.log.write('recovery', self._now_ns, phase='result', side='ARM', target=key,
                       initiator='AGENT', accepted=accepted, reason=reason,
                       lock_cause=w.arm.lock_cause, used=w.agent.auto_recovery_used)
        return f'분류 팔 자동 복구 {key}: {"받아들임" if accepted else "거부 " + reason}'

    def on_unsent(self, topic: str, payload: dict, now_ns: int) -> str:
        """노드가 MQTT로 실제로 보내지 못한 메시지(#265). 기록용 한 줄을 돌려준다.

        order: 그 작업을 보내기 전으로 되돌려 다음 tick에 같은 orderId로 다시 보낸다.
        instantActions(stopCharging): 다시 보내기 막음을 풀어 다음 tick에 다시 보낸다.
        """
        if topic.endswith('/order'):
            oid = payload.get('orderId', '')
            task = next((t for t in self.world.tasks.values()
                         if t.order_id == oid and t.state == T.DISPATCHED), None)
            if task is None:
                return f'보내지 못한 order {oid}: 해당 작업 없음'
            tasks.undispatch(task, now_ns)
            self.log.write('order_unsent', now_ns, task_id=task.task_id, order_id=oid,
                           robot=task.robot, state=task.state)
            self._log_tasks(now_ns, 'MQTT_UNSENT')
            return f'order {oid}를 보내지 못함(MQTT 연결 없음) → {task.task_id} {task.state}, 다시 보냄'
        if topic.endswith('/instantActions'):
            serial = topic.split('/')[-2]
            if any(a.get('actionType') == 'cancelOrder' for a in payload.get('actions', [])):
                sent = self._cancels.pop(serial, None)    # 다음 tick에 다시 보냄(EA-08)
                if sent:
                    self._cancel_tried.discard(sent[1])
                preempt = self._preempts.pop(serial, None)  # 양보는 planner가 다음 tick에 다시 정함
                if preempt:
                    self.world.park_preempted.discard(preempt)
                self.log.write('order_unsent', now_ns, robot=serial, instant='cancelOrder')
                return f'{serial} cancelOrder를 보내지 못함(MQTT 연결 없음) → 다음 tick에 다시'
            self._stop_sent_ns.pop(serial, None)
            self.log.write('order_unsent', now_ns, robot=serial, instant='stopCharging')
            return f'{serial} stopCharging을 보내지 못함(MQTT 연결 없음) → 다음 tick에 다시'
        return f'보내지 못함 {topic}'

    def on_zone_lock(self, req: dict, now_ns: int) -> zonelock.LockReply:
        zone, who, serial = req.get('zone_id', ''), req.get('requester', ''), req.get('serial', '')
        action, lease = req.get('action', ''), req.get('lease_id', '')
        if action == 'RELEASE':
            r = zonelock.release(self.world, zone, lease)
        elif action != 'ACQUIRE':              # 오타·소문자를 얻기로 읽지 않음(#352)
            lock = self.world.zone_locks.get(zone)
            r = zonelock.LockReply(False, holder=lock.holder if lock else '', reason='BAD_ACTION')
        else:
            r = zonelock.acquire(self.world, zone, who, serial, lease, now_ns,
                                 self.params.lease_ns)
        renew = action != 'RELEASE' and bool(lease) and r.granted and r.lease_id == lease  # E-24
        if not renew:                                # 임대 갱신은 너무 잦아 남기지 않음
            self.log.write('zone_lock', now_ns, zone_id=zone, requester=who, serial=serial,
                           action=action, granted=r.granted, reason=r.reason, holder=r.holder,
                           lease_id=r.lease_id)
        return r

    # ---- tick ----

    def tick(self, now_ns: int, wall_s: float) -> Outbox:
        out = Outbox()
        w = self.world
        self._now_ns = now_ns
        self.log.sample(now_ns, wall_s)
        ts = vda.iso_timestamp(wall_s)
        self._reconcile_robots(now_ns, out)
        self._progress_cancels(now_ns, out)
        for e in vda.update_tasks(w, now_ns, self.accept_timeout_ns, self.offline_grace_ns,
                                  frozenset(self._reconcile) | frozenset(self._cancels)):
            out.events.append(f'작업 {e.task_id} {e.kind} {e.reason}'.rstrip())
            self._log_detached(e, now_ns)
        self._send_cancel_orders(out, now_ns, ts)
        self._log_tasks(now_ns, 'ROBOT_STATE')
        decisions = planner.decide(w, now_ns, self.params, self.advisor)
        while self._advisor_events:
            text = self._advisor_events.popleft()
            out.events.append(text)
            self.log.write('llm', now_ns, text=text)
        planner.apply(w, decisions, now_ns, self.params)
        plan: dict[str, dict] = {}

        # 사람 복구 명령으로 받아 둔 요청(E-16)을 보낸다. 응답 전까지 같은 명령은 거절된다
        for req in self._user_recover:
            out.recover_run.append(req)
            self._user_recover_key = req['key']
            out.events.append(f"분류 팔 사람 복구 요청 {req['key']}")
        self._user_recover = []

        for d in decisions:
            if d.kind == D.DISPATCH:
                self._send_order(out, d.task_id, now_ns, ts)
            elif d.kind == D.STOP_CHARGING:
                self._send_stop_charging(out, d.serial, now_ns, ts)
            elif d.kind == D.PREEMPT_PARK:
                self._send_preempt(out, d.task_id, now_ns, ts)
            elif d.kind == D.RECOVER_ARM:
                out.recover_run.append({'key': d.value, 'lock_id': d.generation,
                                        'initiator': 'AGENT', 'auto_recovery_switch': True})
            elif d.kind == D.SET_SORT_PLAN:
                plan[d.part_class] = {'part_class': d.part_class, 'action': d.value,
                                      'place_table_generation': d.generation}
            if d.kind == D.ASSIGN and d.note:           # LLM이 고른 배정(E-19)은 이유와 함께 남김
                out.events.append(f'배정 {d.task_id} {d.serial} {d.note}')
                self.log.write('llm_assign', now_ns, task_id=d.task_id, serial=d.serial,
                               note=d.note)
            if d.kind not in (D.ASSIGN, D.DISPATCH, D.SET_LOW_BATTERY):
                what = d.task_id or d.pallet_id or d.part_class or d.zone_id
                out.events.append(f'결정 {d.kind} {what} {d.serial} {d.value} {d.note}'.rstrip())
            self._log_decision(d, now_ns)
        out.sort_plan = list(plan.values())
        self._log_tasks(now_ns, 'DECISION')
        self._log_robots(now_ns)
        self.save()
        return out

    # ---- 상태 파일 (§9) ----

    def state_snapshot(self) -> dict:
        return persistence.dump(self.world, {'status_seq': self.status_seq,
                                             'last_run_id': self._last_run_id})

    def save(self) -> None:
        """쓰기 실패는 Store가 잡는다(#285). 처음 실패·회복만 사건 기록에 남긴다."""
        if self.store is None:
            return
        before = self.store.error
        self.store.write(self.state_snapshot())
        if self.store.error != before and bool(self.store.error) != bool(before):
            self.log.write('state_save', self._now_ns, ok=not self.store.error,
                           problem=self.store.error)

    def write_problems(self) -> list[str]:
        """지금 남아 있는 저장·기록 실패(노드가 로그로 알림). 없으면 []."""
        out = []
        if self.store is not None and self.store.error:
            out.append(f'상태 파일 저장 실패({self.store.path}): {self.store.error}')
        if self.log.error:
            out.append(f'사건 기록 쓰기 실패({self.log.path}): {self.log.error}')
        return out

    def restore(self, now_ns: int) -> str:
        """켤 때 한 번: 상태 파일이 있으면 복원. 결과 한 줄(로그용)."""
        if self.store is None:
            return '상태 파일 안 씀'
        try:
            data = self.store.load()
        except persistence.RestoreError as e:
            self.log.write('restore', now_ns, ok=False, problem=str(e))
            return f'상태 파일 복원 안 함: {e}'
        if data is None:
            return f'상태 파일 없음({self.store.path}): 새로 시작'
        return self.restore_from(data, now_ns)

    def restore_from(self, data: dict, now_ns: int) -> str:
        try:
            extra = persistence.restore(self.world, data)
        except (persistence.RestoreError, KeyError, TypeError, ValueError) as e:
            self.world = registry.build_world(self.cfg)        # 반쯤 덮인 세계는 버림
            for serial in self.cfg.agent['amr']['serials']:
                self.world.amrs.setdefault(serial, AmrView(serial))
            bad = self.store.quarantine() if self.store is not None and \
                self.store.path.exists() else None
            self.log.write('restore', now_ns, ok=False, problem=str(e),
                           moved_to=str(bad or ''))
            return f'상태 파일 복원 안 함({e}): 새로 시작' + (f', {bad.name}로 옮김' if bad else '')
        # 화면은 status_seq가 줄면 버리므로, 저장 뒤 더 발행했을 몫만큼 띄워서 이어 감
        self.status_seq = int(extra.get('status_seq', 0)) + 1000
        self._last_run_id = str(extra.get('last_run_id', '')) or self.world.agent.run_id
        self.log.run_id = self.world.agent.run_id
        self._boot_ns = now_ns
        sent = {t.robot for t in self.world.tasks.values()
                if t.state in (T.DISPATCHED, T.RUNNING) and t.robot}
        self._reconcile = sent
        for serial in sent:                        # 끊김 판정은 켠 시각부터 셈
            self.world.amrs[serial].last_seen_ns = now_ns
        w = self.world
        self.log.write('restore', now_ns, ok=True, mode=w.agent.mode, tasks=len(w.tasks),
                       reconcile=sorted(sent),
                       generations={pc: e.generation for pc, e in w.place_table.items()})
        self._task_seen = {t.task_id: t.state for t in w.tasks.values()}
        return (f'상태 파일 복원: 운전 {w.agent.mode}, 작업 {len(w.tasks)}개, '
                f'세대 {[e.generation for e in w.place_table.values()]}, 맞춰 볼 로봇 {sorted(sent)}')

    def _reconcile_robots(self, now_ns: int, out: Outbox) -> None:
        """재시작 뒤 로봇 state를 처음 받으면 보낸 작업과 맞춘다. 끝내 안 오면 끊김으로."""
        for serial in sorted(self._reconcile):
            v = self.world.amrs[serial]
            if v.connection == 'ONLINE' and v.last_seen_ns is not None \
                    and v.last_seen_ns > self._boot_ns:
                res = persistence.reconcile(self.world, serial, now_ns)
            elif now_ns - self._boot_ns > self.offline_grace_ns:
                res = []
                for t in self.world.tasks.values():
                    if t.robot == serial and t.state in (T.DISPATCHED, T.RUNNING):
                        tasks.fail(self.world, t, now_ns, 'CONNECTION_LOST')
                        res.append((t.task_id, 'CONNECTION_LOST'))
            else:
                continue
            self._reconcile.discard(serial)
            for task_id, result in res:
                out.events.append(f'재시작 맞춤 {task_id} {serial}: {result}')
                self.log.write('reconcile', now_ns, task_id=task_id, serial=serial,
                               result=result, robot_order=v.order_id)

    # ---- STOP 때 cancelOrder (EA-08) ----

    def _send_cancel_orders(self, out: Outbox, now_ns: int, ts: str) -> None:
        """STOPPING 중 로봇이 하고 있는 작업(RUNNING)이 있으면 그 order를 취소하라고 한 번 보낸다.

        DISPATCHED는 로봇이 아직 받지 않았으므로 보내지 않는다(받으면 RUNNING, 거부·시간 초과면 실패).
        같은 로봇에 거듭 보내지 않는다: 두 번째 cancelOrder는 로봇이 NO_ORDER_TO_CANCEL로 거절해
        「이미 끝남」으로 잘못 읽힐 수 있다.
        """
        w = self.world
        if w.agent.mode != M.STOPPING:
            return
        for serial in sorted(w.amrs):
            if serial in self._cancels or serial in self._reconcile:
                continue
            running = [t for t in w.tasks.values()
                       if t.robot == serial and t.state == T.RUNNING and t.order_id]
            if not running or w.amrs[serial].connection != 'ONLINE':
                continue
            order_id = running[0].order_id
            if order_id in self._cancel_tried:
                continue
            self._cancel(out, serial, order_id, now_ns, ts)

    def _cancel(self, out: Outbox, serial: str, order_id: str, now_ns: int, ts: str) -> None:
        """그 로봇의 order에 cancelOrder를 한 번 보내고 진행을 _cancels에 둔다(STOP·대기 자리 양보 공통)."""
        self._cancel_tried.add(order_id)
        self._cancel_seq += 1
        action_id = f'cancelOrder/{self._boot_tag}/{self._cancel_seq}'
        topic = self.vda_topic(serial, 'instantActions')
        out.mqtt.append((topic, vda.build_cancel_order(
            vda.OrderHeader(self.manufacturer, serial), self.headers.next(topic), ts,
            action_id, order_id)))
        self._cancels[serial] = (action_id, order_id, now_ns)
        out.events.append(f'{self._cancel_tag(serial)}: {serial} cancelOrder {order_id} 보냄')
        self.log.write('cancel_order', now_ns, robot=serial, order_id=order_id,
                       action_id=action_id, phase='sent', purpose=self._cancel_purpose(serial))

    def _cancel_purpose(self, serial: str) -> str:
        """사건 기록(cancel_order)에 남길 취소 목적."""
        return 'PREEMPT_PARK' if serial in self._preempts else 'STOP'

    def _cancel_tag(self, serial: str) -> str:
        """화면 사건 줄 앞에 붙일 말."""
        return '대기 자리 양보' if serial in self._preempts else 'STOP'

    def _send_preempt(self, out: Outbox, task_id: str, now_ns: int, ts: str) -> None:
        """E-26 1번: 대기 자리로 가는 GO_TO의 order를 멈추라고 보낸다(planner PREEMPT_PARK).

        이미 그 로봇에 보낸 취소가 진행 중이거나, 재시작 맞춤 중이거나, 로봇이 끊겼으면 보내지 않고
        planner가 다음 tick에 다시 정하게 둔다. 그 order에 취소를 이미 보냈으면 다시 정하지도 않는다.
        어느 경우든 그동안 GO_TO는 평소대로 진행한다.
        """
        w = self.world
        task = w.tasks[task_id]
        serial, order_id = task.robot, task.order_id
        busy = (serial in self._cancels or serial in self._reconcile or not order_id
                or order_id in self._cancel_tried or task.state != T.RUNNING
                or w.amrs[serial].connection != 'ONLINE')
        if busy:
            if order_id not in self._cancel_tried:       # 이미 취소를 보낸 order는 다시 보지 않음
                w.park_preempted.discard(task_id)
            out.events.append(f'대기 자리 양보: {serial} {task_id} 취소를 보내지 않음(다음 tick에 다시 봄)')
            return
        self._preempts[serial] = task_id
        self._cancel(out, serial, order_id, now_ns, ts)

    def _progress_cancels(self, now_ns: int, out: Outbox) -> None:
        """보낸 cancelOrder의 결과를 본다. FINISHED면 최종 state로 작업을 정리, 아니면 평소 판정으로."""
        for serial, (action_id, order_id, sent_ns) in sorted(self._cancels.items()):
            view = self.world.amrs[serial]
            # 보낸 뒤 받은 state만 결과로 친다(#353): 보내기 전 state의 같은 id는 이번 취소가 아님
            fresh = view.last_seen_ns is not None and view.last_seen_ns > sent_ns
            status = (view.instant_states.get(action_id)
                      or view.action_states.get(action_id, '')) if fresh else ''
            preempt = serial in self._preempts
            if status == 'FINISHED':
                phase = 'finished'
                reason = planner.PREEMPTED if preempt else 'CANCELED_BY_STOP'
                for e in vda.finish_cancel(self.world, serial, order_id, now_ns, reason):
                    out.events.append(f'작업 {e.task_id} {e.kind} {e.reason}'.rstrip())
                    self._log_detached(e, now_ns)
            elif status == 'FAILED':
                phase = 'refused'           # NO_ORDER_TO_CANCEL: 그 order는 이미 끝남 → 평소 판정
            elif now_ns - sent_ns > self.cancel_timeout_ns:
                phase = 'timeout'           # 끝내 안 끝남 → 평소 판정(ACTION_FAILED·CONNECTION_LOST 등)
            else:
                continue
            tag = self._cancel_tag(serial)
            del self._cancels[serial]
            self._preempts.pop(serial, None)
            if preempt and phase != 'finished':
                # 양보 못 함: GO_TO는 평소대로 대기 자리에 도착해 끝나기를 기다린다(막힘·운영자 대기 아님).
                # 같은 order에는 다시 보내지 않는다(_cancel_tried, park_preempted 그대로)
                out.events.append(f'대기 자리 양보 못 함: {serial} {order_id} {phase} → 도착을 기다림')
            out.events.append(f'{tag}: {serial} cancelOrder {order_id} {phase}')
            self.log.write('cancel_order', now_ns, robot=serial, order_id=order_id,
                           action_id=action_id, phase=phase, status=status,
                           purpose='PREEMPT_PARK' if preempt else 'STOP')

    # ---- 기록 ----

    def _log_tasks(self, now_ns: int, by: str) -> None:
        """지난번 기록 뒤 상태가 바뀐 작업마다 한 줄(by = 바꾼 쪽: 로봇 state·판단·사용자)."""
        for t in self.world.tasks.values():
            prev = self._task_seen.get(t.task_id, '')
            if prev == t.state:
                continue
            self._task_seen[t.task_id] = t.state
            self.log.write('task', now_ns, task_id=t.task_id, prev=prev, state=t.state, by=by,
                           kind=t.kind, plan_id=t.plan_id, priority=t.priority,
                           reason=t.fail_reason, order_id=t.order_id, attempts=t.attempts,
                           robot=t.robot, pallet_id=t.pallet_id, from_slot=t.from_slot,
                           to_slot=t.to_slot, attached=t.attached, dropped=t.dropped,
                           created_ns=t.created_ns, dispatched_ns=t.dispatched_ns)

    def _log_detached(self, e, now_ns: int) -> None:
        """내린 순간(DETACHED)은 작업 상태가 바뀌지 않아 task 줄로 남지 않으므로 따로 한 줄 남긴다."""
        if e.kind != 'DETACHED':
            return

        t = self.world.tasks[e.task_id]
        self.log.write('detached', now_ns, task_id=t.task_id, state=t.state, order_id=t.order_id,
                       robot=t.robot, pallet_id=t.pallet_id, to_slot=t.to_slot)

    def _log_decision(self, d, now_ns: int) -> None:
        if d.kind in (D.ASSIGN, D.DISPATCH):          # 작업 상태 바뀜(task)으로 남음
            return
        self.log.write('decision', now_ns, kind=d.kind, task_id=d.task_id,
                       pallet_id=d.pallet_id, part_class=d.part_class, serial=d.serial,
                       zone_id=d.zone_id, value=d.value, note=d.note, generation=d.generation)
        a = self.world.agent
        if d.kind == D.AUTO_RETRY:
            self.log.write('recovery', now_ns, phase='start', side='AMR', target=d.task_id,
                           initiator='AGENT', reason=d.value, switch=a.auto_recovery,
                           used=a.auto_recovery_used)
        elif d.kind == D.RECOVER_ARM:
            self.log.write('recovery', now_ns, phase='start', side='ARM', target=d.value,
                           initiator='AGENT', reason=self.world.arm.lock_cause,
                           switch=a.auto_recovery, used=a.auto_recovery_used)
        elif d.kind == D.BLOCK_TASK:
            self.log.write('recovery', now_ns, phase='to_user', side='AMR', target=d.task_id,
                           initiator='', reason=d.value, why=d.note, switch=a.auto_recovery,
                           used=a.auto_recovery_used)

    def _log_robots(self, now_ns: int) -> None:
        """로봇 이용 가능 상태가 바뀌면 한 줄(충전 대기 지연 계산용)."""
        for serial, v in self.world.amrs.items():
            avail = planner.availability(self.world, serial, now_ns, self.params)
            prev = self._avail_seen.get(serial, '')
            if avail != prev:
                self._avail_seen[serial] = avail
                self.log.write('robot', now_ns, serial=serial, prev=prev, state=avail,
                               soc=v.soc, charging=v.charging, connection=v.connection,
                               pending=sum(t.state == T.PENDING
                                           for t in self.world.tasks.values()))

    def _send_order(self, out: Outbox, task_id: str, now_ns: int, ts: str) -> None:
        task = self.world.tasks[task_id]
        topic = self.vda_topic(task.robot, 'order')
        header = vda.OrderHeader(self.manufacturer, task.robot)
        try:
            order = vda.build_order(self.world, task, header, self.headers.next(topic), ts)
        except vda.OrderBuildError as e:
            tasks.fail(self.world, task, now_ns, 'ORDER_BUILD_ERROR')
            out.events.append(f'작업 {task_id} order 못 만듦: {e}')
            return
        out.mqtt.append((topic, order))
        out.events.append(f'작업 {task_id} order {task.order_id} → {task.robot}')

    def _send_stop_charging(self, out: Outbox, serial: str, now_ns: int, ts: str) -> None:
        last = self._stop_sent_ns.get(serial)
        if last is not None and now_ns - last < STOP_CHARGING_RESEND_NS:
            return                       # 로봇 state가 바뀌기 전 같은 요청을 거듭 보내지 않음
        self._stop_sent_ns[serial] = now_ns
        self._stop_seq += 1
        topic = self.vda_topic(serial, 'instantActions')
        out.mqtt.append((topic, vda.build_stop_charging(
            vda.OrderHeader(self.manufacturer, serial), self.headers.next(topic), ts,
            f'stopCharging/{self._boot_tag}/{self._stop_seq}')))

    # ---- 출력: 표·잠금·상태 ----

    def place_table(self, now_ns: int) -> dict:
        return {'publish_stamp_ns': now_ns,
                'entries': [self._entry(pc) for pc in PART_CLASSES]}

    def _entry(self, pc: str) -> dict:
        e = self.world.place_table[pc]
        return {'part_class': pc, 'active': e.active, 'generation': e.generation,
                'bin_id': e.bin_id, 'pallet_id': e.pallet_id, 'slot_id': e.slot_id,
                'color': e.color}

    def zone_lock_states(self, now_ns: int) -> list[dict]:
        return [{'zone_id': z.zone_id, 'holder': z.holder, 'holder_serial': z.holder_serial,
                 'lease_id': z.lease_id, 'granted_stamp_ns': z.granted_ns,
                 'lease_until_ns': z.lease_until_ns, 'priority': z.priority,
                 'handover_requested': z.handover_requested, 'handover_to': z.handover_to,
                 'waiting': list(z.waiting), 'publish_stamp_ns': now_ns}
                for z in self.world.zone_locks.values()]

    def status(self, now_ns: int, wall_ns: int) -> dict:
        """eyetoarm/agent/status 전체 스냅샷(AgentStatus.msg 필드 이름, 예시 #244)."""
        w, a, arm = self.world, self.world.agent, self.world.arm
        self.status_seq += 1
        shown = [t for t in w.tasks.values() if t.state in T.OPEN
                 or now_ns - t.finished_ns <= RECENT_DONE_NS]
        return {
            'status_seq': self.status_seq, 'stamp_ns': now_ns, 'wall_ns': wall_ns,
            'mode': a.mode, 'run_id': a.run_id, 'auto_recovery': a.auto_recovery,
            'auto_recovery_used': a.auto_recovery_used,
            'tasks': [self._task(t) for t in sorted(shown, key=lambda t: int(t.task_id[1:]))],
            'robots': [self._robot(robot, now_ns)
                       for robot in sorted(w.amrs.values(), key=lambda item: item.serial)],
            'pallets': [self._pallet(p) for p in sorted(w.pallets.values(),
                                                        key=lambda p: p.pallet_id)],
            'zone_locks': self.zone_lock_states(now_ns),
            'place_table': [self._entry(pc) for pc in PART_CLASSES],
            'blocked_task_ids': [t.task_id for t in sorted(w.tasks.values(),
                                                           key=lambda t: int(t.task_id[1:]))
                                 if t.state == T.BLOCKED],
            'arm_lock_waiting_user': recovery.arm_waiting_user(
                w, self.params.auto_recovery_limit),
            'arm_lock_cause': arm.lock_cause if arm.locked else '',
        }

    def _task(self, t) -> dict:
        robot = self.world.amrs.get(t.robot)
        order_update_id = (robot.order_update_id
                           if robot is not None and robot.order_id == t.order_id else 0)
        return {'task_id': t.task_id, 'kind': t.kind, 'plan_id': t.plan_id,
                'priority': t.priority, 'robot_serial': t.robot, 'pallet_id': t.pallet_id,
                'from_slot': t.from_slot, 'to_slot': t.to_slot,
                'needs_zone_lock': t.needs_zone_lock, 'state': t.state, 'order_id': t.order_id,
                'order_update_id': order_update_id, 'attempts': t.attempts, 'max_attempts': MAX_ATTEMPTS,
                'fail_reason': t.fail_reason, 'created_stamp_ns': t.created_ns,
                'dispatched_stamp_ns': t.dispatched_ns, 'finished_stamp_ns': t.finished_ns}

    def _robot(self, robot: AmrView, now_ns: int) -> dict:
        return {'serial': robot.serial, 'connection': robot.connection,
                'order_id': robot.order_id, 'order_update_id': robot.order_update_id,
                'last_node_id': robot.last_node_id, 'driving': robot.driving,
                'x': robot.x, 'y': robot.y, 'theta': robot.theta, 'map_id': robot.map_id,
                'localized': robot.localized,
                'stale': robot.is_stale(now_ns, self.params.stale_ns),
                'state_of_charge': robot.soc, 'charging': robot.charging,
                'estop': robot.estop,
                'error_types': [error_type for error_type, _ in robot.errors],
                'error_levels': [error_level for _, error_level in robot.errors],
                'last_seen_ns': robot.last_seen_ns or 0}

    def _pallet(self, p) -> dict:
        """PalletInfo: 파레트 하나에 상자 여럿(볼트 A·B, 12/2 팀 회의 §12.3 ⓒ)."""
        return {'pallet_id': p.pallet_id, 'state': p.state,
                'slot_id': p.slot_id or '', 'on_robot_serial': p.on_robot or '',
                'fill': registry.pallet_fill(self.world, p.pallet_id),
                'bins': [self._bin(b) for b in p.bins.values()]}

    def _bin(self, b) -> dict:
        th = self.world.thresholds[b.part_class]
        return {'bin_id': b.bin_id, 'part_class': b.part_class, 'color': b.color,
                'count': b.count, 'count_seq': b.count_seq,
                'place_table_generation': b.place_table_generation,
                'max_count': th.max_count, 'near_full_count': th.near_full_count,
                'fill': registry.fill_of(b.count, th)}
