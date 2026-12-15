"""판단 규칙 시험 (E 상세설계 §5.3·§6·§7, 작업계획 12/4).

가짜 이동 로봇·가짜 분류 팔을 tick마다 움직여 결정에 반응하게 한다.
"""

from dataclasses import replace
from pathlib import Path

import pytest

from central_agent import tasks, zonelock
from central_agent.config import load_config
from central_agent.model import (
    AgentMode, AmrView, CountUpdate, Holder, PalletState as P, Priority, SlotKind, SortPlan, TaskKind,
    TaskState as T,
)
from central_agent.planner import NUT_FULL_NOTE, D, Params, apply, decide
from central_agent.registry import apply_count, build_world, set_state

CONFIG_DIR = Path(__file__).resolve().parent.parent / 'config'
SEC = 1_000_000_000
PRM = Params()
Z1, Z2 = 'HZ_CELL_1', 'HZ_CELL_2'      # 셀 자리별 교대 구역(D layout, 12/2 회의 §12.3 ⓐ)


def tasks_mod_move(w, pallet_id, frm, to):
    """시험 준비: 빈 파레트를 다른 자리로 옮겨 둠(로봇 없이)."""
    from central_agent import registry
    registry.take_onto_robot(w, pallet_id, 'setup')
    registry.drop_from_robot(w, pallet_id, to, P.EMPTY_READY)


class Sim:
    """세계 상태 + 가짜 상대. tick()은 decide → apply → 상대 반응.

    가짜 분류 팔은 쓰는 파레트(볼트 표)가 있는 셀의 구역을 쥐고 놓는다(구역은 셀 자리마다, §12.3 ⓐ).
    쓰는 파레트가 다른 셀로 넘어가면 옛 구역은 반납하고 새 구역을 잡는다.
    """

    def __init__(self, soc=90.0, robot=True, arm_holds_lock=True):
        self.world = build_world(load_config(CONFIG_DIR))
        self.world.agent.mode = AgentMode.RUNNING
        self.now = 10 * SEC
        self.seq = 0
        self.log = []                 # (tick, decision)
        self.robot_ok = True          # False면 가짜 로봇이 order를 수행하지 않음
        self.arm_cooperates = True    # False면 넘김 요청을 무시하고 잠금을 쥠
        self.arm_works = arm_holds_lock
        self.world.arm.last_seen_ns = self.now
        if robot:
            park = self.world.slots['PARK']
            self.world.amrs['amr_1'] = AmrView(
                'amr_1', connection='ONLINE', localized=True, soc=soc, x=park.x, y=park.y,
                last_node_id=park.vda_node_id, last_seen_ns=self.now)
        if arm_holds_lock:
            r = zonelock.acquire(self.world, Z1, Holder.ARM, '', '', self.now, PRM.lease_ns)
            self.arm_lease = r.lease_id

    @property
    def lock(self):
        return self.world.zone_locks[Z1]

    def zone(self, zone_id):
        return self.world.zone_locks[zone_id]

    def count(self, pallet_id, count, pc='BOLT_A'):
        b = self.world.pallets[pallet_id].bins[pc]
        self.seq += 1
        return apply_count(self.world, CountUpdate(
            b.bin_id, pc, count, self.seq, self.world.place_table[pc].generation,
            sort_job_id='J', run_epoch=1))

    def tick(self, n=1, prm=PRM):
        for _ in range(n):
            self.now += SEC
            w = self.world
            w.arm.last_seen_ns = self.now
            for v in w.amrs.values():
                v.last_seen_ns = self.now
            ds = decide(w, self.now, prm)
            apply(w, ds, self.now, prm)
            self.log += [(self.now // SEC, d) for d in ds]
            for d in ds:
                if d.kind == D.STOP_CHARGING:
                    w.amrs[d.serial].charging = False
            self._robot()
            self._arm()

    def _robot(self):
        if not self.robot_ok:
            return
        w = self.world
        for t in list(w.tasks.values()):
            if t.state == T.DISPATCHED:
                tasks.mark_running(t, self.now)
            elif t.state == T.RUNNING:
                tasks.succeed(w, t, self.now)
                s = w.slots[t.to_slot]
                v = w.amrs[t.robot]
                v.x, v.y, v.last_node_id = s.x, s.y, s.vda_node_id
                if t.kind == TaskKind.CHARGE:
                    v.charging = True

    def _arm(self):
        if not self.arm_works:
            return
        w = self.world
        e = w.place_table['BOLT_A']
        working = w.slots[e.slot_id].zone_id if e.active else ''
        for zid, lock in w.zone_locks.items():
            done = lock.handover_requested or zid != working
            if lock.holder == Holder.ARM and done and self.arm_cooperates:
                zonelock.release(w, zid, lock.lease_id)          # 한 건 마치고 HOME에서 반납
            elif lock.holder == Holder.ARM:
                zonelock.acquire(w, zid, Holder.ARM, '', lock.lease_id, self.now,
                                 PRM.lease_ns)                   # 임대 갱신
            elif lock.holder == Holder.NONE and zid == working:
                zonelock.acquire(w, zid, Holder.ARM, '', '', self.now, PRM.lease_ns)

    def kinds(self, kind):
        return [d for _, d in self.log if d.kind == kind]

    def moves(self):
        return [(t.pallet_id, t.from_slot, t.to_slot) for t in
                sorted(self.world.tasks.values(), key=lambda t: int(t.task_id[1:]))
                if t.kind == TaskKind.MOVE_PALLET]

    def task_to(self, prefix):
        return next((t for t in self.world.tasks.values() if t.to_slot.startswith(prefix)), None)


def state_history(sim, pallet_id, ticks):
    hist = [sim.world.pallets[pallet_id].state]
    for _ in range(ticks):
        sim.tick()
        s = sim.world.pallets[pallet_id].state
        if s != hist[-1]:
            hist.append(s)
    return hist


# ---- 교체 한 바퀴 (작업계획 12/4 완료 기준, 상세설계 §5.3, 12/2 팀 회의 §12.3) ----

def test_full_swap_cycle_follows_team_decision_12_3():
    sim = Sim()
    w = sim.world
    sim.count('P1', 7)                               # 꽉 참에 가까움: 셀에 대기 파레트가 있어 할 일 없음
    sim.tick(3)
    assert not w.tasks and sim.lock.priority == Holder.ARM
    sim.count('P1', 10, pc='BOLT_B')                 # 볼트 B 상자가 꽉 참(A는 덜 참)
    sim.tick()
    t = sim.now // SEC
    assert [d.kind for n, d in sim.log if n == t][:2] == [D.DEACTIVATE, D.ACTIVATE]   # 같은 tick
    for pc in ('BOLT_A', 'BOLT_B'):                  # 두 종류 함께 P2로, 세대 함께 +2
        e = w.place_table[pc]
        assert (e.active, e.pallet_id, e.slot_id, e.generation) == (True, 'P2', 'CELL_2', 3)
    assert w.place_table['NUT'].generation == 1      # 너트는 그대로
    p1 = state_history(sim, 'P1', 30)                 # 가짜 로봇은 한 tick에 들고 내림
    assert p1 == [P.FULL_WAITING, P.AT_DRAIN, P.EMPTY_READY]
    assert sim.moves() == [('P1', 'CELL_1', 'SHIP_2'),        # 찬 파레트는 안쪽 출하장부터
                           ('P3', 'STORE_1', 'CELL_1'),       # 빈 셀에 빈 파레트를 대기로
                           ('P1', 'SHIP_2', 'STORE_1')]       # 비운 파레트는 보관 자리로
    assert w.pallets['P3'].state == P.STAGED and w.pallets['P1'].slot_id == 'STORE_1'
    plans = {t.pallet_id: t.plan_id for t in w.tasks.values() if t.kind == TaskKind.MOVE_PALLET}
    assert plans == {'P1': 'SWAP/P1/1', 'P3': 'FILL/CELL_1'}   # 빠진 파레트 하나 = plan 하나
    assert not sim.kinds(D.SET_SORT_PLAN)            # 대기 파레트가 있어 HOLD 없음
    # 쓰는 파레트가 셀 2로 넘어가 분류 팔이 셀 1 구역을 스스로 반납 → 넘김 요청 없이 로봇에 줌
    assert {d.zone_id for d in sim.kinds(D.GRANT_LOCK)} == {Z1}
    assert not [d for d in sim.kinds(D.REQUEST_HANDOVER) if d.zone_id == Z2]
    assert all(t.state == T.SUCCEEDED for t in w.tasks.values())
    assert sim.zone(Z2).holder == Holder.ARM         # 분류 팔은 셀 2에서 계속 놓음
    assert all(d.zone_id != Z2 or d.value == Holder.ARM for d in sim.kinds(D.SET_LOCK_PRIORITY))
    sim.tick(3)
    assert sim.lock.holder == Holder.NONE and not sim.lock.handover_requested
    assert sim.lock.priority == Holder.ARM


def test_next_swap_goes_back_to_cell_1():
    sim = Sim()
    w = sim.world
    sim.count('P1', 10)
    sim.tick(30)                                      # 첫 교체 끝: P2 쓰는 중, P3 셀 1 대기
    sim.count('P2', 10)
    sim.tick()
    assert w.place_table['BOLT_A'].pallet_id == 'P3' and w.pallets['P2'].state == P.FULL_WAITING
    sim.tick(30)
    # EA-14: P1은 처음 셀(CELL_1)로만 가므로 셀 2는 처음 셀이 없는 P4가 채움
    assert sim.moves()[3:5] == [('P2', 'CELL_2', 'SHIP_2'), ('P4', 'STORE_2', 'CELL_2')]


def test_no_standby_holds_both_bolt_classes_and_nut_keeps_sorting():
    sim = Sim()
    sim.robot_ok = False                              # 로봇이 빈 셀을 아직 못 채움
    sim.count('P1', 10)
    sim.tick(2)
    sim.count('P2', 10, pc='BOLT_B')
    sim.tick()
    assert sim.world.sort_plan == {'BOLT_A': SortPlan.HOLD, 'BOLT_B': SortPlan.HOLD,
                                   'NUT': SortPlan.PLACE}
    assert [(d.part_class, d.generation) for d in sim.kinds(D.SET_SORT_PLAN)] == [
        ('BOLT_A', 4), ('BOLT_B', 4)]
    assert sim.count('PN', 1, pc='NUT').applied       # 너트 개수는 계속 반영


def test_standby_arriving_after_full_is_activated():
    sim = Sim()
    sim.robot_ok = False
    sim.count('P1', 10)
    sim.tick(2)
    sim.count('P2', 10)
    sim.tick(2)                                       # 둘 다 꽉 참, 표에 볼트 없음(HOLD)
    sim.robot_ok = True
    sim.tick(40)
    e = sim.world.place_table['BOLT_A']
    assert e.active and e.pallet_id in ('P3', 'P4')   # 빈 파레트가 셀에 닿으면 올림
    assert [d.value for d in sim.kinds(D.SET_SORT_PLAN) if d.part_class == 'BOLT_A'] == [
        SortPlan.HOLD, SortPlan.PLACE]


def test_inner_ship_slot_only_when_outer_is_empty():
    # D layout: SHIP_2 접근점은 SHIP_1 파레트와 0.02 m → SHIP_1이 비어 있을 때만 SHIP_2에 들고 남
    sim = Sim()
    sim.robot_ok = False
    w = sim.world
    tasks_mod_move(w, 'P3', 'STORE_1', 'SHIP_1')      # 바깥 SHIP_1에 빈 파레트
    sim.count('P1', 10)
    sim.tick()
    assert not [t for t in w.tasks.values() if t.pallet_id == 'P1']   # SHIP_2는 지나갈 수 없음
    back = next(t for t in w.tasks.values() if t.pallet_id == 'P3')
    assert (back.from_slot, back.to_slot) == ('SHIP_1', 'STORE_1')  # 바깥 파레트를 먼저 치움
    sim.robot_ok = True
    sim.tick(6)
    rm = next(t for t in w.tasks.values() if t.pallet_id == 'P1')
    assert rm.to_slot == 'SHIP_2'                     # SHIP_1이 빈 뒤 안쪽부터


def test_pick_from_inner_ship_slot_waits_for_outer():
    sim = Sim()
    sim.robot_ok = False
    w = sim.world
    tasks_mod_move(w, 'P3', 'STORE_1', 'SHIP_2')      # 안쪽에 빈 파레트
    tasks_mod_move(w, 'P4', 'STORE_2', 'SHIP_1')      # 바깥에도
    sim.tick()
    froms = sorted(t.from_slot for t in w.tasks.values())
    assert froms == ['SHIP_1']                        # 바깥 것만 보관 자리로(안쪽은 막힘)


def test_empty_pallet_at_ship_goes_straight_to_free_cell():
    # 셀이 비어 있고 출하장에 비운 파레트가 있으면 보관 자리를 거치지 않고 셀로(빈 파레트 STORE보다 먼저)
    from central_agent import registry
    sim = Sim()
    sim.robot_ok = False
    w = sim.world
    sim.count('P1', 10)
    set_state(w, 'P1', P.FULL_WAITING)
    set_state(w, 'P2', P.ACTIVE)
    registry.take_onto_robot(w, 'P1', 'setup')
    registry.drop_from_robot(w, 'P1', 'SHIP_2', P.AT_DRAIN)
    set_state(w, 'P1', P.EMPTIED)
    set_state(w, 'P1', P.EMPTY_READY)
    sim.tick()
    fill = next(t for t in w.tasks.values() if t.to_slot == 'CELL_1')
    assert (fill.pallet_id, fill.from_slot) == ('P1', 'SHIP_2')


# ---- 막는 조건 (§6.1) ----

def test_no_decisions_when_off():
    sim = Sim()
    sim.world.agent.mode = AgentMode.OFF
    sim.count('P1', 10)
    assert decide(sim.world, sim.now + SEC, PRM) == []


def test_paused_takes_full_bin_off_table_but_moves_no_robot():
    """일시정지 중에도 찬 상자는 표에서 내리고 대기 파레트를 올린다(분류 팔이 찬 상자에 계속
    놓지 않게). 운반 작업·잠금 허가는 만들지 않는다. 다시 시작하면 찬 파레트 빼기가 이어진다."""
    sim = Sim()
    w = sim.world
    w.agent.mode = AgentMode.PAUSED
    sim.count('P1', 10)                               # 볼트 A 상자가 꽉 참
    sim.tick(3)
    assert [d.kind for _, d in sim.log if d.kind in (D.DEACTIVATE, D.ACTIVATE)] == [
        D.DEACTIVATE, D.ACTIVATE]                     # 한 번만(다음 tick에 되풀이 안 함)
    for pc in ('BOLT_A', 'BOLT_B'):
        e = w.place_table[pc]
        assert (e.active, e.pallet_id) == (True, 'P2')
    assert w.pallets['P1'].state == P.FULL_WAITING
    assert not w.tasks                                # 로봇 일은 만들지 않음
    assert not sim.kinds(D.CREATE_TASK) and not sim.kinds(D.GRANT_LOCK)
    w.agent.mode = AgentMode.RUNNING                  # 다시 시작 → 찬 파레트를 출하장으로
    sim.tick(30)
    assert ('P1', 'CELL_1', 'SHIP_2') in sim.moves()


def test_paused_holds_kind_when_no_standby_pallet():
    sim = Sim()
    w = sim.world
    w.pallets['P2'].state = P.EMPTY_READY             # 셀 2의 파레트가 대기가 아님 → 넘길 곳 없음
    w.agent.mode = AgentMode.PAUSED
    sim.count('P1', 10)
    sim.tick()
    assert {d.part_class for d in sim.kinds(D.SET_SORT_PLAN)} >= {'BOLT_A'}
    assert not w.tasks


def test_stale_arm_blocks_everything():
    sim = Sim()
    sim.count('P1', 10)
    sim.world.arm.last_seen_ns = sim.now - 4 * SEC
    assert decide(sim.world, sim.now, PRM) == []


@pytest.mark.parametrize('break_robot', [
    lambda v: setattr(v, 'estop', True),
    lambda v: setattr(v, 'localized', False),
    lambda v: v.errors.append(('navigationError', 'FATAL')),
    lambda v: setattr(v, 'connection', 'CONNECTIONBROKEN'),
])
def test_faulty_or_offline_robot_gets_no_task(break_robot):
    sim = Sim()
    break_robot(sim.world.amrs['amr_1'])
    sim.count('P1', 10)
    ds = decide(sim.world, sim.now, PRM)
    assert any(d.kind == D.CREATE_TASK for d in ds)          # 작업은 생김
    apply(sim.world, ds, sim.now, PRM)
    assert not [d for d in decide(sim.world, sim.now, PRM) if d.kind == D.ASSIGN]


def test_blocked_task_on_robot_stops_new_tasks():
    sim = Sim()
    t = tasks.new_task(sim.world, TaskKind.GO_TO, Priority.PARK, 0, to_slot='PARK',
                       robot='amr_1', state=T.BLOCKED)
    sim.count('P1', 10)
    sim.tick(3)
    assert t.state == T.BLOCKED
    assert not sim.kinds(D.ASSIGN)


def test_robot_fault_before_dispatch_unassigns():
    sim = Sim()
    sim.arm_cooperates = False                       # 잠금을 쥔 채라 빼기 작업은 WAIT_LOCK에 머묾
    sim.count('P1', 10)
    t = None
    for _ in range(10):
        sim.tick()
        t = sim.task_to('SHIP')
        if t is not None and t.state == T.WAIT_LOCK:
            break
    assert t is not None and t.state == T.WAIT_LOCK
    sim.world.amrs['amr_1'].estop = True
    sim.tick()
    assert t.state == T.PENDING and t.fail_reason == 'FAULT' and t.robot == ''
    assert sim.world.slots[t.to_slot].reserved_by is None


def test_failed_task_goes_to_user():
    sim = Sim()
    sim.robot_ok = False
    sim.count('P1', 10)
    sim.tick(3)
    t = next(iter(sim.world.tasks.values()))
    tasks.mark_running(t, sim.now)
    tasks.fail(sim.world, t, sim.now, 'DOCKING_FAILED')
    sim.tick()
    assert t.state == T.BLOCKED and t.fail_reason == 'DOCKING_FAILED'


# ---- 우선순위·배정 (§6.2) ----

def test_one_new_task_per_robot_per_tick_and_priority_order():
    sim = Sim()
    sim.robot_ok = False
    w = sim.world
    w.amrs['amr_1'].estop = True                      # 작업이 쌓이는 동안 로봇을 못 씀
    tasks.new_task(w, TaskKind.GO_TO, Priority.PARK, sim.now, to_slot='PARK')   # 먼저 생긴 P6
    sim.count('P1', 10)                               # 꽉 참 → P1 빼기(P1)
    sim.tick(3)
    pending = [t for t in w.tasks.values() if t.state == T.PENDING]
    assert {t.priority for t in pending} >= {Priority.SWAP, Priority.PARK}
    w.amrs['amr_1'].estop = False
    sim.tick()
    assigns = sim.kinds(D.ASSIGN)
    assert len(assigns) == 1                          # 로봇 1대 → 한 번에 1건
    assert w.tasks[assigns[0].task_id].priority == Priority.SWAP   # P1이 P6보다 먼저


def test_low_battery_robot_charges_instead_of_swap():
    sim = Sim(soc=25.0)
    sim.robot_ok = False
    sim.count('P1', 10)
    sim.tick(3)
    assigned = [sim.world.tasks[d.task_id] for d in sim.kinds(D.ASSIGN)]
    assert [t.kind for t in assigned] == [TaskKind.CHARGE]
    assert assigned[0].priority == Priority.CHARGE


def test_critical_battery_is_urgent_charge():
    sim = Sim(soc=10.0)
    sim.robot_ok = False
    sim.tick(2)
    t = next(iter(sim.world.tasks.values()))
    assert t.kind == TaskKind.CHARGE and t.priority == Priority.URGENT_CHARGE


def test_not_enough_battery_for_move_is_not_assigned():
    sim = Sim(soc=40.0)                               # 낮음(30) 위
    sim.robot_ok = False
    hungry = replace(PRM, drive_pct_per_m=5.0)        # 몇 m만 가도 위험 기준(15) 밑
    sim.count('P1', 10)
    sim.tick(3, prm=hungry)
    assert not sim.kinds(D.ASSIGN)
    assert sim.world.tasks['T1'].state == T.PENDING


def test_battery_hysteresis_and_stop_charging():
    sim = Sim(soc=29.0)
    sim.robot_ok = False
    w, v = sim.world, sim.world.amrs['amr_1']
    sim.tick()
    assert w.amr_low['amr_1']
    v.soc = 45.0
    sim.tick()
    assert w.amr_low['amr_1']                         # 회복(60) 전까지 낮음 유지
    v.soc, v.charging = 61.0, True
    ds = decide(w, sim.now + SEC, PRM)
    assert any(d.kind == D.STOP_CHARGING for d in ds)
    assert any(d.kind == D.SET_LOW_BATTERY and not d.value for d in ds)


def test_carrying_robot_does_not_go_charge_mid_transport():
    sim = Sim()
    sim.robot_ok = False
    sim.count('P1', 10)
    sim.tick(3)
    t = next(iter(sim.world.tasks.values()))
    tasks.mark_running(t, sim.now)
    tasks.mark_attached(sim.world, t)
    sim.world.amrs['amr_1'].soc = 20.0               # 운반 중 낮음
    sim.tick()
    assert not [x for x in sim.world.tasks.values() if x.kind == TaskKind.CHARGE]


# ---- 교대 구역 잠금 (§7) ----

def test_lock_priority_is_per_cell_zone_and_starts_on_full():
    sim = Sim()
    sim.robot_ok = False
    sim.tick()
    assert sim.lock.priority == Holder.ARM
    sim.count('P1', 7)                               # 꽉 참에 가까움: 아직 분류 팔 우선
    sim.tick(2)
    assert sim.lock.priority == Holder.ARM
    sim.count('P1', 10)
    sim.tick()
    assert sim.lock.priority == Holder.AMR           # 셀 1 구역만 이동 로봇 우선
    assert sim.zone(Z2).priority == Holder.ARM       # 넘겨받은 셀 2에서는 분류 팔이 계속 놓음
    assert [(d.zone_id, d.value) for d in sim.kinds(D.SET_LOCK_PRIORITY)] == [(Z1, Holder.AMR)]
    r = zonelock.acquire(sim.world, Z2, Holder.ARM, '', '', sim.now, PRM.lease_ns)
    assert r.granted


def test_lock_priority_follows_real_zone_task():
    sim = Sim(robot=False)                           # 배정 없이 작업만 있음
    tasks.new_task(sim.world, TaskKind.GO_TO, Priority.PARK, 0, to_slot='PARK',
                   zone_id=Z1)
    sim.tick()
    assert sim.lock.priority == Holder.AMR


def test_lock_priority_back_to_arm_while_swap_waits_for_user():
    sim = Sim()
    sim.robot_ok = False
    sim.count('P1', 10)
    sim.tick(3)
    rm = sim.task_to('SHIP')
    tasks.fail(sim.world, rm, sim.now, 'DOCKING_FAILED') if rm.state == T.DISPATCHED else None
    if rm.state != T.FAILED:
        tasks.mark_running(rm, sim.now)
        tasks.fail(sim.world, rm, sim.now, 'DOCKING_FAILED')
    sim.tick(2)
    assert rm.state == T.BLOCKED
    assert Holder.AMR in [d.value for d in sim.kinds(D.SET_LOCK_PRIORITY)]
    assert sim.lock.priority == Holder.ARM            # 사용자 대기 동안 분류 팔을 굶기지 않음


def test_full_nut_bin_notifies_and_waits_for_empty_bin():
    # N3: 너트는 운반하지 않음 → 꽉 차면 표에서 내리고(HOLD) 화면 알림. 사람이 비운 뒤 EMPTY_BIN
    from central_agent.registry import empty_in_place
    sim = Sim()
    sim.count('PN', 10, pc='NUT')
    sim.tick(3)
    assert not sim.world.tasks                        # 운반 작업은 만들지 않음
    assert [d.value for d in sim.kinds(D.NOTIFY)] == [NUT_FULL_NOTE]   # 한 번만
    assert sim.world.pallets['PN'].state == P.FULL_WAITING
    assert sim.world.sort_plan['NUT'] == SortPlan.HOLD
    assert sim.world.sort_plan['BOLT_A'] == SortPlan.PLACE
    empty_in_place(sim.world, 'PN')
    sim.tick()
    assert sim.world.sort_plan['NUT'] == SortPlan.PLACE and sim.world.place_table['NUT'].active


def test_arm_lock_is_not_taken_away():
    sim = Sim()
    sim.arm_cooperates = False                       # 분류 팔이 아직 한 건을 하는 중
    sim.count('P1', 10)
    sim.tick(6)
    t = sim.task_to('SHIP')
    assert t.state == T.WAIT_LOCK                     # 보내지 않고 기다림
    assert sim.lock.holder == Holder.ARM and sim.lock.handover_requested
    assert not sim.kinds(D.GRANT_LOCK)
    assert all(not sim.world.tasks[d.task_id].to_slot.startswith('SHIP')
               for d in sim.kinds(D.DISPATCH))
    # 넘김 요청 중에도 분류 팔의 갱신은 받아 줌
    r = zonelock.acquire(sim.world, Z1, Holder.ARM, '', sim.lock.lease_id, sim.now,
                         PRM.lease_ns)
    assert r.granted
    sim.arm_cooperates = True                        # 한 건 마치고 반납
    sim.tick(2)
    assert sim.lock.holder == Holder.AMR and t.state in (T.DISPATCHED, T.RUNNING, T.SUCCEEDED)


def test_arm_gets_no_new_lease_while_handover_requested():
    sim = Sim()
    zonelock.release(sim.world, Z1, sim.arm_lease)
    sim.lock.handover_requested = True
    r = zonelock.acquire(sim.world, Z1, Holder.ARM, '', '', sim.now, PRM.lease_ns)
    assert not r.granted and r.reason == 'QUEUED'


def test_expired_arm_lease_released_only_when_outside_and_empty_handed():
    sim = Sim()
    w = sim.world
    w.arm.in_handover_zone, w.arm.holding_part = True, True
    later = sim.lock.lease_until_ns + SEC
    w.arm.last_seen_ns = later
    w.amrs['amr_1'].last_seen_ns = later
    assert not [d for d in decide(w, later, PRM) if d.kind == D.RELEASE_LOCK]
    w.arm.in_handover_zone, w.arm.holding_part = False, False
    assert [d.value for d in decide(w, later, PRM) if d.kind == D.RELEASE_LOCK] == [
        'LEASE_EXPIRED']


def test_zone_lock_service_replies():
    sim = Sim()
    w = sim.world
    assert zonelock.acquire(w, 'NOPE', Holder.ARM, '', '', 0, 1).reason == 'UNKNOWN_ZONE'
    r = zonelock.acquire(w, Z1, Holder.AMR, 'amr_1', '', sim.now, PRM.lease_ns)
    assert not r.granted and r.reason == 'HELD_BY_OTHER' and 'AMR' in sim.lock.waiting
    r = zonelock.acquire(w, Z1, Holder.ARM, '', 'L999', sim.now, PRM.lease_ns)
    assert r.reason == 'LEASE_MISMATCH'
    w.agent.mode = AgentMode.OFF
    assert zonelock.acquire(w, Z1, Holder.ARM, '', '', 0, 1).reason == 'AGENT_OFF'


# ---- 정지 ----

def test_stopping_cancels_pending_and_turns_off():
    sim = Sim()
    sim.robot_ok = False
    sim.count('P1', 10)
    sim.world.amrs['amr_1'].estop = True             # 배정 못 하게
    sim.tick(2)
    sim.world.agent.mode = AgentMode.STOPPING
    sim.tick()
    assert all(t.state == T.CANCELED for t in sim.world.tasks.values())
    assert sim.world.agent.mode == AgentMode.OFF


# ---- 12/3: PAUSED·STOPPING 중 실패, 충전 중 끼워 넣기 ----

def _running_task(sim):
    sim.robot_ok = False
    sim.count('P1', 10)
    sim.tick(3)
    t = next(iter(sim.world.tasks.values()))
    tasks.mark_running(t, sim.now)
    return t


def test_failed_task_is_blocked_while_paused():
    sim = Sim()
    t = _running_task(sim)
    sim.world.agent.mode = AgentMode.PAUSED
    tasks.fail(sim.world, t, sim.now, 'DOCKING_FAILED')
    sim.tick()
    assert t.state == T.BLOCKED and t.fail_reason == 'DOCKING_FAILED'
    now = [d.kind for n, d in sim.log if n == sim.now // SEC]
    # 새 작업·배정·보내기는 없음. 로봇이 구역에 들어가지 않은 채 실패했으니 잠금 정리는 함
    assert now[0] == D.BLOCK_TASK and set(now) <= {D.BLOCK_TASK, D.SET_LOCK_PRIORITY,
                                                   D.RELEASE_LOCK}


def test_failed_task_is_blocked_while_arm_is_stale():
    sim = Sim()
    t = _running_task(sim)
    tasks.fail(sim.world, t, sim.now, 'DOCKING_FAILED')
    sim.world.arm.last_seen_ns = sim.now - 10 * SEC
    ds = decide(sim.world, sim.now, PRM)
    assert [d.kind for d in ds] == [D.BLOCK_TASK]


def test_stopping_cancels_failed_task_and_goes_off():
    sim = Sim()
    t = _running_task(sim)
    tasks.fail(sim.world, t, sim.now, 'DOCKING_FAILED')
    sim.world.agent.mode = AgentMode.STOPPING
    sim.tick()
    assert t.state == T.CANCELED
    assert sim.world.agent.mode == AgentMode.OFF


def test_stopping_blocks_failed_task_that_holds_pallet():
    sim = Sim()
    t = _running_task(sim)
    tasks.mark_attached(sim.world, t)
    tasks.fail(sim.world, t, sim.now, 'NAVIGATION_FAILED')
    sim.world.agent.mode = AgentMode.STOPPING
    sim.tick()
    assert t.state == T.BLOCKED                       # 든 파레트는 사용자 복구
    assert sim.world.agent.mode == AgentMode.OFF


def _charging_sim(soc):
    sim = Sim(soc=soc)
    w, v = sim.world, sim.world.amrs['amr_1']
    ch = w.slots['CHARGER_1']
    v.x, v.y, v.last_node_id, v.charging = ch.x, ch.y, ch.vda_node_id, True
    w.amr_low['amr_1'] = True                         # 낮음으로 충전하러 왔음
    return sim


def test_full_swap_interrupts_charging():
    sim = _charging_sim(45.0)
    sim.count('P1', 10)
    sim.tick(4)                                       # 꽉 참 → 빼기 작업 → 충전 멈춤 → 배정
    stops = sim.kinds(D.STOP_CHARGING)
    assert [d.value for d in stops] == ['SWAP_WAITING']
    first = sim.world.tasks[sim.kinds(D.ASSIGN)[0].task_id]
    assert first.priority == Priority.SWAP and first.kind == TaskKind.MOVE_PALLET
    sim.tick(30)
    assert sim.world.place_table['BOLT_A'].pallet_id == 'P2'   # 대기 파레트로 바로 넘어감
    assert sim.world.pallets['P1'].state == P.EMPTY_READY      # 빼기·비우기 끝
    assert any(t.kind == TaskKind.CHARGE and t.state == T.SUCCEEDED
               for t in sim.world.tasks.values())          # 그 뒤 다시 충전하러 감


def test_near_full_staging_does_not_interrupt_charging():
    sim = _charging_sim(45.0)
    sim.count('P1', 7)
    sim.tick(3)
    assert not sim.kinds(D.STOP_CHARGING)
    assert not sim.kinds(D.ASSIGN)


@pytest.mark.parametrize('soc,prm', [
    (29.0, PRM),                                      # 낮음 기준(30) 밑
    (45.0, replace(PRM, drive_pct_per_m=5.0)),        # 운반 뒤 위험 기준(15) 밑
])
def test_full_swap_does_not_interrupt_charging_without_battery(soc, prm):
    sim = _charging_sim(soc)
    sim.count('P1', 10)
    sim.tick(3, prm=prm)
    assert not sim.kinds(D.STOP_CHARGING)


# ---- 12/2: 일시정지·정지 중 교대 구역 잠금 정리 ----

def _robot_took_zone_lock(sim):
    """빼기 운반이 구역 잠금을 받아 로봇 위에서 진행 중(RUNNING)인 순간에 가짜 로봇을 멈춘다."""
    sim.count('P1', 10)
    t = None
    for _ in range(20):
        sim.tick()
        t = sim.task_to('SHIP')
        if t is not None and t.state == T.RUNNING:
            break
    sim.robot_ok = False
    assert t is not None and t.state == T.RUNNING and sim.lock.holder == Holder.AMR
    return t


def test_paused_releases_robot_lock_after_zone_work_and_grants_nothing():
    sim = Sim()
    t = _robot_took_zone_lock(sim)
    sim.world.agent.mode = AgentMode.PAUSED
    sim.lock.handover_requested, sim.lock.handover_to = True, Holder.AMR
    tasks.succeed(sim.world, t, sim.now)                       # 로봇이 구역 일을 마치고
    v = sim.world.amrs['amr_1']
    v.last_node_id = sim.world.slots[t.to_slot].vda_node_id   # 구역 밖으로 나감
    tasks.new_task(sim.world, TaskKind.GO_TO, Priority.PARK, sim.now, to_slot='CELL_1',
                   zone_id=Z1, robot='amr_1', state=T.WAIT_LOCK)
    sim.robot_ok = True
    sim.tick(2)
    assert sim.lock.holder != Holder.AMR or sim.lock.holder_serial != 'amr_1'
    assert not sim.lock.handover_requested and sim.lock.priority == Holder.ARM
    paused = [d for n, d in sim.log if n > (sim.now // SEC) - 2]
    assert not [d for d in paused if d.kind in (D.GRANT_LOCK, D.REQUEST_HANDOVER, D.DISPATCH)]


def test_paused_keeps_robot_priority_while_zone_order_runs():
    sim = Sim()
    _robot_took_zone_lock(sim)
    sim.world.agent.mode = AgentMode.PAUSED
    ds = decide(sim.world, sim.now, PRM)
    assert not [d for d in ds if d.kind in (D.RELEASE_LOCK, D.SET_LOCK_PRIORITY)]


def test_stop_to_off_clears_zone_locks():
    sim = Sim()
    t = _robot_took_zone_lock(sim)
    sim.world.agent.mode = AgentMode.STOPPING
    tasks.succeed(sim.world, t, sim.now)
    sim.world.amrs['amr_1'].last_node_id = t.to_slot
    sim.tick()
    assert sim.world.agent.mode == AgentMode.OFF
    lk = sim.lock
    assert (lk.holder, lk.handover_requested, lk.priority, lk.waiting) == \
        (Holder.NONE, False, Holder.ARM, [])


# ---- #261: 같은 tick에 취소한 작업을 다시 배정하지 않음(로봇 2대) ----

def test_issue_261_two_robots_fill_freed_cell_without_double_assign():
    """amr_2가 꽉 찬 P1을 들고 가는 중(셀 1 빔), amr_1은 놂 → 빈 셀 채우기는 amr_1 한 대만.

    옛 재현(#261: 같은 tick에 취소한 「미리 가져다 두기」를 다시 배정)은 셀 앞자리 둘 배치에서
    그 취소 경로가 없어졌다. 같은 자리(로봇 2대·셀이 빈 순간)에서 배정이 겹치지 않는지 본다.
    """
    sim = Sim()
    w = sim.world
    park = w.slots['PARK']
    w.amrs['amr_2'] = AmrView('amr_2', connection='ONLINE', localized=True, soc=90.0,
                              x=park.x, y=park.y, last_node_id=park.vda_node_id,
                              last_seen_ns=sim.now)
    set_state(w, 'P1', P.FULL_WAITING)
    set_state(w, 'P2', P.ACTIVE)
    drain = tasks.new_task(w, TaskKind.MOVE_PALLET, Priority.SWAP, sim.now, pallet_id='P1',
                           from_slot='CELL_1', to_slot='SHIP_2', target_state=P.AT_DRAIN,
                           zone_id=Z1)
    tasks.assign(w, drain, 'amr_2', sim.now)
    tasks.dispatch(drain, sim.now)
    tasks.mark_running(drain, sim.now)
    tasks.mark_attached(w, drain)
    ds = decide(w, sim.now, PRM)
    apply(w, ds, sim.now, PRM)                                # 예외 없음
    fill = next(t for t in w.tasks.values() if t.to_slot == 'CELL_1')
    assert (fill.pallet_id, fill.priority) == ('P3', Priority.STAGE_EMPTY)
    w.amrs['amr_1'].last_seen_ns = w.amrs['amr_2'].last_seen_ns = sim.now + SEC
    w.arm.last_seen_ns = sim.now + SEC
    ds = decide(w, sim.now + SEC, PRM)
    assert [(d.task_id, d.serial) for d in ds if d.kind == D.ASSIGN] == \
        [(fill.task_id, 'amr_1')]
    apply(w, ds, sim.now + SEC, PRM)


# ---- #267: RETRY가 CHARGE·GO_TO의 로봇을 지우지 않음 ----

def _blocked_charge(sim):
    """amr_1용 CHARGE가 보내진 뒤 실패해 사용자 결정 대기(스위치 꺼짐)."""
    sim.robot_ok = False
    ch = None
    for _ in range(5):
        sim.tick()
        ch = next((t for t in sim.world.tasks.values() if t.kind == TaskKind.CHARGE), None)
        if ch is not None and ch.state == T.DISPATCHED:
            break
    tasks.mark_running(ch, sim.now)
    tasks.fail(sim.world, ch, sim.now, 'NODE_UNREACHABLE')
    sim.tick()
    assert ch.state == T.BLOCKED and ch.robot == 'amr_1'
    return ch


def test_issue_267_retried_charge_keeps_robot_and_no_duplicate():
    sim = Sim(soc=25.0)
    ch = _blocked_charge(sim)
    tasks.retry(sim.world, ch, sim.now)                       # 사용자 RETRY
    assert ch.robot == 'amr_1'
    sim.tick()
    charges = [t for t in sim.world.tasks.values() if t.kind == TaskKind.CHARGE]
    assert [(t.task_id, t.robot) for t in charges] == [(ch.task_id, 'amr_1')]
    assert ch.state in (T.ASSIGNED, T.DISPATCHED)


def test_issue_267_retried_charge_does_not_go_to_other_robot():
    sim = Sim(soc=25.0)
    ch = _blocked_charge(sim)
    park = sim.world.slots['PARK']
    sim.world.amrs['amr_2'] = AmrView('amr_2', connection='ONLINE', localized=True, soc=90.0,
                                      x=park.x, y=park.y, last_node_id=park.vda_node_id,
                                      last_seen_ns=sim.now)          # 배터리 넉넉한 로봇이 놂
    sim.world.amrs['amr_1'].estop = True                               # amr_1은 지금 못 맡음
    tasks.retry(sim.world, ch, sim.now)
    sim.tick(2)
    assert ch.state == T.PENDING and ch.robot == 'amr_1'              # amr_2에 가지 않음
    assert not [d for d in sim.kinds(D.ASSIGN) if d.task_id == ch.task_id and d.serial == 'amr_2']


def test_issue_267_go_to_keeps_robot_but_move_pallet_is_freed():
    sim = Sim()
    w = sim.world
    go = tasks.new_task(w, TaskKind.GO_TO, Priority.PARK, 0, to_slot='PARK', robot='amr_1',
                        state=T.BLOCKED)
    mv = tasks.new_task(w, TaskKind.MOVE_PALLET, Priority.STAGE_EMPTY, 0, pallet_id='P3',
                        from_slot='STORE_1', to_slot='SHIP_2', target_state=P.EMPTY_READY,
                        robot='amr_1', state=T.BLOCKED)
    tasks.retry(w, go, sim.now)
    tasks.retry(w, mv, sim.now)
    assert (go.robot, mv.robot) == ('amr_1', '')


# ---- #266: 다른 로봇이 맡는 운반 때문에 충전을 멈추지 않음(로봇 2대) ----

def _two_robots(sim, amr1_charging=True, amr2='idle'):
    w = sim.world
    ch, park = w.slots['CHARGER_1'], w.slots['PARK']
    if amr1_charging:
        v1 = w.amrs['amr_1']
        v1.x, v1.y, v1.last_node_id, v1.charging, v1.soc = ch.x, ch.y, ch.vda_node_id, True, 45.0
        w.amr_low['amr_1'] = True
    v2 = AmrView('amr_2', connection='ONLINE', localized=True, soc=90.0, x=park.x, y=park.y,
                 last_node_id=park.vda_node_id, last_seen_ns=sim.now)
    if amr2 == 'charging':
        v2.x, v2.y, v2.last_node_id, v2.charging, v2.soc = ch.x, ch.y, ch.vda_node_id, True, 45.0
        w.amr_low['amr_2'] = True
    w.amrs['amr_2'] = v2


def _pending_drain(sim):
    set_state(sim.world, 'P1', P.FULL_WAITING)
    return tasks.new_task(sim.world, TaskKind.MOVE_PALLET, Priority.SWAP, sim.now,
                          pallet_id='P1', from_slot='CELL_1', to_slot='SHIP_1',
                          target_state=P.AT_DRAIN, zone_id=Z1)


def _kinds(ds):
    return [(d.kind, d.task_id, d.serial) for d in ds if d.kind in (D.ASSIGN, D.STOP_CHARGING)]


def test_issue_266_idle_robot_takes_swap_and_charging_robot_keeps_charging():
    sim = Sim()
    _two_robots(sim)                                  # amr_1 충전 중 45 %, amr_2 놂 90 %
    t = _pending_drain(sim)
    assert _kinds(decide(sim.world, sim.now, PRM)) == [(D.ASSIGN, t.task_id, 'amr_2')]


def test_issue_266_charging_robot_still_interrupted_when_other_is_busy():
    sim = Sim()
    _two_robots(sim)
    sim.world.amrs['amr_2'].estop = True              # amr_2는 지금 못 맡음
    _pending_drain(sim)
    assert _kinds(decide(sim.world, sim.now, PRM)) == [(D.STOP_CHARGING, '', 'amr_1')]


def test_issue_266_one_swap_stops_only_one_charging_robot():
    sim = Sim()
    _two_robots(sim, amr2='charging')                 # 둘 다 충전 중
    _pending_drain(sim)
    assert _kinds(decide(sim.world, sim.now, PRM)) == [(D.STOP_CHARGING, '', 'amr_1')]


def test_two_idle_robots_never_get_the_same_task():
    """#266을 고치며 같은 곳에서 찾은 것: 놀던 로봇 2대가 한 작업을 함께 받아 노드가 죽던 것."""
    sim = Sim()
    _two_robots(sim, amr1_charging=False)
    w = sim.world
    one = tasks.new_task(w, TaskKind.MOVE_PALLET, Priority.RETURN_EMPTY, sim.now,
                         pallet_id='P3', from_slot='STORE_1', to_slot='SHIP_2',
                         target_state=P.EMPTY_READY)
    ds = decide(w, sim.now, PRM)
    assert _kinds(ds) == [(D.ASSIGN, one.task_id, 'amr_1')]
    apply(w, ds, sim.now, PRM)                        # 예외 없음
    two = tasks.new_task(w, TaskKind.MOVE_PALLET, Priority.RETURN_EMPTY, sim.now,
                         pallet_id='P4', from_slot='STORE_2', to_slot='SHIP_1',
                         target_state=P.EMPTY_READY)
    three = tasks.new_task(w, TaskKind.GO_TO, Priority.PARK, sim.now, to_slot='PARK')
    w.amrs['amr_1'].last_seen_ns = w.amrs['amr_2'].last_seen_ns = sim.now
    assert _kinds(decide(w, sim.now, PRM)) == [(D.ASSIGN, two.task_id, 'amr_2')]
    assert three.state == T.PENDING                   # 로봇마다 한 tick에 1건


# ---- A 요청 E-24·E-27 (2026-12-13) ----

def test_renew_with_lease_e_released_is_refused_e24():
    sim = Sim()
    w = sim.world
    old = sim.arm_lease
    later = sim.lock.lease_until_ns + SEC
    w.arm.last_seen_ns = w.amrs['amr_1'].last_seen_ns = later
    apply(w, decide(w, later, PRM), later, PRM)                 # E가 만료로 풂
    assert sim.lock.holder == Holder.NONE
    r = zonelock.acquire(w, Z1, Holder.ARM, '', old, later, PRM.lease_ns)
    assert not r.granted and r.reason == 'LEASE_MISMATCH'       # 옛 번호 갱신 → 새 임대 아님
    r = zonelock.acquire(w, Z1, Holder.ARM, '', '', later, PRM.lease_ns)
    assert r.granted and r.lease_id != old                      # 번호 없이 다시 잡기는 됨


def test_unknown_lease_on_free_zone_still_granted_e24():
    sim = Sim(arm_holds_lock=False)
    r = zonelock.acquire(sim.world, Z2, Holder.ARM, '', 'L77', sim.now, PRM.lease_ns)
    assert r.granted                     # E를 새로 켜 모르는 번호: 구역 안일 수 있어 예전처럼 줌


def test_standby_not_activated_while_amr_holds_its_zone_e27():
    sim = Sim()
    sim.robot_ok = False
    w = sim.world
    assert zonelock.grant_to_amr(w, Z2, 'amr_1', sim.now, PRM.lease_ns).granted
    sim.count('P1', 10)
    sim.count('P1', 10, 'BOLT_B')
    sim.tick()
    assert w.pallets['P2'].state == P.STAGED and not w.place_table['BOLT_A'].active
    zonelock.force_release(sim.zone(Z2))                        # 로봇이 구역을 놓음
    sim.tick()
    assert w.pallets['P2'].state == P.ACTIVE and w.place_table['BOLT_A'].active


# ---- EA-14: 파레트는 처음 셀로만 되돌림 (2026-12-13) ----

def test_empty_pallet_returns_only_to_its_home_cell_ea14():
    w = build_world(load_config(CONFIG_DIR.parent / 'config_warehouse'))
    w.agent.mode = AgentMode.RUNNING
    w.arm.last_seen_ns = 10 * SEC
    assert (w.pallets['P1'].home_cell, w.pallets['P2'].home_cell) == ('CELL_1', 'CELL_2')
    for pid in ('P1', 'P2'):
        w.pallets[pid].state = P.EMPTY_READY
    tasks_mod_move(w, 'P1', 'CELL_1', 'SHIP_2')        # 12/13 실행: 안쪽에 P1, 바깥에 P2
    tasks_mod_move(w, 'P2', 'CELL_2', 'SHIP_1')
    fills = [(d.task.pallet_id, d.task.to_slot) for d in decide(w, 10 * SEC, PRM)
             if d.kind == D.CREATE_TASK and d.task.plan_id.startswith('FILL/')]
    assert fills == [('P2', 'CELL_2')]                  # 셀 1로 보내지 않음(뒤집혀 놓임)


def test_pallet_without_home_cell_fills_any_cell_ea14():
    sim = Sim()                                         # 기본 설정: P3·P4는 보관 자리에서 시작
    assert sim.world.pallets['P3'].home_cell == ''
    assert sim.world.pallets['P1'].home_cell == 'CELL_1'


# ---- D-21: 창고 판 대기 자리 PARK_A·PARK_B (A 결정 2026-12-13, A 반영 2026-12-15) ----

def test_warehouse_idle_robot_parks_at_park_a_d21():
    """창고 판에서 교대 구역 자리에 서서 할 일 없는 로봇은 충전소가 아니라 D 배치의 첫 대기 자리 PARK_A로 간다."""
    w = build_world(load_config(CONFIG_DIR.parent / 'config_warehouse'))
    w.agent.mode = AgentMode.RUNNING
    w.arm.last_seen_ns = 10 * SEC
    cell = w.slots['CELL_2']
    w.amrs['amr_1'] = AmrView('amr_1', connection='ONLINE', localized=True, soc=90.0, x=cell.x, y=cell.y,
                              last_node_id=cell.vda_node_id, last_seen_ns=10 * SEC)

    parks = [s.slot_id for s in w.slots.values() if s.kind == SlotKind.PARK]
    goes = [(d.task.to_slot, d.task.priority, d.task.robot) for d in decide(w, 10 * SEC, PRM)
            if d.kind == D.CREATE_TASK and d.task.kind == TaskKind.GO_TO]

    assert parks == ['PARK_A', 'PARK_B'] and 'PARK' not in w.slots
    assert goes == [('PARK_A', Priority.PARK, 'amr_1')]
