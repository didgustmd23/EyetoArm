"""파레트 등록부·자리·놓을 상자 표 시험 (E 상세설계 §4.4·§4.5·§4.7, 작업계획 12/3).

12/2 팀 회의(A 상세설계 §12.3): 파레트 하나에 볼트 A·B 상자 둘, 셀 앞자리 둘(CELL_1·CELL_2),
너트는 운반하지 않음(CELL_NUT 상자 하나짜리 파레트 PN). 자리 이름은 D layout.yaml.
"""

from pathlib import Path

import pytest

from central_agent.config import load_config
from central_agent.model import ArmView, AmrView, CountUpdate, Fill, PalletState as S, Slot
from central_agent.registry import (
    CountReason, RegistryError, apply_count, build_world, drop_from_robot, empty_in_place, empty_on_robot,
    pallet_fill, place_table_entries, put_on_slot, release_slot, reserve_slot, set_max_count,
    set_state, take_onto_robot,
)

CONFIG_DIR = Path(__file__).resolve().parent.parent / 'config'


@pytest.fixture
def world():
    # 시작: P1 = CELL_1 ACTIVE(볼트 A·B), P2 = CELL_2 STAGED(대기), P3·P4 = STORE_1·2 EMPTY_READY,
    #       PN = CELL_NUT ACTIVE(너트 상자, 옮기지 않음)
    return build_world(load_config(CONFIG_DIR))


def cnt(world, pallet_id, count, seq, pc='BOLT_A', gen=None, job='J1', epoch=1):
    b = world.pallets[pallet_id].bins[pc]
    g = world.place_table[pc].generation if gen is None else gen
    return apply_count(world, CountUpdate(b.bin_id, pc, count, seq, g,
                                          sort_job_id=job, run_epoch=epoch))


def count(world, pallet_id, pc='BOLT_A'):
    return world.pallets[pallet_id].bins[pc].count


def to_drain(world, pallet_id, slot='SHIP_1'):
    """꽉 찬 쓰는 파레트를 표에서 내리고 출하장에 내림."""
    set_state(world, pallet_id, S.FULL_WAITING)
    take_onto_robot(world, pallet_id, 'amr_1')
    drop_from_robot(world, pallet_id, slot, S.AT_DRAIN)


# ---- 시작 상태 ----

def test_build_world_initial_state(world):
    p = world.pallets
    assert [p[i].state for i in ('P1', 'P2', 'P3', 'P4', 'PN')] == [
        S.ACTIVE, S.STAGED, S.EMPTY_READY, S.EMPTY_READY, S.ACTIVE]
    assert list(p['P1'].bins) == ['BOLT_A', 'BOLT_B'] and list(p['PN'].bins) == ['NUT']
    entries = place_table_entries(world)
    assert [e.part_class for e in entries] == ['BOLT_A', 'BOLT_B', 'NUT']
    assert all(e.active and e.generation == 1 for e in entries)
    assert (entries[0].bin_id, entries[0].pallet_id, entries[0].slot_id) == (
        'P1/sort_bin_bolt_a', 'P1', 'CELL_1')
    assert (entries[1].bin_id, entries[1].pallet_id) == ('P1/sort_bin_bolt_b', 'P1')
    assert (entries[2].bin_id, entries[2].slot_id) == ('PN/sort_bin_nut', 'CELL_NUT')
    assert world.slots['STORE_1'].occupied_by == 'P3'
    assert set(world.zone_locks) == {'HZ_CELL_1', 'HZ_CELL_2'}
    assert world.slots['CELL_1'].zone_id == 'HZ_CELL_1' and not world.slots['CELL_NUT'].transport
    assert world.agent.auto_recovery is False


# ---- 개수 반영 ----

def test_count_overwrites_cumulative_value(world):
    assert cnt(world, 'P1', 1, 1).applied
    assert cnt(world, 'P1', 2, 2).applied
    b = world.pallets['P1'].bins['BOLT_A']
    assert (b.count, b.count_seq) == (2, 2)      # 더하지 않고 C 누적값으로 덮어씀
    assert count(world, 'P1', 'BOLT_B') == 0      # 같은 파레트의 다른 상자는 따로


def test_duplicate_seq_ignored_quietly(world):
    cnt(world, 'P1', 1, 1)
    r = cnt(world, 'P1', 1, 1)
    assert not r.applied and r.reason == CountReason.OLD_SEQ and not r.anomaly


def test_out_of_order_seq_ignored(world):
    assert cnt(world, 'P1', 5, 5).applied
    r = cnt(world, 'P1', 3, 3)                  # 늦게 도착한 옛 값
    assert r.reason == CountReason.OLD_SEQ
    assert count(world, 'P1') == 5


def test_seq_shared_across_bins(world):
    # seq는 C 실행 관리자 하나가 모든 상자에 이어서 센다(너트 공급기 포함).
    assert cnt(world, 'P1', 1, 1).applied
    assert cnt(world, 'PN', 1, 2, pc='NUT').applied
    assert cnt(world, 'P1', 1, 2, pc='BOLT_B').reason == CountReason.OLD_SEQ


def test_new_run_continues_seq(world):
    # A 결정(E-08): C가 다시 시작해도 count·seq를 이어서 냄 → 실행이 바뀌어도 seq를 되돌리지 않음
    cnt(world, 'P1', 3, 10, epoch=1)
    assert cnt(world, 'P1', 4, 11, epoch=2).applied
    assert cnt(world, 'P1', 5, 1, epoch=3).reason == CountReason.OLD_SEQ


def test_late_message_from_old_run_is_dropped(world):
    # A 요청 E-01 재현: run_epoch 2의 seq 1·2 뒤 run_epoch 1의 seq 10·count 9 → 버림
    assert cnt(world, 'P1', 1, 1, epoch=2).applied
    assert cnt(world, 'P1', 2, 2, epoch=2).applied
    r = cnt(world, 'P1', 9, 10, epoch=1)
    assert not r.applied and r.reason == CountReason.OLD_RUN and r.anomaly
    assert count(world, 'P1') == 2
    assert world.last_count_seq == 2                 # 옛 실행 메시지는 seq도 건드리지 않음
    assert cnt(world, 'P1', 3, 3, epoch=2).applied


def test_count_for_inactive_bin_is_anomaly(world):
    r = cnt(world, 'P2', 1, 1)                  # 셀의 대기 파레트(STAGED)
    assert not r.applied and r.reason == CountReason.NOT_ACTIVE and r.anomaly
    assert count(world, 'P2') == 0


def test_count_with_old_generation_is_anomaly(world):
    r = cnt(world, 'P1', 1, 1, gen=0)
    assert r.reason == CountReason.OLD_GENERATION and r.anomaly


def test_unknown_bin_and_class_mismatch(world):
    r = apply_count(world, CountUpdate('P9/sort_bin_bolt_a', 'BOLT_A', 1, 1, 1))
    assert r.reason == CountReason.UNKNOWN_BIN
    r = apply_count(world, CountUpdate('P1/sort_bin_bolt_a', 'BOLT_B', 1, 2, 1))
    assert r.reason == CountReason.CLASS_MISMATCH


def test_count_going_down_is_anomaly(world):
    cnt(world, 'P1', 4, 1)
    r = cnt(world, 'P1', 3, 2)
    assert r.reason == CountReason.COUNT_WENT_DOWN and count(world, 'P1') == 4


# ---- 채움 정도 ----

@pytest.mark.parametrize('n,fill', [(0, Fill.NORMAL), (6, Fill.NORMAL), (7, Fill.NEAR_FULL),
                                    (9, Fill.NEAR_FULL), (10, Fill.FULL), (12, Fill.FULL)])
def test_fill_boundaries_default_10(world, n, fill):
    # 최대 10(팀 회의 2026-12-01), 꽉 참에 가까움 7(담당자 D 값 전 임시: 10 - 3)
    cnt(world, 'P1', n, 1)
    assert pallet_fill(world, 'P1') == fill


def test_pallet_fill_is_fullest_bin(world):
    # 12/2 팀 회의 ⓑ: 볼트 A·B 중 하나라도 차면 파레트째 바꿈
    cnt(world, 'P1', 2, 1, pc='BOLT_A')
    cnt(world, 'P1', 10, 2, pc='BOLT_B')
    assert pallet_fill(world, 'P1') == Fill.FULL


def test_fill_change_reported(world):
    r = cnt(world, 'P1', 6, 1)
    assert r.applied and not r.fill_changed
    r = cnt(world, 'P1', 7, 2)
    assert r.fill_changed and (r.fill_before, r.fill_after) == (Fill.NORMAL, Fill.NEAR_FULL)


def test_deactivate_takes_both_bolt_classes_off_the_table(world):
    # ⓑ: 파레트를 내리면 볼트 A·B 두 종류가 함께 내려가고 두 세대가 함께 오름. 너트는 그대로
    cnt(world, 'P1', 10, 1)
    set_state(world, 'P1', S.FULL_WAITING)
    t = world.place_table
    assert [(t[pc].active, t[pc].generation) for pc in ('BOLT_A', 'BOLT_B', 'NUT')] == [
        (False, 2), (False, 2), (True, 1)]
    set_state(world, 'P2', S.ACTIVE)                        # 셀의 대기 파레트로 넘김
    assert [(t[pc].pallet_id, t[pc].slot_id, t[pc].generation) for pc in ('BOLT_A', 'BOLT_B')] \
        == [('P2', 'CELL_2', 3)] * 2
    assert cnt(world, 'P2', 1, 2, pc='BOLT_B').applied
    assert cnt(world, 'PN', 1, 3, pc='NUT').applied          # 너트 세대는 그대로


def test_set_max_count(world):
    assert set_max_count(world, 'NUT', 20) is None
    th = world.thresholds['NUT']
    assert (th.max_count, th.near_full_count) == (20, 17)
    assert set_max_count(world, 'BOLT_A', 0) == 'BAD_VALUE'
    assert set_max_count(world, 'SCREW', 5) == 'UNKNOWN_PART_CLASS'
    world.thresholds['BOLT_B'].upper_limit = 12          # 담당자 D 상한
    assert set_max_count(world, 'BOLT_B', 13) == 'OVER_LIMIT'
    cnt(world, 'P1', 5, 1)
    set_max_count(world, 'BOLT_A', 5)                    # 지금 개수 이하로 내리면 바로 FULL
    assert pallet_fill(world, 'P1') == Fill.FULL


# ---- 상태 전이·세대 ----

def test_full_swap_flow_generation_changes_only_on_active(world):
    """§5.3 교체(셀 앞자리 둘): P1(꽉 참) → 출하장, 대기 P2를 올림, 빈 P3 → 빈 CELL_1에 대기."""
    cnt(world, 'P1', 10, 1)
    gen = lambda: world.place_table['BOLT_A'].generation  # noqa: E731
    set_state(world, 'P1', S.FULL_WAITING)
    assert gen() == 2 and not world.place_table['BOLT_A'].active
    set_state(world, 'P2', S.ACTIVE)
    assert gen() == 3 and world.pallets['P2'].bins['BOLT_A'].place_table_generation == 3
    take_onto_robot(world, 'P1', 'amr_1')
    assert world.slots['CELL_1'].occupied_by is None
    drop_from_robot(world, 'P1', 'SHIP_2', S.AT_DRAIN)
    take_onto_robot(world, 'P3', 'amr_1')
    drop_from_robot(world, 'P3', 'CELL_1', S.STAGED)        # 빈 셀에 대기 파레트
    assert gen() == 3
    set_state(world, 'P1', S.EMPTIED)
    assert count(world, 'P1') == 0
    set_state(world, 'P1', S.EMPTY_READY)
    assert world.place_table['NUT'].generation == 1          # 너트는 그대로
    assert cnt(world, 'P2', 1, 2).applied
    assert cnt(world, 'P1', 11, 3, gen=2).reason == CountReason.NOT_ACTIVE


@pytest.mark.parametrize('pallet,new', [('P1', S.AT_DRAIN), ('P1', S.EMPTY_READY),
                                        ('P3', S.EMPTIED), ('P3', S.FULL_WAITING)])
def test_invalid_transition_raises(world, pallet, new):
    with pytest.raises(RegistryError, match='허용되지 않음'):
        set_state(world, pallet, new)


def test_activate_rules(world):
    with pytest.raises(RegistryError, match=r'STORE_1\(STORE\) 자리에 둘 수 없음'):
        set_state(world, 'P3', S.ACTIVE)                 # STORE 자리
    with pytest.raises(RegistryError, match='이미 ACTIVE 파레트 P1'):
        set_state(world, 'P2', S.ACTIVE)                 # 볼트에 쓰는 파레트는 하나
    cnt(world, 'P1', 3, 1)
    set_state(world, 'P1', S.FULL_WAITING)
    with pytest.raises(RegistryError, match='허용되지 않음'):
        set_state(world, 'P1', S.ACTIVE)                 # 교체 취소로 찬 상자를 다시 올리지 않음
    take_onto_robot(world, 'P1', 'amr_1')
    with pytest.raises(RegistryError, match='들어가지 않는 자리'):
        drop_from_robot(world, 'P1', 'CELL_NUT', S.STAGED)       # 너트 셀(transport: false)
    drop_from_robot(world, 'P1', 'SHIP_1', S.AT_DRAIN)
    set_state(world, 'P1', S.EMPTIED)
    set_state(world, 'P1', S.EMPTY_READY)
    take_onto_robot(world, 'P1', 'amr_1')
    drop_from_robot(world, 'P1', 'CELL_1', S.ACTIVE)            # 비운 뒤에는 다시 ACTIVE 가능
    assert world.place_table['BOLT_A'].generation == 3


def test_two_active_same_class_rejected(world):
    cnt(world, 'P1', 10, 1)
    to_drain(world, 'P1')
    set_state(world, 'P2', S.ACTIVE)
    take_onto_robot(world, 'P3', 'amr_1')
    with pytest.raises(RegistryError, match='이미 ACTIVE'):
        drop_from_robot(world, 'P3', 'CELL_1', S.ACTIVE)        # P2가 볼트를 받는 중
    assert world.pallets['P3'].on_robot == 'amr_1'             # 실패하면 되돌림


def test_fixed_nut_bin_is_emptied_in_place(world):
    # N3(회의 #21): 너트 상자는 옮기지 않고 사람이 비운 뒤 「개수 0」 → 세대 +1, 다시 0부터
    cnt(world, 'PN', 10, 1, pc='NUT')
    set_state(world, 'PN', S.FULL_WAITING)
    assert not world.place_table['NUT'].active
    with pytest.raises(RegistryError, match='옮기는 자리'):
        empty_in_place(world, 'P1')
    empty_in_place(world, 'PN')
    e = world.place_table['NUT']
    assert (world.pallets['PN'].state, count(world, 'PN', 'NUT'), e.active, e.generation) == (
        S.ACTIVE, 0, True, 3)
    assert cnt(world, 'PN', 1, 2, pc='NUT').applied
    empty_in_place(world, 'PN')                       # 차기 전에도 비울 수 있음
    assert (count(world, 'PN', 'NUT'), e.generation) == (0, 5)
    with pytest.raises(RegistryError, match='들 수 없음|IN_TRANSIT'):
        take_onto_robot(world, 'PN', 'amr_1')


# ---- 자리 ----

def test_slot_double_reservation_rejected(world):
    reserve_slot(world, 'SHIP_1', 'T1')
    reserve_slot(world, 'SHIP_1', 'T1')                  # 같은 작업은 그대로
    with pytest.raises(RegistryError, match='T1'):
        reserve_slot(world, 'SHIP_1', 'T2')
    with pytest.raises(RegistryError, match='P3'):
        reserve_slot(world, 'STORE_1', 'T3')             # 파레트가 있는 자리
    release_slot(world, 'SHIP_1', 'T2')                  # 남의 예약은 풀지 않음
    assert world.slots['SHIP_1'].reserved_by == 'T1'


def test_drop_on_reserved_slot_needs_same_task(world):
    cnt(world, 'P1', 10, 1)
    set_state(world, 'P1', S.FULL_WAITING)
    reserve_slot(world, 'SHIP_1', 'T1')
    take_onto_robot(world, 'P1', 'amr_1')
    with pytest.raises(RegistryError, match='예약'):
        drop_from_robot(world, 'P1', 'SHIP_1', S.AT_DRAIN, task_id='T2')
    drop_from_robot(world, 'P1', 'SHIP_1', S.AT_DRAIN, task_id='T1')
    s = world.slots['SHIP_1']
    assert (s.occupied_by, s.reserved_by) == ('P1', None)


def test_one_pallet_per_slot_and_robot(world):
    with pytest.raises(RegistryError, match='이미'):
        put_on_slot(world, 'P3', 'STORE_2')              # P3은 이미 STORE_1에
    take_onto_robot(world, 'P3', 'amr_1')
    with pytest.raises(RegistryError, match='이미 파레트'):
        take_onto_robot(world, 'P4', 'amr_1')
    with pytest.raises(RegistryError, match='이미 P4'):
        drop_from_robot(world, 'P3', 'STORE_2', S.EMPTY_READY)


# ---- 사본 오래됨 ----

def test_views_stale():
    arm = ArmView()
    assert arm.is_stale(now_ns=0, limit_ns=3_000_000_000)          # 한 번도 못 받음
    arm.last_seen_ns = 1_000_000_000
    assert not arm.is_stale(4_000_000_000, 3_000_000_000)
    assert arm.is_stale(4_000_000_001, 3_000_000_000)
    amr = AmrView('amr_1', last_seen_ns=0)
    assert not amr.is_stale(3_000_000_000, 3_000_000_000)


# ---- 담당자 A 코드 검토 요청 (A 협업 요청 §9 E-02~E-05) ----

def test_failed_drop_keeps_reservation(world):
    # E-02 재현: T1이 예약한 자리에 내리다 상태 단계에서 실패 → 예약은 T1로 남아야 함
    cnt(world, 'P1', 10, 1)
    to_drain(world, 'P1')
    set_state(world, 'P2', S.ACTIVE)
    reserve_slot(world, 'CELL_1', 'T1')
    cnt(world, 'P2', 3, 2)
    set_state(world, 'P2', S.FULL_WAITING)
    take_onto_robot(world, 'P2', 'amr_1')            # 찬 파레트(개수 3)
    with pytest.raises(RegistryError):
        drop_from_robot(world, 'P2', 'CELL_1', S.STAGED, task_id='T1')
    s = world.slots['CELL_1']
    assert (s.reserved_by, s.occupied_by) == ('T1', None)
    p = world.pallets['P2']
    assert (p.on_robot, p.slot_id, p.state) == ('amr_1', None, S.IN_TRANSIT)   # 아무것도 안 바뀜


def test_full_pallet_cannot_become_empty_state(world):
    # E-03 재현: 개수 10인 파레트를 CELL 자리에 EMPTY_READY로 내리기 → 거부
    cnt(world, 'P1', 10, 1)
    set_state(world, 'P1', S.FULL_WAITING)
    take_onto_robot(world, 'P1', 'amr_1')
    with pytest.raises(RegistryError, match='둘 수 없음'):
        drop_from_robot(world, 'P1', 'CELL_1', S.EMPTY_READY)
    world.slots['STORE_9'] = Slot('STORE_9', 'STORE', 'STORE_9')
    with pytest.raises(RegistryError, match='빈 상자만'):
        drop_from_robot(world, 'P1', 'STORE_9', S.EMPTY_READY)        # 자리는 맞아도 찬 상자


@pytest.mark.parametrize('slot,state', [('STORE_2', S.AT_DRAIN), ('SHIP_1', S.STAGED),
                                        ('STORE_2', S.ACTIVE), ('SHIP_1', S.FULL_WAITING)])
def test_state_must_match_slot_kind(world, slot, state):
    # E-03: 상태별 자리 종류 표(AT_DRAIN은 DRAIN, STAGED는 STAGE·CELL, ACTIVE·FULL_WAITING은 CELL)
    if world.slots[slot].occupied_by:
        world.pallets[world.slots[slot].occupied_by].slot_id = None
        world.slots[slot].occupied_by = None
    take_onto_robot(world, 'P3', 'amr_1')
    with pytest.raises(RegistryError, match='둘 수 없음'):
        drop_from_robot(world, 'P3', slot, state)
    assert world.pallets['P3'].on_robot == 'amr_1'


def test_max_count_change_keeps_d_value(world):
    # E-04 재현: D 값 7·최대 10 → 최대 5 → 다시 10 → 7로 돌아와야 함
    th = world.thresholds['NUT']
    th.d_near_full, th.near_full_from_d, th.near_full_count = 7, True, 7
    set_max_count(world, 'NUT', 5)
    assert th.near_full_count == 5
    set_max_count(world, 'NUT', 10)
    assert th.near_full_count == 7


def test_small_max_count_keeps_empty_bin_normal(world):
    # E-05 재현: 너트 최대 3 → 빈 너트 상자는 NORMAL
    set_max_count(world, 'NUT', 3)
    assert world.thresholds['NUT'].near_full_count == 1
    assert pallet_fill(world, 'PN') == Fill.NORMAL
    cnt(world, 'PN', 1, 1, pc='NUT')
    assert pallet_fill(world, 'PN') == Fill.NEAR_FULL


# ---- BA-24 안 2: 로봇 위에서 비우기 ----

def test_empty_on_robot_zeroes_counts_and_keeps_in_transit(world):
    """로봇이 든 채 비운 파레트는 개수·순번만 0, 상태는 IN_TRANSIT·로봇 위 그대로."""
    world.pallets['P1'].bins['BOLT_A'].count = world.pallets['P1'].bins['BOLT_A'].count_seq = 7
    set_state(world, 'P1', S.FULL_WAITING)                # 꽉 차서 표에서 내린 파레트를 듦
    take_onto_robot(world, 'P1', 'amr_1')
    empty_on_robot(world, 'P1')
    p = world.pallets['P1']
    assert (p.state, p.on_robot, p.slot_id) == (S.IN_TRANSIT, 'amr_1', None)
    assert all((b.count, b.count_seq) == (0, 0) for b in p.bins.values()) and p.empty


def test_empty_on_robot_rejects_pallet_on_slot(world):
    """자리에 놓인 파레트는 든 채 비우기로 비울 수 없음(아무것도 바꾸지 않음)."""
    world.pallets['P1'].bins['BOLT_A'].count = 7
    with pytest.raises(RegistryError, match='로봇 위 IN_TRANSIT'):
        empty_on_robot(world, 'P1')
    assert world.pallets['P1'].bins['BOLT_A'].count == 7
