"""가짜 상대 시험과 E 단독 한 바퀴 (작업계획 12/5·12/6 시나리오 S1·S2·S3).

E(AgentCore)와 가짜 이동 로봇(FakeAmr)·가짜 분류 팔(FakeSorter)을 MQTT·ROS 없이 메모리에서
이어 붙여, 노드가 하는 일(메시지 전달)을 그대로 흉내 낸다.
"""

import json
from pathlib import Path

import pytest

from central_agent.config import load_config
from central_agent.core import AgentCore
from central_agent.model import PalletState as P, TaskState as T
from central_agent.registry import build_world
from central_agent.tools.fake_amr import FakeAmr, Settings, nodes_from_config
from central_agent.tools.fake_bin_counts import FakeSorter
from central_agent.tools.scenarios import start_config, start_world

CONFIG_DIR = Path(__file__).resolve().parent.parent / 'config'
SEC = 1_000_000_000
WALL0 = 1796187600.0


class Loop:
    """1 s마다: 가짜 분류 팔 → E 입력, 가짜 로봇 1 s 진행 → E 입력, E tick → 가짜 상대에 전달."""

    def __init__(self, classes=('BOLT_A',), interval_s=1.0, sorter=None, advisor=None, log=None,
                 empty_cells=(), full_pallets=(), **amr_kw):
        # 시작 배치(S10): 비울 셀의 파레트는 설정에서 빼고(재시작 때도 같은 설정), 꽉 찬 파레트는 세계에서 채움
        self.cfg = start_config(load_config(CONFIG_DIR), tuple(empty_cells))
        self.core = AgentCore(self.cfg, start_world(self.cfg, tuple(full_pallets)), log=log,
                              advisor=advisor)
        # 로봇은 대기 자리 node에서 시작(E-18: 할 일 없는 로봇은 어디 있든 대기 자리로 가므로,
        # 지도에 없는 기본 node 'n_park'에서 시작하면 첫 일보다 대기 자리 이동이 먼저 생김)
        amr_kw.setdefault('start_node', 'PARK')
        self.amr = FakeAmr(Settings(nodes=nodes_from_config(str(CONFIG_DIR)), drive_s=2.0,
                                    action_s=1.0, **amr_kw))
        self.sorter = FakeSorter(classes, interval_s, **(sorter or {}))
        self.t = 0
        self.amr_alive = True
        self.events: list[str] = []
        self.orders: list[dict] = []

    def run(self, seconds: int, until=None) -> None:
        for _ in range(seconds):
            self.t += 1
            now, wall = self.t * SEC, WALL0 + self.t
            self.sorter.on_place_table(self.core.place_table(now)['entries'])
            for c in self.sorter.tick(float(self.t)):
                self.core.on_bin_count(c)
            self.core.on_get_run(self.sorter.get_run(), now)
            if self.amr_alive:
                self.amr.step(1.0)
                assert self.core.on_vda('vda5050/v3/eyetoarm/amr_1/state',
                                        self.amr.state(wall), now) == ''
            out = self.core.tick(now, wall)
            self.events += out.events
            for topic, msg in out.mqtt:
                if not self.amr_alive:
                    continue
                if topic.endswith('/order'):
                    self.orders.append(msg)
                    self.amr.on_order(msg)
                elif topic.endswith('/instantActions'):
                    self.amr.on_instant_actions(msg)
            if out.sort_plan:
                assert self.sorter.on_set_sort_plan(out.sort_plan) == (True, '')
            for req in out.recover_run:
                ok, why = self.sorter.recover_run(req['lock_id'], req['initiator'])
                self.events.append(self.core.on_recover_result(req['key'], ok, why))
            if until is not None and until(self):
                return

    def restart_agent(self):
        """E 재시작: 저장한 상태로 새 E를 만들고 복원(가짜 상대는 그대로 돎)."""
        data, old = self.core.state_snapshot(), self.core
        self.core = AgentCore(self.cfg, build_world(self.cfg), old.log)
        self.restore_note = self.core.restore_from(data, self.t * SEC)

    def kill_amr(self):
        """가짜 로봇 강제 종료: state가 끊기고 브로커가 last will(CONNECTION_BROKEN)을 냄."""
        self.amr_alive = False
        will = self.amr.connection(WALL0 + self.t, 'CONNECTION_BROKEN')
        assert self.core.on_vda('vda5050/v3/eyetoarm/amr_1/connection', will,
                                self.t * SEC) == ''

    def cmd(self, command, **kw):
        return self.core.on_command({'request_id': '', 'command': command, **kw},
                                    self.t * SEC, WALL0 + self.t)

    @property
    def world(self):
        return self.core.world


def swapped(loop):
    """교체 한 바퀴: P1이 출하장에서 든 채 비워진 뒤, 출하장에서 출발한 작업으로 셀이나 보관 자리에 내려짐(BA-24 안 2)."""
    p1 = loop.world.pallets['P1']
    back = any(t.pallet_id == 'P1' and t.state == T.SUCCEEDED and t.from_slot.startswith('SHIP')
               for t in loop.world.tasks.values())
    return back and p1.on_robot is None and p1.slot_id is not None \
        and not p1.slot_id.startswith('SHIP')


# ---- 가짜 상대 단독 ----

def test_fake_sorter_counts_resets_on_new_bin_and_holds():
    s = FakeSorter(('BOLT_A',), 1.0)
    s.on_place_table([{'part_class': 'BOLT_A', 'active': True, 'generation': 1, 'bin_id': 'P1/b'}])
    got = [c for t in range(1, 5) for c in s.tick(float(t))]
    assert [(c['count'], c['seq']) for c in got] == [(1, 1), (2, 2), (3, 3)]
    s.on_set_sort_plan([{'part_class': 'BOLT_A', 'action': 'HOLD'}])
    assert s.tick(10.0) == []                                  # HOLD: 세지 않음
    s.on_set_sort_plan([{'part_class': 'BOLT_A', 'action': 'PLACE'}])
    s.on_place_table([{'part_class': 'BOLT_A', 'active': True, 'generation': 3, 'bin_id': 'P4/b'}])
    c = s.tick(11.0)[0]
    assert (c['bin_id'], c['count'], c['seq'], c['place_table_generation']) == ('P4/b', 1, 4, 3)


def test_fake_amr_rejects_second_order_and_unknown_node():
    amr = FakeAmr(Settings(nodes={'a': (0, 0), 'b': (1, 0)}, start_node='a'))
    order = {'orderId': 'T1#1', 'nodes': [{'nodeId': 'b', 'sequenceId': 0, 'released': True,
                                           'actions': []}]}
    amr.on_order(order)
    amr.on_order({**order, 'orderId': 'T2#1'})
    st = amr.state(WALL0)
    assert st['orderId'] == 'T1#1'
    assert st['errors'][-1]['errorType'] == 'OTHER_ORDER_ACTIVE'
    assert st['errors'][-1]['errorReferences'][0]['referenceValue'] == 'T2#1'
    amr.step(10)
    amr.on_order({**order, 'orderId': 'T3#1', 'nodes': [{**order['nodes'][0], 'nodeId': 'z'}]})
    assert amr.state(WALL0)['errors'][-1]['errorType'] == 'NO_ROUTE_TO_TARGET'


def test_fake_amr_state_passes_robot_side_order_check_shape():
    """가짜 로봇 state의 필수 필드가 E가 요구하는 것(vda.STATE_REQUIRED)을 모두 가짐."""
    from central_agent.vda import STATE_REQUIRED
    st = FakeAmr(Settings(nodes={'n_park': (0, 0)})).state(WALL0)
    assert set(STATE_REQUIRED) <= st.keys()


# ---- E 단독 한 바퀴 ----

def test_s1_full_bin_swap_round_trip():
    """S1(12/2 팀 회의 §12.3, BA-24 안 2): P1 볼트 A 꽉 참 → 같은 tick에 셀 대기 파레트 P2로 넘김(HOLD 없음)
    → 로봇이 P1을 들고 안쪽 출하장 SHIP_2에서 비우기 시간만큼 기다림 → 든 채 빈 CELL_1로 돌려놓음."""
    loop = Loop()
    loop.cmd('START')
    loop.run(60, until=lambda lp: lp.world.tasks.get('T1') and lp.world.tasks['T1'].state == T.SUCCEEDED)
    w = loop.world
    p1 = w.pallets['P1']
    assert (p1.state, p1.on_robot, w.amrs['amr_1'].last_node_id) == (P.IN_TRANSIT, 'amr_1', 'SHIP_2')
    assert w.slots['SHIP_2'].occupied_by is None and w.slots['SHIP_2'].reserved_by is None
    assert p1.bins['BOLT_A'].count == 10                    # 아직 비우는 중
    for pc in ('BOLT_A', 'BOLT_B'):                         # 두 종류가 함께 P2로, 세대 함께 +2
        e = w.place_table[pc]
        assert (e.active, e.pallet_id, e.slot_id, e.generation) == (True, 'P2', 'CELL_2', 3)
    assert not any('HOLD' in e for e in loop.events)        # 대기 파레트가 있어 HOLD 없음
    assert loop.sorter.counts['BOLT_A'] >= 1                # 새 상자(P2)에 다시 세기 시작
    assert w.pallets['P2'].bins['BOLT_A'].count == loop.sorter.counts['BOLT_A']
    assert not [t for t in w.tasks.values() if t.to_slot == 'CELL_1' and t.pallet_id != 'P1']

    loop.run(120, until=swapped)
    assert swapped(loop), loop.events[-10:]
    moves = [(t.pallet_id, t.from_slot, t.to_slot, t.target_state) for t in sorted(
        w.tasks.values(), key=lambda t: int(t.task_id[1:])) if t.state == T.SUCCEEDED]
    assert moves[:2] == [('P1', 'CELL_1', 'SHIP_2', P.AT_DRAIN), ('P1', 'SHIP_2', 'CELL_1', P.STAGED)]
    t1, t2 = w.tasks['T1'], w.tasks['T2']
    assert t2.created_ns - t1.finished_ns >= loop.core.params.drain_wait_ns   # 비우기 시간만큼 기다림
    assert all(b.count == 0 for b in p1.bins.values()) and p1.slot_id == 'CELL_1'
    acts = {o['orderId']: [(n['nodeId'], [a['actionType'] for a in n['actions']]) for n in o['nodes']]
            for o in loop.orders}
    assert acts['T1#1'] == [('CELL_1', ['pick']), ('SHIP_2', [])]   # 출하장에 내리지 않음
    assert acts['T2#1'] == [('CELL_1', ['drop'])]                   # 출하장에서 다시 들지 않음
    assert all(o['version'] == '3.0.0' for o in loop.orders)


def test_s2_pick_fails_once_then_user_retry_finishes_swap():
    """S2: 붙이기 전 실패 → BLOCKED(사용자 결정) → RETRY → 끝까지."""
    loop = Loop(fail='pick', fail_count=1)
    loop.cmd('START')
    loop.run(60, until=lambda lp: any(t.state == T.BLOCKED for t in lp.world.tasks.values()))
    t = next(t for t in loop.world.tasks.values() if t.state == T.BLOCKED)
    assert t.fail_reason == 'ACTION_FAILED' and not t.attached
    assert loop.core.status(loop.t * SEC, 0)['blocked_task_ids'] == [t.task_id]
    assert loop.cmd('RETRY', task_id=t.task_id)['accepted']
    loop.run(150, until=swapped)
    assert swapped(loop)
    assert t.state == T.SUCCEEDED and t.attempts == 2


def test_s3_failure_after_attach_keeps_pallet_on_robot_and_retry_drops():
    """S3: 든 뒤 주행 실패 → 파레트는 로봇 위, BLOCKED(자동 복구 끔), 사용자 RETRY → 같은 로봇이 다시 들지 않고
    출하장까지 가서 든 채 기다림 → 비운 뒤 그 로봇이 drop만 해서 셀에 돌려놓음(2026-12-11, BA-24 안 2)."""
    loop = Loop(fail='drive', fail_count=1)
    loop.cmd('START')
    loop.run(60, until=lambda lp: any(t.state == T.BLOCKED for t in lp.world.tasks.values()))
    t = next(t for t in loop.world.tasks.values() if t.state == T.BLOCKED)
    assert t.fail_reason == 'NODE_UNREACHABLE' and t.attached
    assert loop.world.pallets[t.pallet_id].on_robot == 'amr_1'
    assert loop.cmd('RETRY', task_id=t.task_id)['accepted']
    loop.run(150, until=lambda lp: t.state == T.SUCCEEDED)
    assert t.state == T.SUCCEEDED and t.robot == 'amr_1' and t.attempts == 2
    assert t.keep_load and t.to_slot.startswith('SHIP')
    p = loop.world.pallets[t.pallet_id]
    assert p.on_robot == 'amr_1' and p.slot_id is None        # 출하장에서 든 채 기다림
    retry = [o for o in loop.orders if o['orderId'] == f'{t.task_id}#2'][0]
    assert all(a['actionType'] != 'pick' for n in retry['nodes'] for a in n['actions'])
    loop.run(60, until=swapped)
    assert swapped(loop) and p.on_robot is None and p.slot_id == t.from_slot


@pytest.mark.parametrize('soc', [45.0])
def test_charging_robot_is_interrupted_for_full_swap(soc):
    """충전 중 끼워 넣기(#253): 가짜 로봇이 실제로 stopCharging을 받아 운반한다."""
    loop = Loop(soc=soc, start_node='CHARGER_1')
    loop.amr.charging = True
    loop.world.amr_low['amr_1'] = True
    loop.cmd('START')
    loop.run(150, until=swapped)
    assert swapped(loop)
    assert any('충전 멈춤' in line for line in loop.amr.log)


# ---- #268: 가짜 이동 로봇은 주 루프 한 스레드만 상태를 바꿈 ----

def _orders(i):
    acts = [{'actionId': f'O{i}/a{k}', 'actionType': 'drop', 'blockingType': 'HARD'}
            for k in range(30)]
    return json.dumps({'orderId': f'O{i}', 'nodes': [
        {'nodeId': 'b', 'sequenceId': 0, 'released': True, 'actions': acts},
        {'nodeId': 'c', 'sequenceId': 2, 'released': True, 'actions': acts}]}).encode()


def test_issue_268_messages_wait_for_the_main_loop():
    from central_agent.tools.fake_amr import Runner
    amr = FakeAmr(Settings(nodes={'a': (0, 0), 'b': (1, 0), 'c': (2, 0)}, start_node='a'))
    runner = Runner(amr)
    runner.on_connected()
    runner.on_message('x/order', _orders(1))
    runner.on_message('x/order', b'not json')               # 깨진 메시지는 버림
    assert amr.order_id == '' and amr.log == []             # 받은 스레드에서는 안 바꿈
    out, lines = runner.cycle(0.0, WALL0)
    assert [o[0] for o in out] == ['connection', 'state'] and out[0][1]['connectionState'] == \
        'ONLINE'
    assert amr.order_id == 'O1' and any('O1' in x for x in lines) and amr.log == []


def test_issue_268_no_race_between_mqtt_thread_and_main_loop():
    """이슈 재현(스레드 둘이 잠금 없이) 그대로 부딪혀도 Runner를 거치면 예외가 없음.
    같은 부딪힘을 Runner 없이 하면 5 s에 IndexError 129건(2026-12-02 확인)."""
    import sys
    import threading
    import time
    from central_agent.tools.fake_amr import Runner
    old = sys.getswitchinterval()
    sys.setswitchinterval(1e-6)
    try:
        amr = FakeAmr(Settings(nodes={'a': (0, 0), 'b': (1, 0), 'c': (2, 0)}, start_node='a',
                               drive_s=0.0, action_s=0.0))
        runner, stop, errors = Runner(amr), threading.Event(), []

        def mqtt_thread():
            i = 0
            while not stop.is_set():
                i += 1
                try:
                    runner.on_message('x/order', _orders(i))
                except Exception as e:                 # noqa: BLE001 - 무엇이든 실패로 셈
                    errors.append(repr(e))
        t = threading.Thread(target=mqtt_thread)
        t.start()
        end, n = time.monotonic() + 1.5, 0
        while time.monotonic() < end:
            try:
                runner.cycle(0.001, WALL0)
                n += 1
            except Exception as e:                     # noqa: BLE001
                errors.append(repr(e))
        stop.set()
        t.join()
    finally:
        sys.setswitchinterval(old)
    assert n > 100 and errors == []


def test_fake_amr_starts_at_config_park_node():
    """실제 실행기의 가짜 로봇은 설정의 대기 자리 node에서 시작한다(planner가 보내는 자리와 같음)."""
    from central_agent.tools.fake_amr import park_node
    assert park_node(str(CONFIG_DIR)) == 'PARK'
    assert park_node(str(CONFIG_DIR.parent / 'config_warehouse')) == 'PARK_A'


def test_park_node_start_gets_no_park_order_but_unknown_node_does():
    """지도에 없는 node(예전 n_park)에서 시작하면 E가 대기 자리 GO_TO를 먼저 보내고, 대기 자리에서 시작하면 보내지 않는다."""
    from central_agent.tools.fake_amr import park_node

    def go_tos(start):
        loop = Loop(start_node=start)
        assert loop.cmd('START')['accepted']
        loop.run(5)
        return [t for t in loop.core.world.tasks.values() if t.kind == 'GO_TO']

    assert go_tos('n_park')                                # D2 재현: 첫 order가 대기 자리 GO_TO
    assert go_tos(park_node(str(CONFIG_DIR))) == []
