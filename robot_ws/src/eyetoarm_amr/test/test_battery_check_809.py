"""order 받기 배터리 검사 시험(#809): 모자람·딱 맞음·충전 중·끔·잔량 모름, 창고 판 최악 경로 근거."""
from __future__ import annotations

import itertools
from pathlib import Path

import pytest
import yaml

from eyetoarm_amr import vda_messages as vm
from eyetoarm_amr.battery_check import BatteryCheck, BatteryCheckConfig, RobotPlace, estimate, is_charge_order
from eyetoarm_amr.order_runner import OrderRunner, Ports

from test_aisle_entry_740 import wh_graph
from test_order_runner import ACTION_MAP, Fake
from test_vda_messages import order as vda_order

PKG = Path(__file__).resolve().parents[1]
WH_NODES = PKG / 'config' / 'amr_nodes_warehouse.yaml'
E_AGENT = PKG.parent / 'central_agent' / 'config_warehouse' / 'agent.yaml'

# 창고 판 E가 운반(MOVE_PALLET)으로 오가는 자리
TRANSPORT_SLOTS = ('CELL_1', 'CELL_2', 'SHIP_1', 'SHIP_2')
# E 배정 검사가 보장하는 가장 낮은 잔량 가정(reviewer 지시 #809: 18 %에서 거절되면 안 됨)
E_FLOOR_PERCENT = 18.0


def _yaml(path: Path) -> dict:
    """YAML 파일 하나를 읽는다."""
    return yaml.safe_load(path.read_text(encoding='utf-8'))


def wh_cfg() -> BatteryCheckConfig:
    """창고 판 설정 파일의 배터리 검사 값."""
    p = _yaml(WH_NODES)['/**/vda_connector']['ros__parameters']
    return BatteryCheckConfig(p['battery_check_enabled'], p['battery_check_margin_percent'],
                              p['battery_check_drain_per_meter'], p['battery_check_idle_drain_per_sec'],
                              p['battery_check_speed_mps'], p['battery_check_action_s'],
                              p['battery_check_charger_node'])


def plan(order_id: str, *nodes: tuple[str, list[str]]) -> dict:
    """검사에 필요한 칸만 가진 order: (nodeId, [actionType…]) 차례, 사이에 edge."""
    items, edges = [], []
    for i, (node_id, actions) in enumerate(nodes):
        items.append({'nodeId': node_id, 'sequenceId': 2 * i, 'released': True,
                      'actions': [{'actionType': a} for a in actions]})
        if i:
            edges.append({'edgeId': f'e{i}', 'sequenceId': 2 * i - 1, 'released': True, 'actions': []})
    return {'orderId': order_id, 'nodes': items, 'edges': edges}


def transport(pick: str, drop: str) -> dict:
    """E MOVE_PALLET 모양: 출발 자리 pick → 도착 자리 drop."""
    return plan(f'move_{pick}_{drop}', (pick, ['pick']), (drop, ['drop']))


def checker(remaining, place=RobotPlace(node='CHARGER_1'), cfg=None, logs=None):
    """창고 판 그래프로 만든 검사(기록 줄은 logs에)."""
    logs = [] if logs is None else logs
    return BatteryCheck(wh_graph(), cfg or wh_cfg(), lambda: place, lambda: remaining,
                        info=lambda t: logs.append(('info', t)), warn=lambda t: logs.append(('warn', t)))


# ---------------------------------------------------------------- 계산식

def test_transport_from_charger_counts_legs_docks_and_return():
    """충전소 도킹 → CELL_1 들기 → SHIP_1 내려놓기: 길 + 도킹 0.65 m×2 + 돌아가기, 초는 m÷속도 + 동작×30 s."""
    g = wh_graph()
    cfg = wh_cfg()

    est = estimate(transport('CELL_1', 'SHIP_1'), g, RobotPlace(node='CHARGER_1'), cfg)

    legs = (g.route_length('CHARGER_1', 'PRE_CELL_1') + 0.65 + g.route_length('CELL_1', 'PRE_SHIP_1') + 0.65)
    back = g.route_length('SHIP_1', 'PRE_CHARGER_1') + 0.65
    assert est.return_m == pytest.approx(back)
    assert est.drive_m == pytest.approx(legs + back)
    assert est.dock_actions == 2
    assert est.seconds == pytest.approx(est.drive_m / 0.3 + 2 * 30.0)
    assert est.percent == pytest.approx(est.drive_m * 0.15 + est.seconds * 0.01)
    assert est.need == pytest.approx(est.percent * 1.5)


def test_charge_order_has_no_return_share():
    """충전소에서 끝나는 order는 돌아가기 몫 0."""
    est = estimate(plan('c', ('CHARGER_1', ['startCharging'])), wh_graph(), RobotPlace(node='SHIP_1'), wh_cfg())

    assert est.return_m == 0.0
    assert est.dock_actions == 1


def test_already_docked_at_first_slot_does_not_drive():
    """이미 그 자리에 도킹해 있으면 그 node까지는 0 m(GraphDriver도 움직이지 않음)."""
    g = wh_graph()

    est = estimate(transport('CELL_1', 'SHIP_1'), g, RobotPlace(node='CELL_1'), wh_cfg())

    back = g.route_length('SHIP_1', 'PRE_CHARGER_1') + 0.65
    assert est.drive_m == pytest.approx(g.route_length('CELL_1', 'PRE_SHIP_1') + 0.65 + back)


def test_amcl_place_uses_aisle_entry_distance():
    """그래프 위치를 모르면 AMCL xy에서 통로 들어가기(곧은 거리 + 길)로 센다."""
    g = wh_graph()
    xy = (-2.975, 1.0)

    est = estimate(plan('g', ('PARK_A', [])), g, RobotPlace(xy=xy), wh_cfg())

    first = g.aisle_entry(xy[0], xy[1], 'PRE_PARK_A').total_m
    assert est.drive_m == pytest.approx(first + g.route_length('PRE_PARK_A', 'PRE_CHARGER_1') + 0.65)
    assert est.start_known


def test_unknown_place_skips_first_leg_and_says_so():
    """출발 위치를 모르면 첫 구간을 빼고, 설명에 그렇다고 쓴다."""
    est = estimate(plan('g', ('PARK_A', [])), wh_graph(), RobotPlace(), wh_cfg())

    assert not est.start_known
    assert '출발 위치 모름' in est.describe(50.0)


def test_first_node_not_driven_when_disabled():
    """drive_to_first_node false면 첫 node까지 세지 않는다(OrderRunner와 같게)."""
    g = wh_graph()

    est = estimate(transport('CELL_1', 'SHIP_1'), g, RobotPlace(node='CHARGER_1'), wh_cfg(),
                   drive_to_first_node=False)

    back = g.route_length('SHIP_1', 'PRE_CHARGER_1') + 0.65
    assert est.drive_m == pytest.approx(0.65 + g.route_length('CELL_1', 'PRE_SHIP_1') + 0.65 + back)


def test_unreleased_nodes_not_counted():
    """released가 끊긴 뒤 node는 세지 않는다."""
    full = transport('CELL_1', 'SHIP_1')
    cut = transport('CELL_1', 'SHIP_1')
    cut['nodes'][1]['released'] = False
    cut['edges'][0]['released'] = False
    g, cfg = wh_graph(), wh_cfg()

    assert estimate(cut, g, RobotPlace(node='CHARGER_1'), cfg).dock_actions == 1
    assert estimate(cut, g, RobotPlace(node='CHARGER_1'), cfg).need < estimate(full, g, RobotPlace(node='CHARGER_1'), cfg).need


def test_is_charge_order():
    """startCharging이 있거나 충전소에서 끝나면 충전 order."""
    assert is_charge_order(plan('c', ('CHARGER_1', ['startCharging'])), 'CHARGER_1')
    assert is_charge_order(plan('g', ('CHARGER_1', [])), 'CHARGER_1')
    assert not is_charge_order(plan('g', ('PARK_A', [])), 'CHARGER_1')
    assert not is_charge_order(transport('CELL_1', 'SHIP_1'), 'CHARGER_1')


@pytest.mark.parametrize('field,value', [('margin_percent', -1.0), ('drain_per_meter', float('nan')),
                                         ('speed_mps', 0.0), ('action_s', float('inf'))])
def test_config_rejects_bad_numbers(field, value):
    """음수·NaN·무한·0 속도 설정은 시작 때 막는다."""
    with pytest.raises(ValueError):
        BatteryCheckConfig(**{field: value})


# ---------------------------------------------------------------- 받기·거절

def test_short_battery_rejected_with_numbers():
    """잔량이 필요보다 적으면 설명(필요·예상·여유·주행 m·초·잔량)을 돌려준다."""
    order = transport('CELL_1', 'SHIP_1')
    need = estimate(order, wh_graph(), RobotPlace(node='CHARGER_1'), wh_cfg()).need

    why = checker(need - 0.1)(order)

    assert why.startswith('배터리 부족: 필요 ')
    for part in ('예상 ', '여유 50 %', ' m(충전소 돌아가기 ', ' s, ', '도킹 동작 2번', f'잔량 {need - 0.1:.1f} %'):
        assert part in why


def test_exactly_enough_accepted():
    """잔량이 필요와 같으면 받는다(기록 줄 남김)."""
    order = transport('CELL_1', 'SHIP_1')
    need = estimate(order, wh_graph(), RobotPlace(node='CHARGER_1'), wh_cfg()).need
    logs = []

    assert checker(need, logs=logs)(order) == ''
    assert logs and logs[-1][0] == 'info' and '받음' in logs[-1][1]


def test_charge_order_accepted_even_when_short():
    """충전 order는 모자라도 받고 경고 줄을 남긴다."""
    logs = []

    why = checker(0.0, place=RobotPlace(node='SHIP_2'), logs=logs)(plan('c', ('CHARGER_1', ['startCharging'])))

    assert why == ''
    assert logs[-1][0] == 'warn' and '충전 order' in logs[-1][1]


def test_park_order_is_checked():
    """대기 자리 order는 검사한다(모자라면 거절)."""
    assert checker(0.1, place=RobotPlace(node='SHIP_2'))(plan('g', ('PARK_A', []))).startswith('배터리 부족')


def test_disabled_accepts_without_reading_battery():
    """끔이면 잔량을 읽지 않고 받는다."""
    def boom():
        """끔일 때 불리면 안 됨."""
        raise AssertionError('잔량을 읽음')

    cfg = BatteryCheckConfig(enabled=False)
    check = BatteryCheck(wh_graph(), cfg, lambda: RobotPlace(), boom)

    assert check(transport('CELL_1', 'SHIP_1')) == ''


def test_unknown_battery_accepted_with_warning():
    """잔량 모름(battery_state 못 받음)이면 받고 경고 줄."""
    logs = []

    assert checker(None, logs=logs)(transport('CELL_1', 'SHIP_1')) == ''
    assert logs[-1][0] == 'warn' and '잔량 모름' in logs[-1][1]


def test_unknown_node_accepted_with_warning():
    """그래프에 없는 node는 계산하지 않고 받는다(주행이 그 이유로 실패시킴), 경고 줄."""
    logs = []

    assert checker(0.0, logs=logs)(plan('x', ('NOWHERE', []))) == ''
    assert logs[-1][0] == 'warn' and '예상 계산 못 함' in logs[-1][1]


def test_charger_node_must_be_in_graph():
    """충전소 node가 그래프에 없으면 시작 때 막는다."""
    with pytest.raises(ValueError):
        BatteryCheck(wh_graph(), BatteryCheckConfig(enabled=True, charger_node='NOWHERE'),
                     lambda: RobotPlace(), lambda: 50.0)


def test_charging_robot_gets_order_through_same_check():
    """충전 중(충전소 도킹) 로봇에 운반 order: 같은 검사로 받거나 거절(충전 멈춤 여부를 따로 보지 않음)."""
    order = transport('CELL_2', 'SHIP_1')
    need = estimate(order, wh_graph(), RobotPlace(node='CHARGER_1'), wh_cfg()).need

    assert checker(need + 1.0, place=RobotPlace(node='CHARGER_1'))(order) == ''
    assert checker(need - 1.0, place=RobotPlace(node='CHARGER_1'))(order).startswith('배터리 부족')


# ---------------------------------------------------------------- OrderRunner 연결

def test_runner_rejects_with_insufficient_battery_error():
    """Ports.battery_check가 이유를 돌려주면 INSUFFICIENT_BATTERY(WARNING, orderId 참조)로 거부."""
    fake = Fake()
    r = OrderRunner(Ports(fake.navigate, fake.run_action, battery_check=lambda _o: '배터리 부족: 필요 9.0 %'),
                    ACTION_MAP, {})

    assert not r.receive(vda_order())

    err = r.snapshot()['errors'][-1]
    assert err['errorType'] == vm.INSUFFICIENT_BATTERY == 'INSUFFICIENT_BATTERY'
    assert err['errorLevel'] == 'WARNING'
    assert err['errorDescription'] == '배터리 부족: 필요 9.0 %'
    assert {'referenceKey': 'orderId', 'referenceValue': vda_order()['orderId']} in err['errorReferences']
    assert fake.calls == []


def test_runner_accepts_when_check_passes():
    """battery_check가 ''이면 그대로 받는다(받은 order로 검사함)."""
    seen = []
    fake = Fake()
    r = OrderRunner(Ports(fake.navigate, fake.run_action, battery_check=lambda o: seen.append(o['orderId']) or ''),
                    ACTION_MAP, {})

    assert r.receive(vda_order())
    assert seen == [vda_order()['orderId']]


def test_runner_checks_battery_after_other_rejections():
    """다른 거부(같은 order 등)가 먼저: 배터리 검사는 받을 수 있는 order에만 부른다."""
    calls = []
    fake = Fake()
    r = OrderRunner(Ports(fake.navigate, fake.run_action, battery_check=lambda o: calls.append(1) or ''),
                    ACTION_MAP, {})
    assert r.receive(vda_order())

    assert not r.receive(vda_order())
    assert r.snapshot()['errors'][-1]['errorType'] != vm.INSUFFICIENT_BATTERY
    assert calls == [1]


# ---------------------------------------------------------------- 창고 판 기본값 근거

def test_warehouse_rates_match_battery_and_e():
    """검사 소모율 = 배터리 노드 값, 속도·동작 시간 = E 어림값, 기본 켬·여유 50 %."""
    battery = _yaml(WH_NODES)['/**/battery']['ros__parameters']
    e = _yaml(E_AGENT)['battery']
    cfg = wh_cfg()

    assert cfg.enabled and cfg.margin_percent == 50.0
    assert cfg.drain_per_meter == battery['drain_per_meter']
    assert cfg.idle_drain_per_sec == battery['idle_drain_per_sec']
    assert cfg.speed_mps == e['est_speed_mps']
    assert cfg.action_s == e['est_handling_s']


def worst_transport():
    """창고 판 운반 모든 경우(출발 = 충전소·대기 자리·운반 자리 도킹) 가운데 필요가 가장 큰 것."""
    g, cfg = wh_graph(), wh_cfg()
    starts = ('CHARGER_1', 'PARK_A', 'PARK_B') + TRANSPORT_SLOTS   # D-21: 옛 PARK 대신 대기 자리 두 개
    cases = []
    for start, (pick, drop) in itertools.product(starts, itertools.permutations(TRANSPORT_SLOTS, 2)):
        est = estimate(transport(pick, drop), g, RobotPlace(node=start), cfg)
        cases.append((est.need, start, pick, drop, est))
    return max(cases, key=lambda c: c[0])


def test_worst_warehouse_transport_not_rejected_at_18_percent():
    """가장 긴 운반 + 충전소 돌아가기도 잔량 18 %에서 거절하지 않는다(여유 50 % 기본값 근거)."""
    need, start, pick, drop, est = worst_transport()

    assert checker(E_FLOOR_PERCENT, place=RobotPlace(node=start))(transport(pick, drop)) == ''
    assert need < E_FLOOR_PERCENT
    # 근거 숫자(보고서): CELL_2 도킹에서 출발, SHIP_1 들기 → CELL_1 내려놓기 → 충전소, 31.4 m·165 s, 필요 9.5 %
    assert need == pytest.approx(est.percent * 1.5)
    assert 8.0 < need < 12.0, (start, pick, drop, est)
