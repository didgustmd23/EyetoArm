"""충전소 도킹(BA-07 수락, A 결정 2026-12-03 「ㄱ」, #558) 시험.

startCharging 앞 dock_robot, 충전 실패 때 빠져나옴, 도킹해 있는 동안 새 order는 주행 앞에 undock_robot(2회까지),
두 번 실패면 그 order 실패(CHARGER_UNDOCK_FAILED, CRITICAL)·다음 order에서 다시, none 방식은 지금 그대로.
"""
from eyetoarm_amr import vda_messages as vm
from eyetoarm_amr.docking import (CHARGER_UNDOCK_FAILED, DockConfig, DockPorts, UnderPallet, charger_before_drive,
                                  with_docking)
from eyetoarm_amr.order_runner import OrderRunner, Outcome, Ports
from eyetoarm_amr.settings import DEFAULT_ACTION_MAP

P = 'pallet_bolt_a'
NAV2 = DockConfig('nav2')
CHARGE_SRV = DEFAULT_ACTION_MAP['startCharging']


class Robot:
    """주행·동작·도킹을 한 줄 기록으로 남기는 가짜(각 결과는 설정)."""

    def __init__(self, dock_ok=True, undock_ok=True, charge_ok=True):
        """결과를 정한다. undock_ok는 참·거짓 하나(늘 같음) 또는 부를 때마다의 목록(다 쓰면 마지막 값)."""
        self.log = []
        self.dock_ok, self.charge_ok = dock_ok, charge_ok
        self.undock_results = list(undock_ok) if isinstance(undock_ok, (list, tuple)) else [undock_ok]
        self.runner = None
        self.under_pallet = UnderPallet()
        self.dock_ports = DockPorts(dock=self.dock, undock=self.undock, announce=self.announce,
                                    node_id=self.node_id, under_pallet=self.under_pallet, attached=lambda: False)

    def navigate(self, node_id, target):
        """주행 기록."""
        self.log.append(('nav', node_id))
        return Outcome(True, f'{node_id} 도착')

    def run_action(self, service, action_type, params):
        """동작 서비스 기록(충전만 결과 설정, 나머지는 성공)."""
        self.log.append(('srv', service))
        ok = self.charge_ok if action_type == 'startCharging' else True
        return Outcome(ok, '서비스 성공' if ok else '충전 서비스 실패')

    def dock(self, dock_id):
        """dock_robot 기록."""
        self.log.append(('dock', dock_id))
        return Outcome(True, 'dock 성공') if self.dock_ok else Outcome(False, 'dock_robot 실패: error_code=904')

    def undock(self):
        """undock_robot 기록."""
        self.log.append(('undock',))
        ok = self.undock_results.pop(0) if len(self.undock_results) > 1 else self.undock_results[0]
        return Outcome(True, 'undock 성공') if ok else Outcome(False, 'undock_robot 실패: error_code=905')

    def node_id(self):
        """지금 action이 붙은 node."""
        return self.runner.action_node_id if self.runner is not None else ''

    def announce(self, pallet):
        """도킹 신호 기록."""
        self.log.append(('dock_state', pallet))

    def make_runner(self, cfg, drive_to_first_node=True):
        """노드와 같은 방식으로 도킹·주행 전 준비를 끼운 OrderRunner."""
        ports = Ports(navigate=self.navigate, run_action=with_docking(self.run_action, cfg, self.dock_ports),
                      order_block=self.under_pallet.order_block,
                      before_drive=charger_before_drive(cfg, self.dock_ports))
        self.runner = OrderRunner(ports, DEFAULT_ACTION_MAP, {}, drive_to_first_node=drive_to_first_node)
        return self.runner


def _node(nid, seq, actions):
    """위치가 있는 node."""
    return {'nodeId': nid, 'sequenceId': seq, 'released': True,
            'nodePosition': {'x': float(seq), 'y': 0.0, 'theta': 0.0, 'mapId': 'map'}, 'actions': actions}


def _order(order_id, nodes):
    """node 목록으로 order(edge는 사이마다 빈 것)."""
    edges = [{'edgeId': f'e{i}', 'sequenceId': nodes[i]['sequenceId'] + 1, 'released': True, 'actions': []}
             for i in range(len(nodes) - 1)]
    return {'headerId': 0, 'timestamp': '2026-12-03T00:00:00.000Z', 'version': '3.0.0',
            'manufacturer': 'eyetoarm', 'serialNumber': 'amr_1', 'orderId': order_id, 'orderUpdateId': 0,
            'nodes': nodes, 'edges': edges}


def charge_order(order_id='c1', node='CHARGER_1'):
    """E CHARGE 작업과 같은 모양: 충전 자리 node 하나에 startCharging."""
    act = {'actionId': f'{order_id}-charge', 'actionType': 'startCharging', 'blockingType': 'HARD',
           'actionParameters': []}
    return _order(order_id, [_node(node, 0, [act])])


def move_order(order_id='m1'):
    """A에서 pick, B에서 drop."""
    def act(aid, typ):
        """loadId가 붙은 action."""
        return {'actionId': aid, 'actionType': typ, 'blockingType': 'HARD',
                'actionParameters': [{'key': 'loadId', 'value': P}]}
    return _order(order_id, [_node('A', 0, [act(f'{order_id}-pick', 'pick')]),
                             _node('B', 2, [act(f'{order_id}-drop', 'drop')])])


def go_order(order_id='g1', node='PARK'):
    """action 없이 한 node로 가는 order."""
    return _order(order_id, [_node(node, 0, [])])


def run(robot, msg):
    """order 하나를 받아 끝까지 돌린다."""
    assert robot.runner.receive(msg)
    return robot.runner.run(), robot.runner.snapshot()


def docked_robot(**kwargs):
    """충전 order 하나를 끝내 충전소에 도킹해 있는 로봇(기록은 비움)."""
    robot = Robot(**kwargs)
    robot.make_runner(NAV2)
    result, _ = run(robot, charge_order())
    assert result == 'SUCCEEDED'
    robot.log.clear()
    return robot


def test_charge_docks_then_charges():
    """startCharging: 주행 → dock_robot(CHARGER_1) → 충전 서비스, 충전소에 도킹해 있음으로 기억."""
    robot = Robot()
    robot.make_runner(NAV2)
    result, snap = run(robot, charge_order())

    assert result == 'SUCCEEDED'
    assert robot.log == [('nav', 'CHARGER_1'), ('dock', 'CHARGER_1'), ('srv', CHARGE_SRV)]
    assert snap['actionStates'][0]['actionStatus'] == 'FINISHED'
    assert robot.dock_ports.charger.dock_id == 'CHARGER_1'
    assert not robot.under_pallet.active


def test_charge_uses_dock_ids_override():
    """dock_ids 덮어쓰기 표가 충전소에도 쓰인다(BA-04 규칙 그대로)."""
    robot = Robot()
    robot.make_runner(DockConfig('nav2', {'CHARGER_1': 'charger_dock_1'}))
    run(robot, charge_order())

    assert ('dock', 'charger_dock_1') in robot.log


def test_charge_dock_failure_does_not_charge():
    """dock_robot 실패: 충전 서비스 없이 startCharging FAILED, 설명에 Nav2 결과, 파레트 밑 표시 없음."""
    robot = Robot(dock_ok=False)
    robot.make_runner(NAV2)
    result, snap = run(robot, charge_order())

    assert result == 'FAILED'
    assert ('srv', CHARGE_SRV) not in robot.log
    st = snap['actionStates'][0]
    assert st['actionStatus'] == 'FAILED' and 'error_code=904' in st['actionResult']
    assert snap['errors'][-1]['errorType'] == vm.ACTION_FAILED
    assert robot.dock_ports.charger.dock_id == ''
    assert not robot.under_pallet.active


def test_charge_without_node_does_not_dock():
    """edge에 붙은 startCharging: 도킹할 자리를 몰라 도킹·충전 없이 실패."""
    robot = Robot()
    robot.make_runner(NAV2)
    msg = _order('c1', [_node('A', 0, []), _node('B', 2, [])])
    msg['edges'][0]['actions'] = [{'actionId': 'c1-charge', 'actionType': 'startCharging', 'blockingType': 'HARD',
                                   'actionParameters': []}]
    result, snap = run(robot, msg)

    assert result == 'FAILED'
    assert not any(e[0] in ('dock', 'srv') for e in robot.log)
    assert '모름' in snap['actionStates'][0]['actionResult']


def test_charge_service_failure_undocks():
    """도킹 뒤 충전 서비스 실패: undock_robot 하고 실패, 기억 지움."""
    robot = Robot(charge_ok=False)
    robot.make_runner(NAV2)
    result, snap = run(robot, charge_order())

    assert result == 'FAILED'
    assert robot.log == [('nav', 'CHARGER_1'), ('dock', 'CHARGER_1'), ('srv', CHARGE_SRV), ('undock',)]
    assert '빠져나옴' in snap['actionStates'][0]['actionResult']
    assert robot.dock_ports.charger.dock_id == ''


def test_charge_service_failure_undock_fails_twice_stays_docked():
    """충전 실패 뒤 빠져나오기 두 번 실패: 「도킹해 있음」을 그대로 두고, 파레트 밑 표시는 하지 않음."""
    robot = Robot(charge_ok=False, undock_ok=False)
    robot.make_runner(NAV2)
    result, snap = run(robot, charge_order())

    assert result == 'FAILED'
    assert robot.log.count(('undock',)) == 2
    assert '도킹해 있음' in snap['actionStates'][0]['actionResult']
    assert robot.dock_ports.charger.dock_id == 'CHARGER_1'
    assert not robot.under_pallet.active


def test_new_order_undocks_before_moving():
    """충전소에 도킹해 있는 동안 새 order: 첫 주행 앞에 undock_robot, 그 뒤 이동·도킹, 기억 지움."""
    robot = docked_robot()
    result, _ = run(robot, move_order())

    assert result == 'SUCCEEDED'
    assert robot.log[:3] == [('undock',), ('nav', 'A'), ('dock', 'A')]
    assert robot.log.count(('undock',)) == 2          # 충전소에서 한 번, drop 뒤 파레트에서 한 번
    assert robot.dock_ports.charger.dock_id == ''


def test_undock_retried_once_then_moves():
    """빠져나오기 첫 시도 실패, 재시도 성공: 그대로 출발."""
    robot = docked_robot(undock_ok=[False, True])
    result, _ = run(robot, go_order())

    assert result == 'SUCCEEDED'
    assert robot.log == [('undock',), ('undock',), ('nav', 'PARK')]


def test_undock_fails_twice_order_not_started_then_retried_next_order():
    """빠져나오기 두 번 실패: 주행 없이 order 실패(CHARGER_UNDOCK_FAILED, CRITICAL), 새 order는 받고 다시 시도."""
    robot = docked_robot(undock_ok=[False, False, True])
    result, snap = run(robot, move_order('m1'))

    assert result == 'FAILED'
    assert robot.log == [('undock',), ('undock',)]
    err = snap['errors'][-1]
    assert err['errorType'] == CHARGER_UNDOCK_FAILED and err['errorLevel'] == 'CRITICAL'
    assert err['errorReferences'] == [{'referenceKey': 'nodeId', 'referenceValue': 'CHARGER_1'}]
    assert all(a['actionStatus'] == 'FAILED' for a in snap['actionStates'])
    assert robot.dock_ports.charger.dock_id == 'CHARGER_1'
    assert not robot.under_pallet.active

    robot.log.clear()
    result, _ = run(robot, go_order('g2'))
    assert result == 'SUCCEEDED'
    assert robot.log == [('undock',), ('nav', 'PARK')]


def test_already_docked_does_not_dock_again():
    """이미 그 충전소에 도킹해 있으면(첫 node로 주행하지 않는 설정) 다시 도킹하지 않고 충전만."""
    robot = Robot()
    robot.make_runner(NAV2, drive_to_first_node=False)
    run(robot, charge_order('c1'))
    robot.log.clear()

    result, _ = run(robot, charge_order('c2'))
    assert result == 'SUCCEEDED'
    assert robot.log == [('srv', CHARGE_SRV)]


def test_pick_without_drive_undocks_from_charger_first():
    """첫 node로 주행하지 않는 설정에서 도킹해 있는 채 pick: 파레트 dock_robot 앞에 충전소에서 빠져나옴."""
    robot = Robot()
    robot.make_runner(NAV2, drive_to_first_node=False)
    run(robot, charge_order())
    robot.log.clear()

    result, _ = run(robot, move_order())
    assert result == 'SUCCEEDED'
    assert robot.log[:2] == [('undock',), ('dock', 'A')]
    assert robot.dock_ports.charger.dock_id == ''


def test_none_mode_charge_is_unchanged():
    """none(기본): 도킹·빠져나오기 없이 주행 → 충전 서비스, 주행 전 준비는 늘 통과."""
    robot = Robot()
    robot.make_runner(DockConfig())
    result, _ = run(robot, charge_order())
    assert result == 'SUCCEEDED'
    assert robot.log == [('nav', 'CHARGER_1'), ('srv', CHARGE_SRV)]

    robot.log.clear()
    run(robot, go_order())
    assert robot.log == [('nav', 'PARK')]
    assert charger_before_drive(DockConfig(), None)('X') is None


def test_not_docked_before_drive_does_nothing():
    """충전소에 도킹해 있지 않으면 주행 전 준비는 아무것도 부르지 않는다."""
    robot = Robot()
    assert charger_before_drive(NAV2, robot.dock_ports)('A') is None
    assert robot.log == []


def test_before_drive_exception_fails_order_without_moving():
    """주행 전 준비가 예외를 내면 주행 없이 order 실패(NODE_UNREACHABLE, 내용을 설명에 남김)."""
    log = []

    def boom(_node_id):
        """예외를 내는 준비."""
        raise RuntimeError('준비 고장')

    ports = Ports(navigate=lambda n, t: log.append(n) or Outcome(True), run_action=lambda s, a, p: Outcome(True),
                  before_drive=boom)
    runner = OrderRunner(ports, DEFAULT_ACTION_MAP, {})
    assert runner.receive(go_order())
    assert runner.run() == 'FAILED'
    assert log == []
    err = runner.snapshot()['errors'][-1]
    assert err['errorType'] == vm.NODE_UNREACHABLE and '준비 고장' in err['errorDescription']


def test_go_to_park_does_not_dock():
    """nav2 방식에서도 action 없는 GO_TO PARK(E _park_tasks)는 주행만 하고 도킹·빠져나오기를 부르지 않는다(#564)."""
    robot = Robot()
    robot.make_runner(NAV2)
    result, _ = run(robot, go_order('p1', 'PARK'))

    assert result == 'SUCCEEDED'
    assert robot.log == [('nav', 'PARK')]
    assert robot.dock_ports.charger.dock_id == ''


def settling_robot(settle_reply='', **kwargs):
    """충전소 도킹 뒤 정지 기다림(charger_settle)을 기록하는 로봇. settle_reply는 기다림 결과('' = 멈춤)."""
    robot = Robot(**kwargs)

    def settle():
        """정지 기다림 기록."""
        robot.log.append(('settle',))
        return settle_reply
    robot.dock_ports.charger_settle = settle
    return robot


def test_charge_waits_for_stop_after_dock_then_charges():
    """dock_robot 성공 뒤 멈추기를 기다린 다음 충전 서비스를 부른다(#732)."""
    robot = settling_robot()
    robot.make_runner(NAV2)
    result, _ = run(robot, charge_order())

    assert result == 'SUCCEEDED'
    assert robot.log == [('nav', 'CHARGER_1'), ('dock', 'CHARGER_1'), ('settle',), ('srv', CHARGE_SRV)]


def test_charge_still_called_when_settle_fails_and_reason_kept():
    """기다림이 한도를 넘겨도 충전 서비스는 부르고(판정은 배터리 노드), 거부되면 빠져나오며 설명에 기다림 결과를 붙인다."""
    robot = settling_robot('시뮬 2.0 s 안에 멈추지 않음(마지막 odom 선속도 0.100 m/s, 각속도 0.000 rad/s)',
                           charge_ok=False)
    robot.make_runner(NAV2)
    result, snap = run(robot, charge_order())

    assert result == 'FAILED'
    assert robot.log == [('nav', 'CHARGER_1'), ('dock', 'CHARGER_1'), ('settle',), ('srv', CHARGE_SRV), ('undock',)]
    desc = snap['actionStates'][0]['actionResult']
    assert '충전 서비스 실패' in desc and '도킹 뒤 정지 기다림: 시뮬 2.0 s 안에 멈추지 않음' in desc


def test_charge_settle_reason_not_added_when_charge_succeeds():
    """기다림이 한도를 넘겼어도 배터리 노드가 받으면 성공(설명은 서비스 결과 그대로)."""
    robot = settling_robot('시뮬 2.0 s 안에 멈추지 않음')
    robot.make_runner(NAV2)
    result, snap = run(robot, charge_order())

    assert result == 'SUCCEEDED'
    assert snap['actionStates'][0]['actionStatus'] == 'FINISHED'


def test_already_docked_charge_does_not_wait():
    """이미 그 충전소에 도킹해 있으면 dock_robot도 정지 기다림도 없이 바로 충전 서비스."""
    robot = settling_robot()
    robot.make_runner(NAV2, drive_to_first_node=False)
    run(robot, charge_order('c1'))
    robot.log.clear()
    run(robot, charge_order('c2'))

    assert ('settle',) not in robot.log and ('dock', 'CHARGER_1') not in robot.log
    assert ('srv', CHARGE_SRV) in robot.log


def test_dock_failure_does_not_wait():
    """dock_robot 실패면 기다리지 않고 충전도 하지 않는다."""
    robot = settling_robot(dock_ok=False)
    robot.make_runner(NAV2)
    run(robot, charge_order())

    assert ('settle',) not in robot.log and ('srv', CHARGE_SRV) not in robot.log
