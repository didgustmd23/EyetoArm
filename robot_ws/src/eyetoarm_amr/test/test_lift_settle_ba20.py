"""들기·내리기 전 멈춤 기다림(B 요청 BA-20) 시험.

도킹 서버는 접촉 순간 성공을 돌려주므로, 들기 노드 pick·drop 바로 전에 로봇이 멈추기를 기다린다(충전소 #732와 같은 방식).
- 멈추기 전에는 들기 서비스를 부르지 않고, 멈춘 뒤 부른다(실제 PoseSettler.wait_stopped로 확인).
- 한도를 넘기면 경고 한 줄 남기고 그대로 들기·내리기(실패면 설명에 기다림 결과).
- 설정 0이면 기다리지 않는다(make_lift_settle → None, DockPorts 기본은 기다림 없음).
"""
import math
import threading
import time

import pytest

from eyetoarm_amr.docking import DockConfig, DockPorts, PlacePose, UnderPallet, make_lift_settle, with_docking
from eyetoarm_amr.graph_drive import PoseSettler, SettleConfig
from eyetoarm_amr.order_runner import Outcome

P = 'pallet_p2'
PICK_SRV = f'lift/{P}/pick'
DROP_SRV = f'lift/{P}/drop'
NAV2 = DockConfig('nav2')
PARAMS = {'loadId': P}


class Robot:
    """도킹·들기 서비스·멈춤 기다림을 한 줄 기록으로 남기는 가짜."""

    def __init__(self, settle=None, lift_ok=True, attached=False, node='SHIP_2'):
        """settle: lift_settle에 넣을 함수(None이면 넣지 않음 = 기본 기다림 없음). lift_ok: 들기 서비스 결과."""
        self.log = []
        self.lift_ok = lift_ok
        self.node = node
        self.under_pallet = UnderPallet()
        self.ports = DockPorts(dock=self.dock, undock=self.undock, announce=self.announce,
                               node_id=lambda: self.node, under_pallet=self.under_pallet,
                               attached=lambda: attached,
                               dock_at=self.dock_at, undock_as=self.undock_as)
        if settle is not None:
            self.ports.lift_settle = settle

    def run_action(self, service, action_type, params):
        """들기 서비스 기록."""
        self.log.append(('srv', service))
        return Outcome(self.lift_ok, '서비스 성공' if self.lift_ok else '서비스 실패')

    def dock(self, dock_id):
        """dock_robot 기록(늘 성공)."""
        self.log.append(('dock', dock_id))
        return Outcome(True, 'dock 성공')

    def dock_at(self, pose, dock_type):
        """내려놓기 dock_robot 기록(늘 성공)."""
        self.log.append(('dock_at', dock_type))
        return Outcome(True, 'dock 성공')

    def undock(self):
        """undock_robot 기록(늘 성공)."""
        self.log.append(('undock',))
        return Outcome(True, 'undock 성공')

    def undock_as(self, dock_type):
        """dock_type을 채운 undock_robot 기록(늘 성공)."""
        self.log.append(('undock', dock_type))
        return Outcome(True, 'undock 성공')

    def announce(self, pallet):
        """도킹 신호 기록."""
        self.log.append(('dock_state', pallet))

    def run(self, action_type, cfg=NAV2):
        """도킹을 끼운 동작 하나를 부른다."""
        service = PICK_SRV if action_type == 'pick' else DROP_SRV
        return with_docking(self.run_action, cfg, self.ports)(service, action_type, dict(PARAMS))


def recording_settle(robot, reply=''):
    """기다림을 로봇 기록에 남기는 lift_settle(reply = 기다림 결과, '' = 멈춤)."""
    def settle():
        """기다림 기록."""
        robot.log.append(('settle',))
        return reply
    return settle


def test_pick_waits_for_stop_after_dock_before_attach():
    """pick: dock_robot 성공 → 도킹 신호 → 멈춤 기다림 → 들기 pick 순서(BA-20)."""
    robot = Robot()
    robot.ports.lift_settle = recording_settle(robot)
    result = robot.run('pick')

    assert result.ok
    assert robot.log == [('dock', 'SHIP_2'), ('dock_state', P), ('settle',), ('srv', PICK_SRV)]


def test_drop_waits_for_stop_before_lowering():
    """drop(도킹 없는 자리): 멈춤 기다림 → 들기 drop → 도킹 신호 풂 → undock 순서."""
    robot = Robot()
    robot.ports.lift_settle = recording_settle(robot)
    result = robot.run('drop')

    assert result.ok
    assert robot.log == [('settle',), ('srv', DROP_SRV), ('dock_state', ''), ('undock',)]


def test_place_dock_drop_waits_after_dock_before_lowering():
    """셀 내려놓기 도킹 자리의 drop도 dock_robot 뒤·들기 drop 전에 기다린다."""
    cfg = DockConfig('nav2', place_docks={'CELL_2': PlacePose(1.0, 2.0, 0.0)})
    robot = Robot(node='CELL_2')
    robot.ports.lift_settle = recording_settle(robot)
    result = robot.run('drop', cfg)

    assert result.ok
    assert robot.log == [('dock_at', cfg.place_dock_type), ('settle',), ('srv', DROP_SRV), ('dock_state', ''),
                         ('undock', cfg.place_dock_type)]


def test_dock_failure_does_not_wait_or_attach():
    """dock_robot이 실패하면 기다리지도 붙이지도 않는다."""
    robot = Robot()
    robot.ports.lift_settle = recording_settle(robot)
    robot.dock = lambda dock_id: (robot.log.append(('dock', dock_id)), Outcome(False, 'error_code=904'))[1]
    robot.ports.dock = robot.dock
    result = robot.run('pick')

    assert not result.ok
    assert robot.log == [('dock', 'SHIP_2')]


def test_pick_not_called_until_robot_stops():
    """실제 PoseSettler: 도킹 직후 움직이는 동안은 들기 pick을 부르지 않고, 멈춤이 0.5 s(stamp) 이어진 뒤 부른다."""
    settler = PoseSettler(lambda: '', SettleConfig(hold_s=0.5))
    warnings = []
    settle = make_lift_settle(2.0, settler.wait_stopped, 5.0, warnings.append)
    robot = Robot(settle=settle)
    settler.on_odom(100.0, 0.05, 0.0)                         # 도킹 성공 순간 아직 밀어 넣는 중

    box = {}
    thread = threading.Thread(target=lambda: box.update(result=robot.run('pick')), daemon=True)
    thread.start()

    # 1) 아직 움직임·멈춘 지 0.3 s: 붙이지 않음
    settler.on_odom(100.1, 0.03, 0.0)
    settler.on_odom(100.2, 0.0, 0.0)
    settler.on_odom(100.5, 0.0, 0.0)
    time.sleep(0.1)
    assert ('srv', PICK_SRV) not in robot.log and 'result' not in box

    # 2) 멈춤 0.5 s 이어짐: 붙임
    settler.on_odom(100.7, 0.0, 0.0)
    thread.join(2.0)
    assert box['result'].ok
    assert robot.log[-1] == ('srv', PICK_SRV)
    assert warnings == []


def test_limit_exceeded_warns_and_still_picks():
    """실제 PoseSettler: 시뮬 상한 2 s 안에 멈추지 않으면 경고 한 줄 남기고 그대로 붙인다(충전소 #732와 같음)."""
    settler = PoseSettler(lambda: '', SettleConfig(hold_s=0.5))
    warnings = []
    settle = make_lift_settle(2.0, settler.wait_stopped, 10.0, warnings.append)
    robot = Robot(settle=settle)
    settler.on_odom(100.0, 0.05, 0.0)

    box = {}
    thread = threading.Thread(target=lambda: box.update(result=robot.run('pick')), daemon=True)
    thread.start()
    for i in range(1, 22):
        settler.on_odom(100.0 + 0.1 * i, 0.05, 0.0)
    thread.join(2.0)

    assert box['result'].ok and robot.log[-1] == ('srv', PICK_SRV)
    assert len(warnings) == 1
    assert '그대로 진행' in warnings[0] and '시뮬 2.0 s 안에 멈추지 않음' in warnings[0]


def test_limit_exceeded_reason_added_when_pick_fails():
    """한도를 넘긴 뒤 붙이기도 실패하면 pick 실패 설명에 기다림 결과를 붙인다(붙지 않음 → 빠져나옴)."""
    robot = Robot(lift_ok=False, attached=False)
    robot.ports.lift_settle = recording_settle(robot, '시뮬 2.0 s 안에 멈추지 않음')
    result = robot.run('pick')

    assert not result.ok
    assert 'pick 전 정지 기다림: 시뮬 2.0 s 안에 멈추지 않음' in result.detail
    assert robot.log[-1] == ('undock',)


def test_limit_exceeded_reason_added_when_drop_fails():
    """한도를 넘긴 뒤 내리기도 실패하면 drop 실패 설명에 기다림 결과를 붙이고 움직이지 않는다."""
    robot = Robot(lift_ok=False)
    robot.ports.lift_settle = recording_settle(robot, '시뮬 2.0 s 안에 멈추지 않음')
    result = robot.run('drop')

    assert not result.ok
    assert 'drop 전 정지 기다림: 시뮬 2.0 s 안에 멈추지 않음' in result.detail
    assert robot.log[-1] == ('srv', DROP_SRV) and robot.under_pallet.active


def test_settle_exception_does_not_block_pick():
    """기다림 함수가 예외를 내도 붙이기는 한다(예전처럼 진행)."""
    def broken():
        """늘 예외."""
        raise RuntimeError('odom 없음')
    robot = Robot(settle=broken)
    result = robot.run('pick')

    assert result.ok and robot.log[-1] == ('srv', PICK_SRV)


def test_zero_setting_does_not_wait():
    """설정 0이면 make_lift_settle이 None이고 wait_stopped를 부르지 않는다. 넣지 않은 DockPorts는 기다리지 않는다."""
    calls = []
    assert make_lift_settle(0.0, lambda sim_s, wall_s: calls.append(1) or '', 10.0, lambda _t: None) is None
    assert calls == []

    robot = Robot()                                          # lift_settle 기본(기다림 없음)
    result = robot.run('pick')
    assert result.ok
    assert robot.log == [('dock', 'SHIP_2'), ('dock_state', P), ('srv', PICK_SRV)]


def test_positive_setting_passes_sim_and_wall_limits():
    """설정이 0보다 크면 wait_stopped에 (시뮬 상한, 벽시계 상한)을 넘기고, 멈췄으면 경고하지 않는다."""
    calls, warnings = [], []
    settle = make_lift_settle(2.0, lambda sim_s, wall_s: calls.append((sim_s, wall_s)) or '', 10.0, warnings.append)

    assert settle() == ''
    assert calls == [(2.0, 10.0)] and warnings == []


@pytest.mark.parametrize('bad', [-0.1, math.nan, math.inf])
def test_invalid_setting_rejected(bad):
    """음수·NaN·무한 설정은 시작할 때 ValueError."""
    with pytest.raises(ValueError, match='lift_settle_s'):
        make_lift_settle(bad, lambda sim_s, wall_s: '', 10.0, lambda _t: None)
