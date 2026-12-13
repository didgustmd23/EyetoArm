"""길 그래프 주행 순수 시험(#582, A 상세설계 §6.2 「길 그래프 따라 달리기」): 그래프 만들기, 길 펼치기 4 시나리오의 동작
순서·거리·회전 각, 위치 모름·셀 줄 안 거부, 중간 실패·취소에서 멈춤, lastNodeId 중간 node 미보고.
#612: spin 각은 멈춘 뒤 새로 받은 위치로 세고(늦은 AMCL 값 안 씀), 기다림 상한을 넘기면 돌지 않고 실패(PoseSettler 포함).
BA-11: spin 뒤 직진 전에 다시 재서 줄 방향과의 차가 한도를 넘으면 다시 돌고, 그래도 넘거나 못 재면 직진하지 않고 실패.

그래프는 실제 D `config/logistics/layout.yaml` v0와 패키지 설정 `config/vda_connector.yaml` `route_graph.aisle_edges`로 만든다.
Nav2 동작은 가짜(부른 차례 기록).
"""
import math
import threading
import time
from pathlib import Path

import pytest

from eyetoarm_amr.graph_drive import GraphDriveConfig, GraphDriver, MotionPorts, PoseSettler, SettleConfig
from eyetoarm_amr.order_runner import NavTarget, OrderRunner, Outcome, Ports
from eyetoarm_amr.route_graph import (BACKUP, DRIVE, NAVIGATE, SPIN_DRIVE, RouteGraphError, graph_from_layout,
                                      load_layout_graph, wrap_angle)
from eyetoarm_amr.settings import load_settings

REPO = Path(__file__).resolve().parents[4]
LAYOUT = REPO / 'config' / 'logistics' / 'layout.yaml'
CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'vda_connector.yaml'
SETTINGS = load_settings(str(CONFIG), 'map')
NODES = SETTINGS.node_table
# 설정 node 표에 있지만 D 길 그래프(layout.yaml v0)에는 없는 node. E 임시 보관 자리로 설정에만 넣었고 D 지도에는
# STAGE·STORE 자리가 아직 정해지지 않았다. 기존 규칙(그래프에 없는 order node는 실패)대로 graph 주행에서는 실패한다.
# 계산하지 않고 이름을 적어 두어, 그래프에 없는 node가 새로 생기면 시험이 실패해 알 수 있게 한다.
NOT_IN_GRAPH = ('STORE_1', 'STORE_2')
GRAPH_NODES = {k: v for k, v in NODES.items() if k not in NOT_IN_GRAPH}
HALF_PI = math.pi / 2


def graph():
    """실제 layout + 설정 표(통로 edge·직선 줄·회전 허용 node) 그래프."""
    return load_layout_graph(str(LAYOUT), SETTINGS.aisle_edges, SETTINGS.straight_lanes, SETTINGS.turn_allowed_nodes)


class FakeMotion:
    """Nav2 동작 가짜: 부른 차례를 기록하고, fail에 든 차례 번호(0부터)는 실패, cancel_at 차례에서 취소를 켠다.

    성공한 동작은 자세를 바꾼다(navigate = 목표 자세 + nav_yaw_error, spin = 방향 + 상대 각, backup·drive = 방향 따라
    뒤·앞으로 이동). moves에는 동작마다 (종류, 부르기 전 자세, 부른 뒤 자세)를 남긴다.
    leave_docked는 연결부처럼 도킹 자리 기억(docked)을 지우고, 그때까지 부른 동작 수를 left_docked_at에 남긴다(BA-12).
    """

    def __init__(self, pose=(0.0, 0.0, 0.0), fail=(), docked='', cancel_at=None, nav_yaw_error=0.0,
                 amcl_lag=0.0, settle_fail='', spin_error=(), settle_fail_from=None):
        """pose: AMCL (x, y, yaw). docked: 도킹한 자리. nav_yaw_error: navigate 도착 방향 오차(rad).

        amcl_lag: pose()가 돌려주는 「멈추기 전」 AMCL 방향이 실제보다 늦은 양(rad, #612). settled_pose는 실제 자세.
        settle_fail: 비어 있지 않으면 settled_pose가 (None, 이 설명)을 돌려줌(기다림 상한 초과).
        spin_error: spin마다 도는 방향으로 더 도는 각(rad, 차례대로, 모자라면 0). 넘침을 흉내 낸다(BA-11).
        settle_fail_from: 이 차례(0부터)의 settled_pose부터 위치 추정 못 받음(None이면 늘 받음).
        """
        self.calls = []
        self.amcl_lag = amcl_lag
        self.settle_fail = settle_fail
        self.settle_timeouts = []
        self.spin_error = list(spin_error)
        self.settle_fail_from = settle_fail_from
        self.moves = []
        self.pose_value = pose
        self.fail = set(fail)
        self.docked = docked
        self.cancel_at = cancel_at
        self.nav_yaw_error = nav_yaw_error
        self.is_cancelled = False
        self.nav_nodes = []
        self.left_docked_at = []               # leave_docked를 부를 때마다 그때까지 부른 동작 수(BA-12)

    def _record(self, call, after):
        """기록하고 결과를 정한다. after: 성공하면 될 자세."""
        index = len(self.calls)
        self.calls.append(call)
        if self.cancel_at == index:
            self.is_cancelled = True
            return Outcome(False, '취소됨')
        if index in self.fail:
            return Outcome(False, 'error_code=714 COLLISION_AHEAD')

        self.moves.append((call[0], self.pose_value, after))
        self.pose_value = after
        return Outcome(True, 'ok')

    def _line(self, distance, sign):
        """지금 방향으로 sign(+1 앞, −1 뒤) × distance 간 자세."""
        x, y, yaw = self.pose_value
        return (x + sign * distance * math.cos(yaw), y + sign * distance * math.sin(yaw), yaw)

    def _turn(self, relative):
        """제자리에서 relative만큼 돈 자세."""
        x, y, yaw = self.pose_value
        return (x, y, wrap_angle(yaw + relative))

    def _nav(self, t, node_id):
        """navigate 기록. 넘겨받은 order nodeId(마지막 navigate만, 그 밖은 '')는 nav_nodes에 차례대로 남긴다."""
        self.nav_nodes.append(node_id)
        return self._record(('nav', round(t.x, 3), round(t.y, 3), round(t.theta, 4)),
                            (t.x, t.y, wrap_angle(t.theta + self.nav_yaw_error)))

    def ports(self):
        """MotionPorts로 묶는다."""
        return MotionPorts(
            navigate=lambda t, node_id: self._nav(t, node_id),
            backup=lambda d, v, s: self._record(('backup', round(d, 3), v, round(s, 1)), self._line(d, -1)),
            drive_on_heading=lambda d, v, s: self._record(('drive', round(d, 3), v, round(s, 1)), self._line(d, 1)),
            spin=lambda yaw, s: self._record(('spin', round(yaw, 4), s),
                                             self._turn(yaw + math.copysign(self._next_spin_error(), yaw))),
            pose=self._stale_pose, settled_pose=self._settled, docked_slot=lambda: self.docked,
            leave_docked=self._leave_docked, cancelled=lambda: self.is_cancelled)

    def _leave_docked(self):
        """연결부 DockedSlot.clear 흉내: 도킹 자리 기억을 지우고 그때까지 부른 동작 수를 남긴다."""
        self.left_docked_at.append(len(self.calls))
        self.docked = ''

    def _next_spin_error(self):
        """이번 spin이 도는 방향으로 더 도는 각(spin_error에서 차례대로 꺼냄, 다 쓰면 0)."""
        return self.spin_error.pop(0) if self.spin_error else 0.0

    def _stale_pose(self):
        """멈추기 전 AMCL: 방향이 amcl_lag만큼 늦다(자세 모르면 None)."""
        if self.pose_value is None:
            return None
        x, y, yaw = self.pose_value
        return (x, y, wrap_angle(yaw - self.amcl_lag))

    def _settled(self, timeout_s):
        """멈춘 뒤 새 위치: 실제 자세. settle_fail이면 상한 초과."""
        self.settle_timeouts.append(timeout_s)
        if self.settle_fail:
            return None, self.settle_fail
        if self.settle_fail_from is not None and len(self.settle_timeouts) > self.settle_fail_from:
            return None, '10.0 s 안에 멈춘 뒤 AMCL 위치가 안 옴'
        return self.pose_value, ''


def driver(motion, at=None, config=None):
    """가짜 동작을 쓰는 GraphDriver. at: 지난 도착 node. config: 없으면 기본 설정."""
    d = GraphDriver(graph(), motion.ports(), config or GraphDriveConfig())
    d._set_at(at)
    return d


def kinds(motion):
    """부른 동작 종류만."""
    return [c[0] for c in motion.calls]


# ---------------------------------------------------------------- 그래프

def test_graph_nodes_and_lanes_from_layout():
    """layout v0에서 운반 자리(너트 자리 제외)·접근점·회전 지점·통로 node, 직선 줄 셋(셀 둘 + 설정 출하 줄)."""
    g = graph()
    assert {'CELL_1', 'CELL_2', 'SHIP_1', 'SHIP_2', 'CHARGER_1', 'PARK'} <= set(g.nodes)
    assert 'CELL_NUT' not in g.nodes
    assert g.nodes['TP_CELL_1'].kind == 'turn' and g.nodes['AISLE_M_B'].kind == 'aisle'
    assert sorted(g.lanes) == [['TP_CELL_1', 'PRE_CELL_1', 'CELL_1'], ['TP_CELL_2', 'PRE_CELL_2', 'CELL_2'],
                               ['TP_SHIP', 'PRE_SHIP_1', 'SHIP_1', 'PRE_SHIP_2', 'SHIP_2']]
    assert g.turn_allowed == {'TP_CELL_1', 'TP_CELL_2', 'TP_SHIP', 'AISLE_R_B', 'AISLE_L_B', 'AISLE_M_B',
                              'PRE_CHARGER_1', 'PRE_PARK'}
    motions = {(e.start, e.end): (e.motion, e.straight) for es in g.edges.values() for e in es}
    assert motions[('CELL_1', 'TP_CELL_1')] == (BACKUP, True)
    assert motions[('PRE_CELL_1', 'TP_CELL_1')] == (BACKUP, True)
    assert motions[('TP_CELL_1', 'PRE_CELL_1')] == (SPIN_DRIVE, True)
    assert motions[('SHIP_1', 'TP_SHIP')] == (BACKUP, True)              # 출하 줄도 자리에서 TP까지 한 번에
    assert motions[('PRE_SHIP_2', 'TP_SHIP')] == (BACKUP, True)
    assert motions[('TP_SHIP', 'PRE_SHIP_1')] == (SPIN_DRIVE, True)
    assert motions[('PRE_SHIP_1', 'PRE_SHIP_2')] == (DRIVE, True)
    assert motions[('CHARGER_1', 'PRE_CHARGER_1')] == (BACKUP, False)    # 줄 밖 자리 → 접근점
    assert motions[('AISLE_M_B', 'TP_SHIP')] == (NAVIGATE, False)
    assert ('CELL_1', 'PRE_CELL_1') not in motions          # 줄 안 자리는 접근점에 서지 않고 TP까지
    assert ('SHIP_1', 'PRE_SHIP_1') not in motions and ('TP_SHIP', 'PRE_SHIP_1') in motions
    assert ('PRE_SHIP_1', 'TP_SHIP') in motions and motions[('PRE_SHIP_1', 'TP_SHIP')][0] == BACKUP


def test_config_order_nodes_map_to_graph_destinations():
    """설정 node 표의 order node는 모두 그래프 도착 node(접근점)가 있고 좌표가 같다(CHARGER·PARK θ는 BA-07)."""
    g = graph()
    for node_id, target in GRAPH_NODES.items():
        dest = g.destination_of(node_id)
        assert dest is not None and dest.startswith('PRE_'), node_id
        assert (g.nodes[dest].x, g.nodes[dest].y) == pytest.approx((target.x, target.y))


@pytest.mark.parametrize('edges, message', [
    ([['TP_CELL_1', 'NOWHERE']], '없는 node NOWHERE'),
    ([['TP_CELL_1']], r'\[a, b\]'),
])
def test_bad_aisle_edges_are_rejected(edges, message):
    """없는 node를 잇거나 모양이 틀린 통로 edge는 그래프를 만들지 않는다."""
    import yaml
    layout = yaml.safe_load(LAYOUT.read_text(encoding='utf-8'))
    with pytest.raises(RouteGraphError, match=message):
        graph_from_layout(layout, edges)


# A 추가 자리 표(#807): 강의실 layout에 대기 자리 하나와 그 접근점을 덧붙여 본다(좌표는 시험용)
EXTRA = {
    'slots': [{'slot_id': 'PARK_X', 'kind': 'PARK', 'vda_node_id': 'PARK_X',
               'pose': {'x': -7.425, 'y': 3.00, 'theta': 1.5708}, 'transport': True}],
    'approach_points': [{'node_id': 'PRE_PARK_X', 'slot_id': 'PARK_X',
                         'pose': {'x': -7.425, 'y': 2.35, 'theta': 1.5708}}],
}


def test_extra_layout_adds_slot_and_approach_without_touching_layout():
    """A 추가 표의 자리·접근점이 그래프에 들어가고(자리 order → 그 접근점), D layout 사전은 그대로다."""
    import yaml
    from eyetoarm_amr.route_graph import merge_layout
    layout = yaml.safe_load(LAYOUT.read_text(encoding='utf-8'))
    before = len(layout['slots'])

    edges = SETTINGS.aisle_edges + [('TP_SHIP', 'PRE_PARK_X')]
    g = graph_from_layout(merge_layout(layout, EXTRA), edges, SETTINGS.straight_lanes, SETTINGS.turn_allowed_nodes)

    assert len(layout['slots']) == before
    assert g.destination_of('PARK_X') == 'PRE_PARK_X'
    assert g.shortest('PRE_PARK_X', 'PRE_CELL_1') is not None
    assert merge_layout(layout, {}) is layout


def test_extra_layout_name_clash_with_d_layout_is_rejected():
    """A 추가 표가 D layout에 이미 있는 이름을 다시 쓰면 그래프를 만들지 않는다(D가 넣으면 A 표에서 빼야 함)."""
    import yaml
    from eyetoarm_amr.route_graph import merge_layout
    layout = yaml.safe_load(LAYOUT.read_text(encoding='utf-8'))
    clash = {'approach_points': [{'node_id': 'PRE_PARK', 'slot_id': 'PARK',
                                  'pose': {'x': 0.0, 'y': 0.0, 'theta': 0.0}}]}

    with pytest.raises(RouteGraphError, match='node 이름 중복: PRE_PARK'):
        graph_from_layout(merge_layout(layout, clash), SETTINGS.aisle_edges)


@pytest.mark.parametrize('section, message', [
    ([], '사전'),
    ({'edges': []}, '모르는 키'),
    ({'slots': {'PARK_X': {}}}, '사전 목록'),
    ({'aisle_nodes': ['AISLE_X']}, '사전 목록'),
])
def test_bad_extra_layout_is_rejected(section, message):
    """route_graph.extra_layout이 사전이 아니거나 모르는 키·목록이 아닌 값이면 설정을 읽지 않는다."""
    from eyetoarm_amr.settings import parse_extra_layout
    with pytest.raises(ValueError, match=message):
        parse_extra_layout(section)


def test_missing_extra_layout_is_empty():
    """extra_layout이 없으면 빈 사전(강의실 판 설정은 A 추가 자리가 없음)."""
    from eyetoarm_amr.settings import parse_extra_layout
    assert parse_extra_layout(None) == {}
    assert SETTINGS.extra_layout == {}


# ---------------------------------------------------------------- 4 시나리오

def test_cell_1_pick_to_ship_1_drop():
    """CELL_1에서 pick 뒤(자리에 도킹, +y를 봄): 자리 → TP_CELL_1 후진 4.80 m 한 번 → 통로 navigate → TP_SHIP에서 이미
    출하 줄 방향이라 spin 생략(2° 미만은 돌지 않음) → 전진 0.20 m로 PRE_SHIP_1(접근점에서 돌지 않음)."""
    motion = FakeMotion(docked='CELL_1', pose=(0.16, -0.50, HALF_PI))
    out = driver(motion).navigate('SHIP_1', NODES['SHIP_1'])
    assert out.ok, out.detail
    assert motion.calls == [
        ('backup', 4.8, 0.10, 96.0),                          # 4.80 / 0.10 × 2
        ('nav', -6.865, -5.3, round(HALF_PI, 4)),             # AISLE_R_B, 다음 edge(→ AISLE_M_B) 방향 +y
        ('nav', -6.865, 1.65, round(math.pi, 4)),             # AISLE_M_B, 다음(→ TP_SHIP) −x
        ('nav', -7.425, 1.65, round(-HALF_PI, 4)),            # TP_SHIP, 다음 출하 줄(→ PRE_SHIP_1) −y
        ('drive', 0.2, 0.10, 4.0),                            # navigate가 이미 줄 방향으로 세워 spin 생략(상대 각 0)
    ]


def test_ship_1_pick_to_cell_2_drop():
    """SHIP_1 pick 뒤(−y를 봄): 자리 → TP_SHIP 후진 0.85 m 한 번(접근점에서 돌지 않음) → 통로 → TP_CELL_2에서 AMCL 방향
    기준 spin → 직선 4.15 m 전진."""
    motion = FakeMotion(docked='SHIP_1', pose=(-7.425, 0.80, -HALF_PI + 0.1), nav_yaw_error=0.1)
    out = driver(motion).navigate('CELL_2', NODES['CELL_2'])
    assert out.ok, out.detail
    assert motion.calls == [
        ('backup', 0.85, 0.10, 17.0),                         # SHIP_1 → TP_SHIP = 0.65 + 0.20
        ('nav', -6.865, 1.65, round(HALF_PI, 4)),             # AISLE_M_B, 다음(→ AISLE_L_B) +y
        ('nav', -6.865, 5.3, 0.0),                            # AISLE_L_B, 다음(→ TP_CELL_2) +x
        ('nav', 0.16, 5.3, round(-HALF_PI, 4)),               # TP_CELL_2, 다음 셀 줄(→ PRE_CELL_2) −y
        ('spin', -0.1, 20.0),                                 # 상대 각 = 줄 방향 − AMCL 방향(navigate 도착 오차 0.1)
        ('drive', 4.15, 0.10, 83.0),
    ]


def test_cell_2_drop_to_charger():
    """CELL_2 drop 뒤(접근점, 도킹 풂): 접근점 → TP_CELL_2 후진 4.15 m → 통로 → 충전소 접근점(θ는 설정 BA-07 +π/2)."""
    motion = FakeMotion(pose=(0.16, 1.15, -HALF_PI))
    out = driver(motion, at='PRE_CELL_2').navigate('CHARGER_1', NODES['CHARGER_1'])
    assert out.ok, out.detail
    assert kinds(motion) == ['backup', 'nav', 'nav', 'nav', 'nav']
    assert motion.calls[0] == ('backup', 4.15, 0.10, 83.0)
    assert motion.calls[-1] == ('nav', -7.425, 4.85, round(NODES['CHARGER_1'].theta, 4))
    assert [c[1:3] for c in motion.calls[1:4]] == [(-6.865, 5.3), (-6.865, 1.65), (-7.425, 1.65)]


def test_charger_to_park_stays_in_place():
    """충전 뒤(빠져나옴, 충전소 접근점) → PARK: 같은 자리 edge 하나(navigate 한 번, TP_SHIP을 돌지 않음)."""
    motion = FakeMotion()
    out = driver(motion, at='PRE_CHARGER_1').navigate('PARK', NODES['PARK'])
    assert out.ok, out.detail
    assert motion.calls == [('nav', -7.425, 4.85, round(NODES['PARK'].theta, 4))]


def test_already_at_destination_does_not_move():
    """이미 그 접근점이면 움직이지 않고 도착."""
    motion = FakeMotion()
    d = driver(motion, at='PRE_SHIP_1')
    assert d.navigate('SHIP_1', NODES['SHIP_1']).ok and motion.calls == []


# ---------------------------------------------------------------- 위치 모름

def test_unknown_position_goes_to_nearest_turn_node_first():
    """위치 모름: AMCL 자세에서 가장 가까운 회전 지점·통로 node로 navigate(지금 방향) 한 뒤 거기서 길을 펼친다.
    TP_SHIP navigate가 이미 줄 방향으로 세우므로 spin은 생략(2° 미만은 돌지 않음)."""
    motion = FakeMotion(pose=(-6.5, 1.0, 0.3))                # AISLE_M_B (−6.865, 1.65) 가까이
    out = driver(motion).navigate('SHIP_1', NODES['SHIP_1'])
    assert out.ok, out.detail
    assert motion.calls[0] == ('nav', -6.865, 1.65, 0.3)
    assert motion.calls[1:] == [('nav', -7.425, 1.65, round(-HALF_PI, 4)), ('drive', 0.2, 0.10, 4.0)]


@pytest.mark.parametrize('pose', [(0.16, -1.15, -HALF_PI), (0.25, -3.0, HALF_PI), (0.10, 2.0, -HALF_PI),
                                  (-7.425, 1.45, HALF_PI), (-7.40, 0.0, 0.0)])
def test_unknown_position_on_lane_is_refused(pose):
    """위치 모름이고 AMCL이 직선 줄 위인데 곧게 빠져나오기 조건(옆 거리·방향)이 안 맞으면 움직이지 않고 실패(#715)."""
    motion = FakeMotion(pose=pose)
    out = driver(motion).navigate('SHIP_1', NODES['SHIP_1'])
    assert not out.ok and '직선 줄 위' in out.detail and '곧게 빠져나오기 안 함' in out.detail
    assert motion.calls == []


def test_unknown_position_without_amcl_is_refused():
    """위치 모름이고 AMCL도 없으면 실패."""
    motion = FakeMotion(pose=None)
    out = driver(motion).navigate('SHIP_1', NODES['SHIP_1'])
    assert not out.ok and 'AMCL' in out.detail and motion.calls == []


def test_unknown_order_node_is_refused():
    """그래프에 없는 order node는 실패."""
    motion = FakeMotion()
    out = driver(motion, at='PRE_SHIP_1').navigate('NOWHERE', NavTarget(0, 0, 0, 'map'))
    assert not out.ok and '그래프에 없음' in out.detail


@pytest.mark.parametrize('node_id', NOT_IN_GRAPH)
def test_config_nodes_missing_from_graph_are_refused_without_moving(node_id):
    """설정에만 있고 그래프에 없는 node(STORE_1·STORE_2)는 graph 주행에서 움직이지 않고 실패한다(직접 주행으로 바꾸지 않음)."""
    assert node_id in NODES and graph().destination_of(node_id) is None

    motion = FakeMotion()
    out = driver(motion, at='PRE_SHIP_1').navigate(node_id, NODES[node_id])

    assert not out.ok and '그래프에 없음' in out.detail and motion.calls == []


def test_every_config_node_is_in_graph_or_listed_as_missing():
    """설정 node 표는 그래프에 있는 node와 그래프에 없다고 적어 둔 node로만 나뉜다(새로 빠진 node를 놓치지 않게)."""
    g = graph()
    missing = {n for n in NODES if g.destination_of(n) is None}

    assert missing == set(NOT_IN_GRAPH)


# ---------------------------------------------------------------- 실패·취소

def test_middle_edge_failure_stops_and_forgets_position():
    """중간 edge 실패: 그 자리에서 멈추고(다음 동작 없음) 설명에 edge·오류 코드, 위치는 모름으로."""
    motion = FakeMotion(docked='CELL_1', fail={2}, pose=(0.16, -0.50, HALF_PI))
    d = driver(motion)
    out = d.navigate('SHIP_1', NODES['SHIP_1'])
    assert not out.ok and len(motion.calls) == 3
    assert 'edge AISLE_R_B→AISLE_M_B navigate 실패' in out.detail and 'COLLISION_AHEAD' in out.detail
    assert d.at is None


def test_cell_lane_failure_is_not_retried():
    """셀 직선 구간 실패는 다시 시도하지 않고 설명에 그렇게 남긴다."""
    motion = FakeMotion(docked='CELL_1', fail={0}, pose=(0.16, -0.50, HALF_PI))
    out = driver(motion).navigate('SHIP_1', NODES['SHIP_1'])
    assert not out.ok and motion.calls == [('backup', 4.8, 0.10, 96.0)]
    assert '다시 시도 안 함' in out.detail


def test_cancel_stops_between_steps():
    """동작 중 취소: 다음 동작을 부르지 않고 멈춘다."""
    motion = FakeMotion(docked='CELL_1', cancel_at=1, pose=(0.16, -0.50, HALF_PI))
    d = driver(motion)
    out = d.navigate('SHIP_1', NODES['SHIP_1'])
    assert not out.ok and len(motion.calls) == 2 and d.at is None


def test_success_remembers_destination_for_next_order():
    """성공하면 도착 node를 기억해 다음 주행의 출발로 쓴다(PRE_SHIP_1 → PRE_SHIP_2는 줄 안 전진 1.15 m, 회전 없음).
    도킹 자리 기억은 주행이 지웠으므로 다음 주행은 CELL_1이 아니라 도착 node에서 출발한다(BA-12)."""
    motion = FakeMotion(docked='CELL_1', pose=(0.16, -0.50, HALF_PI))
    d = driver(motion)
    assert d.navigate('SHIP_1', NODES['SHIP_1']).ok and d.at == 'PRE_SHIP_1'
    assert motion.docked == '' and motion.left_docked_at == [0]     # 첫 단계(후진) 직전에 도킹 자리 기억을 지움
    motion.pose_value = (-7.425, 1.45, -HALF_PI)
    motion.calls.clear()
    assert d.navigate('SHIP_2', NODES['SHIP_2']).ok
    assert motion.calls == [('drive', 1.15, 0.10, 23.0)]


def test_config_rejects_bad_values():
    """속도·시간 여유는 0보다 큰 유한한 수."""
    with pytest.raises(ValueError):
        GraphDriveConfig(straight_speed_mps=0.0)
    with pytest.raises(ValueError):
        GraphDriveConfig(spin_time_allowance_s=float('nan'))


# ---------------------------------------------------------------- OrderRunner와 함께

def test_order_runner_reports_only_order_nodes_and_drives_whole_route():
    """그래프 주행을 끼운 OrderRunner: driving은 펼친 길 내내 참, lastNodeId는 order node만(중간 그래프 node 없음)."""
    motion = FakeMotion(docked='CELL_1', pose=(0.16, -0.50, HALF_PI))
    d = driver(motion)
    seen = []
    runner = None

    def record(call):
        """동작마다 그때의 state 사본."""
        seen.append(runner.snapshot())
        return Outcome(True, 'ok')
    ports = motion.ports()
    ports.navigate = lambda t, _node_id: (motion.calls.append(('nav',)), record(None))[1]
    ports.backup = lambda *a: (motion.calls.append(('backup',)), record(None))[1]
    # spin은 자세도 돌린다(돈 뒤 방향 검사가 줄 방향을 보게, BA-11)
    ports.spin = lambda yaw, _s: (motion.calls.append(('spin',)), setattr(motion, 'pose_value', motion._turn(yaw)),
                                  record(None))[2]
    ports.drive_on_heading = lambda *a: (motion.calls.append(('drive',)), record(None))[1]
    d._ports = ports

    runner = OrderRunner(Ports(d.navigate, lambda *a: Outcome(True, 'ok')), {'drop': 'lift/{loadId}/drop'}, NODES,
                         drive_to_first_node=True)
    msg = {'headerId': 1, 'timestamp': '2026-12-04T00:00:00.000Z', 'version': '3.0.0', 'manufacturer': 'e',
           'serialNumber': 'amr_1', 'orderId': 'o1', 'orderUpdateId': 0, 'edges': [],
           'nodes': [{'nodeId': 'SHIP_1', 'sequenceId': 0, 'released': True,
                      'actions': [{'actionId': 'a1', 'actionType': 'drop', 'blockingType': 'HARD',
                                   'actionParameters': [{'key': 'loadId', 'value': 'p1'}]}]}]}
    assert runner.receive(msg)
    assert runner.run() == 'SUCCEEDED'
    assert len(seen) == 6 and all(s['driving'] for s in seen)
    assert {s['lastNodeId'] for s in seen} == {''}
    assert runner.snapshot()['lastNodeId'] == 'SHIP_1'


def test_order_runner_middle_failure_is_node_unreachable():
    """중간 edge 실패는 order 실패, 오류 NODE_UNREACHABLE(설명에 edge), lastNodeId 그대로."""
    motion = FakeMotion(docked='CELL_1', fail={1}, pose=(0.16, -0.50, HALF_PI))
    d = driver(motion)
    runner = OrderRunner(Ports(d.navigate, lambda *a: Outcome(True, 'ok')), {}, NODES)
    msg = {'headerId': 1, 'timestamp': '2026-12-04T00:00:00.000Z', 'version': '3.0.0', 'manufacturer': 'e',
           'serialNumber': 'amr_1', 'orderId': 'o1', 'orderUpdateId': 0, 'edges': [],
           'nodes': [{'nodeId': 'SHIP_1', 'sequenceId': 0, 'released': True, 'actions': []}]}
    assert runner.receive(msg) and runner.run() == 'FAILED'
    err = runner.snapshot()['errors'][-1]
    assert err['errorType'] == 'NODE_UNREACHABLE' and 'TP_CELL_1→AISLE_R_B' in err['errorDescription']
    assert runner.snapshot()['lastNodeId'] == ''


# ---------------------------------------------------------------- 도킹한 자리 기억(출발 위치)

def test_docked_slot_set_by_pick_dock_and_cleared_by_undock():
    """pick 도킹 성공이면 그 자리를 기억하고(그래프 출발 = 자리), drop 뒤 빠져나오기 성공이면 지운다(출발 = 접근점)."""
    from types import SimpleNamespace

    from eyetoarm_amr.docking import DockConfig, DockedSlot, DockPorts, with_docking
    from test_docking import P, Robot

    robot = Robot(attached=True)
    robot.runner = SimpleNamespace(action_node_id='CELL_1')
    slot = DockedSlot()
    ports = DockPorts(dock=robot.dock, undock=robot.undock, announce=robot.announce, node_id=robot.node_id,
                      under_pallet=robot.under_pallet, attached=lambda: robot.attached, slot=slot)
    run = with_docking(robot.run_action, DockConfig('nav2'), ports)

    assert run('lift/p/pick', 'pick', {'loadId': P}).ok and slot.node_id == 'CELL_1'
    robot.runner = SimpleNamespace(action_node_id='SHIP_1')
    assert run('lift/p/drop', 'drop', {'loadId': P}).ok and slot.node_id == ''


def test_failed_undock_keeps_docked_slot():
    """빠져나오기가 실패하면(파레트 밑) 자리 기억을 지우지 않는다."""
    from types import SimpleNamespace

    from eyetoarm_amr.docking import DockConfig, DockedSlot, DockPorts, with_docking
    from test_docking import P, Robot

    robot = Robot(attached=True, undock_ok=False)
    robot.runner = SimpleNamespace(action_node_id='CELL_1')
    slot = DockedSlot()
    ports = DockPorts(dock=robot.dock, undock=robot.undock, announce=robot.announce, node_id=robot.node_id,
                      under_pallet=robot.under_pallet, attached=lambda: robot.attached, slot=slot)
    run = with_docking(robot.run_action, DockConfig('nav2'), ports)

    assert run('lift/p/pick', 'pick', {'loadId': P}).ok
    assert not run('lift/p/drop', 'drop', {'loadId': P}).ok and slot.node_id == 'CELL_1'


# ---------------------------------------------------------------- 도킹 자리에서 떠남·이미 그 자리(BA-12)

def test_leaving_docked_slot_clears_it_just_before_first_step():
    """도킹 자리(CELL_1)에서 출발하면 첫 단계(후진 4.80 m)를 부르기 직전에 도킹 자리 기억을 한 번만 지운다."""
    motion = FakeMotion(docked='CELL_1', pose=(0.16, -0.50, HALF_PI))
    out = driver(motion).navigate('SHIP_1', NODES['SHIP_1'])

    assert out.ok, out.detail
    assert motion.left_docked_at == [0] and motion.docked == ''
    assert motion.calls[0] == ('backup', 4.8, 0.10, 96.0)


def test_first_step_failure_keeps_docked_slot_cleared_and_next_starts_from_amcl():
    """첫 단계(후진)가 실패해도 도킹 자리 기억은 지운 채로 두고, 다음 주행은 CELL_1에서 후진하지 않고 위치 추정
    (가까운 통로 node)에서 출발한다(BA-12: 실패 뒤 엉뚱한 곳에서 3.25 m 후진하던 것)."""
    motion = FakeMotion(docked='CELL_1', fail={0}, pose=(0.16, -0.50, HALF_PI))
    d = driver(motion)
    assert not d.navigate('SHIP_1', NODES['SHIP_1']).ok
    assert motion.docked == '' and d.at is None

    # 사람이 로봇을 통로로 옮긴 뒤 다시 보냄: AISLE_M_B (−6.865, 1.65) 가까이
    motion.fail.clear()
    motion.pose_value = (-6.5, 1.0, 0.3)
    motion.calls.clear()
    out = d.navigate('SHIP_1', NODES['SHIP_1'])

    assert out.ok, out.detail
    assert motion.calls[0] == ('nav', -6.865, 1.65, 0.3)
    assert 'backup' not in kinds(motion)


def test_first_step_failure_on_lane_refuses_next_drive():
    """첫 단계(후진)가 실패해 로봇이 셀 줄 위에 남으면, 다음 주행은 도킹 자리에서 출발하지 않고 줄 위라 움직이지 않는다
    (run3처럼 도킹 자리 기억이 남아 눈감고 후진하지 않음). 방향을 5° 틀어 두어 곧게 빠져나오기(#715)도 하지 않는다."""
    motion = FakeMotion(docked='CELL_1', fail={0}, pose=(0.16, -0.50, HALF_PI + math.radians(5.0)))
    d = driver(motion)
    assert not d.navigate('SHIP_1', NODES['SHIP_1']).ok

    out = d.navigate('SHIP_2', NODES['SHIP_2'])

    assert not out.ok and '직선 줄 위' in out.detail
    assert motion.calls == [('backup', 4.8, 0.10, 96.0)]      # 처음 실패한 후진 하나뿐


# ---------------------------------------------------------------- 줄에서 곧게 빠져나오기(#715)

def test_lane_back_out_then_continues_graph_drive():
    """위치 모름·셀 줄 가운데·줄에 들어가는 방향이면 돌지 않고 회전 지점까지 곧게 후진한 뒤 거기서 길을 이어 간다."""
    motion = FakeMotion(pose=(0.16, -3.0, HALF_PI))          # TP_CELL_1(y −5.30)에서 2.30 m
    d = driver(motion)

    out = d.navigate('SHIP_1', NODES['SHIP_1'])

    assert out.ok, out.detail
    assert motion.calls[0] == ('backup', 2.3, 0.10, 46.0)
    assert motion.moves[0][2] == pytest.approx((0.16, -5.3, HALF_PI))
    assert motion.settle_timeouts[0] == 10.0                  # 멈춘 뒤 새 위치 추정을 먼저 받음
    assert kinds(motion)[1:] == ['nav', 'nav', 'nav', 'drive'] and d.at == 'PRE_SHIP_1'   # 접근점 도착


def test_lane_back_out_on_ship_lane():
    """출하 줄(PRE_SHIP_2)에서도 같은 조건이면 TP_SHIP까지 곧게 후진한다(적용 범위: 모든 직선 줄)."""
    motion = FakeMotion(pose=(-7.425, 0.3, -HALF_PI))         # TP_SHIP(y 1.65)에서 1.35 m

    out = driver(motion).navigate('PARK', NODES['PARK'])

    assert out.ok, out.detail
    assert motion.calls[0] == ('backup', 1.35, 0.10, 27.0)


@pytest.mark.parametrize('pose, reason', [
    ((0.22, -3.0, HALF_PI), '옆으로 0.060 m'),
    ((0.16, -3.0, HALF_PI + math.radians(3.0)), '줄 방향 차 +3.0°'),
    ((0.16, -3.0, -HALF_PI), '줄 방향 차 +180.0°'),
])
def test_lane_back_out_refused_when_condition_fails(pose, reason):
    """옆 거리·방향 조건이 하나라도 안 맞으면 움직이지 않고, 사유에 안 맞은 조건이 보인다."""
    motion = FakeMotion(pose=pose)

    out = driver(motion).navigate('SHIP_1', NODES['SHIP_1'])

    assert not out.ok and '직선 줄 위' in out.detail and reason in out.detail
    assert motion.calls == []


def test_lane_back_out_refused_without_fresh_pose():
    """멈춘 뒤 새 위치 추정을 못 받으면 옛 AMCL 값으로 후진하지 않고 거부한다."""
    motion = FakeMotion(pose=(0.16, -3.0, HALF_PI), settle_fail='10.0 s 안에 멈추지 않음')

    out = driver(motion).navigate('SHIP_1', NODES['SHIP_1'])

    assert not out.ok and '새 위치 추정을 못 받음' in out.detail and '10.0 s 안에 멈추지 않음' in out.detail
    assert motion.calls == []


def test_lane_back_out_uses_settled_pose_not_stale_pose():
    """조건은 멈추기 전 AMCL이 아니라 멈춘 뒤 새 위치로 잰다(멈추기 전 방향이 늦어 3° 어긋나 보여도 새 값이 맞으면 후진)."""
    motion = FakeMotion(pose=(0.16, -3.0, HALF_PI), amcl_lag=math.radians(3.0))

    out = driver(motion).navigate('SHIP_1', NODES['SHIP_1'])

    assert out.ok, out.detail
    assert motion.calls[0] == ('backup', 2.3, 0.10, 46.0)


def test_lane_back_out_failure_is_refused_and_position_unknown():
    """후진이 실패하면 거부하고 그래프 위치는 모름으로 둔다(다시 후진하지 않음)."""
    motion = FakeMotion(pose=(0.16, -3.0, HALF_PI), fail={0})
    d = driver(motion)

    out = d.navigate('SHIP_1', NODES['SHIP_1'])

    assert not out.ok and '직선 줄 위' in out.detail and '후진 실패' in out.detail and 'COLLISION_AHEAD' in out.detail
    assert motion.calls == [('backup', 2.3, 0.10, 46.0)] and d.at is None


def test_lane_back_out_distance_beyond_slot_uses_measured_distance():
    """멈춘 뒤 새 위치가 줄 끝(CELL_1) node 너머(한도 0.30 m 안)면 줄 길이 4.80 m로 줄이지 않고 잰 거리 5.00 m를 후진해
    회전 지점에 선다(#733: 줄이면 회전 지점에 못 미쳐 선 채 회전 지점으로 기록됨)."""
    motion = FakeMotion(pose=(0.16, -0.6, HALF_PI))
    d = driver(motion)
    d._ports.settled_pose = lambda _t: ((0.16, -0.3, HALF_PI), '')   # 회전 지점에서 5.00 m(자리 너머 0.20 m)

    d.navigate('SHIP_1', NODES['SHIP_1'])

    assert motion.calls[0] == ('backup', 5.0, 0.10, 100.0)


def test_lane_back_out_refused_when_settled_pose_beyond_extension():
    """멈추기 전 AMCL은 줄 위였어도 멈춘 뒤 새 위치가 자리 너머 0.30 m를 넘으면 후진하지 않고 거부한다."""
    motion = FakeMotion(pose=(0.16, -0.6, HALF_PI))
    d = driver(motion)
    d._ports.settled_pose = lambda _t: ((0.16, -0.15, HALF_PI), '')  # 자리 너머 0.35 m

    out = d.navigate('SHIP_1', NODES['SHIP_1'])

    assert not out.ok and '직선 줄 위' in out.detail and '자리 너머 0.30 m를 넘음' in out.detail
    assert motion.calls == []


@pytest.mark.parametrize('beyond', [0.01, 0.05, 0.25])
def test_lane_back_out_from_beyond_slot_node(beyond):
    """도킹해 자리 node(CELL_1)보다 더 들어가 선 로봇(위치 모름)도 줄 위로 보고, 돌지 않고 회전 지점까지 곧게 후진한 뒤
    길을 이어 간다(#733, Gazebo #729 T4: node 너머 8 mm를 줄 밖으로 봐 줄 안에서 navigate함)."""
    motion = FakeMotion(pose=(0.16, -0.5 + beyond, HALF_PI))
    d = driver(motion)

    out = d.navigate('SHIP_1', NODES['SHIP_1'])

    assert out.ok, out.detail
    distance = round(4.8 + beyond, 3)
    assert motion.calls[0] == ('backup', distance, 0.10, round(distance / 0.10 * 2.0, 1))
    assert motion.moves[0][2] == pytest.approx((0.16, -5.3, HALF_PI))      # 회전 지점에 섬
    assert kinds(motion)[1] == 'nav'                                        # 줄 안에서는 navigate 안 함


@pytest.mark.parametrize('beyond', [0.01, 0.05, 0.25])
def test_lane_back_out_from_beyond_ship_slot_node(beyond):
    """출하 줄 가장 바깥 자리(SHIP_2) node 너머도 같다."""
    motion = FakeMotion(pose=(-7.425, -0.35 - beyond, -HALF_PI))

    out = driver(motion).navigate('PARK', NODES['PARK'])

    assert out.ok, out.detail
    distance = round(2.0 + beyond, 3)
    assert motion.calls[0] == ('backup', distance, 0.10, round(distance / 0.10 * 2.0, 1))
    assert motion.moves[0][2] == pytest.approx((-7.425, 1.65, -HALF_PI))


def test_lane_back_out_failure_then_next_order_with_wobbling_amcl_never_navigates():
    """Gazebo #729 T4 재현: CELL_1에 도킹해 있다가 연결부를 다시 띄워(도킹 자리 기억 없음) 후진이 실패한 뒤, AMCL이
    자리 node 앞뒤로 몇 mm 흔들려도 다음 주문은 줄 위로 보고 다시 곧게 후진만 한다(가까운 통로 node로 navigate 안 함)."""
    motion = FakeMotion(pose=(0.163, -0.508, HALF_PI), fail={0, 1, 2})
    d = driver(motion)

    for y in (-0.508, -0.492, -0.49):                     # 자리 node(y −0.50) 앞 8 mm, 너머 8·10 mm
        motion.pose_value = (0.163, y, HALF_PI)
        out = d.navigate('SHIP_2', NODES['SHIP_2'])
        assert not out.ok and '직선 줄 위' in out.detail and '후진 실패' in out.detail

    assert kinds(motion) == ['backup', 'backup', 'backup']
    assert [c[1] for c in motion.calls] == [4.792, 4.808, 4.81]


def test_lane_back_out_stops_on_cancel():
    """새 위치를 받은 뒤 취소가 들어오면 후진하지 않는다."""
    motion = FakeMotion(pose=(0.16, -3.0, HALF_PI))
    d = driver(motion)

    def settled(_t):
        """새 위치를 주면서 취소를 켠다."""
        motion.is_cancelled = True
        return motion.pose_value, ''

    d._ports.settled_pose = settled

    out = d.navigate('SHIP_1', NODES['SHIP_1'])

    assert not out.ok and 'cancelOrder' in out.detail and motion.calls == []


def test_lane_back_out_lateral_limit_is_configurable():
    """옆 거리 한도는 설정값이다(0.10 m로 늘리면 0.06 m 벗어난 위치에서도 후진)."""
    motion = FakeMotion(pose=(0.22, -3.0, HALF_PI))
    config = GraphDriveConfig(lane_exit_lateral_tolerance_m=0.10)

    out = driver(motion, config=config).navigate('SHIP_1', NODES['SHIP_1'])

    assert out.ok, out.detail
    assert motion.calls[0][0] == 'backup'


@pytest.mark.parametrize('value', [0.0, -0.05, math.inf, math.nan, True])
def test_lane_exit_lateral_tolerance_rejects_bad_value(value):
    """옆 거리 한도는 0보다 큰 유한한 수만 받는다."""
    with pytest.raises(ValueError):
        GraphDriveConfig(lane_exit_lateral_tolerance_m=value)


def test_cancel_before_first_step_keeps_docked_slot():
    """첫 단계를 부르기 전에 취소되면 움직이지 않았으므로 도킹 자리 기억을 지우지 않는다."""
    motion = FakeMotion(docked='CELL_1', pose=(0.16, -0.50, HALF_PI))
    d = driver(motion)
    d._ports.cancelled = iter([False, True]).__next__      # 주행 시작 확인은 통과, 첫 단계 앞에서 취소

    out = d.navigate('SHIP_1', NODES['SHIP_1'])

    assert not out.ok and 'cancelOrder' in out.detail
    assert motion.calls == [] and motion.docked == 'CELL_1' and motion.left_docked_at == []


def test_refused_departure_keeps_docked_slot():
    """도킹 자리에서 방향이 맞지 않아 출발을 거부하면(움직이지 않음) 도킹 자리 기억을 지우지 않는다."""
    motion = FakeMotion(docked='CELL_1', pose=(0.16, -0.50, 0.0))   # 줄 방향(+y)에서 90° 옆을 봄

    out = driver(motion).navigate('SHIP_1', NODES['SHIP_1'])

    assert not out.ok and '돌 수 없는데' in out.detail
    assert motion.calls == [] and motion.docked == 'CELL_1'


@pytest.mark.parametrize('slot', ['CELL_1', 'SHIP_2', 'CHARGER_1'])
def test_already_docked_at_order_node_does_not_move(slot):
    """이미 그 order node 자리에 도킹해 있으면 움직이지 않고 성공, 도킹 자리 기억·그래프 위치는 그대로, 로그에 이유."""
    motion = FakeMotion(docked=slot, pose=(0.0, 0.0, 0.0))
    logs = []
    d = GraphDriver(graph(), motion.ports(), GraphDriveConfig(), log=logs.append)
    d._set_at('PRE_SHIP_1')

    out = d.navigate(slot, NODES[slot])

    assert out.ok and '이미 그 자리에 도킹해 있음' in out.detail
    assert motion.calls == [] and motion.docked == slot and motion.left_docked_at == []
    assert d.at == 'PRE_SHIP_1'
    assert any('이미 그 자리에 도킹해 있어 움직이지 않음' in line for line in logs)


def test_docked_at_other_slot_drives_as_before():
    """다른 자리(CELL_1)에 도킹해 있으면 지금처럼 그 자리에서 출발한다(CELL_2로: 후진 4.80 m부터)."""
    motion = FakeMotion(docked='CELL_1', pose=(0.16, -0.50, HALF_PI))

    out = driver(motion).navigate('CELL_2', NODES['CELL_2'])

    assert out.ok, out.detail
    assert motion.calls[0] == ('backup', 4.8, 0.10, 96.0) and motion.docked == ''


def test_two_order_move_pallet_from_docked_slot():
    """E의 MOVE_PALLET처럼 [CELL_1 pick, SHIP_1 drop] 두 node: 이미 CELL_1에 도킹해 있으면 첫 node는 움직이지 않고,
    둘째 node는 CELL_1에서 후진 한 번으로 출발한다(접근점으로 다시 들어갔다 나오지 않음, BA-12 run3)."""
    motion = FakeMotion(docked='CELL_1', pose=(0.16, -0.50, HALF_PI))
    d = driver(motion)

    assert d.navigate('CELL_1', NODES['CELL_1']).ok and motion.calls == []
    assert d.navigate('SHIP_1', NODES['SHIP_1']).ok

    assert kinds(motion).count('backup') == 1 and motion.calls[0] == ('backup', 4.8, 0.10, 96.0)
    assert motion.docked == ''


# ---------------------------------------------------------------- 위치 모를 때 들어갈 node(회전 지점 제외)

def test_nearest_aisle_node_never_picks_turn_point():
    """위치 모를 때 들어갈 node는 통로 node만: 회전 지점(TP_*) 바로 위에서도 가장 가까운 통로 node를 고른다."""
    g = graph()
    turn_points = [n for n in g.nodes.values() if n.node_id.startswith('TP_')]
    assert turn_points

    for tp in turn_points:
        picked = g.nearest_aisle_node(tp.x, tp.y)
        assert picked is not None and picked.startswith('AISLE_'), (tp.node_id, picked)


# #740: 목적지 PARK 기준으로 고르므로 셀 회전 지점 위에서는 곧은 거리로 가장 가까운 AISLE_L_B·AISLE_R_B(7.03 + 그래프 7.41·
# 10.71 m)가 아니라 AISLE_M_B(7.92·9.88 + 3.76 m)로 들어간다. 회전 지점을 고르지 않는 것은 그대로.
@pytest.mark.parametrize('pose, entry', [((-7.425, 1.65, 0.0), (-6.865, 1.65)),     # TP_SHIP 위 → AISLE_M_B
                                         ((0.16, 5.30, 0.2), (-6.865, 1.65)),      # TP_CELL_2 위 → AISLE_M_B
                                         ((0.16, -5.30, 0.0), (-6.865, 1.65))])    # TP_CELL_1 위 → AISLE_M_B
def test_unknown_position_at_turn_point_enters_via_aisle_node(pose, entry):
    """위치 모름이고 회전 지점 위에 있어도 회전 지점으로 navigate하지 않고 통로 node(목적지 기준, #740)로 먼저 간다."""
    motion = FakeMotion(pose=pose)

    out = driver(motion).navigate('PARK', NODES['PARK'])

    assert out.ok, out.detail
    assert motion.calls[0][:3] == ('nav',) + entry and motion.calls[0][3] == round(pose[2], 4)


def test_graph_without_aisle_node_refuses_unknown_position():
    """통로 node가 없는 그래프에서 위치를 모르면 회전 지점으로 대신 가지 않고 움직이지 않는다."""
    from eyetoarm_amr.route_graph import TURN, GraphNode, RouteGraph

    g = RouteGraph()
    g.add_node(GraphNode('TP_X', 0.0, 0.0, TURN))
    motion = FakeMotion(pose=(0.1, 0.0, 0.0))

    out = GraphDriver(g, motion.ports(), GraphDriveConfig()).navigate('TP_X', NavTarget(0.0, 0.0, 0.0, 'map'))

    assert not out.ok and '통로 node가 없음' in out.detail and motion.calls == []


# ---------------------------------------------------------------- 회전 금지 node(#582 r1 결함 1)

def facing_at(g, node):
    """자리·접근점에 선 로봇의 방향: 접근점 → 자리 방향(도킹해 들어간 방향, 빠져나와도 그대로)."""
    n = g.nodes[node]
    slot = node if n.kind == 'slot' else n.slot_id
    return g.heading(g.approach_of_slot[slot], slot)


def start_cases():
    """출발 상태 전부: 각 자리에 도킹해 있음 + 각 접근점에 섬(지난 도착)."""
    g = graph()
    cases = []
    for node in sorted(g.nodes):
        n = g.nodes[node]
        if n.kind == 'slot':
            cases.append(('docked', node, (n.x, n.y, facing_at(g, node))))
        elif n.kind == 'approach':
            cases.append(('at', node, (n.x, n.y, facing_at(g, node))))
    return cases


def test_ship_2_pick_backs_out_to_turn_point_in_one_go():
    """SHIP_2 pick 뒤: SHIP_2 → TP_SHIP 후진 2.00 m 한 번(0.65 + 1.35, 비어 있는 SHIP_1 자리를 지남), 접근점에서 회전 없음.
    TP_CELL_1 navigate가 이미 셀 줄 방향으로 세우므로 spin은 생략(2° 미만은 돌지 않음)."""
    motion = FakeMotion(docked='SHIP_2', pose=(-7.425, -0.35, -HALF_PI))
    out = driver(motion).navigate('CELL_1', NODES['CELL_1'])
    assert out.ok, out.detail
    assert motion.calls[0] == ('backup', 2.0, 0.10, 40.0)
    assert kinds(motion) == ['backup', 'nav', 'nav', 'nav', 'drive']   # TP_SHIP에서 AISLE_M_B·AISLE_R_B·TP_CELL_1


@pytest.mark.parametrize('at, distance', [('PRE_SHIP_1', 0.2), ('PRE_SHIP_2', 1.35)])
def test_ship_drop_departure_backs_out_to_turn_point(at, distance):
    """출하장 drop 뒤(빠져나와 접근점, 빈 로봇): 접근점 → TP_SHIP 후진 → 충전소 접근점 navigate. 접근점에서 회전 없음."""
    g = graph()
    motion = FakeMotion(pose=(g.nodes[at].x, g.nodes[at].y, -HALF_PI))
    out = driver(motion, at=at).navigate('CHARGER_1', NODES['CHARGER_1'])
    assert out.ok, out.detail
    assert motion.calls == [('backup', distance, 0.10, round(distance / 0.10 * 2, 1)),
                            ('nav', -7.425, 4.85, round(NODES['CHARGER_1'].theta, 4))]


def test_charger_departure_turns_only_at_allowed_approach():
    """충전 뒤(충전소에 도킹, +y를 봄) → SHIP_2: 충전소 → 접근점 후진 0.65 m → 접근점(빈 로봇 회전 허용)에서 TP_SHIP으로
    navigate → TP_SHIP에서 이미 줄 방향이라 spin 생략(2° 미만은 돌지 않음) → 줄 안 전진 0.20·1.15 m."""
    motion = FakeMotion(docked='CHARGER_1', pose=(-7.425, 5.50, HALF_PI))
    out = driver(motion).navigate('SHIP_2', NODES['SHIP_2'])
    assert out.ok, out.detail
    assert motion.calls == [('backup', 0.65, 0.10, 13.0), ('nav', -7.425, 1.65, round(-HALF_PI, 4)),
                            ('drive', 0.2, 0.10, 4.0), ('drive', 1.15, 0.10, 23.0)]


def test_wrong_heading_at_no_turn_node_is_refused_before_moving():
    """회전 금지 node(PRE_SHIP_1)에서 로봇이 옆을 보고 있으면(AMCL) 움직이지 않고 실패(돌지 않음)."""
    motion = FakeMotion(pose=(-7.425, 1.45, 0.0))
    out = driver(motion, at='PRE_SHIP_1').navigate('CELL_1', NODES['CELL_1'])
    assert not out.ok and motion.calls == []
    assert 'PRE_SHIP_1에서는 돌 수 없는데' in out.detail and '90°' in out.detail


def test_small_heading_error_at_no_turn_node_is_accepted():
    """허용 각(0.35 rad) 안의 방향 차이는 받아들인다."""
    motion = FakeMotion(pose=(-7.425, 1.45, -HALF_PI + 0.3))
    assert driver(motion, at='PRE_SHIP_1').navigate('CELL_1', NODES['CELL_1']).ok


@pytest.mark.parametrize('kind, start, pose', start_cases(), ids=lambda v: v if isinstance(v, str) else '')
def test_no_turn_at_no_turn_nodes_for_every_route(kind, start, pose):
    """모든 출발(자리 도킹·접근점) × 모든 order node: 회전 지점·통로·회전 허용 node가 아닌 곳에서는 spin이 없고,
    navigate는 지금 방향으로 출발하고(±0.35 rad), 직선 동작은 다음 node에 닿는다."""
    g = graph()
    fixed = {(round(n.x, 3), round(n.y, 3)) for n in g.nodes.values() if n.node_id not in g.turn_allowed}
    allowed = {(round(n.x, 3), round(n.y, 3)) for n in g.nodes.values() if n.node_id in g.turn_allowed}
    places = {(round(n.x, 3), round(n.y, 3)) for n in g.nodes.values()}

    for goal in GRAPH_NODES:
        motion = FakeMotion(pose=pose, docked=start if kind == 'docked' else '')
        out = driver(motion, at=start if kind == 'at' else None).navigate(goal, NODES[goal])
        assert out.ok, (start, goal, out.detail)

        for what, before, after in motion.moves:
            here = (round(before[0], 3), round(before[1], 3))
            assert (round(after[0], 3), round(after[1], 3)) in places, (start, goal, what, after)
            if here not in fixed or here in allowed:
                continue
            assert what != 'spin', (start, goal, here)
            if what == 'nav' and math.hypot(after[0] - before[0], after[1] - before[1]) > 1e-6:
                go = math.atan2(after[1] - before[1], after[0] - before[0])
                assert abs(wrap_angle(go - before[2])) <= 0.35, (start, goal, here, go, before[2])


# ---------------------------------------------------------------- 직선 줄·회전 허용 설정

def test_lane_must_start_at_turn_point_and_be_straight():
    """직선 줄은 회전 지점(TP_*)에서 시작하고 node가 한 직선 위에 있어야 한다."""
    import yaml
    layout = yaml.safe_load(LAYOUT.read_text(encoding='utf-8'))
    with pytest.raises(RouteGraphError, match='첫 node는 회전 지점'):
        graph_from_layout(layout, SETTINGS.aisle_edges, [['PRE_SHIP_1', 'SHIP_1']])
    with pytest.raises(RouteGraphError, match='직선에서'):
        graph_from_layout(layout, SETTINGS.aisle_edges, [['TP_SHIP', 'PRE_CELL_1', 'SHIP_2']])
    with pytest.raises(RouteGraphError, match='없는 node'):
        graph_from_layout(layout, SETTINGS.aisle_edges, [['TP_SHIP', 'NOWHERE']])
    with pytest.raises(RouteGraphError, match='turn_allowed_nodes: 없는 node'):
        graph_from_layout(layout, SETTINGS.aisle_edges, [], ['NOWHERE'])


def test_without_ship_lane_setting_ship_departure_would_turn():
    """설정 출하 줄이 없으면 PRE_SHIP_1에서 TP_SHIP(뒤쪽)으로 navigate하려다 회전 금지로 거부된다(r1 결함 재현 방지)."""
    import yaml
    layout = yaml.safe_load(LAYOUT.read_text(encoding='utf-8'))
    edges = list(SETTINGS.aisle_edges) + [('TP_SHIP', 'PRE_SHIP_1')]
    g = graph_from_layout(layout, edges, [], SETTINGS.turn_allowed_nodes)
    motion = FakeMotion(pose=(-7.425, 1.45, -HALF_PI))
    d = GraphDriver(g, motion.ports(), GraphDriveConfig())
    d._set_at('PRE_SHIP_1')
    out = d.navigate('CELL_1', NODES['CELL_1'])
    assert not out.ok and motion.calls == [] and '돌 수 없는데' in out.detail


@pytest.mark.parametrize('route, message', [
    ({'straight_lanes': [['TP_SHIP']]}, 'straight_lanes'),
    ({'straight_lanes': 'TP_SHIP'}, 'straight_lanes'),
    ({'turn_allowed_nodes': ['']}, 'turn_allowed_nodes'),
    ({'aisle_edges': [['A', 'A']]}, 'aisle_edges'),
    ({'aisle_edges': [['A']]}, 'aisle_edges'),
])
def test_bad_route_graph_settings_are_rejected(route, message):
    """설정 route_graph의 틀린 모양(줄 node 하나, 목록 아님, 빈 이름, 같은 이름 edge, 짝 아님)은 ValueError."""
    from eyetoarm_amr.settings import parse_settings
    with pytest.raises(ValueError, match=message):
        parse_settings({'route_graph': route}, 'map')


def test_route_graph_settings_are_read():
    """설정 파일의 통로 edge·출하 줄·회전 허용 node를 읽는다."""
    assert ('PRE_CHARGER_1', 'PRE_PARK') in [tuple(e) for e in SETTINGS.aisle_edges]
    assert SETTINGS.straight_lanes == [['TP_SHIP', 'PRE_SHIP_1', 'SHIP_1', 'PRE_SHIP_2', 'SHIP_2']]
    assert SETTINGS.turn_allowed_nodes == ['PRE_CHARGER_1', 'PRE_PARK']


def test_unknown_position_right_at_ship_turn_point_is_not_on_lane():
    """위치 모름이고 AMCL이 TP_SHIP 바로 옆(0.10 m 안)이면 줄 위로 보지 않아 거부하지 않는다. 회전 지점은 진입 후보가
    아니므로(A 결정 2026-12-11) 가까운 통로 node AISLE_M_B로 먼저 간 뒤 TP_SHIP으로 돌아온다."""
    motion = FakeMotion(pose=(-7.425, 1.60, 0.0))
    out = driver(motion).navigate('SHIP_1', NODES['SHIP_1'])
    assert out.ok, out.detail
    assert motion.calls[:2] == [('nav', -6.865, 1.65, 0.0), ('nav', -7.425, 1.65, round(-HALF_PI, 4))]


@pytest.mark.parametrize('point, lane', [
    ((0.16, -0.49), 'CELL_1'), ((0.16, -0.45), 'CELL_1'), ((0.16, -0.25), 'CELL_1'),     # CELL_1 node 너머 0.01·0.05·0.25 m
    ((0.16, 0.49), 'CELL_2'), ((0.16, 0.25), 'CELL_2'),                                 # CELL_2 node 너머(반대 방향)
    ((-7.425, -0.36), 'SHIP_2'), ((-7.425, -0.60), 'SHIP_2'),                           # 출하 줄 SHIP_2 node 너머
    ((0.40, -0.30), 'CELL_1'),                                                          # 너머 0.20 m, 옆 0.24 m(옆 한도 0.30 안)
    ((0.16, -0.15), ''), ((0.16, 0.15), ''), ((-7.425, -0.70), ''),                     # 자리 너머 0.35 m: 한도 0.30 m 넘음
    ((0.50, -0.30), ''),                                                                # 너머 0.20 m지만 옆 0.34 m
    ((0.16, -5.25), ''), ((0.16, -5.35), ''), ((-7.425, 1.60), ''), ((-7.425, 1.70), ''),  # 회전 지점 둘레·바깥 그대로
])
def test_on_lane_covers_beyond_slot_node_only_up_to_limit(point, lane):
    """on_lane은 자리 node 너머 0.30 m까지 줄 위로 보고, 그보다 멀거나 회전 지점 둘레·바깥은 줄 밖 그대로다(#733)."""
    assert graph().on_lane(*point, GraphDriveConfig().cell_lane_tolerance_m) == lane


def test_on_lane_beyond_slot_limit_is_a_parameter():
    """자리 너머 거리는 인자다(0이면 고치기 전처럼 자리 node 너머는 줄 밖)."""
    g = graph()
    assert g.on_lane(0.16, -0.49, 0.30, beyond_slot_m=0.0) == ''
    assert g.on_lane(0.16, -0.15, 0.30, beyond_slot_m=0.40) == 'CELL_1'


@pytest.mark.parametrize('pose', [
    (0.16, -0.15, HALF_PI),       # CELL_1 자리 node 너머 0.35 m
    (0.40, -0.10, HALF_PI),       # CELL_1 너머 0.40 m, 옆 0.24 m(옆 한도 안)
    (-7.425, -1.30, -HALF_PI),    # 출하 줄 SHIP_2 너머 0.95 m
])
def test_unknown_position_beyond_lane_end_is_refused(pose):
    """줄 옆 한도 안이면서 자리 node 너머 0.30 m를 넘는 곳(셀 안쪽)은 navigate도 후진도 하지 않고 거부한다(#733)."""
    motion = FakeMotion(pose=pose)

    out = driver(motion).navigate('SHIP_1', NODES['SHIP_1'])

    assert not out.ok and '줄 끝 너머' in out.detail and '사람 확인' in out.detail
    assert motion.calls == []


@pytest.mark.parametrize('pose', [
    (0.50, -0.15, HALF_PI),       # CELL_1 너머 0.35 m지만 옆 0.34 m(옆 한도 밖)
    (-7.425, -1.40, -HALF_PI),    # SHIP_2 너머 1.05 m(줄 끝 너머 한도 1.0 m 밖)
])
def test_unknown_position_off_lane_and_not_beyond_end_goes_to_nearest_aisle_node(pose):
    """줄과 상관없는 곳(옆 한도 밖, 줄 끝 너머 1.0 m 밖)은 지금처럼 가까운 통로 node로 navigate한다."""
    motion = FakeMotion(pose=pose)

    driver(motion).navigate('SHIP_1', NODES['SHIP_1'])

    assert kinds(motion)[0] == 'nav'


# ---------------------------------------------------------------- spin 전 멈춤·새 위치(#612)

def test_spin_angle_uses_settled_pose_not_lagging_amcl():
    """회전 지점 도착 때 AMCL 방향이 0.3 rad 늦어도 spin 각은 멈춘 뒤 새 위치(실제 방향)로 센다. 직선은 줄 방향 그대로."""
    motion = FakeMotion(docked='SHIP_1', pose=(-7.425, 0.80, -HALF_PI + 0.1), nav_yaw_error=0.1, amcl_lag=0.3)
    out = driver(motion).navigate('CELL_2', NODES['CELL_2'])

    assert out.ok, out.detail
    spin = [c for c in motion.calls if c[0] == 'spin']
    assert spin == [('spin', -0.1, 20.0)]                     # 늦은 값이면 −0.1 + 0.3 = +0.2
    assert motion.settle_timeouts == [10.0, 10.0]             # spin 전·직진 전(BA-11) 기다림 상한(GraphDriveConfig 기본)
    assert motion.pose_value[2] == pytest.approx(-HALF_PI)    # spin 뒤 실제 방향 = 줄 방향


def test_spin_skipped_when_already_on_lane_heading():
    """멈춘 뒤 방향이 줄 방향과 2° 안이면 spin을 부르지 않고 바로 직선으로 간다."""
    motion = FakeMotion(pose=(0.16, -3.75, HALF_PI + math.radians(1.0)))
    out = driver(motion, at='TP_CELL_1').navigate('CELL_1', NODES['CELL_1'])

    assert out.ok, out.detail
    assert 'spin' not in kinds(motion)
    assert kinds(motion)[-1] == 'drive'


def test_spin_runs_when_off_by_more_than_skip_angle():
    """멈춘 뒤 방향이 줄 방향과 2°보다 많이 어긋나면 그 차이만큼 spin을 부른다."""
    motion = FakeMotion(pose=(0.16, -3.75, HALF_PI + math.radians(2.5)))
    out = driver(motion, at='TP_CELL_1').navigate('CELL_1', NODES['CELL_1'])

    assert out.ok, out.detail
    spins = [c[1] for c in motion.calls if c[0] == 'spin']
    assert spins == [pytest.approx(-math.radians(2.5), abs=1e-4)]


def test_spin_not_run_when_settle_times_out():
    """멈춤·새 위치 기다림이 상한을 넘기면 spin·직선을 부르지 않고 그 edge 실패(설명에 이유), 위치는 모름."""
    motion = FakeMotion(docked='SHIP_1', pose=(-7.425, 0.80, -HALF_PI + 0.1),
                        settle_fail='10.0 s 안에 멈추지 않음')
    d = driver(motion)
    out = d.navigate('CELL_2', NODES['CELL_2'])

    assert not out.ok
    assert 'TP_CELL_2→PRE_CELL_2 spin 실패' in out.detail and '10.0 s 안에 멈추지 않음' in out.detail
    assert kinds(motion) == ['backup', 'nav', 'nav', 'nav']   # spin·drive 없음
    assert d.at is None


def test_settle_timeout_config_rejects_bad_values():
    """기다림 상한은 0보다 큰 유한한 수."""
    for bad in (0.0, -1.0, float('inf'), float('nan')):
        with pytest.raises(ValueError):
            GraphDriveConfig(settle_timeout_s=bad)
    with pytest.raises(ValueError):
        SettleConfig(hold_s=0.0)


# ---------------------------------------------------------------- 직진 전 방향 검사(BA-11)

# 셀 1 줄: TP_CELL_1에서 +y(π/2)로 들어감. 로봇은 TP_CELL_1에 줄 방향에서 10° 틀어져 서 있다
CELL_1_OFF = (0.16, -3.75, HALF_PI + math.radians(10.0))


def spin_angles(motion):
    """부른 spin의 상대 각(도)."""
    return [math.degrees(c[1]) for c in motion.calls if c[0] == 'spin']


def test_heading_rechecked_after_spin_and_corrected_before_drive():
    """첫 spin이 3° 더 돌아 한도 2°를 넘으면, 다시 재서 그 차만큼 반대로 한 번 더 돈 뒤에 직진한다."""
    motion = FakeMotion(pose=CELL_1_OFF, spin_error=(math.radians(3.0),))
    out = driver(motion, at='TP_CELL_1').navigate('CELL_1', NODES['CELL_1'])

    assert out.ok, out.detail
    assert spin_angles(motion) == [pytest.approx(-10.0, abs=1e-2), pytest.approx(3.0, abs=1e-2)]
    assert kinds(motion) == ['spin', 'spin', 'drive']
    assert motion.settle_timeouts == [10.0, 10.0, 10.0]       # spin 전, 첫 spin 뒤, 다시 돈 뒤
    assert motion.pose_value[2] == pytest.approx(HALF_PI)     # 직진은 줄 방향으로


def test_heading_within_tolerance_after_spin_drives_without_retry():
    """spin 뒤 방향 차가 한도 안(1.5°)이면 다시 돌지 않고 직진한다."""
    motion = FakeMotion(pose=CELL_1_OFF, spin_error=(math.radians(1.5),))
    out = driver(motion, at='TP_CELL_1').navigate('CELL_1', NODES['CELL_1'])

    assert out.ok, out.detail
    assert kinds(motion) == ['spin', 'drive']


def test_heading_still_off_after_retries_fails_before_entering_lane():
    """D 통합시험 run1처럼 spin마다 10.2° 더 돌면(100° → 79.8° → 100.2° → 79.8°), 다시 돌기 2회(spin 3회) 뒤에도
    넘으므로 직진하지 않고 실패한다.
    설명에 edge·횟수·남은 차·한도가 보이고, 위치는 모름으로 둔다."""
    overshoot = math.radians(10.2)
    motion = FakeMotion(pose=CELL_1_OFF, spin_error=(overshoot, overshoot, overshoot))
    d = driver(motion, at='TP_CELL_1')
    out = d.navigate('CELL_1', NODES['CELL_1'])

    assert not out.ok
    assert kinds(motion) == ['spin', 'spin', 'spin']           # drive 없음: 줄에 들어가지 않음
    assert 'TP_CELL_1→PRE_CELL_1 spin 실패' in out.detail
    assert 'spin 3회(다시 돌기 2회) 뒤에도 줄 방향 차 +10.2°가 한도 2.0°를 넘음' in out.detail
    assert '멈춘 뒤 AMCL 방향 79.8°, 줄 방향 90.0°' in out.detail
    assert '직진하지 않음' in out.detail
    assert d.at is None


def test_heading_retry_zero_fails_after_first_spin():
    """다시 돌기 0회 설정이면 첫 spin 뒤 한도를 넘을 때 다시 돌지 않고 실패한다."""
    motion = FakeMotion(pose=CELL_1_OFF, spin_error=(math.radians(3.0),))
    out = driver(motion, at='TP_CELL_1', config=GraphDriveConfig(heading_retry_max=0)).navigate(
        'CELL_1', NODES['CELL_1'])

    assert not out.ok
    assert kinds(motion) == ['spin']
    assert 'spin 1회(다시 돌기 0회) 뒤에도 줄 방향 차 +3.0°' in out.detail


def test_heading_tolerance_is_configurable():
    """한도를 5°로 넓히면 spin 뒤 3° 차는 받아들여 다시 돌지 않고 직진한다."""
    motion = FakeMotion(pose=CELL_1_OFF, spin_error=(math.radians(3.0),))
    config = GraphDriveConfig(heading_tolerance_rad=math.radians(5.0))
    out = driver(motion, at='TP_CELL_1', config=config).navigate('CELL_1', NODES['CELL_1'])

    assert out.ok, out.detail
    assert kinds(motion) == ['spin', 'drive']


def test_no_pose_after_spin_means_no_drive():
    """spin 뒤 멈춤·새 위치 추정을 못 받으면 방향을 모르므로 직진하지 않고 실패한다(설명에 이유)."""
    motion = FakeMotion(pose=CELL_1_OFF, settle_fail_from=1)
    d = driver(motion, at='TP_CELL_1')
    out = d.navigate('CELL_1', NODES['CELL_1'])

    assert not out.ok
    assert kinds(motion) == ['spin']
    assert 'spin 1회 뒤 방향 검사용 멈춤·새 위치 추정 기다림 실패, 직진하지 않음' in out.detail
    assert '멈춘 뒤 AMCL 위치가 안 옴' in out.detail
    assert d.at is None


def test_cancel_during_heading_check_stops_before_drive():
    """첫 spin에서 취소가 켜진 뒤 방향 검사 기다림이 끝나면 다시 돌지도 직진하지도 않는다."""
    motion = FakeMotion(pose=CELL_1_OFF)
    ports = motion.ports()
    spin = ports.spin

    def spin_then_cancel(yaw, allowance):
        """spin을 하고 나서 취소를 켠다(spin 자체는 성공)."""
        outcome = spin(yaw, allowance)
        motion.is_cancelled = True
        return outcome
    ports.spin = spin_then_cancel
    d = GraphDriver(graph(), ports, GraphDriveConfig())
    d._set_at('TP_CELL_1')
    out = d.navigate('CELL_1', NODES['CELL_1'])

    assert not out.ok
    assert kinds(motion) == ['spin']
    assert 'cancelOrder: 방향 검사 뒤 직진 앞에서 멈춤' in out.detail


def test_failed_retry_spin_is_reported_with_count():
    """다시 돌기 spin이 실패하면 직진하지 않고, 몇 번째 다시 돌기인지와 Nav2 오류를 설명에 담는다."""
    motion = FakeMotion(pose=CELL_1_OFF, spin_error=(math.radians(3.0),), fail=(1,))
    out = driver(motion, at='TP_CELL_1').navigate('CELL_1', NODES['CELL_1'])

    assert not out.ok
    assert kinds(motion) == ['spin', 'spin']
    assert '다시 돌기(1회째) 실패: error_code=714 COLLISION_AHEAD' in out.detail


def test_heading_check_config_rejects_bad_values():
    """방향 한도는 0보다 큰 유한한 수, 다시 돌기 횟수는 0 이상 정수(bool·실수 거부)."""
    for bad in (0.0, -0.1, float('inf'), float('nan')):
        with pytest.raises(ValueError):
            GraphDriveConfig(heading_tolerance_rad=bad)
    for bad in (-1, 1.5, True, None):
        with pytest.raises(ValueError):
            GraphDriveConfig(heading_retry_max=bad)
    assert GraphDriveConfig(heading_retry_max=0).heading_retry_max == 0


def settler(requests, reply=''):
    """요청을 requests에 기록하는 PoseSettler(멈춤 0.5 s 이어짐)."""
    return PoseSettler(lambda: (requests.append(1), reply)[1], SettleConfig(hold_s=0.5))


def run_wait(s, timeout_s=2.0):
    """다른 스레드에서 wait를 돌리고 (스레드, 결과 상자)를 돌려준다."""
    box = {}
    thread = threading.Thread(target=lambda: box.update(result=s.wait(timeout_s)), daemon=True)
    thread.start()
    return thread, box


def test_settler_waits_for_stop_then_fresh_pose():
    """돌고 있는 동안·멈춘 직후 0.5 s 전에는 요청하지 않고, 요청 뒤에도 멈추기 전 stamp 위치는 받지 않으며,
    멈춘 뒤 stamp의 새 위치가 오면 그 값을 돌려준다."""
    requests = []
    s = settler(requests)
    s.on_pose(9.0, (1.0, 2.0, 0.10))                          # 돌던 중의 늦은 위치
    thread, box = run_wait(s)

    # 1) 아직 돎 → 멈춤 시작 10.0 s, 0.4 s 지남 → 요청 없음
    s.on_odom(9.8, 0.0, 0.8)
    s.on_odom(10.0, 0.0, 0.0)
    s.on_odom(10.4, 0.0, 0.01)
    time.sleep(0.1)
    assert not requests and 'result' not in box

    # 2) 0.5 s 이어짐 → 요청, 그래도 멈추기 전 위치(stamp 9.0·9.9, 멈춤 시작 10.0 앞)로는 끝나지 않음
    s.on_odom(10.5, 0.0, 0.0)
    time.sleep(0.1)
    assert requests == [1] and 'result' not in box
    s.on_pose(9.9, (1.0, 2.0, 0.20))
    time.sleep(0.1)
    assert 'result' not in box

    # 3) 멈춘 뒤(멈춤 시작 10.0 이후) 스캔 위치 → 그 값
    s.on_pose(10.6, (1.0, 2.0, 0.35))
    thread.join(1.0)
    assert box['result'] == ((1.0, 2.0, 0.35), '')


def test_settler_motion_resets_stop_window():
    """멈춘 듯하다 다시 움직이면 멈춤 시간을 처음부터 다시 센다."""
    requests = []
    s = settler(requests)
    thread, box = run_wait(s)

    s.on_odom(1.0, 0.0, 0.0)
    s.on_odom(1.4, 0.0, 0.05)                                 # 다시 돎
    s.on_odom(1.5, 0.0, 0.0)
    s.on_odom(1.9, 0.0, 0.0)
    time.sleep(0.1)
    assert not requests

    s.on_odom(2.0, 0.0, 0.0)
    s.on_pose(2.1, (0.0, 0.0, 1.0))
    thread.join(1.0)
    assert requests == [1] and box['result'] == ((0.0, 0.0, 1.0), '')


def test_settler_needs_odom_after_wait_starts():
    """기다리기 전에 받은 「멈춤」 odom만으로는 멈췄다고 보지 않는다(옛 odom). 상한 넘기면 새 odom 없음으로 실패."""
    requests = []
    s = settler(requests)
    s.on_odom(1.0, 0.0, 0.0)
    s.on_odom(2.0, 0.0, 0.0)

    result = s.wait(0.2)

    assert result[0] is None and '새 odom 없음' in result[1]
    assert not requests


def test_settler_fails_when_robot_keeps_moving():
    """상한까지 계속 돌면 (None, 멈추지 않음 + 마지막 속도), 요청하지 않음."""
    requests = []
    s = settler(requests)
    thread, box = run_wait(s, timeout_s=0.3)
    for i in range(5):
        s.on_odom(1.0 + 0.1 * i, 0.0, 0.5)
        time.sleep(0.02)
    thread.join(2.0)

    pose, why = box['result']
    assert pose is None and '멈추지 않음' in why and '0.500 rad/s' in why
    assert not requests


def test_settler_fails_when_no_fresh_pose():
    """멈췄지만 상한까지 새 위치가 안 오면 (None, 설명). 옛 위치를 돌려주지 않는다."""
    requests = []
    s = settler(requests)
    s.on_pose(0.5, (1.0, 1.0, 0.0))
    thread, box = run_wait(s, timeout_s=0.3)
    s.on_odom(1.0, 0.0, 0.0)
    s.on_odom(1.6, 0.0, 0.0)
    thread.join(2.0)

    pose, why = box['result']
    assert pose is None and 'AMCL 위치가 안 옴' in why
    assert requests == [1]


def test_settler_fails_when_update_request_fails():
    """AMCL 갱신 요청이 실패하면(서비스 없음) 기다리지 않고 (None, 설명)."""
    requests = []
    s = settler(requests, reply='서비스 request_nomotion_update 없음')
    thread, box = run_wait(s)
    s.on_odom(1.0, 0.0, 0.0)
    s.on_odom(1.6, 0.0, 0.0)
    thread.join(1.0)

    pose, why = box['result']
    assert pose is None and 'AMCL 갱신 요청 실패' in why and '없음' in why


def test_settler_accepts_scan_after_stop_start_even_if_before_last_odom():
    """#612 r1 결함 1: 갱신 요청 뒤 AMCL이 한 번 낸 위치의 스캔 stamp(10.50)가 멈춤 확정 odom(10.52)보다 앞서도,
    멈춤 시작(10.00) 뒤라면 받는다(상한까지 기다리다 실패하지 않음). odom 50 Hz·스캔 10 Hz 상황."""
    box = []
    clock = [0.0]

    def request_update():
        """요청을 받으면 AMCL이 스캔 10.50 s로 위치를 한 번 낸다. 그 뒤 새 위치는 없음."""
        box[0].on_pose(10.50, (1.0, 2.0, 0.3))
        return ''

    s = PoseSettler(request_update, SettleConfig(hold_s=0.5), monotonic=lambda: clock[0])
    box.append(s)
    thread, result = run_wait(s)
    t = 10.00
    while t <= 10.521:
        s.on_odom(t, 0.0, 0.0)
        t += 0.02
    thread.join(1.0)

    assert result['result'] == ((1.0, 2.0, 0.3), '')


def run_wait_stopped(s, sim_limit_s=2.0, wall_limit_s=2.0):
    """다른 스레드에서 wait_stopped를 돌리고 (스레드, 결과 상자)를 돌려준다."""
    box = {}
    thread = threading.Thread(target=lambda: box.update(result=s.wait_stopped(sim_limit_s, wall_limit_s)),
                              daemon=True)
    thread.start()
    return thread, box


def test_wait_stopped_moving_at_contact_then_stops():
    """접촉 순간 0.1 m/s로 움직이다 멈추고 0.5 s(stamp) 이어지면 ''(멈춤). AMCL 갱신은 요청하지 않는다(#732)."""
    requests = []
    s = settler(requests)
    s.on_odom(100.0, 0.1, 0.0)
    thread, box = run_wait_stopped(s)

    s.on_odom(100.1, 0.07, 0.0)
    s.on_odom(100.3, 0.0, 0.0)
    s.on_odom(100.6, 0.0, 0.0)
    time.sleep(0.1)
    assert 'result' not in box                               # 멈춘 지 0.3 s

    s.on_odom(100.8, 0.0, 0.0)
    thread.join(1.0)
    assert box['result'] == '' and not requests


def test_wait_stopped_sim_limit_when_keeps_moving():
    """시뮬 시각(odom stamp)으로 상한 2 s가 지나도 움직이면 설명(마지막 속도). 벽시계 상한보다 먼저 끝난다."""
    s = settler([])
    s.on_odom(100.0, 0.1, 0.0)
    thread, box = run_wait_stopped(s, sim_limit_s=2.0, wall_limit_s=10.0)
    for i in range(1, 22):
        s.on_odom(100.0 + 0.1 * i, 0.1, 0.0)
    thread.join(1.0)

    assert '시뮬 2.0 s 안에 멈추지 않음' in box['result'] and '0.100 m/s' in box['result']


def test_wait_stopped_already_stopped_needs_only_hold():
    """이미 멈춰 있으면 새 odom으로 0.5 s 이어짐만 확인하고 끝난다(옛 odom만으로는 아님)."""
    s = settler([])
    s.on_odom(100.0, 0.0, 0.0)
    thread, box = run_wait_stopped(s)
    time.sleep(0.05)
    assert 'result' not in box

    s.on_odom(100.5, 0.0, 0.0)
    thread.join(1.0)
    assert box['result'] == ''


def test_wait_stopped_wall_limit_without_odom():
    """odom이 안 오면(시뮬 시계 멈춤 등) 벽시계 상한에서 「새 odom 없음」."""
    s = settler([])
    s.on_odom(100.0, 0.1, 0.0)

    assert '새 odom 없음' in s.wait_stopped(2.0, 0.2)
