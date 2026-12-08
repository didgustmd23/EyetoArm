"""준비 자세 정밀 도착(A 협업 요청 B-16, #598) 시험: 설정 읽기와 연결부 노드가 navigate_to_pose 목표에 넣는 behavior_tree.

- 설정 없음(precise_arrival_bt 빈 값) → 모든 목표 behavior_tree 빈 값(= Nav2 기본 BT, 지금 동작 그대로).
- 설정 있음 → precise_arrival.nodes의 node로 갈 때만 B 정밀 BT 경로, 다른 node는 빈 값.
- 정밀 BT 목표가 실패하면 기본 BT로 다시 가지 않고 order 실패(오류 설명에 정밀 BT 경로).
ROS 시험은 가짜 navigate_to_pose 서버를 쓴다(rclpy 없으면 건너뜀).
"""
import json
import os
import threading
import time
import uuid
from pathlib import Path

import pytest
import yaml

from eyetoarm_amr.order_runner import NavTarget
from eyetoarm_amr.settings import (PreciseArrival, load_settings, make_precise_arrival, parse_precise_nodes,
                                   parse_settings)

PKG = Path(__file__).resolve().parents[1]
REPO = Path(__file__).resolve().parents[4]
CONFIG = PKG / 'config' / 'vda_connector.yaml'
NODE_PARAMS = PKG / 'config' / 'amr_nodes.yaml'
B_PRECISE_BT = REPO / 'config' / 'nav2' / 'bt' / 'b_nav_to_pose_precise.xml'   # B-16 B 회신의 파일
DOCK_NODES = {'CELL_1', 'CELL_2', 'SHIP_1', 'SHIP_2', 'CHARGER_1'}
WAIT_S = 10.0
TABLE = {'CELL_1': {'x': 0.16, 'y': -1.15, 'theta': 1.5708}, 'PARK': {'x': -7.425, 'y': 4.85, 'theta': 1.5708}}


@pytest.fixture
def bt_file(tmp_path):
    """시험용 BT 파일(내용은 보지 않음, 있는지만)."""
    path = tmp_path / 'precise.xml'
    path.write_text('<root/>')
    return str(path)


# ── 설정 읽기(ROS 없음) ────────────────────────────────────────────────

def test_no_section_means_no_precise_nodes():
    """precise_arrival 절이 없으면 node 목록이 비고, BT 빈 값과 합치면 꺼짐."""
    s = parse_settings({'nodes': TABLE}, 'map')

    assert s.precise_nodes == ()
    arrival = make_precise_arrival(s.precise_nodes, '')
    assert not arrival.enabled
    assert arrival.behavior_tree_for('CELL_1') == ''


def test_empty_bt_keeps_default_even_with_nodes():
    """node 목록이 있어도 BT 경로가 빈 값이면 모든 node가 빈 값(지금 동작 그대로)."""
    arrival = make_precise_arrival(('CELL_1',), '')

    assert not arrival.enabled
    assert arrival.behavior_tree_for('CELL_1') == ''
    assert arrival.behavior_tree_for('PARK') == ''


def test_enabled_gives_bt_only_to_listed_nodes(bt_file):
    """켜면 목록의 node만 BT 경로, 다른 node는 빈 값."""
    arrival = make_precise_arrival(('CELL_1',), bt_file)

    assert arrival.enabled
    assert arrival.behavior_tree_for('CELL_1') == bt_file
    assert arrival.behavior_tree_for('PARK') == ''
    assert arrival.behavior_tree_for('graph') == ''


def test_default_precise_arrival_is_off():
    """PreciseArrival 기본값은 꺼짐."""
    assert not PreciseArrival().enabled
    assert PreciseArrival(frozenset({'CELL_1'})).behavior_tree_for('CELL_1') == ''


def test_relative_bt_path_is_rejected():
    """상대 경로는 거부(Nav2 bt_navigator 작업 폴더 기준이 되어 다른 파일을 읽을 수 있음)."""
    with pytest.raises(ValueError, match='절대 경로'):
        make_precise_arrival(('CELL_1',), 'config/nav2/bt/b_nav_to_pose_precise.xml')


def test_missing_bt_file_is_rejected(tmp_path):
    """없는 파일이면 시작에서 거부(기본 BT로 조용히 넘어가지 않음)."""
    with pytest.raises(ValueError, match='파일이 없음'):
        make_precise_arrival(('CELL_1',), str(tmp_path / 'none.xml'))


def test_bt_without_nodes_is_rejected(bt_file):
    """BT 경로를 줬는데 node 목록이 비면 거부(켰는데 아무 데도 안 씀)."""
    with pytest.raises(ValueError, match='nodes가 비었음'):
        make_precise_arrival((), bt_file)


def test_bt_path_must_be_string():
    """BT 경로가 문자열이 아니면 거부."""
    with pytest.raises(ValueError, match='문자열'):
        make_precise_arrival(('CELL_1',), 3)


@pytest.mark.parametrize('section, match', [
    ({'nodes': ['NOPE']}, '좌표 표에 없음'),
    ({'nodes': ['CELL_1', 'CELL_1']}, '두 번'),
    ({'nodes': 'CELL_1'}, '목록'),
    ({'nodes': ['']}, '비었거나'),
    ({'nodes': [3]}, '비었거나'),
    ({'nodes': ['CELL_1'], 'behavior_tree': '/x.xml'}, '모르는 키'),
    (['CELL_1'], '사전'),
])
def test_bad_precise_section_is_rejected(section, match):
    """precise_arrival 절이 틀리면 ValueError(node 표에 없는 이름·겹침·형·모르는 키)."""
    with pytest.raises(ValueError, match=match):
        parse_settings({'nodes': TABLE, 'precise_arrival': section}, 'map')


def test_parse_precise_nodes_keeps_order():
    """node 목록은 적은 순서 그대로."""
    table = parse_settings({'nodes': TABLE}, 'map').node_table

    assert parse_precise_nodes({'nodes': ['PARK', 'CELL_1']}, table) == ('PARK', 'CELL_1')


# ── 저장소 설정 파일 ──────────────────────────────────────────────────

def test_repo_config_lists_docking_staging_nodes_only():
    """패키지 vda_connector.yaml의 정밀 도착 node는 도킹 자리 다섯(준비 자세)이고 PARK는 없음."""
    s = load_settings(str(CONFIG), 'map')

    assert set(s.precise_nodes) == DOCK_NODES
    assert 'PARK' not in s.precise_nodes
    assert set(s.precise_nodes) <= set(s.node_table)


def test_repo_node_params_keep_precise_arrival_off():
    """패키지 amr_nodes.yaml의 precise_arrival_bt는 빈 값(launch 없이 노드만 띄우면 꺼짐, launch 기본 켬은 test_precise_arrival_launch)."""
    data = yaml.safe_load(NODE_PARAMS.read_text(encoding='utf-8'))

    assert data['/**/vda_connector']['ros__parameters']['precise_arrival_bt'] == ''


def test_b_precise_bt_file_is_usable_with_repo_config():
    """B 정밀 BT 파일이 저장소에 있고 precise_goal_checker를 쓰며, 저장소 설정과 합치면 켜진다."""
    assert B_PRECISE_BT.is_file()
    assert 'goal_checker_id="precise_goal_checker"' in B_PRECISE_BT.read_text(encoding='utf-8')

    arrival = make_precise_arrival(load_settings(str(CONFIG), 'map').precise_nodes, str(B_PRECISE_BT))
    assert arrival.behavior_tree_for('CELL_1') == str(B_PRECISE_BT)
    assert arrival.behavior_tree_for('PARK') == ''


# ── 연결부 노드(가짜 Nav2) ─────────────────────────────────────────────

class FakeNav2:
    """가짜 navigate_to_pose 서버: 받은 behavior_tree를 적고, abort_when_bt면 behavior_tree가 있는 목표를 중단한다.

    Jazzy bt_navigator는 behavior_tree 파일을 못 읽으면 목표를 중단(ABORTED)한다(bt_action_server_impl.hpp 297~298행).
    """

    def __init__(self, node, name, abort_when_bt=False):
        """액션 서버 하나."""
        from nav2_msgs.action import NavigateToPose
        from rclpy.action import ActionServer
        from rclpy.callback_groups import ReentrantCallbackGroup

        self.trees: list[str] = []
        self.abort_when_bt = abort_when_bt
        self._result = NavigateToPose.Result
        self._server = ActionServer(node, NavigateToPose, name, self._execute, callback_group=ReentrantCallbackGroup())

    def _execute(self, handle):
        """behavior_tree를 적고 바로 끝낸다."""
        bt = handle.request.behavior_tree
        self.trees.append(bt)
        if bt and self.abort_when_bt:
            handle.abort()
        else:
            handle.succeed()
        return self._result()


def start_node(params: list[str], abort_when_bt=False):
    """연결부 노드(MQTT는 닿지 않는 포트)와 가짜 Nav2를 실행기 스레드에서 돌린다. (node, nav, 정리 함수)."""
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('nav2_msgs.action')
    from rclpy.executors import MultiThreadedExecutor

    action = f'/nav_precise_test_{os.getpid()}_{uuid.uuid4().hex[:8]}'
    args = ['--ros-args', '-p', f'nav_action:={action}', '-p', 'mqtt_port:=1', '-p', 'nav_server_wait_s:=2.0']
    for p in params:
        args += ['-p', p]
    rclpy.init(args=args)
    from eyetoarm_amr.vda_connector_node import VdaConnectorNode
    try:
        node = VdaConnectorNode()
    except Exception:
        rclpy.try_shutdown()
        raise
    server_node = rclpy.create_node(f'fake_nav2_{uuid.uuid4().hex[:8]}')
    nav = FakeNav2(server_node, action, abort_when_bt)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.add_node(server_node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    def stop():
        """노드·실행기 정리."""
        node.shutdown_connection()
        executor.shutdown()
        node.destroy_node()
        server_node.destroy_node()
        rclpy.try_shutdown()
    return node, nav, stop


def wait_until(pred, timeout=WAIT_S):
    """조건이 참이 될 때까지(상한 timeout)."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(0.02)
    return False


def go_order(*node_ids, order_id='p1'):
    """action 없이 node를 차례로 가는 order(E GO_TO 꼴, nodePosition 없음 → 설정 표 좌표)."""
    nodes = [{'nodeId': n, 'sequenceId': 2 * i, 'released': True, 'actions': []} for i, n in enumerate(node_ids)]
    edges = [{'edgeId': f'e{i}', 'sequenceId': 2 * i + 1, 'released': True, 'actions': []}
             for i in range(len(node_ids) - 1)]
    return {'headerId': 0, 'timestamp': '2026-12-07T00:00:00.000Z', 'version': '3.0.0', 'manufacturer': 'eyetoarm',
            'serialNumber': 'amr_1', 'orderId': order_id, 'orderUpdateId': 0, 'nodes': nodes, 'edges': edges}


def test_node_without_setting_sends_empty_behavior_tree():
    """매개변수를 안 주면 저장소 설정 파일로 띄워도 도킹 node 목표의 behavior_tree가 빈 값(지금 동작 그대로)."""
    node, nav, stop = start_node([f'config_file:={CONFIG}'])
    try:
        assert node._navigate('CELL_1', NavTarget(0.16, -1.15, 1.5708, 'map')).ok
        assert node._navigate('PARK', NavTarget(-7.425, 4.85, 1.5708, 'map')).ok
        assert nav.trees == ['', '']
    finally:
        stop()


def test_node_with_setting_uses_precise_bt_only_for_dock_nodes():
    """켜면 PARK → CELL_1 order에서 PARK 목표는 빈 값, CELL_1(도킹 준비 자세) 목표만 B 정밀 BT 경로."""
    node, nav, stop = start_node([f'config_file:={CONFIG}', f'precise_arrival_bt:={B_PRECISE_BT}'])
    try:
        core = node._core
        assert core.on_order_payload(json.dumps(go_order('PARK', 'CELL_1')))
        assert wait_until(lambda: core.runner.result != '')
        assert core.runner.result == 'SUCCEEDED'
        assert nav.trees == ['', str(B_PRECISE_BT)]
    finally:
        stop()


def test_precise_bt_failure_fails_order_without_default_retry():
    """정밀 BT 목표를 Nav2가 중단하면 기본 BT로 다시 보내지 않고 order 실패, 오류 설명에 정밀 BT 경로가 남는다."""
    node, nav, stop = start_node([f'config_file:={CONFIG}', f'precise_arrival_bt:={B_PRECISE_BT}'],
                                 abort_when_bt=True)
    try:
        core = node._core
        assert core.on_order_payload(json.dumps(go_order('CELL_1')))
        assert wait_until(lambda: core.runner.result != '')
        assert core.runner.result == 'FAILED'
        assert nav.trees == [str(B_PRECISE_BT)]               # 한 번뿐(기본 BT 재시도 없음)

        errors = core.runner.snapshot()['errors']
        assert [e['errorType'] for e in errors] == ['NODE_UNREACHABLE']
        assert '정밀 도착 BT' in errors[0]['errorDescription']
        assert str(B_PRECISE_BT) in errors[0]['errorDescription']
    finally:
        stop()


def test_node_does_not_start_with_missing_bt_file(tmp_path):
    """매개변수의 BT 파일이 없으면 연결부가 시작하지 않는다(ValueError)."""
    with pytest.raises(ValueError, match='파일이 없음'):
        start_node([f'config_file:={CONFIG}', f'precise_arrival_bt:={tmp_path / "none.xml"}'])
