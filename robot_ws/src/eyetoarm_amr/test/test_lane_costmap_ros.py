"""줄 지도 지우기 ROS 시험(#727): 연결부가 셀 줄 drive_on_heading 바로 앞에 local costmap 지우기 서비스를 부르고
새 costmap_raw를 받은 뒤 목표를 보내는지, 끄거나 서비스가 없으면 예전처럼 보내는지, direct면 만들지 않는지.

가짜 Nav2·지우기 서비스는 test_graph_drive_ros의 connector 고정 장치를 쓴다.
"""
import pytest

pytest.importorskip('rclpy')
pytest.importorskip('nav2_msgs.srv')

from test_graph_drive_ros import WAIT_S, connector, go, set_pose, wait_until  # noqa: E402,F401

ROUTE_TO_CELL_2 = (-6.8, 5.2, 0.0)       # AISLE_L_B 가까이: 통로 → TP_CELL_2 → spin → 셀 줄 전진


def drive_cell_2(node, servers):
    """CELL_2로 가는 order 하나를 끝까지 돌린다(성공이어야 함)."""
    core = node._core
    set_pose(node, *ROUTE_TO_CELL_2)
    assert core.on_order_payload(go('CELL_2', 'o1'))
    assert wait_until(lambda: not core.runner.active, timeout=3 * WAIT_S)
    assert core.runner.result == 'SUCCEEDED', core.build_state()['errors']
    assert len(servers['drive'].goals) == 1


@pytest.mark.parametrize('connector', [{'lane': True}], indirect=True)
def test_clear_is_called_right_before_lane_drive(connector):
    """켜짐(기본): 셀 줄 drive_on_heading 목표 앞에 지우기가 한 번 불리고, 통로 navigate 앞에는 불리지 않는다."""
    node, servers = connector
    assert node.get_parameter('lane_costmap_clear').value is True
    drive_cell_2(node, servers)

    clears = servers['lane_clears']
    assert len(clears) == 1
    assert clears[0] < servers['drive'].goal_times[0]
    assert clears[0] > servers['nav'].goal_times[-1]          # 마지막 통로 navigate 뒤(바로 앞 준비)


@pytest.mark.parametrize('connector', [{'lane': False}], indirect=True)
def test_disabled_sends_drive_without_clear(connector):
    """lane_costmap_clear false: 지우기 준비를 만들지 않고 예전처럼 drive_on_heading을 보낸다."""
    node, servers = connector
    assert node._lane_guard is None
    drive_cell_2(node, servers)
    assert servers['lane_clears'] == []


def test_missing_clear_service_still_drives(connector):
    """지우기 서비스가 없으면 경고 뒤(두 번 시도) 그래도 drive_on_heading을 보낸다(지우기는 주행을 막지 않음)."""
    node, servers = connector
    assert node._lane_guard is not None
    drive_cell_2(node, servers)


@pytest.mark.parametrize('connector', ['direct'], indirect=True)
def test_direct_mode_has_no_lane_guard(connector):
    """direct: 그래프 주행이 없으니 지우기 준비도 만들지 않는다(order node로 navigate 한 번 그대로)."""
    node, servers = connector
    assert node._lane_guard is None
    core = node._core
    assert core.on_order_payload(go('CELL_2', 'o1'))
    assert wait_until(lambda: not core.runner.active) and core.runner.result == 'SUCCEEDED'
    assert len(servers['nav'].goals) == 1 and not servers['drive'].goals
