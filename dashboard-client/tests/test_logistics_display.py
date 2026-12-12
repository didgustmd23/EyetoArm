import json
from pathlib import Path

from eyetoarm.gui.logistics import LogisticsDisplay, SCENES, load_example, map_robot_poses


def test_map_pose_requires_current_localization_and_matching_map():
    robot = {"connection": "ONLINE", "stale": False, "localized": True,
             "map_id": "warehouse", "x": 1.0, "y": 2.0, "theta": 0.5}
    invalid = [dict(robot, stale=True), dict(robot, localized=False),
               dict(robot, connection="OFFLINE"), dict(robot, map_id="classroom"),
               dict(robot, x=float("nan")), dict(robot, theta=True), dict(robot, y=10**400)]
    assert map_robot_poses([*invalid, robot], "warehouse") == ((1.0, 2.0, 0.5),)


EXAMPLES = Path(__file__).resolve().parents[2] / "docs" / "protocol" / "examples" / "agent_status"


def status_with_robot(**updates):
    status = json.loads((EXAMPLES / "status_running.json").read_text(encoding="utf-8"))
    status["robots"][0].update(updates)
    return status


def robot_line(**updates):
    return LogisticsDisplay.from_status(status_with_robot(**updates)).robots[0]


def test_stale_robot_does_not_claim_current_motion_or_pose():
    line = robot_line(stale=True)
    assert "오래된 상태" in line
    assert "주행 상태 미확인" in line
    assert "마지막 위치(현재 위치 아님)" in line
    assert "주행 중" not in line
    assert "위치 (0.19, -0.50)" not in line


def test_disconnected_robot_does_not_claim_motion_or_order_active():
    line = robot_line(connection="CONNECTION_BROKEN", stale=False)
    assert "연결 끊김" in line
    assert "주행 상태 미확인" in line
    assert "주문 상태 미확인" in line
    assert "주행 중" not in line
    assert "주문 T3#1" not in line


def test_unlocalized_robot_and_unknown_connection_are_explicit():
    line = robot_line(connection="MYSTERY", localized=False, stale=False)
    assert "연결 상태 미확인(MYSTERY)" in line
    assert "위치 미확정" in line


def test_invalid_battery_and_unpaired_error_levels_do_not_break_display():
    line = robot_line(state_of_charge=101, error_types=["NODE_UNREACHABLE", "CUSTOM"],
                      error_levels=["WARNING"], stale=False)
    assert "배터리 미확인" in line
    assert "NODE_UNREACHABLE (WARNING), CUSTOM" in line


def test_robot_missing_from_status_is_reported_by_empty_robot_list():
    status = json.loads((EXAMPLES / "status_running.json").read_text(encoding="utf-8"))
    status["robots"] = []
    assert LogisticsDisplay.from_status(status).robots == ()


def test_all_logistics_scenes_load_with_pallet_bin_lists():
    for _, filename in SCENES:
        assert load_example(filename).mode


def test_pallet_lines_show_location_state_robot_and_fullness():
    status = json.loads((EXAMPLES / "status_running.json").read_text(encoding="utf-8"))
    display = LogisticsDisplay.from_status(status)
    transit_line = next(line for line in display.bins if "파레트 P1" in line)

    assert "운반 로봇 amr_1" in transit_line
    assert "IN_TRANSIT" in transit_line
    assert any("가득 참" in line for line in display.bins)


def test_full_waiting_nut_bin_requests_manual_empty_confirmation():
    status = json.loads((EXAMPLES / "status_running.json").read_text(encoding="utf-8"))
    nut_pallet = next(p for p in status["pallets"] if p["slot_id"] == "CELL_NUT")
    nut_pallet["state"] = "FULL_WAITING"

    display = LogisticsDisplay.from_status(status)

    assert any("\ub108\ud2b8 \uc0c1\uc790 \ube44\uc6b0\uae30" in alert for alert in display.alerts)
    assert any("PN/sort_bin_nut" in line for line in display.bins)


def test_stale_estop_scene_marks_motion_pose_and_errors_as_last_seen():
    line = load_example("status_stale_estop.json").robots[0]
    assert "오래된 상태" in line
    assert "주행 상태 미확인" in line
    assert "마지막 위치(현재 위치 아님)" in line
    assert "비상정지(마지막 수신 기준)" in line
    assert "오류 NODE_UNREACHABLE (CRITICAL) (마지막 수신 기준)" in line
    assert "주행 중" not in line


def test_unlocalized_scene_does_not_show_last_coordinates_as_current():
    line = load_example("status_unlocalized.json").robots[0]
    assert "위치 미확정" in line
    assert "위치 (0.19, -0.50)" not in line


def test_fresh_estop_error_scene_shows_current_reported_status():
    line = load_example("status_estop_error.json").robots[0]
    assert "비상정지" in line
    assert "비상정지(마지막 수신 기준)" not in line
    assert "오류 NODE_UNREACHABLE (CRITICAL)" in line
