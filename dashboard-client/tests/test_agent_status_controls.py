import json
import os
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication, QMessageBox

from eyetoarm.gui import window as gui
from eyetoarm.gui.agent_mqtt import AgentStatusSubscriber
from eyetoarm.gui.demo import DemoLink, DemoView


@pytest.fixture
def dashboard(monkeypatch):
    app = QApplication.instance() or QApplication([])
    clock = SimpleNamespace(now=100.0)
    monkeypatch.setattr(gui, "time", SimpleNamespace(monotonic=lambda: clock.now))
    subscriber = AgentStatusSubscriber("127.0.0.1", 1883)
    monkeypatch.setattr(subscriber, "start", Mock())
    monkeypatch.setattr(subscriber, "stop", Mock())
    monkeypatch.setattr(subscriber, "publish_command", Mock(return_value=True))
    window = gui.MainWindow(DemoLink(), DemoView(), demo=True, agent_status=subscriber)
    try:
        window._show_agent_transport(True, "브로커 연결됨")
        yield window, clock, subscriber.publish_command
    finally:
        window.close()
        app.processEvents()


def running_status(window, sequence):
    return json.dumps({
        "status_seq": sequence, "run_id": "test", "mode": "RUNNING",
        "blocked_task_ids": [], "tasks": [], "pallets": [], "arm_lock_waiting_user": False,
        "robots": [{"connection": "ONLINE", "stale": False, "localized": True,
                    "map_id": window.logistics_map.map_id, "x": -4.975, "y": 2.5, "theta": 0}],
    }).encode()


def test_order_route_requires_matching_live_order_and_clears_on_finish(dashboard):
    window, _, _ = dashboard
    status = json.loads(running_status(window, 1))
    status["robots"][0].update(serial="amr_1", order_id="T1#1", order_update_id=0)
    status["tasks"] = [{"task_id": "T1", "robot_serial": "amr_1", "order_id": "T1#1", "state": "RUNNING"}]
    route = {
        "version": "0.1", "serialNumber": "amr_1", "mapId": window.logistics_map.map_id,
        "orderId": "T1#1", "orderUpdateId": 0, "status": "running", "currentStep": 0,
        "nodes": [{"nodeId": "a", "x": -4, "y": 2}, {"nodeId": "b", "x": -3, "y": 2}],
        "edges": [{"startNodeId": "a", "endNodeId": "b", "motion": "navigate"}],
    }
    window._show_order_route("amr_1", json.dumps(route).encode())
    window._show_agent_status(json.dumps(status).encode(), retained=True)
    assert not window.logistics_map._order_segments

    window._show_agent_status(json.dumps(status).encode(), retained=False)
    assert window.logistics_map._order_segments == (((-4, 2), (-3, 2), True, True),)

    route["orderUpdateId"] = 1
    window._show_order_route("amr_1", json.dumps(route).encode())
    assert not window.logistics_map._order_segments

    status["status_seq"] += 1
    status["robots"][0]["order_update_id"] = 1
    window._show_agent_status(json.dumps(status).encode(), retained=False)
    assert window.logistics_map._order_segments
    route["status"] = "cancelled"
    window._show_order_route("amr_1", json.dumps(route).encode())
    assert not window.logistics_map._order_segments


def test_retained_slow_live_status_and_expiry(dashboard, monkeypatch):
    window, clock, publish = dashboard
    stop = window.logistics_mode_buttons["STOP"]
    status = running_status(window, 1)
    window._show_agent_status(status, retained=True)
    assert "새 상태 수신 대기" in window.logistics_status_note.text()
    assert not stop.isEnabled()
    window._send_agent_command("STOP")
    publish.assert_not_called()

    window._show_agent_status(status, retained=False)
    assert window.logistics_map._robot_poses
    clock.now += 7.7
    window._update_status()
    assert stop.isEnabled()
    monkeypatch.setattr(QMessageBox, "question", lambda *_: QMessageBox.StandardButton.Yes)
    stop.click()
    assert publish.call_args.args[0]["command"] == "STOP"
    reply = {"request_id": publish.call_args.args[0]["request_id"], "accepted": True}
    window._show_agent_command_reply(json.dumps(reply).encode())

    status = running_status(window, 2)
    window._show_agent_status(status, retained=False)
    clock.now += 7.7
    window._update_status()
    assert stop.isEnabled()
    window._show_agent_status(status, retained=False)  # duplicate does not refresh
    clock.now += 7.4
    window._update_status()
    assert "갱신 중단" in window.logistics_status_note.text()
    assert window.logistics_run_value.text() == gui.NO_VALUE
    assert not window.logistics_map._robot_poses
    assert not stop.isEnabled()
    assert not window.agent_auto_recovery.isEnabled()

    window._show_agent_status(running_status(window, 3), retained=False)
    assert stop.isEnabled()
    assert window.logistics_map._robot_poses
    window._show_agent_transport(False, "브로커 연결 끊김")
    window._show_agent_transport(True, "브로커 연결됨")
    window._show_agent_status(running_status(window, 3), retained=True)
    assert not stop.isEnabled()
    assert not window.logistics_map._robot_poses


def test_stop_rechecks_freshness_after_confirmation(dashboard, monkeypatch):
    window, clock, publish = dashboard
    window._show_agent_status(running_status(window, 1), retained=False)

    def confirm(*_args):
        clock.now += 15.1
        return QMessageBox.StandardButton.Yes

    monkeypatch.setattr(QMessageBox, "question", confirm)
    window.logistics_mode_buttons["STOP"].click()
    publish.assert_not_called()
    assert not window.logistics_mode_buttons["STOP"].isEnabled()


def test_agent_status_drives_current_pallet_counts_and_nut_arrival_stage(dashboard):
    window, _, _ = dashboard
    example_dir = Path(__file__).resolve().parents[2] / "docs" / "protocol" / "examples" / "agent_status"
    status = json.loads((example_dir / "status_running.json").read_text(encoding="utf-8"))
    window.demo = False  # Exercise the live AgentStatus rendering path.

    window._render_agent_sort_counts(status)
    window._render_agent_nut_stage(status)

    assert window.count_values["BOLT_A"].text() == "6 / 14"
    assert window.count_values["BOLT_B"].text() == "6 / 10"
    assert window.count_values["NUT"].text() == "16 / 18"
    assert "전체 등록 상자 합: 16" in window.count_values["BOLT_A"].toolTip()
    assert window.count_values["QUARANTINE"].text() == "미제공"
    assert window.count_values["EXCEPTION"].text() == "미제공"
    assert window.nut_stages._current == 1  # Arrival only; passing has no source event.
    assert "누적 도착 16개" in window.nut_caption._full

    nut_pallet = next(pallet for pallet in status["pallets"] if pallet["slot_id"] == "CELL_NUT")
    nut_pallet["bins"][0]["count"] = 0
    window._render_agent_nut_stage(status)
    assert window.nut_stages._current is None
    assert "도착 대기" in window.nut_caption._full
