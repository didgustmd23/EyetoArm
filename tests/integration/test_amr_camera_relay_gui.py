"""--view relay 이동 로봇 카메라(A 결정 12-16): MainWindow + RelayViewReceiver 를 시험 안 loopback QTcpServer 에 붙인다.

지도 로봇 누르기 → SET_AMR_VIEW 줄, 실제 중계 pack_packet 으로 만든 amr 패킷 → 카메라 창, 재접속 때 다시 보냄,
창 닫기 → 끄기 줄을 확인한다. 실제 중계·Gazebo·로봇은 쓰지 않는다. 서버·소켓·창은 tearDown 에서 닫는다.
"""
import json
import os
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_d_relay_gui import READY, jpeg, until   # noqa: E402  (도우미만 가져온다. 시험 클래스는 가져오지 않음)
from PySide6.QtCore import QCoreApplication, QEvent  # noqa: E402
from PySide6.QtNetwork import QHostAddress, QTcpServer  # noqa: E402
from PySide6.QtWidgets import QApplication  # noqa: E402
from robot_server_package.display_relay import pack_packet  # noqa: E402
from eyetoarm.gui import motion  # noqa: E402
from eyetoarm.gui.client import StatusLink  # noqa: E402
from eyetoarm.gui.relay_view import RelayViewReceiver  # noqa: E402
from eyetoarm.gui.window import MainWindow  # noqa: E402


def amr_packet(seq, serial="amr_1", stream="color", run="run-A"):
    """중계가 보내는 모양 그대로의 amr 패킷."""
    meta = {"channel": "amr", "variant": "raw", "source_id": "gz_amr", "image_seq": seq, "generation": 0,
            "calibration_id": None, "run_id": run, "capture_generation": 0, "detector_config_id": "raw-camera-v1",
            "job_seq": seq, "serial": serial, "stream": stream, "stamp_sec": 3, "stamp_nanosec": 0}
    if stream == "depth":
        meta.update(depth_near_m=0.05, depth_far_m=5.0)
    return pack_packet(meta, jpeg())


class AmrCameraRelayWindow(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        motion.set_reduced(True)

    @classmethod
    def tearDownClass(cls):
        motion.set_reduced(False)

    def setUp(self):
        self.server = QTcpServer()
        self.assertTrue(self.server.listen(QHostAddress("127.0.0.1"), 0))
        self.clients = []
        self.server.newConnection.connect(lambda: self.clients.append(self.server.nextPendingConnection()))
        link = StatusLink(log_path=None)
        link.start = Mock()                       # 명령 TCP 는 열지 않는다
        link._send = Mock(return_value=True)
        link.state, link._conn_id = "connected", 1
        link._handle_line(json.dumps(READY).encode() + b"\n")
        self.link = link
        self.view = RelayViewReceiver("127.0.0.1", self.server.serverPort())
        self.window = MainWindow(link, self.view)
        self.window.show()
        self.assertTrue(until(lambda: self.view.state == "connected" and self.clients))

    def tearDown(self):
        self.window.close()
        for client in self.clients:
            client.abort()
        self.server.close()
        for item in (self.window, self.view, self.link, self.server, *self.clients):
            item.deleteLater()
        QCoreApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)
        self.app.processEvents()

    def lines(self, count, client=-1):
        """서버가 받은 요청 줄 count 개(압축 JSON + LF)."""
        socket = self.clients[client]
        self.assertTrue(until(lambda: bytes(socket.peek(1 << 16)).count(b"\n") >= count))
        data = bytes(socket.readAll())
        return [json.loads(line) for line in data.split(b"\n")[:-1]]

    def send(self, *packets):
        """마지막 연결로 패킷을 보낸다."""
        self.clients[-1].write(b"".join(packets))
        self.clients[-1].flush()

    def test_click_requests_frames_reach_window_and_close_turns_off(self):
        """로봇 누르기 → 색 요청, amr 영상은 창에만, 깊이 전환 → 깊이 요청, 닫기 → 끄기 요청."""
        self.window.logistics_map.robot_clicked.emit("amr_1")
        self.assertEqual(self.lines(1), [{"type": "SET_AMR_VIEW", "serial": "amr_1", "stream": "color"}])

        camera = self.window.amr_camera
        self.window.display.ingest_frame = Mock()   # amr 영상은 3채널 표시 모델에 들어가면 안 된다
        self.send(amr_packet(1, serial="amr_2"))   # 고르지 않은 로봇의 늦은 영상: 받기는 하되 창은 버린다
        self.assertTrue(until(lambda: self.view.frame_count == 1))
        self.assertIsNone(camera.pane.image)
        self.send(amr_packet(2))
        self.assertTrue(until(lambda: camera.pane.image is not None))
        self.window.display.ingest_frame.assert_not_called()

        camera.select_stream("depth")
        self.assertEqual(self.lines(1), [{"type": "SET_AMR_VIEW", "serial": "amr_1", "stream": "depth"}])
        self.send(amr_packet(3, stream="depth"))
        self.assertTrue(until(lambda: camera.pane.depth_range == (0.05, 5.0)))

        camera.close()
        self.assertEqual(self.lines(1), [{"type": "SET_AMR_VIEW", "serial": None}])

    def test_reconnect_resends_open_view_only(self):
        """창이 열려 있으면 재접속 때 선택을 다시 보내고, 닫은 뒤 재접속에는 아무것도 보내지 않는다."""
        self.window.logistics_map.robot_clicked.emit("amr_2")
        self.assertEqual(len(self.lines(1)), 1)

        self.clients[-1].abort()
        self.assertTrue(until(lambda: self.view.state == "connected" and len(self.clients) == 2))
        self.assertEqual(self.lines(1), [{"type": "SET_AMR_VIEW", "serial": "amr_2", "stream": "color"}])

        self.window.amr_camera.close()
        self.assertEqual(self.lines(1), [{"type": "SET_AMR_VIEW", "serial": None}])
        self.clients[-1].abort()
        self.assertTrue(until(lambda: self.view.state == "connected" and len(self.clients) == 3))
        self.assertFalse(until(lambda: self.clients[-1].bytesAvailable() > 0, timeout=0.3))


if __name__ == "__main__":
    unittest.main()
