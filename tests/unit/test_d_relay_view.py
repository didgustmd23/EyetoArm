"""ETV1 parser/metadata/decoder for the C display_relay prototype; packets made by the UNCHANGED C pack_packet."""
import json
import os
import struct
import sys
import unittest
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "dashboard-client" / "src"))   # canonical D GUI
sys.path.insert(0, str(ROOT / "robot_ws" / "src" / "robot_server_package"))
from PySide6.QtCore import QBuffer, QIODevice
from PySide6.QtGui import QColor, QImage
from PySide6.QtWidgets import QApplication
from robot_server_package.display_relay import MAX_PACKET as C_MAX_PACKET, pack_packet   # stdlib-only at import
from eyetoarm.gui import relay_view
from eyetoarm.gui.relay_view import EtvParser, decode_jpeg, parse_metadata


def jpeg(width=64, height=36, color="#3080c0"):
    image = QImage(width, height, QImage.Format.Format_RGB32)
    image.fill(QColor(color))
    buffer = QBuffer()
    buffer.open(QIODevice.OpenModeFlag.WriteOnly)
    image.save(buffer, "JPG")
    return bytes(buffer.data())


def meta(channel="link", seq=1, run="run-A", variant="raw", **override):
    """Exactly the C display_relay metadata shape (including the stamp keys D must not forward)."""
    value = {"channel": channel, "variant": variant, "source_id": f"gz_{channel}", "image_seq": seq,
             "generation": 0, "calibration_id": None, "run_id": run, "capture_generation": 0,
             "detector_config_id": "raw-camera-v1", "job_seq": seq, "stamp_sec": 12, "stamp_nanosec": 345}
    value.update(override)
    return value


class ParserTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        cls.jpeg = jpeg()

    def test_c_constants_match(self):
        self.assertEqual(relay_view.MAX_PACKET, C_MAX_PACKET)
        self.assertEqual(relay_view.DEFAULT_PORT, 47092)

    def test_split_and_coalesced_packets_keep_only_ingest_keys(self):
        stream = b"".join(pack_packet(meta(ch, 1), self.jpeg) for ch in ("fixed", "gripper", "link"))
        parser = EtvParser()
        got = []
        for index in range(len(stream)):   # one byte at a time
            got += parser.feed(stream[index:index + 1])
        self.assertEqual([channel for channel, _e, _j in got], ["fixed", "gripper", "link"])
        channel, envelope, data = got[0]
        self.assertEqual(data, self.jpeg)
        self.assertEqual(set(envelope), {"source_id", "image_seq", "generation", "capture_generation", "job_seq",
                                         "run_id", "detector_config_id", "calibration_id", "variant",
                                         "source_run_id", "producer_run_id", "capture_stamp_ns", "timestamp_base",
                                         "frame_id"})
        self.assertNotIn("stamp_sec", envelope)
        coalesced = EtvParser().feed(stream + stream)
        self.assertEqual(len(coalesced), 6)

    def test_framing_errors_raise_before_buffering_a_body(self):
        with self.assertRaises(ValueError):
            EtvParser().feed(b"EAV1" + struct.pack(">I", 10))
        with self.assertRaises(ValueError):   # oversize declared length is refused from the 8-byte header alone
            EtvParser().feed(b"ETV1" + struct.pack(">I", C_MAX_PACKET + 1))
        with self.assertRaises(ValueError):
            EtvParser().feed(b"ETV1" + struct.pack(">I", 4))

    def test_bad_packets_are_skipped_and_the_stream_continues(self):
        good = pack_packet(meta("fixed", 2), self.jpeg)

        def raw_packet(meta_bytes, payload=b"\xff\xd8x"):
            body = struct.pack(">I", len(meta_bytes)) + meta_bytes + payload
            return b"ETV1" + struct.pack(">I", len(body)) + body
        bad = [
            raw_packet(b"{not json"),
            raw_packet(json.dumps(meta(image_seq=True)).encode()),                 # bool is not an int
            raw_packet(json.dumps(meta(image_seq=-1)).encode()),
            raw_packet(json.dumps(meta(source_id="gz_fixed")).encode()),            # wrong source for channel
            raw_packet(json.dumps(meta("fixed", variant="detect")).encode()),       # only link has variants
            raw_packet(json.dumps(meta(channel="top")).encode()),
            raw_packet(b'{"channel":"link","image_seq":NaN}'),
            raw_packet(json.dumps(meta(run="")).encode()),
            raw_packet(b"[]"),
            raw_packet(json.dumps(meta()).encode(), payload=b""),                    # no JPEG
            raw_packet(b"x" * (relay_view.MAX_META + 1)),
            raw_packet(json.dumps(meta(channel=[])).encode()),                      # unhashable channel
            raw_packet(json.dumps(meta(channel={})).encode()),
            raw_packet(json.dumps(meta(variant=["raw"])).encode()),
            raw_packet(b"[" * 8000 + b"]" * 8000),                                  # deep nesting under 16 KiB
            raw_packet(b'{"a":' * 3000 + b"1" + b"}" * 3000),
        ]
        parser = EtvParser()
        got = parser.feed(b"".join(bad) + good)
        self.assertEqual([(channel, envelope["image_seq"]) for channel, envelope, _j in got], [("fixed", 2)])
        self.assertEqual(parser.packet_errors, len(bad))
        missing = dict(meta())
        del missing["calibration_id"]
        with self.assertRaises(relay_view.PacketError):
            parse_metadata(json.dumps(missing).encode())

    def test_link_variants_are_accepted_as_metadata(self):
        for variant in ("raw", "detect", "center"):
            channel, envelope = parse_metadata(json.dumps(meta(variant=variant)).encode())
            self.assertEqual((channel, envelope["variant"]), ("link", variant))

    def test_optional_identity_keys_are_checked_and_missing_ones_are_none(self):
        given = dict(source_run_id="a-run", producer_run_id="b-run", capture_stamp_ns=12_000_000_345,
                     timestamp_base="sim_time", frame_id="link_camera")
        _channel, envelope = parse_metadata(json.dumps(meta(variant="center", **given)).encode())
        self.assertEqual({key: envelope[key] for key in given}, given)
        _channel, envelope = parse_metadata(json.dumps(meta()).encode())
        self.assertEqual({key: envelope[key] for key in given}, dict.fromkeys(given))   # missing key: None
        bads = [{key: None} for key in given]                                           # explicit null is an error
        for bad in (*bads, dict(source_run_id=""), dict(producer_run_id=7), dict(frame_id="x" * 129),
                    dict(timestamp_base=[]), dict(capture_stamp_ns=True), dict(capture_stamp_ns=-1),
                    dict(capture_stamp_ns=1.5), dict(capture_stamp_ns="1")):
            with self.subTest(bad=bad), self.assertRaises(relay_view.PacketError):
                parse_metadata(json.dumps(meta(**bad)).encode())

    def test_link_producer_tracking_survives_variant_reconnect_and_relay_run_resets(self):
        receiver = relay_view.RelayViewReceiver("127.0.0.1", 9)   # never started: no socket is opened
        key = ("link", "detect")

        def accept(run, channel="link", relay_run="run-A"):
            envelope = parse_metadata(json.dumps(meta(channel, run=relay_run, source_run_id=run,
                                                      variant="detect" if channel == "link" else "raw")).encode())[1]
            return receiver._accept_source_run((channel, envelope["variant"]), envelope)
        try:
            self.assertTrue(accept("a1"))
            for reset in (receiver.reset_link, receiver._reset_confirmation):   # variant switch; reconnect / new relay run
                with self.subTest(reset=reset.__name__):
                    reset()
                    self.assertEqual(receiver._link_source_run, "a1")
            self.assertTrue(accept("a2", relay_run="run-B"))
            self.assertFalse(accept("a1", relay_run="run-B"))        # late A1 is dropped, A2 stays current
            self.assertTrue(accept("a2", relay_run="run-B"))
            for index in range(relay_view.RETIRED_RUNS + 1):         # aux channels never touch link tracking
                self.assertTrue(accept(f"aux-{index}", channel="fixed"))
            self.assertEqual((receiver._link_source_run, list(receiver._retired_sources)), ("a2", ["a1"]))
            self.assertNotIn(key, receiver._newest)
        finally:
            receiver.stop()
            receiver.deleteLater()

    def test_amr_packets_carry_serial_stream_stamp_and_depth_range(self):
        """이동 로봇 카메라(amr) 패킷은 일련번호·영상·촬영 시각을, 깊이는 칠 범위까지 넘긴다(실제 중계 pack_packet)."""
        color = meta("amr", 3, serial="amr_1", stream="color")
        depth = meta("amr", 4, serial="amr_2", stream="depth", depth_near_m=0.05, depth_far_m=5.0)
        got = EtvParser().feed(pack_packet(color, self.jpeg) + pack_packet(depth, self.jpeg))

        self.assertEqual([channel for channel, _e, _j in got], ["amr", "amr"])
        first, second = got[0][1], got[1][1]
        self.assertEqual((first["source_id"], first["variant"], first["serial"], first["stream"]),
                         ("gz_amr", "raw", "amr_1", "color"))
        self.assertEqual((first["stamp_sec"], first["stamp_nanosec"]), (12, 345))
        self.assertIsNone(first["depth_near_m"])
        self.assertEqual((second["serial"], second["stream"], second["depth_near_m"], second["depth_far_m"]),
                         ("amr_2", "depth", 0.05, 5.0))

    def test_bad_amr_packets_are_skipped(self):
        """amr 메타의 일련번호 없음·모르는 영상·깊이 범위 없음/뒤집힘·원본 아닌 종류는 패킷 오류로 버린다."""
        good = dict(serial="amr_1", stream="depth", depth_near_m=0.05, depth_far_m=5.0)
        bad = [
            {k: v for k, v in good.items() if k != "serial"},
            dict(good, serial=""),
            dict(good, serial=7),
            dict(good, stream="infrared"),
            dict(good, stream=None),
            {k: v for k, v in good.items() if k != "depth_far_m"},
            dict(good, depth_near_m=5.0, depth_far_m=0.05),
            dict(good, depth_near_m=True),
            dict(good, stamp_sec=-1),
            dict(good, variant="center"),
            dict(good, source_id="gz_link"),
        ]
        for override in bad:
            with self.subTest(override=override), self.assertRaises(relay_view.PacketError):
                parse_metadata(json.dumps(meta("amr", **override)).encode())
        self.assertEqual(parse_metadata(json.dumps(meta("amr", **good)).encode())[0], "amr")

    def test_old_channels_do_not_gain_amr_keys(self):
        """세 기존 채널의 넘기는 키는 그대로다(amr 키는 amr 채널에만)."""
        _channel, envelope = parse_metadata(json.dumps(meta("fixed", serial="amr_1", stream="color")).encode())
        self.assertNotIn("serial", envelope)
        self.assertNotIn("stream", envelope)

    def test_request_amr_view_is_remembered_while_disconnected(self):
        """연결 전 요청은 기억만 하고(False), 끄기는 선택을 지운다. 틀린 선택은 ValueError."""
        receiver = relay_view.RelayViewReceiver("127.0.0.1", 9)
        try:
            self.assertFalse(receiver.request_amr_view("amr_1", "depth"))
            self.assertEqual((receiver.amr_view, receiver.amr_view_sent), (("amr_1", "depth"), False))
            self.assertFalse(receiver.request_amr_view(None))
            self.assertIsNone(receiver.amr_view)
            for serial, stream in (("amr_1", "infrared"), ("", "color"), ("amr_1", None), (3, "color")):
                with self.subTest(serial=serial, stream=stream), self.assertRaises(ValueError):
                    receiver.request_amr_view(serial, stream)
            self.assertIsNone(receiver.amr_view)   # 거부된 요청은 선택을 바꾸지 않는다
        finally:
            receiver.stop()
            receiver.deleteLater()

    def test_decode_checks_size_before_allocation(self):
        self.assertIsNotNone(decode_jpeg(self.jpeg))
        self.assertIsNone(decode_jpeg(b"\xff\xd8 not a jpeg \xff\xd9"))
        original = relay_view.MAX_PIXELS
        relay_view.MAX_PIXELS = 64 * 36 - 1
        try:
            self.assertIsNone(decode_jpeg(self.jpeg))   # declared size over the cap: not decoded
        finally:
            relay_view.MAX_PIXELS = original


if __name__ == "__main__":
    unittest.main()
