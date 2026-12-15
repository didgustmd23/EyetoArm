"""C 중계기 이동 로봇 카메라 시험(A 결정 12-16, ROS 없음).

대시보드가 SET_AMR_VIEW로 고른 차량 한 대·영상 하나만 구독해 amr 채널로 보낸다. 구독은 늘 0개 또는 1개이고,
끄기·D 끊김·새 D 접속이면 구독과 표시 캐시를 지운다. 예전 SET_DISPLAY_VARIANT와 세 채널은 그대로다.
"""
from __future__ import annotations

import json
import math
import socket
import struct
import sys
import threading
import time
from pathlib import Path

import numpy as np
import pytest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE))

from robot_server_package.display_relay import (  # noqa: E402
    AMR_CAMERAS_ENV, AMR_CHANNEL, DEPTH_RANGE_M, HEADER, AmrViewSubscriptions, LatestFrameServer, build_parser,
    depth_closeness, pack_packet, parse_amr_cameras)

TABLE = {"amr_1": "/amr1/camera", "amr_2": "/amr2/camera"}


class FakeRos:
    """구독 생성·삭제 대역. 이동 로봇 구독이 둘 이상 살아 있으면 바로 실패시킨다."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.live: dict[object, str] = {}
        self.topics: list[str] = []
        self.unsubscribed: list[str] = []
        self.cleared: list[tuple[str, str]] = []

    def subscribe(self, serial, stream, topic):
        with self.lock:
            assert not self.live, f"이동 로봇 이중 구독: {list(self.live.values())} + {topic}"
            handle = object()
            self.live[handle] = topic
            self.topics.append(topic)
            return handle

    def unsubscribe(self, handle):
        with self.lock:
            self.unsubscribed.append(self.live.pop(handle))

    def clear(self, view):
        with self.lock:
            self.cleared.append(view)

    def manager(self, table=None):
        """이 대역에 묶인 관리 객체."""
        return AmrViewSubscriptions(TABLE if table is None else table, self.subscribe, self.unsubscribe,
                                    on_unsubscribed=self.clear)


def wait_until(predicate, timeout_s=3.0):
    """조건이 참이 될 때까지 짧게 기다린다(소켓 스레드 반영 대기)."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return predicate()


def amr_packet(serial, stream, seq):
    """중계기 이동 로봇 영상 패킷 대역(JPEG 자리에 짧은 바이트)."""
    meta = {"channel": AMR_CHANNEL, "variant": "raw", "source_id": "gz_amr", "image_seq": seq,
            "serial": serial, "stream": stream}
    return pack_packet(meta, b"\xff\xd8jpeg")


def link_packet(seq):
    """링크 원본 영상 패킷 대역."""
    return pack_packet({"channel": "link", "variant": "raw", "source_id": "gz_link", "image_seq": seq}, b"\xff\xd8")


def read_metas(sock, timeout_s=0.6):
    """timeout_s 동안 받은 패킷의 메타 목록."""
    sock.settimeout(0.05)
    data = bytearray()
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            chunk = sock.recv(65536)
        except socket.timeout:
            continue
        if not chunk:
            break
        data.extend(chunk)

    found = []
    while len(data) >= HEADER.size:
        _, body_size = HEADER.unpack_from(data)
        if len(data) < HEADER.size + body_size:
            break
        body = bytes(data[HEADER.size:HEADER.size + body_size])
        del data[:HEADER.size + body_size]
        meta_size = struct.unpack_from(">I", body)[0]
        found.append(json.loads(body[4:4 + meta_size]))
    return found


def send_line(sock, request):
    """요청 한 줄을 보낸다(사전은 JSON으로, 글은 그대로)."""
    text = request if isinstance(request, str) else json.dumps(request)
    sock.sendall(text.encode("utf-8") + b"\n")


@pytest.fixture
def relay():
    """amr_1·amr_2를 아는 중계기(임의 포트)."""
    server = LatestFrameServer("127.0.0.1", 0, "relay-run", amr_serials=TABLE)
    yield server
    server.close()


def connect(server):
    """중계기에 D로 접속하고 접속이 반영될 때까지 기다린다."""
    sock = socket.create_connection(("127.0.0.1", server._listener.getsockname()[1]))
    assert wait_until(server.client_connected)
    return sock


# 1. 표 해석

def test_parse_amr_cameras_reads_table_and_empty_means_none():
    """표 글을 {일련번호: 토픽}으로 읽고, 빈 글은 빈 표(예전 중계)다."""
    assert parse_amr_cameras("amr_1=/amr1/camera, amr_2=/amr2/camera") == TABLE
    assert parse_amr_cameras("") == {} and parse_amr_cameras(None) == {}


@pytest.mark.parametrize("text", ["amr_1", "amr_1=amr1/camera", "=/amr1/camera", "amr_1=/amr1/camera/",
                                  "amr_1=/a,amr_1=/b", "amr_1=/amr1/ca mera"])
def test_parse_amr_cameras_rejects_bad_entries(text):
    """등호 없음·상대 토픽·빈 일련번호·끝 빗금·겹친 일련번호·빈칸 든 토픽은 거부한다."""
    with pytest.raises(ValueError):
        parse_amr_cameras(text)


def test_parser_amr_cameras_defaults_to_none_for_env_fallback():
    """--amr-cameras를 주지 않으면 None(환경 변수 ETV_AMR_CAMERAS로 넘어감), 주면 그 글이다."""
    parser = build_parser()

    assert AMR_CAMERAS_ENV == "ETV_AMR_CAMERAS"
    assert parser.parse_args([]).amr_cameras is None
    assert parser.parse_args(["--amr-cameras", "amr_1=/amr1/camera"]).amr_cameras == "amr_1=/amr1/camera"


# 2. 구독 관리(구독은 늘 0개 또는 1개)

def test_subscriptions_start_empty_and_follow_selection():
    """처음엔 구독이 없고, 고르면 그 차량·영상 토픽 하나만 구독한다."""
    ros = FakeRos()
    views = ros.manager()

    assert views.update(None) == [] and views.active() is None
    assert views.update(("amr_1", "color")) == [(("amr_1", "color"), "subscribe")]
    assert ros.topics == ["/amr1/camera/image"] and views.active() == ("amr_1", "color")

    # 같은 선택을 다시 주면 아무것도 바꾸지 않는다
    assert views.update(("amr_1", "color")) == []
    assert len(ros.live) == 1


def test_stream_and_vehicle_change_swaps_the_single_subscription():
    """영상·차량을 바꾸면 이전 구독을 먼저 지우고(캐시도 지움) 새 구독 하나로 바꾼다."""
    ros = FakeRos()
    views = ros.manager()
    views.update(("amr_1", "color"))

    assert views.update(("amr_1", "depth")) == [(("amr_1", "color"), "unsubscribe"), (("amr_1", "depth"), "subscribe")]
    assert views.update(("amr_2", "depth"))[-1] == (("amr_2", "depth"), "subscribe")
    assert ros.topics == ["/amr1/camera/image", "/amr1/camera/depth_image", "/amr2/camera/depth_image"]
    assert ros.unsubscribed == ["/amr1/camera/image", "/amr1/camera/depth_image"]
    assert ros.cleared == [("amr_1", "color"), ("amr_1", "depth")]
    assert len(ros.live) == 1


def test_off_unknown_serial_and_close_remove_subscription():
    """끄기(None)·표에 없는 차량·모르는 영상은 구독을 지운다. close()는 캐시는 두고 구독만 지운다."""
    ros = FakeRos()
    views = ros.manager()

    for wanted in (None, ("amr_9", "color"), ("amr_1", "infrared")):
        views.update(("amr_1", "color"))
        views.update(wanted)
        assert views.active() is None and not ros.live

    views.update(("amr_2", "color"))
    cleared = len(ros.cleared)
    views.close()
    assert not ros.live and views.active() is None and len(ros.cleared) == cleared


def test_concurrent_updates_never_double_subscribe():
    """여러 스레드가 동시에 선택을 바꿔도 이동 로봇 구독은 둘이 되지 않는다(대역이 이중 구독이면 실패)."""
    ros = FakeRos()
    views = ros.manager()
    choices = [("amr_1", "color"), ("amr_1", "depth"), ("amr_2", "color"), None]
    errors = []

    def worker(offset):
        try:
            for i in range(200):
                views.update(choices[(i + offset) % len(choices)])
        except AssertionError as exc:   # 대역의 이중 구독 검사 실패를 모은다
            errors.append(exc)

    threads = [threading.Thread(target=worker, args=(k,)) for k in range(4)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()

    assert not errors
    assert len(ros.live) == (0 if views.active() is None else 1)


# 3. 깊이 칠하기(가까울수록 밝음)

def test_depth_closeness_maps_range_and_clips():
    """near는 255, far는 0, 가운데는 중간, 범위 밖은 끝 값으로 자른다."""
    near, far = DEPTH_RANGE_M
    depth = np.array([[near, far, (near + far) / 2, 0.01, 9.0]], dtype=np.float32)

    out = depth_closeness(depth)

    assert out.dtype == np.uint8 and out.shape == depth.shape
    assert out[0, 0] == 255 and out[0, 1] == 0 and abs(int(out[0, 2]) - 128) <= 1
    assert out[0, 3] == 255 and out[0, 4] == 0


def test_depth_closeness_handles_nan_and_inf_without_warning():
    """NaN(값 없음)·+inf(너무 멂)는 가장 먼 색 0, -inf(너무 가까움)는 255이고 경고를 내지 않는다."""
    depth = np.array([[math.nan, math.inf, -math.inf, 1.0]], dtype=np.float32)

    with np.errstate(all="raise"):
        out = depth_closeness(depth)

    assert out.tolist()[0][:3] == [0, 0, 255]
    assert 0 < out[0, 3] < 255


def test_depth_closeness_reads_uint16_millimetres_and_rejects_bad_input():
    """16비트 정수 깊이는 mm로 읽고, 2차원이 아니거나 범위가 거꾸로면 거부한다."""
    mm = np.array([[50, 5000]], dtype=np.uint16)

    assert depth_closeness(mm).tolist() == [[255, 0]]
    with pytest.raises(ValueError):
        depth_closeness(np.zeros((2, 2, 3), dtype=np.float32))
    with pytest.raises(ValueError):
        depth_closeness(np.zeros((2, 2), dtype=np.float32), near_m=5.0, far_m=1.0)


def test_depth_colormap_puts_bright_colour_near():
    """OpenCV MAGMA로 칠하면 가까운 칸이 먼 칸보다 밝다(대시보드 범례와 같은 방향)."""
    cv2 = pytest.importorskip("cv2")
    out = cv2.applyColorMap(depth_closeness(np.array([[0.05, 5.0]], dtype=np.float32)), cv2.COLORMAP_MAGMA)

    near_bgr, far_bgr = out[0, 0].astype(int), out[0, 1].astype(int)
    assert near_bgr.sum() > 600 and far_bgr.sum() < 60


# 4. 요청 해석과 실제 소켓

def test_request_selects_and_off_request_clears(relay):
    """SET_AMR_VIEW 켜기는 선택을 바꾸고, serial null 끄기는 선택을 지운다."""
    sock = connect(relay)
    try:
        send_line(sock, {"type": "SET_AMR_VIEW", "serial": "amr_1", "stream": "depth"})
        assert wait_until(lambda: relay.amr_view() == ("amr_1", "depth"))

        send_line(sock, {"type": "SET_AMR_VIEW", "serial": "amr_2", "stream": "color"})
        assert wait_until(lambda: relay.amr_view() == ("amr_2", "color"))

        send_line(sock, {"type": "SET_AMR_VIEW", "serial": None})
        assert wait_until(lambda: relay.amr_view() is None)
    finally:
        sock.close()


@pytest.mark.parametrize("request_", [
    {"type": "SET_AMR_VIEW", "serial": "amr_9", "stream": "color"},          # 모르는 차량
    {"type": "SET_AMR_VIEW", "serial": "amr_1", "stream": "ir"},             # 모르는 영상
    {"type": "SET_AMR_VIEW", "serial": "amr_1", "stream": "color", "x": 1},  # 여분 키
    {"type": "SET_AMR_VIEW", "serial": "amr_1"},                             # 영상 없음
    {"type": "SET_AMR_VIEW", "serial": None, "stream": "color"},             # 끄기에 여분 키
    {"type": "SET_AMR_VIEW", "serial": 1, "stream": "color"},                # 일련번호 형
    {"type": "SET_AMR_VIEW", "serial": ["amr_1"], "stream": "color"},        # 목록
])
def test_bad_requests_are_ignored_and_keep_selection(relay, request_, capsys):
    """모르는 serial·stream·여분 키 요청은 무시하고 로그를 남기며, 이전 선택은 그대로다."""
    sock = connect(relay)
    try:
        send_line(sock, {"type": "SET_AMR_VIEW", "serial": "amr_1", "stream": "color"})
        assert wait_until(lambda: relay.amr_view() == ("amr_1", "color"))

        send_line(sock, request_)
        send_line(sock, {"type": "SET_DISPLAY_VARIANT", "channel": "link", "variant": "detect"})   # 순서 표식
        assert wait_until(lambda: relay.selected_link_variant() == "detect")

        assert relay.amr_view() == ("amr_1", "color")
        assert "지원하지 않는 이동 로봇 영상 요청 무시" in capsys.readouterr().out
    finally:
        sock.close()


def test_relay_without_table_ignores_all_amr_requests(capsys):
    """표가 빈 중계기(예전 실행)는 SET_AMR_VIEW를 모두 무시한다."""
    server = LatestFrameServer("127.0.0.1", 0, "relay-run")
    sock = connect(server)
    try:
        send_line(sock, {"type": "SET_AMR_VIEW", "serial": "amr_1", "stream": "color"})
        send_line(sock, {"type": "SET_DISPLAY_VARIANT", "channel": "link", "variant": "center"})
        assert wait_until(lambda: server.selected_link_variant() == "center")

        assert server.amr_view() is None
        assert "지원하지 않는 이동 로봇 영상 요청 무시" in capsys.readouterr().out
    finally:
        sock.close()
        server.close()


def test_old_display_variant_request_is_unchanged(relay, capsys):
    """예전 링크 선택 요청은 그대로 받고, 틀린 예전 요청은 예전 문구로 무시한다."""
    sock = connect(relay)
    try:
        send_line(sock, {"type": "SET_DISPLAY_VARIANT", "channel": "link", "variant": "center"})
        assert wait_until(lambda: relay.selected_link_variant() == "center")

        send_line(sock, {"type": "SET_DISPLAY_VARIANT", "channel": "gripper", "variant": "raw"})
        send_line(sock, {"type": "SET_DISPLAY_VARIANT", "channel": "link", "variant": "raw"})
        assert wait_until(lambda: relay.selected_link_variant() == "raw")
        assert "[C 영상] 지원하지 않는 표시 요청 무시" in capsys.readouterr().out
        assert relay.amr_view() is None
    finally:
        sock.close()


def test_disconnect_turns_view_off_and_clears_cache(relay):
    """D가 끊기면 선택이 꺼지고 amr 캐시를 지워, 다시 붙은 D에 옛 영상을 보내지 않는다(링크 캐시는 예전처럼 감)."""
    first = connect(relay)
    send_line(first, {"type": "SET_AMR_VIEW", "serial": "amr_1", "stream": "color"})
    assert wait_until(lambda: relay.amr_view() == ("amr_1", "color"))

    relay.offer("link", link_packet(1))
    relay.offer(AMR_CHANNEL, amr_packet("amr_1", "color", 1))
    assert sorted(m["channel"] for m in read_metas(first)) == ["amr", "link"]

    first.close()
    assert wait_until(lambda: not relay.client_connected())
    assert relay.amr_view() is None

    second = connect(relay)
    try:
        assert [m["channel"] for m in read_metas(second)] == ["link"]
    finally:
        second.close()


def test_new_connection_displaces_old_and_starts_off(relay):
    """새 D가 붙으면 예전 D의 선택을 물려받지 않고(끔), 예전 D가 늦게 끊겨도 새 D 선택은 남는다."""
    first = connect(relay)
    send_line(first, {"type": "SET_AMR_VIEW", "serial": "amr_1", "stream": "depth"})
    assert wait_until(lambda: relay.amr_view() == ("amr_1", "depth"))
    relay.offer(AMR_CHANNEL, amr_packet("amr_1", "depth", 1))

    second = socket.create_connection(("127.0.0.1", relay._listener.getsockname()[1]))
    try:
        assert wait_until(lambda: relay.amr_view() is None)
        assert read_metas(second) == []

        send_line(second, {"type": "SET_AMR_VIEW", "serial": "amr_2", "stream": "color"})
        assert wait_until(lambda: relay.amr_view() == ("amr_2", "color"))
        first.close()
        time.sleep(0.3)   # 예전 D 수신 스레드가 끝날 시간
        assert relay.amr_view() == ("amr_2", "color") and relay.client_connected()
    finally:
        second.close()


def test_view_change_drops_cached_frame_of_previous_view(relay):
    """선택을 바꾸면 이전 영상 캐시를 바로 지워 새 선택 쪽으로 옛 영상이 다시 가지 않는다."""
    sock = connect(relay)
    try:
        send_line(sock, {"type": "SET_AMR_VIEW", "serial": "amr_1", "stream": "color"})
        assert wait_until(lambda: relay.amr_view() == ("amr_1", "color"))
        relay.offer(AMR_CHANNEL, amr_packet("amr_1", "color", 1))
        assert [m["stream"] for m in read_metas(sock)] == ["color"]

        send_line(sock, {"type": "SET_AMR_VIEW", "serial": "amr_1", "stream": "depth"})
        assert wait_until(lambda: relay.amr_view() == ("amr_1", "depth"))
        assert (AMR_CHANNEL, "raw") not in relay._latest

        relay.offer(AMR_CHANNEL, amr_packet("amr_1", "depth", 2))
        metas = read_metas(sock)
        assert [(m["serial"], m["stream"], m["image_seq"]) for m in metas] == [("amr_1", "depth", 2)]
    finally:
        sock.close()


def test_server_and_manager_together_keep_one_subscription(relay):
    """중계기 선택과 구독 관리(실행기 타이머 역할)를 함께 돌려도 구독은 0~1개이고 끊김에 0개가 된다."""
    ros = FakeRos()
    views = AmrViewSubscriptions(TABLE, ros.subscribe, ros.unsubscribe,
                                 on_unsubscribed=lambda _view: relay.clear_cached_frame(AMR_CHANNEL, "raw"))
    sock = connect(relay)
    send_line(sock, {"type": "SET_AMR_VIEW", "serial": "amr_2", "stream": "depth"})
    assert wait_until(lambda: relay.amr_view() == ("amr_2", "depth"))

    views.update(relay.amr_view())
    assert ros.topics == ["/amr2/camera/depth_image"] and len(ros.live) == 1

    sock.close()
    assert wait_until(lambda: relay.amr_view() is None)
    views.update(relay.amr_view())
    assert not ros.live and ros.unsubscribed == ["/amr2/camera/depth_image"]


def test_offer_accepts_amr_raw_only():
    """amr 채널은 raw만 받는다(다른 종류는 거부), 예전 채널 검사도 그대로다."""
    server = LatestFrameServer("127.0.0.1", 0, "relay-run")
    try:
        server.offer(AMR_CHANNEL, amr_packet("amr_1", "color", 1))
        with pytest.raises(ValueError):
            server.offer(AMR_CHANNEL, amr_packet("amr_1", "color", 2), variant="detect")
        with pytest.raises(ValueError):
            server.offer("rear", b"x")
    finally:
        server.close()
