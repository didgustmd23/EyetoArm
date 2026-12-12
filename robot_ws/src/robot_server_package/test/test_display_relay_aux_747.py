"""C 중계기 보조 카메라 필요할 때만 받기 시험(#747, ROS 없음).

gripper·fixed 카메라는 D가 접속해 있을 때만 구독하고, 끊기면 구독과 표시 캐시를 지운다.
link 채널(표시 선택·A detect handoff·center 대체)은 이 관리 대상이 아니라 그대로다.
"""
from __future__ import annotations

import json
import socket
import struct
import sys
import threading
import time
from pathlib import Path

import pytest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE))

from robot_server_package.display_relay import (  # noqa: E402
    AUX_CHANNELS, HEADER, AuxCameraSubscriptions, LatestFrameServer, build_parser, pack_packet)


class FakeRos:
    """구독 생성·삭제 대역. 같은 채널을 두 번 살려 두면 바로 실패시킨다."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.live: dict[str, object] = {}
        self.subscribed: list[str] = []
        self.unsubscribed: list[str] = []
        self.cleared: list[str] = []

    def subscribe(self, channel):
        with self.lock:
            assert channel not in self.live, f"{channel} 이중 구독"
            handle = object()
            self.live[channel] = handle
            self.subscribed.append(channel)
            return handle

    def unsubscribe(self, handle):
        with self.lock:
            channel = next(name for name, live in self.live.items() if live is handle)
            del self.live[channel]
            self.unsubscribed.append(channel)

    def clear(self, channel):
        with self.lock:
            self.cleared.append(channel)

    def manager(self, mode="on-demand"):
        """이 대역에 묶인 관리 객체."""
        return AuxCameraSubscriptions(self.subscribe, self.unsubscribe, mode=mode, on_unsubscribed=self.clear)


def wait_until(predicate, timeout_s=3.0):
    """조건이 참이 될 때까지 짧게 기다린다(소켓 스레드 반영 대기)."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return predicate()


def raw_packet(channel, seq):
    """중계기 원본 영상 패킷 대역(JPEG 자리에 짧은 바이트)."""
    meta = {"channel": channel, "variant": "raw", "source_id": f"gz_{channel}", "image_seq": seq}
    return pack_packet(meta, b"\xff\xd8jpeg")


def read_channels(sock, timeout_s=0.6):
    """timeout_s 동안 받은 패킷의 (채널, image_seq) 목록."""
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
        meta = json.loads(body[4:4 + meta_size])
        found.append((meta["channel"], meta["image_seq"]))
    return found


def test_on_demand_has_no_subscription_before_d_connects():
    """D 접속 전에는 gripper·fixed 어느 것도 구독하지 않는다."""
    ros = FakeRos()
    aux = ros.manager()

    assert aux.update(False) == []
    assert aux.active() == ()
    assert ros.subscribed == []


def test_connect_subscribes_and_disconnect_unsubscribes_and_clears_cache():
    """접속하면 두 보조 채널을 구독하고, 끊기면 구독을 지우고 그 채널 표시 캐시 지우기를 부른다."""
    ros = FakeRos()
    aux = ros.manager()

    assert aux.update(True) == [("gripper", "subscribe"), ("fixed", "subscribe")]
    assert aux.active() == AUX_CHANNELS
    assert aux.update(True) == []   # 같은 상태면 아무것도 바꾸지 않는다

    assert aux.update(False) == [("gripper", "unsubscribe"), ("fixed", "unsubscribe")]
    assert aux.active() == ()
    assert ros.live == {}
    assert ros.cleared == ["gripper", "fixed"]


def test_repeated_reconnects_keep_subscriptions_balanced():
    """접속·해제를 여러 번 되풀이해도 구독과 해제 횟수가 맞고 이중 구독이 없다."""
    ros = FakeRos()
    aux = ros.manager()

    for _ in range(5):
        aux.update(True)
        aux.update(False)
    aux.update(True)

    assert len(ros.subscribed) == 12
    assert len(ros.unsubscribed) == 10
    assert sorted(ros.live) == sorted(AUX_CHANNELS)


def test_always_mode_keeps_previous_behaviour():
    """always면 D 접속과 무관하게 처음부터 구독하고 끊겨도 지우지 않는다(이전 동작)."""
    ros = FakeRos()
    aux = ros.manager("always")

    assert aux.update(False) == [("gripper", "subscribe"), ("fixed", "subscribe")]
    assert aux.update(True) == []
    assert aux.update(False) == []
    assert ros.unsubscribed == [] and ros.cleared == []


def test_link_channel_and_unknown_mode_are_rejected():
    """link는 보조 카메라 관리 대상이 아니고, 모르는 방식 이름은 거부한다."""
    ros = FakeRos()

    with pytest.raises(ValueError):
        AuxCameraSubscriptions(ros.subscribe, ros.unsubscribe, channels=("link", "gripper"))
    with pytest.raises(ValueError):
        AuxCameraSubscriptions(ros.subscribe, ros.unsubscribe, mode="lazy")

    assert ros.subscribed == []


def test_close_unsubscribes_everything_without_clearing_cache():
    """종료 정리는 남은 구독을 모두 지우고 캐시 지우기는 부르지 않는다."""
    ros = FakeRos()
    aux = ros.manager()
    aux.update(True)

    aux.close()

    assert ros.live == {}
    assert ros.cleared == []
    assert aux.active() == ()


def test_concurrent_updates_never_double_subscribe():
    """여러 스레드가 접속·해제를 섞어 불러도 이중 구독이 없고 최종 상태가 마지막 호출과 맞는다."""
    ros = FakeRos()
    aux = ros.manager()
    errors = []

    def worker(index):
        try:
            for step in range(200):
                aux.update((index + step) % 2 == 0)
                aux.active()
        except AssertionError as exc:   # FakeRos가 이중 구독을 잡으면 여기로 온다
            errors.append(exc)

    threads = [threading.Thread(target=worker, args=(i,)) for i in range(8)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()

    assert errors == []
    aux.update(False)
    assert ros.live == {}
    assert len(ros.subscribed) == len(ros.unsubscribed)


def test_parser_default_is_on_demand_and_always_is_accepted():
    """--aux-cameras 기본은 on-demand, always는 받고 다른 값은 거부한다."""
    parser = build_parser()

    assert parser.parse_args([]).aux_cameras == "on-demand"
    assert parser.parse_args(["--aux-cameras", "always"]).aux_cameras == "always"
    with pytest.raises(SystemExit):
        parser.parse_args(["--aux-cameras", "lazy"])


def test_relay_connection_drives_subscriptions_and_link_replay_is_unchanged():
    """실제 소켓: D 접속이 구독을 켜고 끄며, 재접속 때 보조 캐시는 다시 보내지 않고 link 캐시는 이전처럼 보낸다."""
    relay = LatestFrameServer("127.0.0.1", 0, "relay-run")
    port = relay._listener.getsockname()[1]
    ros = FakeRos()
    aux = AuxCameraSubscriptions(ros.subscribe, ros.unsubscribe,
                                 on_unsubscribed=lambda channel: relay.clear_cached_frame(channel, "raw"))
    try:
        assert relay.client_connected() is False
        aux.update(relay.client_connected())
        assert aux.active() == ()

        # 1. D 접속 → 구독, 보조·링크 영상이 모두 간다
        first = socket.create_connection(("127.0.0.1", port))
        assert wait_until(relay.client_connected)
        aux.update(relay.client_connected())
        assert aux.active() == AUX_CHANNELS

        relay.offer("link", raw_packet("link", 1))
        relay.offer("gripper", raw_packet("gripper", 1))
        relay.offer("fixed", raw_packet("fixed", 1))
        assert sorted(read_channels(first)) == [("fixed", 1), ("gripper", 1), ("link", 1)]

        # 2. D 해제 → 구독 해제, 보조 캐시 지움
        first.close()
        assert wait_until(lambda: not relay.client_connected())
        aux.update(relay.client_connected())
        assert aux.active() == ()

        # 3. 재접속: link 캐시는 곧바로 다시 가고 보조 채널은 새 영상이 올 때까지 없다
        second = socket.create_connection(("127.0.0.1", port))
        assert wait_until(relay.client_connected)
        aux.update(relay.client_connected())
        assert read_channels(second) == [("link", 1)]
        assert aux.active() == AUX_CHANNELS
        second.close()
    finally:
        relay.close()
