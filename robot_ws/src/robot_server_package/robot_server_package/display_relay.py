"""Relay selected link variants and raw auxiliary camera topics to D over TCP."""
from __future__ import annotations

import argparse
from collections import OrderedDict, deque
import json
import os
import socket
import struct
import threading
import time
import uuid

MAGIC = b"ETV1"
HEADER = struct.Struct(">4sI")
MAX_PACKET = 8 * 1024 * 1024
MAX_META = 16 * 1024
MAX_REQUEST_LINE = 4096
DEFAULT_HOST = "0.0.0.0"
DEFAULT_PORT = 47092
DEFAULT_CENTER_TOPIC = "/b/center_overlay"
CAMERAS = {"link": "/link_cam/image", "gripper": "/gripper_cam/image", "fixed": "/overview_cam/image"}
LINK_VARIANTS = {"raw", "detect", "center"}
# 이동 로봇 카메라(A 결정 12-16): 대시보드가 고른 차량 한 대·영상 하나만 받아 amr 채널로 보낸다
AMR_CHANNEL = "amr"
AMR_SOURCE_ID = "gz_amr"
AMR_VIEW_REQUEST = "SET_AMR_VIEW"
AMR_STREAMS = {"color": "image", "depth": "depth_image"}   # 고를 수 있는 영상 → 카메라 토픽 아래 이름
AMR_CAMERAS_ENV = "ETV_AMR_CAMERAS"                        # launch가 넘기는 표(명령줄이 비었을 때 기본값)
DEPTH_RANGE_M = (0.05, 5.0)                                # 깊이를 칠하는 범위(scripts/amr_sdf.py DEPTH_RANGE_M와 같음)
COUNT_CHANNELS = (*CAMERAS, AMR_CHANNEL)


def recv_exact(sock, size):
    """Read exactly one bounded ETV1 field or return None on a closed stream."""
    chunks = bytearray()
    while len(chunks) < size:
        part = sock.recv(size - len(chunks))
        if not part:
            return None
        chunks.extend(part)
    return bytes(chunks)


class HandoffIngress:
    """Receive A's selected-frame JPEG packets from the in-process C handoff consumer."""

    def __init__(self, relay, host, port):
        self.relay = relay
        self._stop = threading.Event()
        self._client_lock = threading.Lock()
        self._active_client = None
        self._listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._listener.bind((host, port))
        self._listener.listen(1)
        self._listener.settimeout(0.5)
        threading.Thread(target=self._accept, name="a-handoff-ingress", daemon=True).start()

    def _accept(self):
        while not self._stop.is_set():
            try:
                client, address = self._listener.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            with self._client_lock:
                old, self._active_client = self._active_client, client
            if old is not None:
                try:
                    old.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                old.close()
            print(f"[C 영상] A handoff 접속 {address}", flush=True)
            threading.Thread(target=self._receive, args=(client,), daemon=True).start()

    def _receive(self, client):
        source_run_id = None
        try:
            while not self._stop.is_set():
                with self._client_lock:
                    if self._active_client is not client:
                        return
                header = recv_exact(client, HEADER.size)
                if header is None:
                    return
                magic, body_size = HEADER.unpack(header)
                if magic != MAGIC or not 4 < body_size <= MAX_PACKET:
                    raise ValueError("invalid ETV1 handoff header")
                body = recv_exact(client, body_size)
                if body is None:
                    return
                meta_size = struct.unpack_from(">I", body)[0]
                if not 0 < meta_size <= MAX_META or 4 + meta_size >= len(body):
                    raise ValueError("invalid ETV1 handoff metadata length")
                metadata = json.loads(body[4:4 + meta_size].decode("utf-8"))
                jpeg = body[4 + meta_size:]
                if (not isinstance(metadata, dict) or metadata.get("channel") != "link"
                        or metadata.get("variant") != "detect" or metadata.get("source_id") != "gz_link"
                        or not jpeg or any(type(metadata.get(key)) is not int or metadata[key] < 0
                                           for key in ("image_seq", "generation", "capture_generation", "job_seq"))
                        or not isinstance(metadata.get("run_id"), str) or not metadata["run_id"]
                        or not isinstance(metadata.get("detector_config_id"), str)
                        or not metadata["detector_config_id"] or "calibration_id" not in metadata):
                    raise ValueError("A handoff only accepts link/detect JPEG frames")
                source_run_id = metadata["run_id"]
                changed = self.relay.update_detect_source(
                    source_run_id, metadata["generation"], metadata["capture_generation"])
                if changed:
                    print("[C 영상] A detect 이전 캐시 무효화: 실행 또는 세대 변경", flush=True)
                metadata["source_run_id"] = source_run_id
                metadata["run_id"] = self.relay.run_id
                self.relay.note_handoff_received()
                # center 대체(#379)용 번호는 선택과 관계없이 최신 것을 남긴다(영상은 버림)
                self.relay.fallback.note_detect(metadata)
                # A의 단방향 handoff는 계속 들어오므로, 선택되지 않은 detect는 표시 캐시에 넣지 않는다.
                if self.relay.selected_link_variant() != "detect":
                    continue
                self.relay.offer("link", pack_packet(metadata, jpeg), variant="detect")
                self.relay.note_handoff_selected()
        except (OSError, ValueError, UnicodeDecodeError, json.JSONDecodeError) as exc:
            if not self._stop.is_set():
                print(f"[C 영상] A handoff 패킷 거부: {exc}", flush=True)
        finally:
            with self._client_lock:
                was_active = self._active_client is client
                if was_active:
                    self._active_client = None
            if was_active:
                self.relay.invalidate_detect_source(source_run_id)
            try:
                client.close()
            except OSError:
                pass

    def close(self):
        self._stop.set()
        self._listener.close()


def pack_packet(metadata, jpeg):
    header = json.dumps(metadata, separators=(",", ":")).encode("utf-8")
    body = struct.pack(">I", len(header)) + header + jpeg
    if not jpeg or len(body) > MAX_PACKET:
        raise ValueError("invalid or oversized camera packet")
    return HEADER.pack(MAGIC, len(body)) + body


FALLBACK_PRODUCER = "relay_fallback"
FALLBACK_NUMBER_KEYS = ("image_seq", "job_seq", "generation", "capture_generation")


class CenterFallback:
    """Decide when the relay substitutes the raw link image under the ``center`` label (#379, A decision).

    B draws center only for frames A hands to it. When the arm hides every candidate, A hands nothing and the
    center view freezes for ~10-25 s. While D has selected ``center`` and no center frame has gone out for
    ``stale_s`` (monotonic clock), the relay sends the raw link image labelled ``center``.

    D drops a link frame whose (generation, capture_generation, image_seq, job_seq) does not move forward, so the
    substitute borrows the numbers of the newest A detect frame. A keeps handing detect frames to the relay even
    when they are not selected, and B numbers center frames with the same A numbers. A center frame that is not
    ahead of the last substitute is held back (D would drop it); the first center ahead of it ends the fallback.
    The detector config is the last center's (same generation must keep one config in D), else A detect's.
    All state is guarded by one lock: the handoff thread, the D request thread and the ROS executor call it.

    ``every_frame`` (#426, off by default = the behaviour above): send one substitute per A-numbered link image
    instead of one per 0.1 s, and label each raw image only with the A numbers of the same capture
    (``capture_stamp_ns``), never with a neighbour's. A center frame held back as "not ahead of the last
    substitute" ends the fallback episode and restarts the wait, so the next B frame gets ahead and D returns to B.
    """

    def __init__(self, stale_s=1.0, clock=time.monotonic, every_frame=False):
        if not stale_s >= 0:
            raise ValueError("stale_s must be >= 0")
        self.stale_s = float(stale_s)
        self.every_frame = bool(every_frame)
        self._clock = clock
        self._by_stamp = OrderedDict()   # every_frame: capture_stamp_ns -> A numbers (newest 64)
        self._lock = threading.Lock()
        self._selected = False
        self._ref = None             # selection time or last center sent (monotonic s)
        self._numbers = None         # newest A detect numbering
        self._center_config = None
        self._last_order = None      # order of the last substitute sent
        self._active = False
        self._no_numbers_episode = False
        self._detect_at = None       # 마지막 A detect 번호를 받은 단조 시각(진단)
        self.detect_gaps = deque(maxlen=256)   # 1 s 이상 A detect 공백: (벽시계, 공백 s, 앞 순서, 뒤 순서), 진단 기록용
        self.counts = {"fallback_tx": 0, "fallback_starts": 0, "fallback_no_numbers": 0, "center_behind_fallback": 0,
                       "fallback_ends": 0, "detect_gaps_ge1s": 0}
        if self.every_frame:
            self.counts.update(fallback_ended_by_center=0, fallback_unmatched=0)

    @staticmethod
    def order_of(meta):
        """D's forward order for one link frame."""
        return tuple(meta[key] for key in ("generation", "capture_generation", "image_seq", "job_seq"))

    def set_selected(self, variant):
        """D chose a link variant. Selecting center starts a fresh wait; anything else stops the fallback."""
        with self._lock:
            selected = variant == "center"
            if selected and not self._selected:
                self._ref = self._clock()
                self._last_order = None
                self._active = False
                self._no_numbers_episode = False
            self._selected = selected
            if not selected:
                self._active = False

    def note_detect(self, metadata):
        """Remember the newest A detect numbering (handoff thread), whether or not detect is selected."""
        numbers = {key: metadata[key] for key in FALLBACK_NUMBER_KEYS}
        numbers.update(calibration_id=metadata.get("calibration_id"), detector_config_id=metadata["detector_config_id"])
        now = self._clock()
        with self._lock:
            previous, at = self._numbers, self._detect_at
            if at is not None and now - at >= 1.0:   # 대체가 멈출 수 있는 A detect 공백(진단)
                self.counts["detect_gaps_ge1s"] += 1
                self.detect_gaps.append((time.time(), round(now - at, 3),
                                         None if previous is None else self.order_of(previous), self.order_of(numbers)))
            self._numbers, self._detect_at = numbers, now
            if self.every_frame:
                stamp = metadata.get("capture_stamp_ns")
                if type(stamp) is int and stamp > 0:
                    self._by_stamp[stamp] = numbers
                    while len(self._by_stamp) > 64:
                        self._by_stamp.popitem(last=False)

    def forget_detect(self):
        """A detect source changed or disconnected: its numbers can no longer be compared."""
        with self._lock:
            self._numbers = None
            self._last_order = None
            self._by_stamp.clear()

    def center_allowed(self, metadata):
        """Called before a center frame goes to D. False holds it back (not ahead of the last substitute)."""
        order = self.order_of(metadata)
        with self._lock:
            if self._last_order is not None and order <= self._last_order:
                self.counts["center_behind_fallback"] += 1
                if self.every_frame and self._active:
                    # B is drawing again but lags the substitute: stop substituting and wait again, so the
                    # next B frame is ahead of the last substitute (_last_order stays the D order floor)
                    self._active = False
                    self._ref = self._clock()
                    self.counts["fallback_ended_by_center"] += 1
                    self.counts["fallback_ends"] += 1
                return False
            if self._active:
                self.counts["fallback_ends"] += 1
            self._active = False
            self._no_numbers_episode = False
            # every_frame: a later substitute must be ahead of this center frame too (an equal one is dropped by D)
            self._last_order = order if self.every_frame else None
            self._center_config = metadata["detector_config_id"]
            self._ref = self._clock()
            return True

    def next_fallback(self):
        """Numbers for one substitute frame now, or None (not due, no numbers, or nothing newer)."""
        with self._lock:
            if not self._selected or self.stale_s <= 0 or self._ref is None:
                return None
            if self._clock() - self._ref < self.stale_s:
                return None
            if self._numbers is None:
                if not self._no_numbers_episode:
                    self.counts["fallback_no_numbers"] += 1
                    self._no_numbers_episode = True
                return None
            numbers = dict(self._numbers)
            order = self.order_of(numbers)
            if self._last_order is not None and order <= self._last_order:
                return None
            if not self._active:
                self.counts["fallback_starts"] += 1
            self._active = True
            self._last_order = order
            self.counts["fallback_tx"] += 1
            if self._center_config is not None:
                numbers["detector_config_id"] = self._center_config
            return numbers

    def next_fallback_for(self, stamps):
        """every_frame: (capture stamp, numbers) for the newest raw image that has its own A numbers and is ahead
        of the last substitute, or None. ``stamps`` are the capture stamps (ns) of the raw images held, any order."""
        with self._lock:
            if not self.every_frame or not self._selected or self.stale_s <= 0 or self._ref is None:
                return None
            if self._clock() - self._ref < self.stale_s:
                return None
            if self._numbers is None:
                if not self._no_numbers_episode:
                    self.counts["fallback_no_numbers"] += 1
                    self._no_numbers_episode = True
                return None
            matched = False
            for stamp in sorted(stamps, reverse=True):
                numbers = self._by_stamp.get(stamp)
                if numbers is None:
                    continue
                matched = True
                order = self.order_of(numbers)
                if self._last_order is not None and order <= self._last_order:
                    return None   # newer images have no numbers yet and older ones would go backwards
                if not self._active:
                    self.counts["fallback_starts"] += 1
                self._active = True
                self._last_order = order
                self.counts["fallback_tx"] += 1
                numbers = dict(numbers)
                if self._center_config is not None:
                    numbers["detector_config_id"] = self._center_config
                return stamp, numbers
            if stamps and not matched:   # raw images held but none has its own A numbers (yet)
                self.counts["fallback_unmatched"] += 1
            return None

    def take_counts(self):
        """Snapshot of the cumulative counters."""
        with self._lock:
            return dict(self.counts)


AUX_CHANNELS = ("gripper", "fixed")
AUX_CAMERA_MODES = ("on-demand", "always")


class AuxCameraSubscriptions:
    """보조 카메라(gripper·fixed) ROS 구독을 D 접속 여부에 맞춘다(#747 영상 부하 줄이기).

    on-demand(기본): D가 접속해 있을 때만 구독하고, 끊기면 구독을 지운 뒤 ``on_unsubscribed(채널)``을 부른다
    (중계기는 여기서 그 채널의 표시 캐시를 지워 재접속 때 오래된 영상을 다시 보내지 않는다).
    always: 이전 동작 그대로 처음부터 계속 구독한다.
    link 채널은 다루지 않는다(링크 표시 선택·A detect handoff·center 대체가 따로 정한다).

    ``subscribe(채널)``은 구독 손잡이를 돌려주고 ``unsubscribe(손잡이)``는 그것을 지운다(ROS에서는
    create_subscription·destroy_subscription, 시험에서는 가짜). update()는 ROS 실행기 타이머 스레드가 부르고
    active()는 진단·시험의 다른 스레드도 읽으므로, 구독 표는 락 하나로 지킨다.
    """

    def __init__(self, subscribe, unsubscribe, mode="on-demand", channels=AUX_CHANNELS, on_unsubscribed=None):
        if mode not in AUX_CAMERA_MODES:
            raise ValueError(f"unknown aux camera mode: {mode}")

        unknown = [channel for channel in channels if channel not in CAMERAS or channel == "link"]
        if unknown:
            raise ValueError(f"not an auxiliary camera channel: {unknown}")

        self.mode = mode
        self.channels = tuple(channels)
        self._subscribe = subscribe
        self._unsubscribe = unsubscribe
        self._on_unsubscribed = on_unsubscribed
        self._lock = threading.Lock()
        self._handles = {}

    def update(self, connected):
        """D 접속 여부로 구독을 맞추고 바뀐 것을 [(채널, "subscribe" 또는 "unsubscribe")]로 돌려준다."""
        want = self.mode == "always" or bool(connected)
        changes = []

        with self._lock:
            for channel in self.channels:
                handle = self._handles.get(channel)

                if want and handle is None:
                    self._handles[channel] = self._subscribe(channel)
                    changes.append((channel, "subscribe"))
                elif not want and handle is not None:
                    del self._handles[channel]
                    self._unsubscribe(handle)
                    if self._on_unsubscribed is not None:
                        self._on_unsubscribed(channel)
                    changes.append((channel, "unsubscribe"))

        return changes

    def active(self):
        """지금 구독 중인 보조 채널(채널 순서 그대로)."""
        with self._lock:
            return tuple(channel for channel in self.channels if channel in self._handles)

    def close(self):
        """종료 정리: 남은 구독을 모두 지운다(표시 캐시는 중계기가 함께 닫히므로 건드리지 않는다)."""
        with self._lock:
            handles, self._handles = list(self._handles.values()), {}

        for handle in handles:
            self._unsubscribe(handle)


def parse_amr_cameras(text):
    """이동 로봇 카메라 표 "amr_1=/amr1/camera,amr_2=/amr2/camera"를 {일련번호: 카메라 토픽}으로 읽는다.

    빈 글이면 빈 표(이동 로봇 영상 없음 = 예전 중계). 형식이 틀리거나 일련번호가 겹치면 ValueError로 시작을 멈춘다.
    """
    table = {}
    for item in (text or "").split(","):
        item = item.strip()
        if not item:
            continue

        serial, sep, topic = item.partition("=")
        serial, topic = serial.strip(), topic.strip()
        if not sep or not serial or not topic.startswith("/") or topic.endswith("/") or " " in topic:
            raise ValueError(f"bad AMR camera entry: {item!r}")
        if serial in table:
            raise ValueError(f"duplicate AMR camera serial: {serial!r}")

        table[serial] = topic
    return table


def amr_stream_topic(camera_topic, stream):
    """카메라 토픽과 고른 영상으로 ROS 영상 토픽 이름을 만든다(예: /amr1/camera + depth → /amr1/camera/depth_image)."""
    return f"{camera_topic}/{AMR_STREAMS[stream]}"


def depth_closeness(depth, near_m=DEPTH_RANGE_M[0], far_m=DEPTH_RANGE_M[1]):
    """깊이 영상(m, 실수 2차원)을 가까울수록 큰 0~255 밝기(uint8)로 바꾼다. numpy만 쓴다.

    near 이하(-inf 포함)는 255, far 이상(+inf 포함)은 0, 값이 없는 칸(NaN)은 0(가장 먼 색)으로 칠한다.
    16비트 정수 깊이(mm)는 m로 바꿔 쓴다.
    """
    import numpy as np

    if not 0 <= near_m < far_m:
        raise ValueError(f"bad depth range: {near_m}..{far_m}")

    values = np.asarray(depth)
    if values.ndim != 2:
        raise ValueError(f"depth image must be 2-D, got shape {values.shape}")
    meters = values.astype(np.float64) / 1000.0 if values.dtype == np.uint16 else values.astype(np.float64)

    # 0(먼 쪽)~1(가까운 쪽) 비율. NaN은 먼저 먼 쪽으로 바꿔 경고 없이 자른다
    ratio = (far_m - np.nan_to_num(meters, nan=far_m, posinf=far_m, neginf=near_m)) / (far_m - near_m)
    return np.rint(np.clip(ratio, 0.0, 1.0) * 255.0).astype(np.uint8)


class AmrViewSubscriptions:
    """이동 로봇 카메라 ROS 구독을 대시보드 선택(SET_AMR_VIEW)에 맞춘다. 구독은 늘 0개 또는 1개다.

    ``update(선택)``의 선택은 (일련번호, 영상) 또는 None(끔)이다. 선택이 바뀌면 이전 구독을 먼저 지우고
    ``on_unsubscribed(이전 선택)``(중계기 표시 캐시 지우기)을 부른 뒤 새 구독을 만든다. 표에 없는 일련번호나
    모르는 영상은 끈 것으로 본다(요청 검사는 중계기가 먼저 한다).
    ``subscribe(일련번호, 영상, 토픽)``은 구독 손잡이를, ``unsubscribe(손잡이)``는 지우기를 맡는다(ROS에서는
    create_subscription·destroy_subscription, 시험에서는 가짜). update()는 ROS 실행기 타이머 스레드가 부르고
    active()는 영상 콜백·시험 스레드도 읽으므로 상태는 락 하나로 지킨다.
    """

    def __init__(self, cameras, subscribe, unsubscribe, on_unsubscribed=None):
        self.cameras = dict(cameras)
        self._subscribe = subscribe
        self._unsubscribe = unsubscribe
        self._on_unsubscribed = on_unsubscribed
        self._lock = threading.Lock()
        self._active = None
        self._handle = None

    def update(self, wanted):
        """구독을 선택에 맞추고 바뀐 것을 [((일련번호, 영상), "subscribe" 또는 "unsubscribe")]로 돌려준다."""
        if wanted is not None and (wanted[0] not in self.cameras or wanted[1] not in AMR_STREAMS):
            wanted = None
        changes = []

        with self._lock:
            if wanted == self._active:
                return changes

            if self._handle is not None:
                old, handle = self._active, self._handle
                self._active, self._handle = None, None
                self._unsubscribe(handle)
                if self._on_unsubscribed is not None:
                    self._on_unsubscribed(old)
                changes.append((old, "unsubscribe"))

            if wanted is not None:
                serial, stream = wanted
                self._handle = self._subscribe(serial, stream, amr_stream_topic(self.cameras[serial], stream))
                self._active = wanted
                changes.append((wanted, "subscribe"))

        return changes

    def active(self):
        """지금 구독 중인 (일련번호, 영상) 또는 None."""
        with self._lock:
            return self._active

    def close(self):
        """종료 정리: 남은 구독을 지운다(표시 캐시는 중계기가 함께 닫히므로 건드리지 않는다)."""
        with self._lock:
            handle, self._handle, self._active = self._handle, None, None

        if handle is not None:
            self._unsubscribe(handle)


def fallback_period_s(every_frame=False):
    """Fallback timer period: 0.1 s (one substitute per tick, #379), or 0.02 s with every_frame (#426) so each
    A-numbered link image (about 25 per real second in Gazebo) can go out."""
    return 0.02 if every_frame else 0.1


def fallback_metadata(run_id, numbers, stamp_sec, stamp_nanosec, frame_id):
    """Packet metadata for one substitute frame (D keys of a center frame, no B result or producer run)."""
    meta = {"channel": "link", "variant": "center", "source_id": "gz_link",
            "image_seq": numbers["image_seq"], "generation": numbers["generation"],
            "calibration_id": numbers.get("calibration_id"), "run_id": run_id,
            "capture_generation": numbers["capture_generation"], "detector_config_id": numbers["detector_config_id"],
            "job_seq": numbers["job_seq"], "producer": FALLBACK_PRODUCER,
            "capture_stamp_ns": int(stamp_sec) * 1_000_000_000 + int(stamp_nanosec), "timestamp_base": "SIM_TIME",
            "stamp_sec": int(stamp_sec), "stamp_nanosec": int(stamp_nanosec)}
    if frame_id:
        meta["frame_id"] = frame_id
    return meta


class LatestFrameServer:
    """Keep only each channel/variant's newest packet; accept D's link-variant request."""

    def __init__(self, host, port, run_id=None, fallback=None, amr_serials=()):
        self.fallback = fallback or CenterFallback(0.0)
        # 이동 로봇 카메라: 아는 일련번호(빈 값이면 SET_AMR_VIEW를 모두 무시)와 지금 접속한 D의 선택
        self._amr_serials = frozenset(amr_serials)
        self._amr_view = None
        self._lock = threading.Lock()
        self._latest: dict[tuple[str, str], bytes] = {}
        self._revision: dict[tuple[str, str], int] = {}
        self._client = None
        self._stop = threading.Event()
        self._selected_link_variant = "raw"
        self.run_id = run_id or str(uuid.uuid4())
        self._detect_source = None
        self._center_source = None
        self._center_order = None
        self._retired_center_runs = deque(maxlen=32)
        self._rx_count = {name: 0 for name in COUNT_CHANNELS}
        self._center_rx_count = 0
        self._handoff_rx_count = 0
        self._handoff_selected_count = 0
        self._tx_count = {name: 0 for name in COUNT_CHANNELS}
        self._listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._listener.bind((host, port))
        self._listener.listen(1)
        self._listener.settimeout(0.5)
        threading.Thread(target=self._accept, daemon=True).start()
        threading.Thread(target=self._send, daemon=True).start()

    def offer(self, channel, packet, variant="raw"):
        if channel not in CAMERAS and channel != AMR_CHANNEL:
            raise ValueError(f"unknown camera channel: {channel}")
        if channel != "link" and variant != "raw":
            raise ValueError("only the link channel supports detect/center variants")
        if channel == "link" and variant not in LINK_VARIANTS:
            raise ValueError(f"unknown link variant: {variant}")
        key = (channel, variant)
        with self._lock:
            self._latest[key] = packet
            self._revision[key] = self._revision.get(key, 0) + 1

    def clear_cached_frame(self, channel, variant):
        """Forget a frame so a later selection or D connection cannot replay it."""
        key = (channel, variant)
        with self._lock:
            existed = self._latest.pop(key, None) is not None
            if existed:
                self._revision[key] = self._revision.get(key, 0) + 1
        return existed

    def update_detect_source(self, source_run_id, generation, capture_generation):
        """Invalidate A detect cache when its producer run or simulation epoch changes."""
        identity = (source_run_id, generation, capture_generation)
        with self._lock:
            previous = self._detect_source
            if previous == identity:
                return False
            self._detect_source = identity
            if previous is not None:
                self.fallback.forget_detect()
                key = ("link", "detect")
                if self._latest.pop(key, None) is not None:
                    self._revision[key] = self._revision.get(key, 0) + 1
            return previous is not None

    def invalidate_detect_source(self, source_run_id=None):
        """Clear A detect cache when its active producer disconnects."""
        with self._lock:
            if self._detect_source is None:
                return False
            if source_run_id is not None and self._detect_source[0] != source_run_id:
                return False
            self._detect_source = None
            self.fallback.forget_detect()
            key = ("link", "detect")
            existed = self._latest.pop(key, None) is not None
            if existed:
                self._revision[key] = self._revision.get(key, 0) + 1
            return existed

    def update_center_source(self, producer_run_id, generation, capture_generation, image_seq):
        """Accept only forward B frames; retire superseded producer runs."""
        identity = (producer_run_id, generation, capture_generation)
        order = (generation, capture_generation, image_seq)
        with self._lock:
            if producer_run_id in self._retired_center_runs:
                return None
            previous = self._center_source
            if previous is not None and previous[0] == producer_run_id:
                if order <= self._center_order:
                    return None
            elif previous is not None:
                self._retired_center_runs.append(previous[0])
            if previous == identity:
                self._center_order = order
                return False
            self._center_source = identity
            self._center_order = order
            if previous is not None:
                key = ("link", "center")
                if self._latest.pop(key, None) is not None:
                    self._revision[key] = self._revision.get(key, 0) + 1
            return previous is not None

    def invalidate_center_source(self, producer_run_id=None):
        """Clear B cache; retire a matching run on its end marker."""
        with self._lock:
            if producer_run_id is not None and (self._center_source is None
                                                or self._center_source[0] != producer_run_id):
                return False
            if producer_run_id is not None:
                self._retired_center_runs.append(producer_run_id)
                self._center_source = None
                self._center_order = None
            key = ("link", "center")
            existed = self._latest.pop(key, None) is not None
            if existed:
                self._revision[key] = self._revision.get(key, 0) + 1
            return existed

    def note_received(self, channel):
        with self._lock:
            self._rx_count[channel] += 1

    def note_handoff_received(self):
        with self._lock:
            self._handoff_rx_count += 1

    def note_handoff_selected(self):
        with self._lock:
            self._handoff_selected_count += 1

    def note_center_received(self):
        with self._lock:
            self._center_rx_count += 1

    def select_link_variant(self, variant):
        if variant not in LINK_VARIANTS:
            return False
        with self._lock:
            changed = variant != self._selected_link_variant
            self._selected_link_variant = variant
            self.fallback.set_selected(variant)
            key = ("link", variant)
            # Re-send the cached frame immediately when switching back to a cached variant.
            if changed and key in self._latest:
                self._revision[key] = self._revision.get(key, 0) + 1
        print(f"[C 영상] 링크 표시 선택 적용 variant={variant}", flush=True)
        return True

    def selected_link_variant(self):
        with self._lock:
            return self._selected_link_variant

    def client_connected(self):
        """D가 지금 접속해 있는지(보조 카메라 구독 판단용, #747)."""
        with self._lock:
            return self._client is not None

    def amr_view(self):
        """지금 접속한 D가 고른 이동 로봇 영상 (일련번호, 영상) 또는 None(끔·접속 없음)."""
        with self._lock:
            return self._amr_view

    def select_amr_view(self, view):
        """이동 로봇 영상 선택을 바꾼다. 바뀌면 이전 영상 캐시를 바로 지워 새 선택에 옛 영상이 가지 않게 한다."""
        with self._lock:
            changed = view != self._amr_view
            self._amr_view = view
            if changed:
                self._drop_amr_frame_locked()

        state = "끔" if view is None else f"serial={view[0]} stream={view[1]}"
        print(f"[C 영상] 이동 로봇 영상 선택 적용 {state}", flush=True)
        return changed

    def _drop_amr_frame_locked(self):
        """이동 로봇 영상 캐시를 지운다(락을 잡은 채 부른다). 끄기·바꾸기·D 교대 뒤 옛 영상을 다시 보내지 않게."""
        key = (AMR_CHANNEL, "raw")
        if self._latest.pop(key, None) is not None:
            self._revision[key] = self._revision.get(key, 0) + 1

    def _parse_amr_view(self, request):
        """SET_AMR_VIEW 요청을 검사해 (True, 선택)을 돌려준다. 받지 않을 요청이면 (False, None).

        켜기: {"type","serial","stream"} 키만, serial은 아는 일련번호, stream은 color·depth.
        끄기: {"type","serial"} 키만, serial은 null. 그 밖(모르는 일련번호·영상, 여분 키)은 받지 않는다.
        """
        keys = set(request)
        serial = request.get("serial")

        if keys == {"type", "serial"} and serial is None:
            return True, None
        if (keys == {"type", "serial", "stream"} and isinstance(serial, str) and serial in self._amr_serials
                and isinstance(request.get("stream"), str) and request["stream"] in AMR_STREAMS):
            return True, (serial, request["stream"])
        return False, None

    def _handle_request(self, line, address):
        try:
            request = json.loads(line.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            print(f"[C 영상] 잘못된 표시 요청 무시 address={address}", flush=True)
            return
        if isinstance(request, dict) and request.get("type") == AMR_VIEW_REQUEST:
            ok, view = self._parse_amr_view(request)
            if not ok:
                print(f"[C 영상] 지원하지 않는 이동 로봇 영상 요청 무시 address={address} "
                      f"serial={str(request.get('serial'))[:40]!r} stream={str(request.get('stream'))[:16]!r}", flush=True)
                return
            self.select_amr_view(view)
            return
        if (not isinstance(request, dict)
                or request.get("type") != "SET_DISPLAY_VARIANT"
                or request.get("channel") != "link"
                or not isinstance(request.get("variant"), str)
                or request.get("variant") not in LINK_VARIANTS
                or set(request) != {"type", "channel", "variant"}):
            print(f"[C 영상] 지원하지 않는 표시 요청 무시 address={address}", flush=True)
            return
        self.select_link_variant(request["variant"])

    def _receive_requests(self, client, address):
        pending = bytearray()
        try:
            while not self._stop.is_set():
                try:
                    chunk = client.recv(2048)
                except socket.timeout:
                    continue
                if not chunk:
                    break
                pending.extend(chunk)
                if len(pending) > MAX_REQUEST_LINE and b"\n" not in pending:
                    pending.clear()
                    print(f"[C 영상] 표시 요청 길이 초과 무시 address={address}", flush=True)
                    continue
                while b"\n" in pending:
                    line, _, rest = pending.partition(b"\n")
                    pending = bytearray(rest)
                    if len(line) > MAX_REQUEST_LINE:
                        print(f"[C 영상] 표시 요청 길이 초과 무시 address={address}", flush=True)
                        continue
                    if line.strip():
                        self._handle_request(line.strip(), address)
        except OSError:
            pass
        finally:
            with self._lock:
                # 지금 D가 끊겼을 때만 이동 로봇 영상도 끈다(밀려난 예전 D의 끝은 새 D 선택을 건드리지 않는다)
                if self._client is client:
                    self._client = None
                    self._amr_view = None
                    self._drop_amr_frame_locked()
            try:
                client.close()
            except OSError:
                pass

    def report_rates(self):
        previous = time.monotonic()
        fallback_prev = 0
        while not self._stop.wait(1.0):
            now = time.monotonic()
            elapsed = now - previous
            previous = now
            with self._lock:
                rx, self._rx_count = self._rx_count, {name: 0 for name in COUNT_CHANNELS}
                center_rx, self._center_rx_count = self._center_rx_count, 0
                handoff_rx, self._handoff_rx_count = self._handoff_rx_count, 0
                handoff_selected, self._handoff_selected_count = self._handoff_selected_count, 0
                tx, self._tx_count = self._tx_count, {name: 0 for name in COUNT_CHANNELS}
            # 이동 로봇 카메라 표가 있을 때만 amr 칸을 붙인다(없으면 예전 줄 그대로)
            shown = COUNT_CHANNELS if self._amr_serials else tuple(CAMERAS)
            rates = " ".join(f"{name}:rx={rx[name]/elapsed:.1f},tx={tx[name]/elapsed:.1f}" for name in shown)
            fb = self.fallback.take_counts()
            fb_tx = fb["fallback_tx"] - fallback_prev
            fallback_prev = fb["fallback_tx"]
            print(f"[C video FPS] {rates} A_detect_rx={handoff_rx/elapsed:.1f} "
                  f"A_detect_selected={handoff_selected/elapsed:.1f} B_center_selected={center_rx/elapsed:.1f} "
                  f"B_center_fallback={fb_tx/elapsed:.1f} fallback_starts={fb['fallback_starts']} "
                  f"fallback_ends={fb['fallback_ends']} fallback_no_numbers={fb['fallback_no_numbers']} "
                  f"center_behind_fallback={fb['center_behind_fallback']} "
                  f"detect_gaps_ge1s={fb['detect_gaps_ge1s']}", flush=True)
            while self.fallback.detect_gaps:
                wall, gap, before, after = self.fallback.detect_gaps.popleft()
                print(f"[C 영상] A detect 번호 공백 wall={wall:.3f} gap_s={gap} before={before} after={after}", flush=True)

    def _accept(self):
        while not self._stop.is_set():
            try:
                client, address = self._listener.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            client.settimeout(1.0)
            with self._lock:
                # 새 D는 이동 로봇 영상 끈 상태로 시작한다(밀려난 D의 선택을 물려받지 않음)
                old, self._client = self._client, client
                self._amr_view = None
                self._drop_amr_frame_locked()
            if old:
                try:
                    old.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                old.close()
            print(f"[C 영상] D 접속 {address}", flush=True)
            threading.Thread(target=self._receive_requests, args=(client, address), daemon=True).start()

    def _send(self):
        sent_revision = {}
        active_client = None
        while not self._stop.wait(0.01):
            with self._lock:
                client = self._client
                keys = [("link", self._selected_link_variant), ("gripper", "raw"), ("fixed", "raw"), (AMR_CHANNEL, "raw")]
                packets = [(key, self._latest[key], self._revision[key]) for key in keys
                           if key in self._latest and self._revision[key] != sent_revision.get(key, 0)]
            if client is None:
                active_client = None
                sent_revision.clear()
                continue
            if client is not active_client:
                active_client = client
                sent_revision.clear()
                with self._lock:
                    keys = [("link", self._selected_link_variant), ("gripper", "raw"), ("fixed", "raw"), (AMR_CHANNEL, "raw")]
                    packets = [(key, self._latest[key], self._revision[key]) for key in keys if key in self._latest]
            for key, packet, revision in packets:
                try:
                    client.sendall(packet)
                    sent_revision[key] = revision
                    with self._lock:
                        self._tx_count[key[0]] += 1
                except OSError:
                    with self._lock:
                        if self._client is client:
                            self._client = None
                    try:
                        client.close()
                    except OSError:
                        pass
                    active_client = None
                    sent_revision.clear()
                    break

    def close(self):
        self._stop.set()
        self._listener.close()
        with self._lock:
            client, self._client = self._client, None
        if client:
            try:
                client.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            client.close()


FALLBACK_STALE_S = 0.3          # #426 적용: B 영상 간격 대입(0.3 s에서 끼어듦이 꺾임)으로 고른 기본 기다림
LEGACY_FALLBACK_STALE_S = 1.0   # #379 때 값(--center-fallback-legacy)


def build_parser():
    """Relay command line. Fallback defaults are the #426 behaviour; --center-fallback-legacy restores #379."""
    parser = argparse.ArgumentParser(description="Relay selected link variant and raw auxiliary cameras to D")
    parser.add_argument("--host", default=DEFAULT_HOST)
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--handoff-host", default="127.0.0.1",
                        help="local A-to-C display-frame ingress bind address")
    parser.add_argument("--handoff-port", type=int, default=47093,
                        help="local A-to-C display-frame ingress port")
    parser.add_argument("--center-topic", default=DEFAULT_CENTER_TOPIC,
                        help="B CenterOverlay message topic (contains the image and B frame identity)")
    parser.add_argument("--quality", type=int, default=80)
    parser.add_argument("--center-fallback-s", type=float, default=None,
                        help="send the raw link image labelled center after this many seconds without a center "
                             f"frame while D selects center (#379); 0 disables. Default {FALLBACK_STALE_S} "
                             f"({LEGACY_FALLBACK_STALE_S} with --center-fallback-legacy)")
    parser.add_argument("--center-fallback-every-frame", action=argparse.BooleanOptionalAction, default=None,
                        help="#426 (default on): send every A-numbered link image as the substitute (not one per "
                             "0.1 s), each labelled with its own capture's A numbers; a held-back B frame ends the "
                             "substitute")
    parser.add_argument("--aux-cameras", choices=AUX_CAMERA_MODES, default="on-demand",
                        help="#747: on-demand(default) subscribes the gripper/fixed cameras only while D is connected; "
                             "always keeps them subscribed from start (previous behaviour)")
    parser.add_argument("--amr-cameras", default=None,
                        help="이동 로봇 카메라 표 serial=/camera_topic[,…] (예: amr_1=/amr1/camera). 주지 않으면 환경 변수 "
                             f"{AMR_CAMERAS_ENV}, 그것도 비면 이동 로봇 영상 없음(예전 동작)")
    parser.add_argument("--center-fallback-legacy", action="store_true",
                        help=f"#426: the #379 substitute ({LEGACY_FALLBACK_STALE_S} s wait, one per 0.1 s, newest A "
                             "numbers); an explicit --center-fallback-s / --[no-]center-fallback-every-frame still wins")
    return parser


def fallback_settings(args):
    """(stale_s, every_frame) from parsed arguments: explicit values, else legacy or #426 defaults."""
    legacy = bool(args.center_fallback_legacy)
    stale_s = args.center_fallback_s
    every_frame = args.center_fallback_every_frame

    if stale_s is None:
        stale_s = LEGACY_FALLBACK_STALE_S if legacy else FALLBACK_STALE_S

    if every_frame is None:
        every_frame = not legacy

    return float(stale_s), bool(every_frame)


def main():
    parser = build_parser()
    args = parser.parse_args()
    args.center_fallback_s, args.center_fallback_every_frame = fallback_settings(args)
    if not 1 <= args.quality <= 100:
        parser.error("--quality must be between 1 and 100")
    if not args.center_fallback_s >= 0:
        parser.error("--center-fallback-s must be >= 0")
    try:
        amr_table = parse_amr_cameras(args.amr_cameras if args.amr_cameras is not None
                                      else os.environ.get(AMR_CAMERAS_ENV, ""))
    except ValueError as exc:
        parser.error(f"--amr-cameras: {exc}")
    import cv2
    import rclpy
    from cv_bridge import CvBridge
    from eyetoarm_interfaces.msg import CenterOverlay
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    run_id = str(uuid.uuid4())
    relay = LatestFrameServer(args.host, args.port, run_id,
                              fallback=CenterFallback(args.center_fallback_s, every_frame=args.center_fallback_every_frame),
                              amr_serials=amr_table)
    try:
        handoff_ingress = HandoffIngress(relay, args.handoff_host, args.handoff_port)
    except OSError:
        relay.close()
        raise
    threading.Thread(target=relay.report_rates, daemon=True).start()
    bridge = CvBridge()
    sequences = {channel: 0 for channel in COUNT_CHANNELS}
    # /b/results and CenterOverlay use separate ROS topics. Join them by the complete
    # B frame identity and retain only a small bounded set while the topics race.
    center_result_cache = {}
    center_frame = {"key": None, "metadata": None, "jpeg": None, "counted_key": None}
    latest_link = {"message": None}   # center 선택 중 마지막 링크 원본(변환 전)
    recent_link = OrderedDict()       # #426 every_frame: 촬영 시각(ns) → 링크 원본(최근 40장). ROS 실행기 스레드만 씀

    def result_key(payload):
        return tuple(payload.get(key) for key in (
            "run_id", "source_id", "image_seq", "capture_generation", "generation", "job_seq",
            "detector_config_id", "capture_stamp_ns", "timestamp_base", "calibration_id"))

    def publish_center_frame(result_payload=None):
        current = center_frame
        if current["metadata"] is None or current["jpeg"] is None:
            return
        metadata = dict(current["metadata"])
        if result_payload is not None:
            selected = next((item for item in result_payload.get("results", [])
                             if isinstance(item, dict) and item.get("selected") is True), None)
            if selected is not None and type(selected.get("valid")) is bool:
                # D's display result uses the relay run as its session ID. Preserve B's
                # producer run separately while keeping all frame keys identical.
                metadata["detector_config_id"] = result_payload["detector_config_id"]
                metadata["result"] = {
                    **{key: metadata[key] for key in (
                        "source_id", "image_seq", "capture_generation", "generation", "job_seq",
                        "capture_stamp_ns", "timestamp_base", "calibration_id")},
                    **selected,
                    "run_id": metadata["run_id"],
                    "producer_run_id": metadata["producer_run_id"],
                    "detector_config_id": result_payload["detector_config_id"],
                }
        if not relay.fallback.center_allowed(metadata):
            return   # 마지막 대체보다 앞서지 않은 center는 D가 버리므로 보내지 않는다(#379)
        relay.offer("link", pack_packet(metadata, current["jpeg"]), variant="center")
        # Results and CenterOverlay arrive on separate topics and either can arrive first.
        # Count the matched frame here, where both arrival paths converge, exactly once.
        if current["counted_key"] != current["key"]:
            relay.note_center_received()
            current["counted_key"] = current["key"]

    def on_results(message):
        try:
            payload = json.loads(message.data)
            required = ("run_id", "source_id", "image_seq", "capture_generation", "generation", "job_seq",
                        "capture_stamp_ns", "timestamp_base", "calibration_id", "detector_config_id", "results")
            if (not isinstance(payload, dict) or payload.get("version") != "eyetoarm.b_results/1"
                    or any(key not in payload for key in required)
                    or payload["source_id"] != "gz_link"
                    or any(type(payload[key]) is not int or payload[key] < 0 for key in (
                        "image_seq", "capture_generation", "generation", "job_seq", "capture_stamp_ns"))
                    or not isinstance(payload["run_id"], str) or not payload["run_id"]
                    or not isinstance(payload["timestamp_base"], str) or not payload["timestamp_base"]
                    or not isinstance(payload["detector_config_id"], str) or not payload["detector_config_id"]
                    or not isinstance(payload["results"], list)):
                return
            key = result_key(payload)
            center_result_cache[key] = payload
            while len(center_result_cache) > 8:
                center_result_cache.pop(next(iter(center_result_cache)))
            if key == center_frame["key"]:
                publish_center_frame(payload)
        except (ValueError, TypeError, KeyError) as exc:
            node.get_logger().warning(f"B result dropped: {exc}")
    rclpy.init()
    node = rclpy.create_node("c_camera_display_relay")

    def subscribe(channel, topic):
        def on_image(message):
            # #747: 구독을 지운 같은 실행기 차례에 이미 꺼낸 보조 영상이 지운 캐시를 다시 채우지 않게 한다
            if channel != "link" and channel not in aux_cameras.active():
                return
            relay.note_received(channel)
            if channel == "link" and relay.selected_link_variant() != "raw":
                latest_link["message"] = message   # center 대체용: 보낼 때만 변환한다
                if args.center_fallback_every_frame:   # #426: 촬영 시각으로 A 번호와 짝짓도록 최근 원본을 둔다
                    stamp = int(message.header.stamp.sec) * 1_000_000_000 + int(message.header.stamp.nanosec)
                    recent_link[stamp] = message
                    while len(recent_link) > 40:
                        recent_link.popitem(last=False)
                return
            try:
                image = bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
                ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, args.quality])
                if not ok:
                    return
                sequences[channel] += 1
                seq = sequences[channel]
                meta = {"channel": channel, "variant": "raw", "source_id": f"gz_{channel}", "image_seq": seq,
                        "generation": 0, "calibration_id": None, "run_id": run_id, "capture_generation": 0,
                        "detector_config_id": "raw-camera-v1", "job_seq": seq,
                        "stamp_sec": int(message.header.stamp.sec), "stamp_nanosec": int(message.header.stamp.nanosec)}
                relay.offer(channel, pack_packet(meta, encoded.tobytes()), variant="raw")
            except Exception as exc:
                node.get_logger().warning(f"{channel} frame dropped: {exc}")
        return node.create_subscription(Image, topic, on_image, qos_profile_sensor_data)

    def subscribe_amr(serial, stream, topic):
        """이동 로봇 영상 하나를 구독한다. 깊이는 가까울수록 밝게 칠해 JPEG로 보낸다(범위는 메타에 싣는다)."""
        def on_amr_image(message):
            # 선택을 바꾼 뒤 이미 꺼낸 예전 영상이 새 선택 자리에 들어가지 않게 한다
            if relay.amr_view() != (serial, stream):
                return
            relay.note_received(AMR_CHANNEL)
            try:
                if stream == "depth":
                    depth = bridge.imgmsg_to_cv2(message, desired_encoding="passthrough")
                    image = cv2.applyColorMap(depth_closeness(depth), cv2.COLORMAP_MAGMA)
                else:
                    image = bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
                ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, args.quality])
                if not ok:
                    return
                sequences[AMR_CHANNEL] += 1
                seq = sequences[AMR_CHANNEL]
                meta = {"channel": AMR_CHANNEL, "variant": "raw", "source_id": AMR_SOURCE_ID, "image_seq": seq,
                        "generation": 0, "calibration_id": None, "run_id": run_id, "capture_generation": 0,
                        "detector_config_id": "raw-camera-v1", "job_seq": seq, "serial": serial, "stream": stream,
                        "stamp_sec": int(message.header.stamp.sec), "stamp_nanosec": int(message.header.stamp.nanosec)}
                if stream == "depth":
                    meta["depth_near_m"], meta["depth_far_m"] = DEPTH_RANGE_M
                relay.offer(AMR_CHANNEL, pack_packet(meta, encoded.tobytes()), variant="raw")
            except Exception as exc:
                node.get_logger().warning(f"{AMR_CHANNEL} {serial} {stream} frame dropped: {exc}")
        return node.create_subscription(Image, topic, on_amr_image, qos_profile_sensor_data)

    def on_center_overlay(message):
        # CenterOverlay carries the annotated image and the B frame identity in one ROS message.
        # Only accepted frame messages have a displayable image; status/end markers have no frame.
        if message.kind != "accepted":
            if message.kind == "marker":
                relay.invalidate_center_source(str(message.run_id))
                if center_frame["metadata"] is not None and center_frame["metadata"].get("producer_run_id") == str(message.run_id):
                    center_frame.update(key=None, metadata=None, jpeg=None, counted_key=None)
            return
        try:
            image_message = message.image
            stamp_ns = int(image_message.header.stamp.sec) * 1_000_000_000 + int(image_message.header.stamp.nanosec)
            keys = {
                "source_id": str(message.source_id),
                "image_seq": int(message.image_seq),
                "capture_generation": int(message.capture_generation),
                "generation": int(message.generation),
                "job_seq": int(message.job_seq),
                "capture_stamp_ns": int(message.capture_stamp_ns),
                "timestamp_base": str(message.timestamp_base),
                "calibration_id": str(message.calibration_id),
                "detector_config_id": str(message.detector_config_id),
            }
            if (keys["source_id"] != "gz_link"
                    or any(keys[key] < 0 for key in ("image_seq", "capture_generation", "generation", "job_seq"))
                    or keys["capture_stamp_ns"] < 0
                    or keys["capture_stamp_ns"] != stamp_ns
                    or not message.run_id
                    or not keys["timestamp_base"]
                    or not keys["detector_config_id"]):
                raise ValueError("invalid B frame identity or image timestamp")
            image = bridge.imgmsg_to_cv2(image_message, desired_encoding="bgr8")
            ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, args.quality])
            if not ok:
                return
            seq = keys["image_seq"]
            changed = relay.update_center_source(
                str(message.run_id), keys["generation"], keys["capture_generation"], keys["image_seq"])
            if changed is None:
                return
            if changed:
                print("[C 영상] B center 이전 캐시 무효화: 실행 또는 세대 변경", flush=True)
            # Keep the C relay run_id stable across raw/detect/center switches so D's
            # session guard remains usable. Carry B's original run and correlation keys
            # alongside the display envelope; B sequence/generation values are preserved.
            meta = {
                "channel": "link", "variant": "center",
                "source_id": keys["source_id"], "image_seq": seq,
                "generation": keys["generation"],
                "calibration_id": keys["calibration_id"] or None,
                "run_id": run_id, "capture_generation": keys["capture_generation"],
                "detector_config_id": keys["detector_config_id"], "job_seq": keys["job_seq"],
                "producer": "B", "producer_run_id": str(message.run_id),
                "producer_topic": args.center_topic, "kind": message.kind,
                "capture_stamp_ns": keys["capture_stamp_ns"],
                "timestamp_base": keys["timestamp_base"],
                "frame_id": image_message.header.frame_id,
                "stamp_sec": int(image_message.header.stamp.sec),
                "stamp_nanosec": int(image_message.header.stamp.nanosec),
            }
            frame_key = result_key({**keys, "run_id": str(message.run_id)})
            center_frame.update(key=frame_key, metadata=meta, jpeg=encoded.tobytes(), counted_key=None)
            result_payload = center_result_cache.pop(frame_key, None)
            # Publish only after its matching B result is available. D rejects a repeated
            # (capture_generation, image_seq, job_seq), so a later enriched resend is lost.
            if result_payload is not None:
                publish_center_frame(result_payload)
        except Exception as exc:
            node.get_logger().warning(f"B center frame dropped: {exc}")

    # Raw is subscribed only for the raw selection; detect uses A handoff and center uses B CenterOverlay.
    # Subscription changes stay inside the ROS executor timer.
    link_subscription = {"value": subscribe("link", CAMERAS["link"])}
    applied_link_variant = {"value": "raw"}
    center_subscription = {"value": None}
    results_subscription = {"value": None}
    applied_center_enabled = {"value": False}
    subscriptions = [link_subscription["value"]]
    # #747: gripper·fixed는 D가 접속해 있을 때만 받는다(--aux-cameras always면 이전처럼 계속). 끊기면 표시 캐시도 지운다
    aux_cameras = AuxCameraSubscriptions(lambda channel: subscribe(channel, CAMERAS[channel]), node.destroy_subscription,
                                         mode=args.aux_cameras,
                                         on_unsubscribed=lambda channel: relay.clear_cached_frame(channel, "raw"))
    aux_cameras.update(relay.client_connected())
    # 이동 로봇 카메라: D가 고른 차량·영상 하나만 구독한다(끄면·D가 끊기면 구독과 표시 캐시를 지움)
    amr_views = AmrViewSubscriptions(amr_table, subscribe_amr, node.destroy_subscription,
                                     on_unsubscribed=lambda _view: relay.clear_cached_frame(AMR_CHANNEL, "raw"))

    def update_link_input_subscription():
        selected = relay.selected_link_variant()
        if selected == applied_link_variant["value"]:
            return
        # raw와 center(대체용, #379)는 링크 원본을 받고 detect만 끊는다
        want_raw = selected in ("raw", "center") and (selected == "raw" or args.center_fallback_s > 0)
        if want_raw and link_subscription["value"] is None:
            link_subscription["value"] = subscribe("link", CAMERAS["link"])
            subscriptions.append(link_subscription["value"])
            print(f"[C 영상] link raw 입력 구독 재개 variant={selected}", flush=True)
        elif not want_raw and link_subscription["value"] is not None:
            current = link_subscription["value"]
            node.destroy_subscription(current)
            subscriptions.remove(current)
            link_subscription["value"] = None
            print(f"[C 영상] link raw 입력 구독 중지 variant={selected}", flush=True)
        latest_link["message"] = None
        recent_link.clear()
        applied_link_variant["value"] = selected

        center_enabled = selected == "center"
        if center_enabled != applied_center_enabled["value"]:
            if center_enabled:
                center_subscription["value"] = node.create_subscription(
                    CenterOverlay, args.center_topic, on_center_overlay, qos_profile_sensor_data)
                subscriptions.append(center_subscription["value"])
                from std_msgs.msg import String
                results_subscription["value"] = node.create_subscription(
                    String, "/b/results", on_results, qos_profile_sensor_data)
                subscriptions.append(results_subscription["value"])
                print("[C 영상] B center 입력 구독 재개", flush=True)
            else:
                current = center_subscription["value"]
                if current is not None:
                    node.destroy_subscription(current)
                    subscriptions.remove(current)
                    center_subscription["value"] = None
                current_results = results_subscription["value"]
                if current_results is not None:
                    node.destroy_subscription(current_results)
                    subscriptions.remove(current_results)
                    results_subscription["value"] = None
                relay.invalidate_center_source()
                center_frame.update(key=None, metadata=None, jpeg=None)
                center_result_cache.clear()
                print(f"[C 영상] B center 입력 구독 중지 variant={selected}", flush=True)
            applied_center_enabled["value"] = center_enabled

    def update_input_subscriptions():
        """링크 입력 구독(표시 선택)과 보조 카메라 구독(D 접속, #747)을 실행기 타이머에서 함께 맞춘다."""
        update_link_input_subscription()

        for channel, change in aux_cameras.update(relay.client_connected()):
            state = "재개" if change == "subscribe" else "중지(표시 캐시 지움)"
            print(f"[C 영상] {channel} 입력 구독 {state}: D 접속={relay.client_connected()}", flush=True)

        for (serial, stream), change in amr_views.update(relay.amr_view()):
            state = "시작" if change == "subscribe" else "중지(표시 캐시 지움)"
            print(f"[C 영상] 이동 로봇 영상 구독 {state}: serial={serial} stream={stream}", flush=True)

    def send_center_fallback():
        """center 대체(#379): 기한이 지났고 새 A 번호와 링크 원본이 있으면 원본을 center 이름표로 보낸다.

        #426 every_frame: 같은 촬영 시각의 A 번호가 있는 가장 새 원본을 그 번호로 보낸다.
        """
        if relay.selected_link_variant() != "center":
            return
        if args.center_fallback_every_frame:
            pair = relay.fallback.next_fallback_for(list(recent_link))
            if pair is None:
                return
            message, numbers = recent_link[pair[0]], pair[1]
        else:
            message = latest_link["message"]
            if message is None:
                return
            numbers = relay.fallback.next_fallback()
            if numbers is None:
                return
        try:
            image = bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
            ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, args.quality])
            if not ok:
                return
            meta = fallback_metadata(run_id, numbers, message.header.stamp.sec, message.header.stamp.nanosec,
                                     message.header.frame_id)
            relay.offer("link", pack_packet(meta, encoded.tobytes()), variant="center")
        except Exception as exc:
            node.get_logger().warning(f"center fallback frame dropped: {exc}")

    subscription_control_timer = node.create_timer(0.1, update_input_subscriptions)
    fallback_timer = node.create_timer(fallback_period_s(args.center_fallback_every_frame), send_center_fallback)
    print(f"[C 영상] {CAMERAS} + B center={args.center_topic} -> {args.host}:{args.port} 대기 중 · "
          f"link variant 기본값=raw · 보조 카메라 구독={args.aux_cameras}"
          + (f" · 이동 로봇 카메라={amr_table}" if amr_table else ""), flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        # 종료 신호로 컨텍스트가 내려간 직후 수신 중이던 메시지를 꺼내면 rclpy가 RuntimeError를 낸다. 종료 중일 때만 무시
        if rclpy.ok():
            raise
    finally:
        node.destroy_timer(subscription_control_timer)
        node.destroy_timer(fallback_timer)
        handoff_ingress.close()
        relay.close()
        aux_cameras.close()
        amr_views.close()
        subscriptions.clear()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
