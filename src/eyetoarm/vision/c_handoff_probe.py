"""C-side AToCHandoff consumer; logs metadata and forwards current AI display frames to C relay."""
from __future__ import annotations

import json
import os
import queue
import socket
import struct
import threading
import time
from typing import Any

from eyetoarm.vision.ai_result import AiSegResult
from eyetoarm.vision.handoff import HandoffView, annotate
from eyetoarm.vision import stage_timing

MAGIC = b"ETV1"
PACKET_HEADER = struct.Struct(">4sI")
DEFAULT_INGRESS_HOST = "127.0.0.1"
DEFAULT_INGRESS_PORT = 47093
CONSUMER_RESTART_LIMIT = 1
SUMMARY_INTERVAL_S = 1.0     # 장마다 줄을 끈 기본 상태에서 요약 한 줄을 찍는 주기(초)
SUMMARY_REASON_MAX = 40      # 요약 줄에 넣는 마지막 무효 사유 글자 수 상한(한 줄 200자 안쪽)


class _DisplayFrameForwarder:
    """Best-effort latest-frame TCP sender to C display_relay; never blocks A's producer."""

    def __init__(self, host: str, port: int) -> None:
        self.host, self.port = host, port
        self._pending: queue.Queue[HandoffView | None] = queue.Queue(maxsize=1)
        self._stop = threading.Event()
        self._last_error_at = 0.0
        self._thread = threading.Thread(target=self._run, name="c-display-frame-forwarder", daemon=True)
        self._thread.start()

    def offer(self, view: HandoffView) -> bool:
        if not isinstance(view.display, AiSegResult):
            return False
        try:
            self._pending.put_nowait(view)
        except queue.Full:
            try:
                self._pending.get_nowait()
            except queue.Empty:
                pass
            self._pending.put_nowait(view)
        return True

    @staticmethod
    def _packet(view: HandoffView) -> bytes:
        import cv2

        frame = view.frame
        metadata = {
            "channel": "link", "variant": "detect", "source_id": frame.source_id,
            "image_seq": frame.image_seq, "generation": view.generation,
            "calibration_id": frame.calibration_id, "run_id": frame.run_id,
            "capture_generation": frame.capture_generation,
            "detector_config_id": view.display.config_sha256, "job_seq": view.job_seq,
            "capture_stamp_ns": frame.ros_stamp_ns,
            "timestamp_base": str(getattr(frame.timestamp_base, "value", frame.timestamp_base)),
        }
        stage_timing.mark("c_detect_start", frame.image_seq)
        image = annotate(view)
        ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 80])
        stage_timing.mark("c_detect_done", frame.image_seq)
        if not ok:
            raise ValueError("JPEG encoding failed")
        header = json.dumps(metadata, separators=(",", ":")).encode("utf-8")
        body = struct.pack(">I", len(header)) + header + encoded.tobytes()
        if len(body) > 8 * 1024 * 1024:
            raise ValueError("A display frame exceeds ETV1 packet limit")
        return PACKET_HEADER.pack(MAGIC, len(body)) + body

    def _run(self) -> None:
        client = None
        try:
            while not self._stop.is_set():
                item = self._pending.get()
                if item is None or self._stop.is_set():
                    break
                try:
                    packet = self._packet(item)
                    if client is None:
                        client = socket.create_connection((self.host, self.port), timeout=0.5)
                        client.settimeout(1.0)
                    client.sendall(packet)
                except (OSError, ValueError) as exc:
                    if client is not None:
                        try:
                            client.close()
                        except OSError:
                            pass
                        client = None
                    now = time.monotonic()
                    if now - self._last_error_at >= 5.0:
                        print(f"[C handoff] detect 영상 전송 대기/실패: {exc}", flush=True)
                        self._last_error_at = now
        finally:
            if client is not None:
                try:
                    client.close()
                except OSError:
                    pass

    def close(self) -> None:
        self._stop.set()
        try:
            self._pending.put_nowait(None)
        except queue.Full:
            try:
                self._pending.get_nowait()
            except queue.Empty:
                pass
            self._pending.put_nowait(None)
        self._thread.join(timeout=2.0)
        if self._thread.is_alive():
            raise RuntimeError("display frame forwarder did not stop within 2 seconds")


class HandoffProbe:
    """Drain A-to-C handoff data on a worker thread and print concise summaries."""

    def __init__(self, *, display_host: str | None = None, display_port: int | None = None,
                 frame_log: bool = False, clock: Any = time.monotonic) -> None:
        """`frame_log`가 참이면 예전처럼 장마다 RESULT·FRAME 줄을 찍고, 거짓(기본)이면 약 1초에 요약 한 줄만 찍는다.

        `frame_log`는 `start()` 전에만 바꾼다. `clock`은 요약 주기용 단조 시계(시험에서 가짜 시계를 넣음).
        """
        self.wakeup = threading.Event()
        self.frame_log = frame_log
        self._clock = clock
        self._summary_started_at: float | None = None
        self._reset_summary()
        self._stop = threading.Event()
        self._handoff: Any = None
        self._thread: threading.Thread | None = None
        self._lifecycle_lock = threading.Lock()
        self._closed = False
        self._forwarder = _DisplayFrameForwarder(
            display_host or os.environ.get("EYETOARM_DISPLAY_INGRESS_HOST", DEFAULT_INGRESS_HOST),
            display_port or int(os.environ.get("EYETOARM_DISPLAY_INGRESS_PORT", DEFAULT_INGRESS_PORT)),
        )

    def notify(self) -> None:
        """Nonblocking callback passed to AToCHandoff."""
        self.wakeup.set()

    def start(self, handoff: Any) -> None:
        with self._lifecycle_lock:
            if self._closed:
                raise RuntimeError("handoff probe is closed")
            if self._thread is not None:
                raise RuntimeError("handoff probe already started; use restart() with a fresh handoff after failure")
            self._handoff = handoff
            self._thread = threading.Thread(target=self._consume, name="c-handoff-probe", daemon=True)
            self._thread.start()

    def restart(self, handoff: Any) -> None:
        """Restart a failed consumer against a fresh handoff; a FAILED handoff is never reusable."""
        with self._lifecycle_lock:
            if self._closed or self._stop.is_set():
                raise RuntimeError("handoff probe was stopped; create a new probe")
            if self._thread is None:
                raise RuntimeError("handoff probe has not been started")
            if self._thread.is_alive():
                raise RuntimeError("cannot restart while the consumer thread is still running")
            if handoff is self._handoff:
                raise ValueError("restart requires a fresh handoff instance")
            self._handoff = handoff
            self._thread = threading.Thread(target=self._consume, name="c-handoff-probe", daemon=True)
            self._thread.start()

    def stop(self) -> None:
        with self._lifecycle_lock:
            self._stop.set()
            self.wakeup.set()
            thread = self._thread
            if thread is not None:
                if thread is threading.current_thread():
                    raise RuntimeError("handoff probe cannot join its own consumer thread")
                thread.join(timeout=2.0)
                if thread.is_alive():
                    raise RuntimeError("handoff probe consumer did not stop within 2 seconds")
            self._thread = None
            self._forwarder.close()
            self._closed = True

    @staticmethod
    def _display_summary(display: Any) -> str:
        if display is None:
            return "none"
        parts = [type(display).__name__]
        for key in ("model_id", "config_sha256", "infer_ms", "post_ms", "process_ms",
                    "raw_contour_count", "eligible_count"):
            value = getattr(display, key, None)
            if value is not None:
                parts.append(f"{key}={value}")
        instances = getattr(display, "instances", None)
        if instances is not None:
            parts.append("instances=" + repr([
                {k: getattr(item, k, None) for k in ("index", "class_name", "confidence", "box_xyxy", "rejected")}
                for item in instances
            ]))
        candidates = getattr(display, "candidates", None)
        if candidates is not None:
            parts.append("candidates=" + repr([
                {k: getattr(item, k, None) for k in ("index", "area_source_px2", "bbox_source", "eligible", "area_reject_reason")}
                for item in candidates
            ]))
        return " ".join(parts)

    def _reset_summary(self) -> None:
        """요약 구간의 세는 값을 비운다(마지막 msg_seq·후보 수는 구간 안 값만 보인다)."""
        self._sum_results = 0
        self._sum_valid = 0
        self._sum_invalid = 0
        self._sum_last_invalid: Any = None
        self._sum_frames = 0
        self._sum_forwarded = 0
        self._sum_last_seq: Any = None
        self._sum_candidates: Any = None

    def _maybe_print_summary(self, *, force: bool = False) -> None:
        """장마다 줄을 끈 상태에서 구간이 `SUMMARY_INTERVAL_S` 이상 지났으면 요약 한 줄을 찍고 구간을 새로 연다.

        처리한 결과·영상이 없으면 찍지 않는다. `force`는 소비 루프가 끝날 때 남은 구간을 내보낼 때 쓴다.
        """
        if self.frame_log:
            return

        now = self._clock()

        if self._summary_started_at is None:
            self._summary_started_at = now
            return

        elapsed = now - self._summary_started_at

        if elapsed < SUMMARY_INTERVAL_S and not force:
            return

        if self._sum_results or self._sum_frames:
            reason = self._sum_last_invalid
            reason = None if reason is None else str(getattr(reason, "value", reason))[:SUMMARY_REASON_MAX]
            print(f"[C handoff] summary dt={elapsed:.1f}s results={self._sum_results}"
                  f" valid={self._sum_valid} invalid={self._sum_invalid} last_invalid={reason}"
                  f" frames={self._sum_frames} forwarded={self._sum_forwarded}"
                  f" last_msg_seq={self._sum_last_seq} candidates={self._sum_candidates}", flush=True)

        self._summary_started_at = now
        self._reset_summary()

    def _count_result(self, msg: Any) -> None:
        """요약용으로 RESULT 하나를 센다(유효·무효, 마지막 무효 사유, 후보 수, msg_seq)."""
        obs = msg.observation
        self._sum_results += 1
        self._sum_last_seq = msg.msg_seq
        self._sum_candidates = getattr(obs, "candidate_count", None)

        if getattr(obs, "valid", None):
            self._sum_valid += 1
        else:
            self._sum_invalid += 1
            self._sum_last_invalid = getattr(obs, "reason", None)

    def _log_control(self, msg: Any) -> None:
        kind = getattr(msg.msg_kind, "value", str(msg.msg_kind))
        common = (f"kind={kind} msg_seq={msg.msg_seq} run_id={msg.run_id} source_id={msg.source_id} "
                  f"core_generation={msg.core_generation}")
        if kind == "RESULT":
            # 기본은 장마다 찍지 않고 요약에만 센다(#660). frame_log면 예전 줄 그대로
            if not self.frame_log:
                self._count_result(msg)
                return

            obs = msg.observation
            print("[C handoff] " + common +
                  f" image_seq={msg.image_seq} capture_generation={msg.capture_generation}"
                  f" generation={msg.generation} job_seq={msg.job_seq}"
                  f" timestamp_ms={msg.timestamp_ms} timestamp_base={msg.timestamp_base}"
                  f" calibration_id={msg.calibration_id} valid={getattr(obs, 'valid', None)}"
                  f" reason={getattr(obs, 'reason', None)} observed_face={getattr(obs, 'observed_face', None)}"
                  f" candidate_count={getattr(obs, 'candidate_count', None)}"
                  f" selected_index={getattr(obs, 'selected_index', None)}"
                  f" method={getattr(obs, 'method', None)} class_name={getattr(obs, 'class_name', None)}"
                  f" confidence={getattr(obs, 'confidence', None)} process_ms={getattr(obs, 'process_ms', None)}"
                  f" display_only={msg.display_only} display=({self._display_summary(msg.display)})", flush=True)
        else:
            extras = {key: getattr(msg, key, None) for key in
                      ("detector_config_id", "method", "model_id", "status", "detail", "reason", "exit_code", "stop_reason", "applied")
                      if getattr(msg, key, None) is not None}
            if msg.event is not None:
                extras["event"] = repr(msg.event)
            print(f"[C handoff] {common} data={extras}", flush=True)

    def _consume(self) -> None:
        restarts = 0
        while not self._stop.is_set():
            try:
                self._consume_loop()
                self._maybe_print_summary(force=True)
                return
            except Exception as exc:
                reason = f"{type(exc).__name__}: {exc}"
                if self._stop.is_set():
                    return
                if restarts < CONSUMER_RESTART_LIMIT:
                    restarts += 1
                    print(f"[C handoff] consumer loop restarting attempt={restarts}/"
                          f"{CONSUMER_RESTART_LIMIT} reason={reason}", flush=True)
                    # Ensure the resumed loop drains anything published during the exception.
                    self.wakeup.set()
                    continue
                # Repeated failures fail-stop the producer; never leave A producing silently.
                print(f"[C handoff] consumer failed after restart: {reason}", flush=True)
                self._handoff.report_consumer_failure(reason)
                return

    def _consume_loop(self) -> None:
        while True:
            # Clear before draining so a producer notification during the drain is retained.
            self.wakeup.clear()
            while True:
                messages, controls_empty = self._handoff.take_control(64)
                for msg in messages:
                    self._log_control(msg)
                view, all_empty = self._handoff.take_view()
                if view is not None:
                    if self._handoff.is_current(view.msg_seq):
                        frame = view.frame.image
                        forwarded = self._forwarder.offer(view)

                        # 기본은 장마다 찍지 않고 요약에만 센다(#660). frame_log면 예전 줄 그대로
                        if self.frame_log:
                            print("[C handoff] FRAME"
                                  f" msg_seq={view.msg_seq} generation={view.generation} job_seq={view.job_seq}"
                                  f" shape={getattr(frame, 'shape', None)} dtype={getattr(frame, 'dtype', None)}"
                                  f" display=({self._display_summary(view.display)})"
                                  f" detect_forward_queued={forwarded}", flush=True)
                        else:
                            self._sum_frames += 1
                            self._sum_forwarded += int(bool(forwarded))
                            self._sum_last_seq = view.msg_seq
                    else:
                        print(f"[C handoff] FRAME_STALE msg_seq={view.msg_seq} dropped", flush=True)
                self._maybe_print_summary()

                if controls_empty and all_empty:
                    break
            if self._stop.is_set():
                break
            self.wakeup.wait(timeout=0.5)
