"""C 연결부 소비자(`HandoffProbe`) 출력 시험(#660) — 기본은 약 1초 요약 한 줄, 인자를 켜면 장마다 RESULT·FRAME 줄.

넘기는 자료·순서는 바꾸지 않고 출력만 바뀌는지, 이상 줄(FRAME_STALE·그 밖의 종류·소비 루프 재시작·실패)은
두 경우 모두 그대로 나오는지 본다. 요약 주기는 가짜 시계로 시험한다.
"""
from __future__ import annotations

import contextlib
import io
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent))

from eyetoarm.vision import c_handoff_probe  # noqa: E402
from handoff_isolation import IsolatedHandoffProbe  # noqa: E402


class _Clock:
    """손으로 움직이는 단조 시계."""

    def __init__(self) -> None:
        """0초에서 시작한다."""
        self.now = 0.0

    def __call__(self) -> float:
        """지금 값."""
        return self.now


def _kind(value: str) -> SimpleNamespace:
    """`msg_kind.value`를 가진 종류 대역."""
    return SimpleNamespace(value=value)


def _result(seq: int, *, valid: bool, reason: str | None = None, candidates: int = 2) -> SimpleNamespace:
    """RESULT 제어 메시지 대역(장마다 줄이 읽는 필드를 모두 가짐)."""
    obs = SimpleNamespace(valid=valid, reason=reason, observed_face=None, candidate_count=candidates,
                          selected_index=0, method="ai", class_name="bolt", confidence=0.9, process_ms=10.0)

    return SimpleNamespace(msg_kind=_kind("RESULT"), msg_seq=seq, run_id="r1", source_id="cam",
                           core_generation=1, observation=obs, image_seq=seq, capture_generation=1,
                           generation=1, job_seq=seq, timestamp_ms=seq, timestamp_base="SIM_TIME",
                           calibration_id="cal", display_only=False, display=None)


def _control(kind: str, seq: int) -> SimpleNamespace:
    """RESULT가 아닌 제어 메시지 대역(RUN_START 등)."""
    return SimpleNamespace(msg_kind=_kind(kind), msg_seq=seq, run_id="r1", source_id="cam", core_generation=1,
                           event=None, status="OK", detail=None)


def _view(seq: int) -> SimpleNamespace:
    """영상 묶음 대역."""
    frame = SimpleNamespace(image=SimpleNamespace(shape=(4, 4, 3), dtype="uint8"))

    return SimpleNamespace(msg_seq=seq, generation=1, job_seq=seq, frame=frame, display=None)


class _FakeHandoff:
    """정해 둔 차례대로 제어 메시지·영상을 내주는 연결부 대역. 한 차례마다 시계를 움직인다."""

    def __init__(self, steps, clock: _Clock, *, stale=(), step_s: float = 0.0) -> None:
        """`steps`는 (제어 메시지 목록, 영상 | None) 차례 목록."""
        self.steps = list(steps)
        self.clock = clock
        self.stale = set(stale)
        self.step_s = step_s
        self._view = None
        self.failure = None

    def take_control(self, limit):
        """다음 차례의 제어 메시지를 내주고, 그 차례의 영상을 take_view용으로 잡아 둔다."""
        if not self.steps:
            self._view = None
            return [], True

        messages, self._view = self.steps.pop(0)
        self.clock.now += self.step_s

        return messages, False

    def take_view(self):
        """잡아 둔 영상(없으면 None)과 모두 비었는지."""
        view, self._view = self._view, None

        return view, not self.steps

    def is_current(self, msg_seq) -> bool:
        """`stale`에 없는 번호만 최신."""
        return msg_seq not in self.stale

    def report_consumer_failure(self, reason) -> None:
        """실패 보고 기록."""
        self.failure = reason


def _drain(probe, handoff) -> str:
    """소비 루프를 한 번 비우고(정지 표시를 미리 세움) 끝날 때의 요약까지 찍은 표준 출력."""
    probe._handoff = handoff
    probe._stop.set()
    out = io.StringIO()

    with contextlib.redirect_stdout(out):
        probe._consume_loop()
        probe._maybe_print_summary(force=True)

    return out.getvalue()


def _steps():
    """RESULT 유효·무효, 영상, 오래된 영상, RUN_START가 섞인 차례."""
    return [
        ([_control("RUN_START", 1)], None),
        ([_result(2, valid=True)], _view(2)),
        ([_result(3, valid=False, reason="NO_CANDIDATE", candidates=0)], _view(3)),
        ([], _view(4)),
    ]


class HandoffProbeLogTest(unittest.TestCase):
    """장마다 줄 끄기·요약·이상 줄 유지."""

    def _probe(self, *, frame_log: bool, clock=None):
        """송신 없는 소비자. 시험 끝에 forwarder 대역을 닫는다."""
        probe = IsolatedHandoffProbe(frame_log=frame_log, clock=clock or _Clock())
        self.addCleanup(probe._forwarder.close)

        return probe

    def test_default_prints_summary_not_per_frame_lines(self):
        """기본이면 RESULT·FRAME 장마다 줄이 없고, 이상 줄(RUN_START·FRAME_STALE)과 요약 한 줄만 나온다."""
        clock = _Clock()
        probe = self._probe(frame_log=False, clock=clock)

        out = _drain(probe, _FakeHandoff(_steps(), clock, stale={4}, step_s=0.1))

        self.assertNotIn("kind=RESULT", out)
        self.assertNotIn("[C handoff] FRAME msg_seq", out)
        self.assertNotIn("detect_forward_queued", out)
        self.assertIn("kind=RUN_START", out)
        self.assertIn("[C handoff] FRAME_STALE msg_seq=4 dropped", out)

        summaries = [line for line in out.splitlines() if line.startswith("[C handoff] summary")]
        self.assertEqual(len(summaries), 1, out)
        self.assertIn("results=2 valid=1 invalid=1 last_invalid=NO_CANDIDATE", summaries[0])
        self.assertIn("frames=2 forwarded=2 last_msg_seq=3 candidates=0", summaries[0])

    def test_frame_log_prints_old_lines(self):
        """인자를 켜면 예전 RESULT·FRAME 줄이 그대로 나오고 요약은 없으며, 이상 줄도 그대로 나온다."""
        clock = _Clock()
        probe = self._probe(frame_log=True, clock=clock)

        out = _drain(probe, _FakeHandoff(_steps(), clock, stale={4}, step_s=0.1))

        self.assertEqual(out.count("[C handoff] kind=RESULT msg_seq="), 2, out)
        self.assertIn("valid=False reason=NO_CANDIDATE", out)
        self.assertEqual(out.count("[C handoff] FRAME msg_seq="), 2, out)
        self.assertIn("detect_forward_queued=True", out)
        self.assertIn("kind=RUN_START", out)
        self.assertIn("[C handoff] FRAME_STALE msg_seq=4 dropped", out)
        self.assertNotIn("summary", out)

    def test_summary_period_follows_clock(self):
        """요약은 구간이 1초 이상 지났을 때만 찍히고, 그 사이 결과가 없으면 찍히지 않는다."""
        clock = _Clock()
        probe = self._probe(frame_log=False, clock=clock)
        out = io.StringIO()

        with contextlib.redirect_stdout(out):
            probe._maybe_print_summary()              # 0.0초: 구간 시작
            probe._log_control(_result(1, valid=True))
            clock.now = 0.9
            probe._maybe_print_summary()              # 1초 전: 찍지 않음
            first = out.getvalue()
            clock.now = 1.0
            probe._maybe_print_summary()              # 1초: 찍음
            second = out.getvalue()
            clock.now = 2.5
            probe._maybe_print_summary()              # 결과 없는 구간: 찍지 않음
            third = out.getvalue()

        self.assertEqual(first, "")
        self.assertEqual(second.count("[C handoff] summary dt=1.0s results=1 valid=1 invalid=0"), 1, second)
        self.assertEqual(third, second)

    def test_summary_line_is_short(self):
        """마지막 무효 사유가 길어도 요약 한 줄은 200자 안쪽이다."""
        clock = _Clock()
        probe = self._probe(frame_log=False, clock=clock)
        out = io.StringIO()

        with contextlib.redirect_stdout(out):
            probe._maybe_print_summary()
            probe._log_control(_result(123456789, valid=False, reason="X" * 500, candidates=12345))
            probe._sum_frames, probe._sum_forwarded = 99999, 99999
            clock.now = 1.0
            probe._maybe_print_summary()

        line = out.getvalue().strip()
        self.assertTrue(line.startswith("[C handoff] summary"), line)
        self.assertLessEqual(len(line), 200, line)

    def test_consumer_failure_lines_kept_in_both_modes(self):
        """소비 루프 재시작·실패 줄은 장마다 줄을 끄든 켜든 그대로 나온다."""
        for frame_log in (False, True):
            with self.subTest(frame_log=frame_log):
                probe = self._probe(frame_log=frame_log)
                handoff = SimpleNamespace(failure=None)

                def boom(limit):
                    """늘 실패하는 take_control."""
                    raise RuntimeError("boom")

                handoff.take_control = boom
                handoff.report_consumer_failure = lambda reason, h=handoff: setattr(h, "failure", reason)
                probe._handoff = handoff
                out = io.StringIO()

                with contextlib.redirect_stdout(out):
                    probe._consume()

                self.assertIn("[C handoff] consumer loop restarting attempt=1/", out.getvalue())
                self.assertIn("[C handoff] consumer failed after restart: RuntimeError: boom", out.getvalue())
                self.assertEqual(handoff.failure, "RuntimeError: boom")

    def test_default_is_off(self):
        """인자를 주지 않으면 장마다 줄은 꺼져 있고, 요약 주기는 1초다."""
        probe = self._probe(frame_log=False)
        default = c_handoff_probe.HandoffProbe.__init__.__kwdefaults__

        self.assertFalse(default["frame_log"])
        self.assertFalse(probe.frame_log)
        self.assertEqual(c_handoff_probe.SUMMARY_INTERVAL_S, 1.0)


class RunPipelineArgumentTest(unittest.TestCase):
    """run_pipeline의 `--log-handoff-frames` 인자."""

    def test_flag_default_off_and_parses(self):
        """인자는 기본 꺼짐이고, 주면 켜진다."""
        from test_handoff_isolation import load_cli

        parser = load_cli().build_parser()
        base = ["--images", "a.png", "--log", "out.jsonl"]

        self.assertFalse(parser.parse_args(base).log_handoff_frames)
        self.assertTrue(parser.parse_args(base + ["--log-handoff-frames"]).log_handoff_frames)


if __name__ == "__main__":
    unittest.main()
