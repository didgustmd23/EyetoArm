"""#783: 송신기가 막은 추적 번호의 후보를 B에 넘기는 목록에서 미리 뺀다.

#782 재현(`_workspace/782_k/repro.py`)과 같은 모양: 맨 앞 볼트 67이 재시도 제한에 걸리면 B가 67만 계속 골라
뒤 볼트 70이 67이 집는 구간을 벗어날 때까지 기다렸다. 실제 B 단계(`BStage.process_frame`), 실제 A 송신기
(`LiveSortPartSender`), 실제 단계 L 거르기(`LiveObservationLink._without_blocked_tracks`)를 잇고 C만 가짜로 둔다.
"""
from __future__ import annotations

import dataclasses
import tempfile
import time
import unittest
from types import SimpleNamespace

from eyetoarm.transforms.b_stage import BStage
from eyetoarm.vision.live_observation_link import LiveObservationLink
from eyetoarm.vision.live_sort_part import LiveSortPartSender, RetryConfig
from eyetoarm.vision.tracked_observation import with_candidate_track
from test_b_process_frame import CAM, ROOT, bolt, envelope
from test_live_sort_part import FakeRuntime, cfg, records

SEC = 1_000_000_000
X_M = 0.55                                     # 볼트의 x(벨트 가로 위치)
RETRY = RetryConfig(max_failures_per_track=2, failed_point_block_s=10.0, failed_point_block_mm=15.0)   # 관리 시험 설정 값


def tracked(track_id, index, y_m):
    """추적 번호를 실은 볼트 후보(A 단계 L이 싣는 모양)."""
    return with_candidate_track(bolt(index, X_M, y_m), track_id, "confirmed")


def frame_envelope(t_s, cands):
    """t_s(SIM) 촬영 시각의 목록 봉투와 프레임. 사진·TF 시각을 함께 옮긴다."""
    env = envelope(cands)
    fo = env.observations
    stamp = int(t_s * SEC)

    fo = dataclasses.replace(fo, frame=dataclasses.replace(fo.frame, ros_stamp_ns=stamp),
                             capture=dataclasses.replace(fo.capture, stamp_ns=stamp),
                             tf=dataclasses.replace(fo.tf, stamp_ns=stamp))

    return dataclasses.replace(env, observations=fo), fo.frame


class FakeLink(SimpleNamespace):
    """`_without_blocked_tracks`가 쓰는 연결부 속성만 가진 대역(송신기·추적 계수)."""

    def __init__(self, sort_part):
        """송신기를 받고 추적 계수를 비운다."""
        super().__init__(sort_part=sort_part, counts={})

    def _count_tracking(self, key):
        """연결부 `_count_tracking`과 같은 계수."""
        self.counts[key] = self.counts.get(key, 0) + 1


def filtered(link, env, frame):
    """실제 단계 L 거르기를 봉투의 목록에 적용한다(연결부 `_build_list_envelope`의 추적 뒤 단계)."""
    obs = LiveObservationLink._without_blocked_tracks(link, frame, env.observations)

    return dataclasses.replace(env, observations=obs)


class Base(unittest.TestCase):
    """실제 B 단계와 실제 송신기(가짜 C)를 잇는다."""

    retry = RETRY

    def setUp(self):
        """B 단계·송신기·기록 폴더를 만든다."""
        self.stage = BStage.from_config(ROOT, CAM, lambda frame: None)
        self.rt = FakeRuntime()
        self.tmp = tempfile.TemporaryDirectory()
        self.sender = LiveSortPartSender("run-783", cfg(retry=self.retry), self.rt, self.tmp.name, tracking=True,
                                         release_target=self.stage)
        self.rt.set_event_sink(self.sender.on_client_event)
        self.sender.start()
        self.link = FakeLink(self.sender)
        self.seq = 0

    def tearDown(self):
        """송신기를 닫고 기록 폴더를 지운다."""
        self.sender.close(2.0)
        self.tmp.cleanup()

    def step(self, t_s, cands, *, status_of=None):
        """사진 한 장: 거르기 → B 선택 → 송신. 보냈으면 `status_of(번호)` 결과로 끝내고 B 기록을 푼다.

        반환은 (B가 고른 번호, 송신기 사건, B에 넘긴 후보 번호들)."""
        env, frame = frame_envelope(t_s, cands)
        env = filtered(self.link, env, frame)
        rec = self.stage.process_frame(env)
        chosen = next((o for o in self.stage.last_frame if o.goal is rec["goal"]), None)
        passed = [c.part_track_id for c in env.observations.candidates]

        if chosen is None:
            return None, None, passed

        self.seq += 1
        track = chosen.goal.get("part_track_id")
        event = self.sender.offer(chosen, frame, {"part_track_id": track}, self.seq)

        if event == "sent" and status_of is not None:
            status = status_of(track)
            self.rt.finish(chosen.goal["goal_id"], status, "ZONE_LOCK_NOT_GRANTED" if status == "FAILED" else "")
            self.stage.release(track)   # 실제로는 B 클라이언트가 결과를 받으면 푼다

        return track, event, passed

    def lines(self):
        """송신 기록을 디스크에 쓴 뒤 읽는다(기록 스레드가 비울 때까지 잠깐 기다림)."""
        deadline = time.monotonic() + 2.0

        while time.monotonic() < deadline:
            with self.sender._qcond:
                if not self.sender._queue:
                    break

            time.sleep(0.01)

        time.sleep(0.05)

        return records(f"{self.tmp.name}/sort_part.jsonl")


class BlockedTrackScenarioTest(Base):
    """#782 시나리오: 67이 두 번 실패한 뒤 같은 장면의 70이 곧바로 나간다."""

    def test_next_bolt_sent_after_retry_limit(self):
        """67이 재시도 제한에 걸리면 다음 사진에서 67은 목록에 없고 B가 70을 골라 보낸다(막힘 사건 없음)."""
        fail_67 = lambda track: "FAILED" if track == 67 else "SUCCEEDED"

        # 67(앞)을 두 번 보내 두 번 다 실패. 둘째 송신은 실패 위치 막힘(15 mm)을 벗어난 사진에서 나간다
        first = self.step(630.0, [tracked(67, 0, -0.13), tracked(70, 1, -0.25)], status_of=fail_67)
        self.assertEqual(first[:2], (67, "sent"))
        second = self.step(632.0, [tracked(67, 0, -0.106), tracked(70, 1, -0.226)], status_of=fail_67)
        self.assertEqual(second[:2], (67, "sent"))
        self.assertEqual(self.sender.blocked_tracks(), {67: "track_retry_limit"})

        # 다음 사진: 67은 목록에서 빠지고 B는 70을 고른다
        track, event, passed = self.step(633.0, [tracked(67, 0, -0.094), tracked(70, 1, -0.214)], status_of=fail_67)
        self.assertEqual(passed, [70])
        self.assertEqual((track, event), (70, "sent"))
        self.assertEqual(self.sender.retry_counts["track_limit"], 0)
        self.assertEqual(self.link.counts, {"list_candidates_excluded_blocked": 1})

        # 뺀 번호와 사유가 송신 기록에 남는다
        excluded = [r for r in self.lines() if r["event"] == "list_excluded"]
        self.assertEqual(len(excluded), 1)
        self.assertEqual(excluded[0]["excluded"], [{"instance_index": 0, "part_track_id": 67,
                                                    "reason": "track_retry_limit"}])
        self.assertEqual(excluded[0]["ros_stamp_ns"], 633 * SEC)

    def test_unknown_result_track_excluded(self):
        """결과 모름으로 끝난 번호도 다음 사진 목록에서 빠지고 70이 나간다."""
        track, event, _ = self.step(630.0, [tracked(67, 0, -0.13), tracked(70, 1, -0.25)],
                                    status_of=lambda t: "UNKNOWN")
        self.assertEqual((track, event), (67, "sent"))
        self.assertEqual(self.sender.blocked_tracks(), {67: "result_unknown_track"})

        track, event, passed = self.step(631.0, [tracked(67, 0, -0.118), tracked(70, 1, -0.238)])
        self.assertEqual(passed, [70])
        self.assertEqual((track, event), (70, "sent"))
        self.assertEqual(self.sender.unknown_counts["blocked"], 0)

    def test_nothing_blocked_list_unchanged(self):
        """막힌 번호가 없으면 목록은 그대로(같은 객체)이고 기록 줄도 없다."""
        env, frame = frame_envelope(630.0, [tracked(67, 0, -0.13), tracked(70, 1, -0.25)])

        # 한 번 실패는 제한(2회) 아래라 막지 않는다
        self.sender._track_failures[67] = 1
        self.assertEqual(self.sender.blocked_tracks(), {})
        self.assertIs(filtered(self.link, env, frame).observations, env.observations)
        self.assertEqual(self.link.counts, {})
        self.assertFalse([r for r in self.lines() if r["event"].startswith("list_")])

    def test_all_blocked_keeps_list(self):
        """후보가 모두 막혔으면 목록을 비울 수 없으므로 그대로 두고 송신기가 지금처럼 막는다."""
        self.sender._track_failures.update({67: 2, 70: 2})
        env, frame = frame_envelope(630.0, [tracked(67, 0, -0.13), tracked(70, 1, -0.25)])

        self.assertIs(filtered(self.link, env, frame).observations, env.observations)
        self.assertEqual(self.link.counts, {"list_blocked_kept": 1})

        track, event, _ = self.step(630.0, [tracked(67, 0, -0.13), tracked(70, 1, -0.25)])
        self.assertEqual((track, event), (67, "skip:track_retry_limit"))
        self.assertEqual([r["event"] for r in self.lines() if r["event"].startswith("list_")],
                         ["list_blocked_kept", "list_blocked_kept"])

    def test_untracked_candidate_never_excluded(self):
        """번호 없는 후보(추적 미확정)는 막힌 번호가 있어도 빼지 않는다."""
        self.sender._track_failures[67] = 2
        env, frame = frame_envelope(630.0, [tracked(67, 0, -0.13), with_candidate_track(bolt(1, X_M, -0.25), None,
                                                                                         "track_pending")])

        out = filtered(self.link, env, frame).observations
        self.assertEqual([(c.instance_index, c.part_track_id) for c in out.candidates], [(1, None)])

    def test_success_clears_block(self):
        """성공하면 그 번호의 실패 수가 지워져 다시 목록에 들어간다."""
        self.sender._track_failures[67] = 2
        self.sender._goal_meta["g-67"] = (67, None, None, None)
        self.sender.on_client_event("result:SUCCEEDED", "g-67", {"reason": "", "arrived_stamp_ns": None})

        self.assertEqual(self.sender.blocked_tracks(), {})


class NoRetryConfigTest(Base):
    """`retry` 설정이 없으면 목록을 거르지 않는다(지금 동작 그대로)."""

    retry = None

    def test_no_retry_config_list_unchanged(self):
        """retry 블록이 없으면 실패·결과 모름이 있어도 막힌 번호는 비어 있고 목록은 같은 객체로 남는다."""
        self.sender._track_failures[67] = 5
        self.sender._unknown_tracks[67] = "SERVER_LOST"
        env, frame = frame_envelope(630.0, [tracked(67, 0, -0.13), tracked(70, 1, -0.25)])

        self.assertEqual(self.sender.blocked_tracks(), {})
        self.assertIs(filtered(self.link, env, frame).observations, env.observations)
        self.assertEqual(self.link.counts, {})


if __name__ == "__main__":
    unittest.main()
