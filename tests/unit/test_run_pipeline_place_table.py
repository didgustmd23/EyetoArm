"""실시간 A→B→C에 D 놓는 자리 공급자를 붙이는 `--place-table` 시험(#608, B DB-11·A DA-22).

실제 ROS·`eyetoarm_interfaces` 없이 가짜 송신 런타임(`FakeRuntime`)과 가짜 놓는 자리 입력을 쓴다.
D 공급자(`make_provider`)는 가짜 결정을 내도록 바꿔 끼워, A가 붙이는 자리·켜고 끄기·실패 처리·요약만 본다.
"""
from __future__ import annotations

import io
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from eyetoarm.logistics import place_target_ros as ptr
from test_live_sort_part import SORT_CONFIG, CliBase, FakeRuntime
from test_run_pipeline_live_observation import Scenario

GEN = 5
TARGET = SimpleNamespace(center_xy_m=(0.235, -0.35), top_z_m=0.18, yaw_rad=0.0, generation=GEN)


class FakePlaceInput:
    """`PlaceTargetRosInput` 대역: 실제 상태 객체 + 닫기 계수."""

    def __init__(self) -> None:
        self.state = ptr.PlaceTargetState()
        self.closed = 0

    def close(self, timeout_s: float = 1.0) -> None:
        """닫기 횟수를 세고 D처럼 상태를 비운다."""
        self.closed += 1
        self.state.invalidate("closed")


def provider_of(decide):
    """`make_provider` 대역 공장: 부를 때마다 `decide(part_class)` 결과를 낸다."""
    calls = []

    def make(state, layout, resolve=None):
        calls.append(layout)
        return decide

    return make, calls


def ok(part_class):
    """결정 있음(세대 5)."""
    return SimpleNamespace(target=TARGET, reason="PLACE_OK")


def missing(part_class):
    """결정 없음: 관측 없음."""
    return SimpleNamespace(target=None, reason="PLACE_OBS_MISSING")


class PlaceTableBase(CliBase):
    """CLI 실행에 놓는 자리 입력 주입을 더한다."""

    def setUp(self):
        """입력 기록."""
        super().setUp()
        self.inputs = []
        self.stages = []

    def place_factory(self, make_input=None):
        """`place_input_factory()` 대역."""
        def make():
            inp = (make_input or FakePlaceInput)()
            self.inputs.append(inp)
            return inp

        return make

    def run_place(self, scenario, *, decide=ok, extra=("--live-sort-part", "--place-table"), rt=None,
                  place_factory=None, max_frames=None, tf_factory=None):
        """main 실행 → (종료 코드, stderr, 출력 폴더, 런타임, make_provider 호출)."""
        rt = rt or FakeRuntime()
        make, calls = provider_of(decide)
        orig_main = self.mod.main

        def main(argv, **kw):
            """주입 인자에 놓는 자리 입력 공장을 더한다(필요하면 TF 공장도 바꿈)."""
            if tf_factory is not None:
                kw["live_tf_factory"] = tf_factory

            return orig_main(argv, place_input_factory=place_factory or self.place_factory(), **kw)

        # CliBase.run_sort가 self.mod.main을 부르므로 바꿔 끼운 main이 쓰인다
        with mock.patch.object(ptr, "make_provider", make), mock.patch.object(self.mod, "main", main):
            code, err, out = self.run_sort(scenario, extra=extra, factory=self.factory(rt), hook=self.stages.append,
                                           max_frames=max_frames)

        return code, err, out, rt, calls

    def bolt_goals(self, rt):
        """보낸 볼트 PICK_PLACE 목표."""
        return [g for g in rt.sent if g.get("kind") == "PICK_PLACE"]


class PlaceTableOnTest(PlaceTableBase):
    """켬: 공급자를 붙이고 결정을 목표에 싣는다."""

    def test_on_attaches_same_provider_and_fills_goal(self):
        """입력 1개·공급자 1개를 모든 B 단계에 붙이고, 보낸 볼트 목표 = D 결정 위치·세대·TABLE."""
        code, err, out, rt, calls = self.run_place(Scenario(4))
        self.assertEqual(code, 0, err)
        self.assertEqual((len(self.inputs), len(calls)), (1, 1))
        self.assertTrue(self.stages)
        providers = {id(st.place_provider) for st in self.stages}
        self.assertEqual(len(providers), 1)
        self.assertIsNotNone(self.stages[0].place_provider)
        bolts = self.bolt_goals(rt)
        self.assertTrue(bolts, "시나리오가 볼트 PICK_PLACE를 내야 한다")

        for g in bolts:
            self.assertEqual(g["place"]["source"], "TABLE")
            self.assertEqual(g["place"]["position_mm"], [235.0, -350.0, 280.0])
            self.assertEqual(g["place_table_generation"], GEN)

        self.assertIn("PLACE TABLE ON layout=config/logistics/layout.yaml", err)
        self.assertNotIn("first bolt SKIP", err)
        block = self.summary(out)["place_table"]
        self.assertEqual(block["decisions"], {"TABLE": block["provider_calls"]})
        self.assertEqual((block["provider_errors"], block["input_stopped"], block["c_place_table_stale_results"]),
                         (0, None, 0))
        self.assertEqual(self.inputs[0].closed, 1)

    def test_no_decision_skips_bolt_and_notes_once(self):
        """결정 없음 → 볼트 PICK_PLACE 송신 0, 사유별 첫 SKIP 한 줄, 요약 사유 수, 종료 0."""
        code, err, out, rt, _ = self.run_place(Scenario(4), decide=missing)
        self.assertEqual(code, 0, err)
        self.assertEqual(self.bolt_goals(rt), [])
        self.assertEqual(err.count("first bolt SKIP reason=PLACE_OBS_MISSING"), 1)
        block = self.summary(out)["place_table"]
        self.assertGreater(block["decisions"].get("PLACE_OBS_MISSING", 0), 0)
        self.assertNotIn("TABLE", block["decisions"])
        accepted = [r["goal"] for r in self.accepts(out) if r["goal"].get("spec", "").startswith("BOLT")]
        self.assertTrue(accepted, "시나리오가 볼트 수락을 내야 한다")

        for g in accepted:
            self.assertEqual((g["kind"], g["reason"]), ("SKIP", "PLACE_OBS_MISSING"))

    def test_provider_error_counted_and_reraised(self):
        """공급자 예외 → B가 PLACE_PROVIDER_ERROR로 SKIP, 요약 오류 수·첫 오류, 한 줄 알림."""
        def boom(part_class):
            raise RuntimeError("bad layout row")

        code, err, out, rt, _ = self.run_place(Scenario(3), decide=boom)
        self.assertEqual(code, 0, err)
        self.assertEqual(self.bolt_goals(rt), [])
        self.assertEqual(err.count("place table provider error"), 1)
        block = self.summary(out)["place_table"]
        self.assertGreater(block["provider_errors"], 0)
        self.assertEqual(block["first_provider_error"], "RuntimeError: bad layout row")

    def test_input_stopped_during_run_is_problem(self):
        """실행 중 D 수신이 멈춤(dead) → 한 번 알림, 요약 input_stopped, 문제로 종료 1."""
        holder = {}

        def decide(part_class):
            """첫 호출 때 수신을 죽인다(spin 실패 흉내)."""
            holder["inp"].state.invalidate("spin failed: RuntimeError: x")
            return missing(part_class)

        def make_input():
            inp = FakePlaceInput()
            holder["inp"] = inp
            return inp

        code, err, out, rt, _ = self.run_place(Scenario(3), decide=decide, place_factory=self.place_factory(make_input))
        self.assertEqual(code, 1, err)
        self.assertEqual(err.count("place table input stopped (spin failed: RuntimeError: x)"), 1)
        self.assertIn("place table input stopped during run: spin failed: RuntimeError: x", err)
        self.assertEqual(self.summary(out)["place_table"]["input_stopped"], "spin failed: RuntimeError: x")

    def test_old_interface_refuses_start(self):
        """C 인터페이스에 세대 필드가 없으면(B has_table_generation 거짓) 시작 거절: 1, 출력 폴더 없음,
        입력·C 송신 런타임을 한 번씩 닫음(A 결정 2026-12-08). 필드가 있으면 그대로 실행."""
        rt = FakeRuntime()
        rt.client = SimpleNamespace(has_table_generation=False)
        code, err, out, _, _ = self.run_place(Scenario(2), rt=rt)
        self.assertEqual(code, 1, err)
        self.assertIn("--place-table: SortPart.Goal has no place_table_generation (old interface)", err)
        self.assertFalse(Path(out).exists())
        self.assertEqual((len(self.inputs), self.inputs[0].closed, rt.closed, rt.sent), (1, 1, 1, []))

        rt = FakeRuntime()
        rt.client = SimpleNamespace(has_table_generation=True)
        code, err, out, _, _ = self.run_place(Scenario(2), rt=rt)
        self.assertEqual(code, 0, err)
        self.assertNotIn("old interface", err)

    def test_c_stale_results_counted_and_forwarded(self):
        """C 결과 FAILED PLACE_TABLE_STALE 수를 요약에 남기고, 연결부 기록에도 그대로 간다."""
        class StaleRuntime(FakeRuntime):
            """보낸 목표마다 C가 STALE로 실패를 돌려준다(다른 스레드)."""

            def send(self, out):
                sent = super().send(out)

                if sent:
                    gid = out.goal["goal_id"]
                    threading.Timer(0.0, self.finish, (gid, "FAILED", "PLACE_TABLE_STALE")).start()

                return sent

        rt = StaleRuntime()
        code, err, out, _, _ = self.run_place(Scenario(4), rt=rt)
        self.assertEqual(code, 0, err)
        stale = [r for r in self.sort_records(out) if r["event"] == "result:FAILED" and r.get("reason") == "PLACE_TABLE_STALE"]
        self.assertTrue(stale)
        self.assertEqual(self.summary(out)["place_table"]["c_place_table_stale_results"], len(stale))


class PlaceTableOffAndErrorsTest(PlaceTableBase):
    """끔·인자 오류·입력 생성 실패."""

    def test_off_keeps_fixed_bin(self):
        """옵션 없음 → 입력 0, 단계 공급자 없음, 볼트 목표 FIXED·세대 0, 요약 블록 없음."""
        code, err, out, rt, calls = self.run_place(Scenario(3), extra=("--live-sort-part",))
        self.assertEqual(code, 0, err)
        self.assertEqual((self.inputs, calls), ([], []))
        self.assertTrue(self.stages and all(st.place_provider is None for st in self.stages))
        self.assertTrue(self.bolt_goals(rt), "시나리오가 볼트 PICK_PLACE를 내야 한다")

        for g in self.bolt_goals(rt):
            self.assertEqual((g["place"]["source"], g["place_table_generation"]), ("FIXED", 0))

        self.assertNotIn("place_table", self.summary(out))
        self.assertNotIn("PLACE TABLE", err)

    def test_argument_errors(self):
        """--live-sort-part 없는 --place-table, --place-table 없는 --place-layout, 저장 입력 경로는 2, 입력·TF 0."""
        base = ["--ros-link", "--detector", "ai", "--ai-config", self.case.ai, "--log", str(Path(self.tmp.name) / "x.jsonl"),
                "--live-observation-out", self.out(), "--live-observation-config", str(SORT_CONFIG)]
        stored = ["--images", str(Path(self.tmp.name) / "a.png"), "--detector", "ai", "--ai-config", self.case.ai,
                  "--log", str(Path(self.tmp.name) / "y.jsonl")]
        # 저장 입력(--images·--capture-meta 등)은 --live-sort-part를 받지 않으므로 --place-table도 거부된다
        cases = [[*base, "--place-table"], [*base, "--live-sort-part", "--place-layout", "x.yaml"],
                 [*stored, "--place-table"], [*stored, "--live-sort-part", "--place-table"]]

        for argv in cases:
            with self.subTest(argv=argv):
                err = io.StringIO()

                try:
                    code = self.mod.main(argv, stderr=err, ros_available=lambda: True,
                                         live_tf_factory=lambda c: self.fail("tf must not start"),
                                         live_run_controller=self.controller,
                                         live_sort_part_factory=lambda c: self.fail("runtime must not start"),
                                         place_input_factory=lambda: self.fail("place input must not start"))
                except SystemExit as exc:
                    code = exc.code

                self.assertEqual(code, 2, err.getvalue())

        self.assertIsNone(self.controller.current)

    def test_missing_interfaces_refuse_run(self):
        """입력 생성 ImportError → 1, 출력 폴더 없음, C 송신 런타임 닫힘(고정 상자로 계속하지 않음)."""
        def missing_input():
            raise ImportError("No module named 'eyetoarm_interfaces'")

        rt = FakeRuntime()
        code, err, out, _, _ = self.run_place(Scenario(2), rt=rt, place_factory=missing_input)
        self.assertEqual(code, 1, err)
        self.assertIn("--place-table: eyetoarm_interfaces PlaceTable/rclpy not found", err)
        self.assertFalse(Path(out).exists())
        self.assertEqual(rt.closed, 1)

    def test_session_start_failure_closes_input_once(self):
        """입력을 만든 뒤 TF 시작이 실패하면 1, 입력·C 송신 런타임을 한 번씩 닫는다."""
        def tf_boom(c):
            raise RuntimeError("tf down")

        rt = FakeRuntime()
        code, err, out, _, _ = self.run_place(Scenario(2), rt=rt, tf_factory=tf_boom)
        self.assertEqual(code, 1, err)
        self.assertIn("live TF start failed", err)
        self.assertEqual((len(self.inputs), self.inputs[0].closed, rt.closed), (1, 1, 1))

    def test_layout_error_refuses_before_input(self):
        """자리 표를 못 읽으면 1, 입력을 만들지 않음, C 송신 런타임 닫힘."""
        rt = FakeRuntime()
        bad = str(Path(self.tmp.name) / "no_such_layout.yaml")
        code, err, out, _, _ = self.run_place(Scenario(2), rt=rt,
                                              extra=("--live-sort-part", "--place-table", "--place-layout", bad))
        self.assertEqual(code, 1, err)
        self.assertIn("--place-table: layout error", err)
        self.assertEqual(self.inputs, [])
        self.assertEqual(rt.closed, 1)
        self.assertFalse(Path(out).exists())


class FakeClock:
    """손으로 움직이는 경과 시계(초)."""

    def __init__(self) -> None:
        self.t = 100.0

    def __call__(self) -> float:
        """지금 시각."""
        return self.t


class PlaceSkipRepeatTest(unittest.TestCase):
    """BA-19: SKIP이 이어지면 종류마다 간격에 한 줄, TABLE이면 풀림 한 줄(결정 값은 그대로)."""

    REPEAT = 30.0
    P = "run_pipeline: place table: "

    def setUp(self):
        """공급자 감싸개를 가짜 시계·가짜 결정 순서로 만든다."""
        import importlib.util

        spec = importlib.util.spec_from_file_location("run_pipeline_place_skip_under_test",
                                                      Path(__file__).resolve().parents[2] / "scripts" / "run_pipeline.py")
        self.mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.mod)

        self.clock = FakeClock()
        self.err = io.StringIO()
        self.next = missing
        self.wrap = self.mod._PlaceTableProvider(lambda pc: self.next(pc), SimpleNamespace(dead=None), self.err,
                                                 repeat_s=self.REPEAT, clock=self.clock)

    def call(self, decide, at=None, part="BOLT_A"):
        """시각을 `at`으로 옮기고 종류 `part`로 한 번 부른 결정을 돌려준다."""
        if at is not None:
            self.clock.t = at

        self.next = decide
        return self.wrap(part)

    def lines(self):
        """지금까지 적힌 줄."""
        return self.err.getvalue().splitlines()

    def test_default_interval_constant(self):
        """기본 간격은 모듈 상수 30 s, 시계 기본은 time.monotonic."""
        self.assertEqual(self.mod.PLACE_SKIP_REPEAT_S, 30.0)
        wrap = self.mod._PlaceTableProvider(missing, SimpleNamespace(dead=None), io.StringIO())
        self.assertEqual(wrap._repeat_s, 30.0)
        self.assertIs(wrap._clock, self.mod.time.monotonic)

    def test_first_then_repeat_then_release_then_again(self):
        """처음 한 줄 → 간격마다 한 줄(시간·건수) → TABLE 풀림 한 줄 → 다시 SKIP이면 시작 한 줄."""
        self.call(missing, at=100.0)
        self.assertEqual(self.lines(), [self.P + "first bolt SKIP reason=PLACE_OBS_MISSING (no fixed-bin fallback)"])

        for t in (110.0, 120.0, 129.9):   # 간격 안: 더 안 적음
            self.call(missing, at=t)

        self.assertEqual(len(self.lines()), 1)

        self.call(missing, at=130.0)   # 5번째, 시작부터 30 s
        self.assertEqual(self.lines()[-1], self.P + "class=BOLT_A bolt SKIP continuing for 30.0 s: "
                                                    "5 bolts SKIP (PLACE_OBS_MISSING=5), 0 TABLE")

        self.call(missing, at=150.0)
        self.assertEqual(len(self.lines()), 2)   # 마지막 줄(130)에서 30 s 안

        self.call(missing, at=160.0)
        self.assertEqual(self.lines()[-1], self.P + "class=BOLT_A bolt SKIP continuing for 60.0 s: "
                                                    "7 bolts SKIP (PLACE_OBS_MISSING=7), 0 TABLE")

        self.call(ok, at=190.0)
        self.assertEqual(self.lines()[-1], self.P + "class=BOLT_A target decided again after SKIP for 60.0 s: "
                                                    "7 bolts SKIP (PLACE_OBS_MISSING=7), 1 TABLE")

        self.call(ok, at=400.0)   # TABLE이 이어지면 더 안 적음
        self.assertEqual(len(self.lines()), 4)

        self.call(missing, at=410.0)
        self.assertEqual(self.lines()[-1], self.P + "class=BOLT_A bolt SKIP again reason=PLACE_OBS_MISSING "
                                                    "(no fixed-bin fallback)")

        self.call(missing, at=439.0)
        self.assertEqual(len(self.lines()), 5)   # 새로 센 간격 안

        self.call(missing, at=440.0)
        self.assertEqual(self.lines()[-1], self.P + "class=BOLT_A bolt SKIP continuing for 30.0 s: "
                                                    "3 bolts SKIP (PLACE_OBS_MISSING=3), 0 TABLE")
        self.assertEqual(sum("first bolt SKIP" in ln for ln in self.lines()), 1)   # 첫 줄은 사유마다 한 번 그대로

    def test_release_waits_for_interval_and_counts_tables(self):
        """간격 안에 온 TABLE은 세기만 하고, 간격이 지난 뒤 처음 온 TABLE에서 풀림 줄."""
        self.call(missing, at=100.0)
        self.call(missing, at=105.0)

        for t in (110.0, 120.0):
            self.call(ok, at=t)

        self.assertEqual(len(self.lines()), 1)

        self.call(ok, at=130.0)
        self.assertEqual(self.lines()[-1], self.P + "class=BOLT_A target decided again after SKIP for 5.0 s: "
                                                    "2 bolts SKIP (PLACE_OBS_MISSING=2), 3 TABLE")

    def test_classes_alternating_bounded(self):
        """r1 결함 1: BOLT_A TABLE·BOLT_B PLACE_CLASS_HOLD 번갈아 20번(2 s 간격, 40 s) → B 첫 줄·이어짐 한 줄뿐."""
        def hold(part_class):
            """결정 없음: 종류 보류."""
            return SimpleNamespace(target=None, reason="PLACE_CLASS_HOLD")

        for i in range(20):
            self.call(ok if i % 2 == 0 else hold, at=100.0 + 2 * (i + 1), part="BOLT_A" if i % 2 == 0 else "BOLT_B")

        self.assertEqual(self.lines(), [self.P + "first bolt SKIP reason=PLACE_CLASS_HOLD (no fixed-bin fallback)",
                                        self.P + "class=BOLT_B bolt SKIP continuing for 32.0 s: "
                                                 "9 bolts SKIP (PLACE_CLASS_HOLD=9), 0 TABLE"])

        for i in range(20, 100):   # 같은 번갈음이 160 s 더(전체 200 s) 이어짐
            self.call(ok if i % 2 == 0 else hold, at=100.0 + 2 * (i + 1), part="BOLT_A" if i % 2 == 0 else "BOLT_B")

        self.assertLessEqual(len(self.lines()), 1 + 200 // 30)
        self.assertTrue(all("BOLT_A" not in ln for ln in self.lines()))
        self.assertIn("class=BOLT_B bolt SKIP continuing", self.lines()[-1])

    def test_same_class_flapping_bounded(self):
        """한 종류 안에서 TABLE·SKIP이 번갈아 와도 줄은 간격마다 하나를 넘지 않음."""
        for i in range(100):   # 1 s마다, 100 s
            self.call(ok if i % 2 else missing, at=100.0 + i)

        self.assertLessEqual(len(self.lines()), 1 + 100 // 30)

    def test_reason_change_counted_in_same_streak(self):
        """같은 종류에서 사유가 바뀌면 새 사유 첫 줄을 적고, 이어짐 줄에 사유별 수를 함께 적는다."""
        def stale(part_class):
            """결정 없음: 관측 오래됨."""
            return SimpleNamespace(target=None, reason="PLACE_OBS_STALE")

        self.call(missing, at=100.0)
        self.call(missing, at=104.0)
        self.call(stale, at=110.0)
        self.assertEqual(self.lines()[-1], self.P + "first bolt SKIP reason=PLACE_OBS_STALE (no fixed-bin fallback)")

        self.call(stale, at=130.0)
        self.assertEqual(self.lines()[-1], self.P + "class=BOLT_A bolt SKIP continuing for 30.0 s: "
                                                    "4 bolts SKIP (PLACE_OBS_MISSING=2, PLACE_OBS_STALE=2), 0 TABLE")

    def test_table_without_skip_writes_nothing(self):
        """처음부터 TABLE이면 줄 없음."""
        self.call(ok, at=100.0)
        self.call(ok, at=500.0)
        self.assertEqual(self.lines(), [])

    def test_decisions_returned_unchanged_and_counted(self):
        """감싸개는 D 결정 객체를 그대로 돌려주고 사유 수는 예전처럼 센다."""
        same_missing = SimpleNamespace(target=None, reason="PLACE_OBS_MISSING")
        same_ok = SimpleNamespace(target=TARGET, reason="PLACE_OK")
        got = [self.call(lambda pc: same_missing, at=100.0 + 20 * i) for i in range(4)]
        got.append(self.call(lambda pc: same_ok, at=200.0))
        self.assertTrue(all(g is same_missing for g in got[:4]))
        self.assertIs(got[4], same_ok)
        self.assertEqual(self.wrap.summary()["decisions"], {"PLACE_OBS_MISSING": 4, "TABLE": 1})

    def test_provider_error_does_not_break_streak(self):
        """공급자 예외는 이어지는 SKIP을 끊지 않고(오류 알림은 예전처럼 한 번) 건수에도 안 들어감."""
        def boom(part_class):
            raise RuntimeError("bad")

        self.call(missing, at=100.0)

        with self.assertRaises(RuntimeError):
            self.call(boom, at=110.0)

        self.call(missing, at=130.0)
        self.assertEqual(self.lines()[-1], self.P + "class=BOLT_A bolt SKIP continuing for 30.0 s: "
                                                    "2 bolts SKIP (PLACE_OBS_MISSING=2), 0 TABLE")
        self.assertEqual(sum("provider error" in ln for ln in self.lines()), 1)

    def test_threads_lines_not_interleaved(self):
        """작업 스레드 여럿이 불러도 줄이 섞이지 않고 이어진 건수가 모두 셈해진다."""
        threads = [threading.Thread(target=lambda: [self.wrap("BOLT_A") for _ in range(200)]) for _ in range(4)]

        for th in threads:
            th.start()

        for th in threads:
            th.join()

        self.call(ok, at=200.0)
        self.assertEqual(self.lines()[-1], self.P + "class=BOLT_A target decided again after SKIP for 0.0 s: "
                                                    "800 bolts SKIP (PLACE_OBS_MISSING=800), 1 TABLE")
        self.assertTrue(all(ln.startswith(self.P) for ln in self.lines()))


if __name__ == "__main__":
    unittest.main()
