"""src/eyetoarm/logistics/place_target.py 시험 (지도·좌표 기능 D, 5일차 놓는 목표 계산, 상세설계 §7).

Gazebo·ROS 없이 순수 함수만 봄. 실제 config/logistics/layout.yaml 을 읽는다.
실행: python -m pytest -q tests/logistics
"""
from __future__ import annotations

import copy
import math
import sys
import unittest
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from eyetoarm.logistics import place_target as P  # noqa: E402

LAYOUT = yaml.safe_load((ROOT / "config" / "logistics" / "layout.yaml").read_text(encoding="utf-8"))

NOW = 100_000_000_000          # 100 s SIM_TIME
GEN_A = 7
REF_A_CELL_1 = (0.235, -0.35, 0.14)   # layout.yaml CELL_1 BOLT_A ref_center_m
REF_B_CELL_1 = (0.085, -0.35, 0.14)


def entry(part_class="BOLT_A", **kw):
    e = {"part_class": part_class, "active": True, "generation": GEN_A,
         "bin_id": "sort_bin_bolt_a" if part_class == "BOLT_A" else "sort_bin_bolt_b",
         "pallet_id": "PAL_1", "slot_id": "CELL_1",
         "color": {"BOLT_A": "blue", "BOLT_B": "green", "NUT": "orange"}[part_class]}
    e.update(kw)
    return e


def table(*entries, stamp=NOW - 1_000_000_000):
    return {"publish_stamp_ns": stamp, "entries": list(entries) or [entry(), entry("BOLT_B")]}


def obs(part_class="BOLT_A", dx=0.01, dy=-0.005, **kw):
    """B /b/bin_observations 관측 하나 (b_color_bin_observer.observe 와 같은 필드)."""
    ref = REF_A_CELL_1 if part_class == "BOLT_A" else REF_B_CELL_1
    o = {"stamp_ns": NOW - 50_000_000, "frame_id": "world", "camera": "overview_cam",
         "color": "blue" if part_class == "BOLT_A" else "green",
         "part_class": part_class, "slot_id": "CELL_1", "generation": GEN_A,
         "center_m": [ref[0] + dx, ref[1] + dy, 0.10], "top_z_m": None, "yaw_rad": None,
         "confidence": 1.0, "found": True,
         "bin_id": "sort_bin_bolt_a" if part_class == "BOLT_A" else "sort_bin_bolt_b",
         "plane_z_m": 0.10, "in_view": True, "u": 400.0, "v": 300.0, "area_px": 900}
    o.update(kw)
    return o


def resolve(part_class="BOLT_A", *, tbl="default", observations=None, layout=None, now=NOW):
    return P.resolve_place_target(
        part_class,
        table=table() if tbl == "default" else tbl,
        observations=[obs(), obs("BOLT_B")] if observations is None else observations,
        layout=LAYOUT if layout is None else layout,
        now_ns=now)


class Success(unittest.TestCase):
    def test_bolt_a_uses_observation_xy_and_fallback_top_yaw(self):
        d = resolve()
        self.assertTrue(d.ok)
        self.assertEqual(d.reason, P.PLACE_OK)
        t = d.target
        self.assertAlmostEqual(t.center_xy_m[0], REF_A_CELL_1[0] + 0.01)
        self.assertAlmostEqual(t.center_xy_m[1], REF_A_CELL_1[1] - 0.005)
        self.assertAlmostEqual(t.top_z_m, 0.18)          # 0.14 + 0.08 / 2
        self.assertAlmostEqual(t.yaw_rad, 1.5708)        # layout ref_yaw_rad
        self.assertEqual(t.generation, GEN_A)
        self.assertIsInstance(t.generation, int)

    def test_bolt_b_picks_its_own_bin_on_same_pallet(self):
        d = resolve("BOLT_B")
        self.assertTrue(d.ok)
        self.assertAlmostEqual(d.target.center_xy_m[0], REF_B_CELL_1[0] + 0.01)

    def test_cell_2_slot(self):
        tbl = table(entry(slot_id="CELL_2"))
        o = obs(slot_id="CELL_2", center_m=[0.09, 0.36, 0.1])   # CELL_2 BOLT_A ref (0.085, 0.35)
        d = resolve(tbl=tbl, observations=[o])
        self.assertTrue(d.ok, d.reason)
        self.assertEqual(d.target.center_xy_m, (0.09, 0.36))

    def test_observed_top_and_yaw_used_when_finite(self):
        d = resolve(observations=[obs(top_z_m=0.2, yaw_rad=0.3)])
        self.assertAlmostEqual(d.target.top_z_m, 0.2)
        self.assertAlmostEqual(d.target.yaw_rad, 0.3)

    def test_nan_top_and_yaw_fall_back(self):
        d = resolve(observations=[obs(top_z_m=float("nan"), yaw_rad=float("inf"))])
        self.assertAlmostEqual(d.target.top_z_m, 0.18)
        self.assertAlmostEqual(d.target.yaw_rad, 1.5708)

    def test_b_wrapper_message_is_flattened_and_wrapper_stamp_used(self):
        o = obs()
        del o["stamp_ns"]
        d = resolve(observations=[{"stamp_ns": NOW, "observations": [o, obs("BOLT_B")]}])
        self.assertTrue(d.ok, d.reason)

    def test_base_link_frame_accepted(self):
        self.assertTrue(resolve(observations=[obs(frame_id="base_link")]).ok)

    def test_generation_zero_and_int64_max(self):
        for g in (0, P.INT64_MAX):
            d = resolve(tbl=table(entry(generation=g)), observations=[obs(generation=g)])
            self.assertTrue(d.ok, (g, d.reason))
            self.assertEqual(d.target.generation, g)

    def test_missing_bin_id_on_either_side_is_ok(self):
        self.assertTrue(resolve(observations=[obs(bin_id="")]).ok)
        self.assertTrue(resolve(tbl=table(entry(bin_id="")), observations=[obs()]).ok)

    def test_invalid_entries_of_other_classes_are_skipped(self):
        tbl = table(entry(), {"part_class": "BOLT_B", "generation": "x"}, "garbage", None)
        self.assertTrue(resolve(tbl=tbl).ok)

    def test_invalid_observations_are_skipped(self):
        bad = [None, "x", 3, {"observations": "bad"}, obs(center_m=None, found=False)]
        self.assertTrue(resolve(observations=bad + [obs()]).ok)


class Boundaries(unittest.TestCase):
    def test_table_age_exactly_3s_ok_and_1ns_more_stale(self):
        self.assertTrue(resolve(tbl=table(stamp=NOW - P.T_TABLE_STALE_NS)).ok)
        self.assertEqual(resolve(tbl=table(stamp=NOW - P.T_TABLE_STALE_NS - 1)).reason, P.PLACE_TABLE_STALE)

    def test_table_future_rejected(self):
        self.assertEqual(resolve(tbl=table(stamp=NOW + 1)).reason, P.PLACE_TABLE_FUTURE)
        self.assertTrue(resolve(tbl=table(stamp=NOW)).ok)

    def test_obs_age_exactly_ttl_ok_and_1ns_more_dropped(self):
        self.assertEqual(P.T_OBS_TTL_NS, 500_000_000)
        self.assertTrue(resolve(observations=[obs(stamp_ns=NOW - P.T_OBS_TTL_NS)]).ok)
        self.assertEqual(resolve(observations=[obs(stamp_ns=NOW - P.T_OBS_TTL_NS - 1)]).reason,
                         P.PLACE_OBS_MISSING)

    def test_obs_future_dropped(self):
        self.assertEqual(resolve(observations=[obs(stamp_ns=NOW + 1)]).reason, P.PLACE_OBS_MISSING)

    def test_r_match_inclusive_planar(self):
        # 평면 거리만 봄: z 가 멀어도 됨
        self.assertTrue(resolve(observations=[obs(center_m=[0.24, -0.35, 5.0])]).ok)
        # 경계: ref 와 평면 거리가 정확히 0.1 이면 후보, 조금이라도 넘으면 아님
        exact = [0.5, 0.0, 0.0]
        lay = copy.deepcopy(LAYOUT)
        lay["slots"][0]["bins"][0]["ref_center_m"] = [0.5, 0.1, 0.14]   # 차가 정확히 0.1 (이진 표현 그대로)
        self.assertTrue(resolve(observations=[obs(center_m=exact)], layout=lay).ok)
        exact[1] = -1e-9
        self.assertEqual(resolve(observations=[obs(center_m=exact)], layout=lay).reason, P.PLACE_OBS_MISSING)
        self.assertEqual(resolve(observations=[obs(dx=0.1001, dy=0.0)]).reason, P.PLACE_OBS_MISSING)

    def test_other_bin_on_same_pallet_outside_r_match(self):
        # BOLT_B 상자(0.15 m 옆) 위치에 BOLT_A 색 관측 → 기준에서 0.15 m 라 후보 아님
        self.assertEqual(resolve(observations=[obs(dx=-0.15, dy=0.0)]).reason, P.PLACE_OBS_MISSING)


class Rejections(unittest.TestCase):
    def test_nut_and_unknown_class_unsupported(self):
        for c in ("NUT", "", "BOLT_C", None):
            self.assertEqual(resolve(c).reason, P.PLACE_CLASS_UNSUPPORTED)

    def test_clock_missing(self):
        for now in (None, -1, 1.5, True, P.INT64_MAX + 1):
            self.assertEqual(resolve(now=now).reason, P.PLACE_CLOCK_MISSING, now)

    def test_table_missing_and_invalid(self):
        self.assertEqual(resolve(tbl=None).reason, P.PLACE_TABLE_MISSING)
        for t in ("x", {}, {"publish_stamp_ns": NOW, "entries": "x"},
                  {"entries": [entry()]}, {"publish_stamp_ns": -1, "entries": [entry()]},
                  {"publish_stamp_ns": float(NOW), "entries": [entry()]},
                  {"publish_stamp_ns": True, "entries": [entry()]}):
            self.assertEqual(resolve(tbl=t).reason, P.PLACE_TABLE_INVALID, t)

    def test_class_missing(self):
        self.assertEqual(resolve(tbl=table(entry("BOLT_B"))).reason, P.PLACE_CLASS_MISSING)

    def test_class_ambiguous(self):
        self.assertEqual(resolve(tbl=table(entry(), entry(generation=8))).reason, P.PLACE_CLASS_AMBIGUOUS)

    def test_hold(self):
        self.assertEqual(resolve(tbl=table(entry(active=False))).reason, P.PLACE_CLASS_HOLD)

    def test_generation_range(self):
        for g in (-1, P.INT64_MAX + 1):
            self.assertEqual(resolve(tbl=table(entry(generation=g))).reason, P.PLACE_GEN_RANGE, g)

    def test_entry_invalid(self):
        for kw in ({"generation": 1.0}, {"generation": True}, {"generation": None}, {"active": 1},
                   {"slot_id": ""}, {"color": None}, {"bin_id": 3}):
            self.assertEqual(resolve(tbl=table(entry(**kw))).reason, P.PLACE_ENTRY_INVALID, kw)

    def test_two_rows_of_class_ambiguous_even_if_one_malformed(self):
        # 종류마다 한 줄 계약: 잘못된 줄을 건너뛰고 남은 줄을 쓰지 않음
        for bad in (entry(generation=-1), entry(generation="x"), entry(active=None), entry(slot_id="")):
            self.assertEqual(resolve(tbl=table(bad, entry())).reason, P.PLACE_CLASS_AMBIGUOUS, bad)
            self.assertEqual(resolve(tbl=table(entry(), bad)).reason, P.PLACE_CLASS_AMBIGUOUS, bad)

    def test_ref_missing(self):
        self.assertEqual(resolve(tbl=table(entry(slot_id="SHIP_1"))).reason, P.PLACE_REF_MISSING)
        lay = copy.deepcopy(LAYOUT)
        lay["slots"][0]["bins"][0]["ref_center_m"] = [0.2, float("nan"), 0.14]
        self.assertEqual(resolve(layout=lay).reason, P.PLACE_REF_MISSING)
        self.assertEqual(resolve(layout={}).reason, P.PLACE_REF_MISSING)

    def test_layout_bin_size_invalid(self):
        lay = copy.deepcopy(LAYOUT)
        del lay["bin_size_m"]
        self.assertEqual(resolve(layout=lay).reason, P.PLACE_LAYOUT_INVALID)

    def test_obs_field_mismatches_dropped(self):
        for kw in ({"found": False}, {"found": "true"}, {"frame_id": "map"}, {"frame_id": None},
                   {"color": "green"}, {"part_class": "BOLT_B"}, {"slot_id": "CELL_2"},
                   {"generation": GEN_A + 1}, {"generation": GEN_A - 1}, {"generation": float(GEN_A)},
                   {"generation": -1}, {"stamp_ns": None}, {"stamp_ns": -5},
                   {"bin_id": "sort_bin_bolt_b"},
                   {"center_m": None}, {"center_m": [float("nan"), -0.35, 0.1]},
                   {"center_m": [0.235]}, {"center_m": ["0.235", -0.35, 0.1]}):
            self.assertEqual(resolve(observations=[obs(**kw)]).reason, P.PLACE_OBS_MISSING, kw)

    def test_no_observations(self):
        for observations in ([], None, 5):
            d = P.resolve_place_target("BOLT_A", table=table(), observations=observations,
                                       layout=LAYOUT, now_ns=NOW)
            self.assertEqual(d.reason, P.PLACE_OBS_MISSING)
            self.assertIsNone(d.target)

    def test_obs_ambiguous(self):
        self.assertEqual(resolve(observations=[obs(), obs(dx=-0.02)]).reason, P.PLACE_OBS_AMBIGUOUS)

    def test_old_generation_observation_does_not_make_ambiguous(self):
        self.assertTrue(resolve(observations=[obs(), obs(dx=-0.02, generation=GEN_A - 1)]).ok)

    def test_no_xy_fallback_to_reference(self):
        d = resolve(observations=[obs(found=False, center_m=None)])
        self.assertIsNone(d.target)
        self.assertEqual(d.reason, P.PLACE_OBS_MISSING)


class IntegrationRegressions(unittest.TestCase):
    """E registry·B JSON 실제 모양 (5일차 연동 검토)."""

    def test_real_inactive_row_from_e_registry_is_hold(self):
        # E `_apply_state`: ACTIVE 에서 벗어나면 세대 +1, active False, 자리·색·bin·파레트 '' 로 비움
        empty = {"part_class": "BOLT_A", "generation": GEN_A + 1, "active": False,
                 "bin_id": "", "pallet_id": "", "slot_id": "", "color": ""}
        self.assertEqual(resolve(tbl=table(empty, entry("BOLT_B"))).reason, P.PLACE_CLASS_HOLD)

    def test_inactive_row_still_checks_generation_and_active_type(self):
        base = {"part_class": "BOLT_A", "bin_id": "", "pallet_id": "", "slot_id": "", "color": ""}
        self.assertEqual(resolve(tbl=table({**base, "generation": -1, "active": False})).reason, P.PLACE_GEN_RANGE)
        self.assertEqual(resolve(tbl=table({**base, "generation": 1, "active": 0})).reason, P.PLACE_ENTRY_INVALID)

    def test_wrapper_or_single_observation_dict_passed_directly(self):
        self.assertTrue(resolve(observations={"stamp_ns": NOW, "observations": [obs()]}).ok)
        self.assertTrue(resolve(observations=obs()).ok)

    def test_huge_json_ints_fail_safely(self):
        huge = 10 ** 400
        self.assertEqual(resolve(observations=[obs(center_m=[huge, -0.35, 0.1])]).reason, P.PLACE_OBS_MISSING)
        d = resolve(observations=[obs(top_z_m=huge, yaw_rad=-huge)])
        self.assertAlmostEqual(d.target.top_z_m, 0.18)
        self.assertAlmostEqual(d.target.yaw_rad, 1.5708)
        lay = copy.deepcopy(LAYOUT)
        lay["slots"][0]["bins"][0]["ref_center_m"] = [huge, -0.35, 0.14]
        self.assertEqual(resolve(layout=lay).reason, P.PLACE_REF_MISSING)
        lay = copy.deepcopy(LAYOUT)
        lay["bin_size_m"] = [0.16, 0.12, huge]
        self.assertEqual(resolve(layout=lay).reason, P.PLACE_LAYOUT_INVALID)

    def test_bad_layout_shapes_fail_safely(self):
        for bins in ({"part_class": "BOLT_A"}, 5, "BOLT_A", None, [None, 3]):
            lay = copy.deepcopy(LAYOUT)
            lay["slots"][0]["bins"] = bins
            self.assertEqual(resolve(layout=lay).reason, P.PLACE_REF_MISSING, bins)
        for slots in ({"slot_id": "CELL_1"}, None, [None, 3, "CELL_1"]):
            self.assertEqual(resolve(layout={**LAYOUT, "slots": slots}).reason, P.PLACE_REF_MISSING, slots)


class Types(unittest.TestCase):
    def test_frozen_dataclasses(self):
        t = resolve().target
        with self.assertRaises(Exception):
            t.generation = 1  # type: ignore[misc]
        self.assertIsInstance(t.center_xy_m, tuple)
        self.assertTrue(all(isinstance(v, float) and math.isfinite(v) for v in (*t.center_xy_m, t.top_z_m, t.yaw_rad)))

    def test_inputs_not_mutated(self):
        tbl, observations = table(), [{"stamp_ns": NOW, "observations": [obs()]}]
        before = copy.deepcopy((tbl, observations, LAYOUT))
        P.resolve_place_target("BOLT_A", table=tbl, observations=observations, layout=LAYOUT, now_ns=NOW)
        self.assertEqual((tbl, observations, LAYOUT), before)


if __name__ == "__main__":
    unittest.main()
