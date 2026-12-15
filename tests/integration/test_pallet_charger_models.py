"""파레트·충전소 모델과 파레트 붙이기 설정 파일 회귀 시험(4~5주차 로봇 실행 기능, #506).

SDF 글을 직접 읽어 구조·치수·충돌 모양을 확인한다. 치수 상수(scripts/pallet_sdf.py)와 만들어진 SDF가 같은지,
이동 로봇(amr_lowdeck)이 다리 사이로 들어가고 들기 판이 파레트 밑면에 닿지 않는지,
scripts/amr_sdf.py가 만드는 DetachableJoint 플러그인·브리지 토픽이 이름공간 아래인지도 본다.
`gz sdf -k` 검사는 gz 명령이 있는 환경(WSL)에서만 돈다. Gazebo는 띄우지 않는다.
"""

import importlib.util
import math
import os
import shutil
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
MODELS = ROOT / "simulation/models"
AMR_SDF = MODELS / "amr_lowdeck/model.sdf"
STATION = MODELS / "charging_station/model.sdf"
WORLD = ROOT / "simulation/worlds/amr_pallet_test.sdf"
SORT_WORLD = ROOT / "simulation/worlds/sort_cell.sdf"
PALLET_WORLD = ROOT / "simulation/worlds/sort_cell_pallets.sdf"
LAUNCH = ROOT / "scripts/amr_spawn.launch.py"
BODY_MARGIN = 0.05     # 다리 안쪽 폭 여유(한쪽, m): Nav2 정차 허용 0.05 m(#470 3.2절)
BELT_TOP_Z = 0.100     # 컨베이어 벨트 윗면(m), sort_cell.sdf 45행. 파레트 윗면을 여기에 맞춤(A 결정 2026-12-02, #542)
LIFT_GAP_MIN = 0.01    # 들기 판 내림 윗면과 파레트 밑면 사이 최소 틈(m, #542 지시)
LIFT_FLOAT_MIN = 0.015 # 판이 파레트를 받쳐 든다고 볼 때 0.03 m 올림으로 파레트가 받침에서 뜨는 최소 높이(m, #542 지시)


def amr_lift_heights(amr):
    """들기 판 (내림 윗면, 올림 윗면, 판 밑면). 윗면은 깔개(pad)까지 포함한다."""
    lift = amr.find("link[@name='lift_link']")
    center = floats(lift.findtext("pose"))[2]
    thick = floats(lift.find("visual[@name='plate']/geometry/box/size").text)[2]
    pad = lift.find("visual[@name='pad']")
    top = center + thick / 2
    if pad is not None:
        top = max(top, center + floats(pad.findtext("pose"))[2] + floats(pad.find("geometry/box/size").text)[2] / 2)
    travel = float(amr.find("joint[@name='lift_joint']/axis/limit/upper").text)
    return top, top + travel, center - thick / 2


def amr_fixed_top(amr, skip=()):
    """들기 판을 뺀 로봇 고정 부분(몸체 충돌·바퀴·보조 바퀴·몸체 겉모양)의 가장 높은 윗면(m). skip은 뺄 요소 이름."""
    base = amr.find("link[@name='base_link']")
    tops = []
    for el in list(base.findall("collision")) + list(base.findall("visual")):
        if el.get("name") in skip:
            continue
        z = floats(el.findtext("pose"))[2]
        g = el.find("geometry")
        if g.find("box") is not None:
            tops.append(z + floats(g.findtext("box/size"))[2] / 2)
        elif g.find("sphere") is not None:
            tops.append(z + float(g.findtext("sphere/radius")))
        elif g.find("cylinder") is not None:     # 라이다 겉모양(축 z)
            tops.append(z + float(g.findtext("cylinder/length")) / 2)
    for name in ("left_wheel", "right_wheel"):
        wheel = amr.find(f"link[@name='{name}']")
        tops.append(floats(wheel.findtext("pose"))[2] + float(wheel.findtext("collision/geometry/cylinder/radius")))
    return max(tops)


def load(name):
    """scripts/<name>.py를 모듈로 읽는다(scripts는 패키지가 아님)."""
    spec = importlib.util.spec_from_file_location(name, ROOT / f"scripts/{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def floats(text):
    """공백으로 나뉜 수 글을 실수 목록으로."""
    return [float(v) for v in text.split()]


def model_root(path):
    """SDF 파일의 model 요소."""
    return ET.parse(path).getroot().find("model")


def collisions(model):
    """{충돌 이름: (중심 xyz, 크기 xyz)} — 상자만. 충돌 모양은 상자 또는 이름이 _foot인 구(다리 발, #818)만 허용한다."""
    out = {}
    for col in model.iter("collision"):
        box = col.find("geometry/box/size")
        if box is None:
            is_foot = col.get("name", "").endswith("_foot") and col.find("geometry/sphere/radius") is not None
            assert is_foot, f"collision {col.get('name')} is not a box (or a _foot sphere)"
            continue
        pose = floats(col.findtext("pose", "0 0 0 0 0 0"))[:3]
        out[col.get("name")] = (pose, floats(box.text))
    return out


def foot_spheres(model):
    """{발 충돌 이름: (중심 xyz, 반지름)} — 이름이 _foot인 구 충돌."""
    out = {}
    for col in model.iter("collision"):
        radius = col.find("geometry/sphere/radius")
        if radius is not None and col.get("name", "").endswith("_foot"):
            out[col.get("name")] = (floats(col.findtext("pose", "0 0 0 0 0 0"))[:3], float(radius.text))
    return out


class PalletModels(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.ps = load("pallet_sdf")
        cls.amr = model_root(AMR_SDF)

    def pallet(self, name):
        """파레트 모델 요소."""
        return model_root(MODELS / name / "model.sdf")

    def test_files_match_generator(self):
        """simulation/models/pallet*/ 파일이 pallet_sdf.py 출력과 같다(치수를 한 곳에서 바꿈)."""
        self.assertEqual(self.ps.names(), ["pallet", "pallet_bolt_a", "pallet_bolt_b", "pallet_nut", "pallet_bolt_ab"])
        for name in self.ps.names():
            self.assertEqual((MODELS / name / "model.sdf").read_text(encoding="utf-8"), self.ps.model_sdf(name), name)
            self.assertEqual((MODELS / name / "model.config").read_text(encoding="utf-8"), self.ps.model_config(name))
        self.assertEqual(self.ps.main(["--check"]), 0)

    def test_one_link_named_link_and_few_box_collisions(self):
        """링크는 link 하나(DetachableJoint child_link), 상자 충돌 5개(파레트)·10개(상자 하나)·15개(상자 둘), 발 구는 FOOT_MODELS만 4개, 메시 충돌 없음."""
        for name in self.ps.names():
            model = self.pallet(name)
            self.assertEqual([l.get("name") for l in model.findall("link")], ["link"])
            self.assertIsNone(model.find("static"), "pallet must be dynamic (carried)")
            cols = collisions(model)
            n_bins = 1 if name in self.ps.BINS else len(self.ps.MULTI_BINS.get(name, []))
            self.assertEqual(len(cols), 5 + 5 * n_bins, name)
            self.assertEqual(len(foot_spheres(model)), 4 if name in self.ps.FOOT_MODELS else 0, name)
            self.assertEqual(len(list(model.iter("collision"))), len(cols) + len(foot_spheres(model)), name)
            self.assertFalse(any(c.find("geometry/mesh") is not None for c in model.iter("collision")))

    def test_dimensions_match_constants(self):
        """윗판·다리 크기와 위치가 상수와 같다: 윗판 밑면 UNDERSIDE_Z, 다리는 네 귀퉁이에서 바닥까지."""
        ps = self.ps
        cols = collisions(self.pallet("pallet"))
        (tx, ty, tz), tsize = cols["top"]
        self.assertEqual(tsize, [ps.TOP_X, ps.TOP_Y, ps.TOP_T])
        self.assertAlmostEqual(tz - ps.TOP_T / 2, ps.UNDERSIDE_Z)
        legs = {k: v for k, v in cols.items() if k.startswith("leg_")}
        self.assertEqual(len(legs), 4)
        for (x, y, z), size in legs.values():
            self.assertEqual(size, [ps.LEG, ps.LEG, ps.UNDERSIDE_Z])
            self.assertAlmostEqual(z - size[2] / 2, 0.0)
            self.assertAlmostEqual(abs(x) + ps.LEG / 2, ps.TOP_X / 2)
            self.assertAlmostEqual(abs(y) + ps.LEG / 2, ps.TOP_Y / 2)

    def test_leg_feet_touch_floor(self):
        """발 붙인 모델은 다리 상자 4개가 바닥에서 FOOT_LIFT 떠 있고 윗면은 밑면 높이 그대로, 발 구 4개는 다리 가운데 밑에서 바닥(z 0)에 닿고
        상자 밑면과 겹친다. 다리 겉모양(라이다가 봄)은 바닥까지 전체 높이 그대로. 발은 측정한 pallet_bolt_ab에만 붙인다(#818)."""
        ps = self.ps
        self.assertEqual(tuple(ps.FOOT_MODELS), ("pallet_bolt_ab",))
        self.assertLess(ps.FOOT_R, ps.LEG / 2)
        for name in ps.FOOT_MODELS:
            model = self.pallet(name)
            legs = {k: v for k, v in collisions(model).items() if k.startswith("leg_")}
            feet = foot_spheres(model)
            self.assertEqual(len(legs), 4, name)
            self.assertEqual(set(feet), {f"{k}_foot" for k in legs}, name)

            for leg, ((x, y, z), size) in legs.items():
                self.assertEqual(size[:2], [ps.LEG, ps.LEG])
                bottom, top = z - size[2] / 2, z + size[2] / 2
                self.assertAlmostEqual(bottom, ps.FOOT_LIFT, msg=leg)
                self.assertGreater(bottom, 0.0, leg)
                self.assertAlmostEqual(top, ps.UNDERSIDE_Z, msg=leg)

                (fx, fy, fz), r = feet[f"{leg}_foot"]
                self.assertAlmostEqual(r, ps.FOOT_R)
                self.assertAlmostEqual(fx, x, msg=leg)
                self.assertAlmostEqual(fy, y, msg=leg)
                self.assertAlmostEqual(fz - r, 0.0, msg=leg)      # 구 밑점이 바닥
                self.assertGreater(fz + r, bottom, leg)           # 구 윗점이 상자 밑면보다 위(틈 없음)

            for vis in model.iter("visual"):
                if vis.get("name", "").startswith("leg_"):
                    z = floats(vis.findtext("pose"))[2]
                    sz = floats(vis.findtext("geometry/box/size"))[2]
                    self.assertAlmostEqual(z - sz / 2, 0.0, msg=vis.get("name"))
                    self.assertAlmostEqual(sz, ps.UNDERSIDE_Z, msg=vis.get("name"))

    def test_robot_fits_between_legs(self):
        """다리 안쪽 폭이 로봇 몸체 폭 + 양쪽 여유보다 넓고, 몸체 길이보다도 넓다(어느 쪽으로도 들어감)."""
        body = floats(self.amr.find("link[@name='base_link']/collision[@name='body']/geometry/box/size").text)
        gap_x, gap_y = self.ps.leg_inner_gap()
        self.assertGreaterEqual(min(gap_x, gap_y), body[1] + 2 * BODY_MARGIN - 1e-9)
        self.assertGreater(min(gap_x, gap_y), body[0])

    def test_pallet_top_at_belt_height(self):
        """파레트 윗면(상자 바닥) = 벨트 윗면 0.100 m, 윗판 두께 0.015 m, 밑면 0.085 m(#542)."""
        self.assertAlmostEqual(self.ps.top_z(), BELT_TOP_Z)
        self.assertAlmostEqual(self.ps.TOP_T, 0.015)
        self.assertAlmostEqual(self.ps.UNDERSIDE_Z, 0.085)

    def test_lift_plate_gap_and_float(self):
        """들기 판 내림 윗면은 파레트 밑면보다 1 cm 이상 낮고, 들기 행정만큼 올리면 받쳐 든 파레트가 받침에서 1.5 cm 이상 뜬다."""
        lowered, raised, _ = amr_lift_heights(self.amr)
        self.assertAlmostEqual(lowered, 0.074)
        self.assertGreaterEqual(self.ps.UNDERSIDE_Z - lowered, LIFT_GAP_MIN - 1e-9)
        self.assertGreaterEqual(raised - self.ps.UNDERSIDE_Z, LIFT_FLOAT_MIN - 1e-9)

    def test_robot_passes_under_pallet(self):
        """들기 판을 내린 로봇의 가장 높은 곳(판 깔개·몸체·바퀴)이 파레트 밑면보다 1 cm 이상 낮아 밑으로 지나간다."""
        lowered, _, plate_bottom = amr_lift_heights(self.amr)
        fixed = amr_fixed_top(self.amr)
        # 몸체·바퀴가 들기 판 밑에 있음. 라이다 겉모양은 0.06 m 라이다(9d65a88)에 맞춰 판 높이에 걸침(겉모양만, #581)
        self.assertLessEqual(amr_fixed_top(self.amr, skip=("lidar_visual",)), plate_bottom + 1e-9)
        self.assertGreaterEqual(self.ps.UNDERSIDE_Z - max(fixed, lowered), LIFT_GAP_MIN - 1e-9)

    def test_carried_pallet_legs_filtered_from_scan(self):
        """라이다 0.06 m(9d65a88, A 결정 2026-12-08)에서는 든 파레트 다리가 라이다 평면에 걸치므로, 다리 지우기 필터
        (scan_footprint_filter, #581)가 기본으로 켜져 있어야 한다(꺼지면 자기 다리를 장애물로 봄). 들기 노드 기본
        들기 높이는 모델 들기 관절 상한과 같다. 예전 기준 「다리 밑이 라이다보다 1 cm 높음」(#542 r1·#551)은 대신함."""
        travel = float(self.amr.find("joint[@name='lift_joint']/axis/limit/upper").text)
        self.assertAlmostEqual(travel, 0.05)
        self.assertAlmostEqual(self.ps.top_z() + travel, 0.15)
        launch = (ROOT / "robot_ws/src/eyetoarm_amr/launch/eyetoarm_amr.launch.py").read_text(encoding="utf-8")
        self.assertIn("DeclareLaunchArgument('scan_filter', default_value='true'", launch)
        spec = importlib.util.spec_from_file_location(
            "lift_sequence", ROOT / "robot_ws/src/eyetoarm_amr/eyetoarm_amr/lift_sequence.py")
        lift_sequence = importlib.util.module_from_spec(spec)
        sys.modules.setdefault("lift_sequence", lift_sequence)   # dataclass가 모듈을 sys.modules에서 찾음
        spec.loader.exec_module(lift_sequence)
        cfg = lift_sequence.LiftConfig()
        self.assertAlmostEqual(cfg.lift_up_m, travel)

    def test_lidar_plane_sees_pallet_legs(self):
        """라이다 평면은 바닥 위이고 파레트 밑면보다 낮아(다리 높이 안) 다리를 본다."""
        lidar = floats(self.amr.find("link[@name='base_link']/sensor[@name='lidar']").findtext("pose"))[2]
        self.assertGreater(lidar, 0.02)
        self.assertLess(lidar, self.ps.UNDERSIDE_Z - 0.02)

    def test_bin_matches_sort_bin_models(self):
        """상자 조각은 sort_bin_* 모델과 같은 크기·상대 위치이고 윗판 위에 놓이며, 색도 같다."""
        for name, (bin_model, amb, dif) in self.ps.BINS.items():
            ref = collisions(model_root(MODELS / bin_model / "model.sdf"))
            got = collisions(self.pallet(name))
            pairs = {"floor": "bin_floor", "wall_py": "bin_wall_py", "wall_ny": "bin_wall_ny",
                     "wall_px": "bin_wall_px", "wall_nx": "bin_wall_nx"}
            for r, g in pairs.items():
                (rx, ry, rz), rsize = ref[r]
                (gx, gy, gz), gsize = got[g]
                for a, b in zip(rsize, gsize):
                    self.assertAlmostEqual(a, b, msg=(name, g))
                self.assertAlmostEqual(gx, rx)
                self.assertAlmostEqual(gy, ry)
                self.assertAlmostEqual(gz - self.ps.top_z(), rz, msg=(name, g))
            ref_mat = model_root(MODELS / bin_model / "model.sdf").find("link/visual/material")
            mat = self.pallet(name).find("link/visual[@name='bin_visual']/material")
            self.assertEqual(floats(mat.findtext("ambient"))[:3], floats(ref_mat.findtext("ambient"))[:3])
            self.assertEqual(floats(mat.findtext("diffuse"))[:3], floats(ref_mat.findtext("diffuse"))[:3])

    def test_mass_and_inertia_are_physical(self):
        """질량은 양수이고 SDF와 계산값이 같으며, 관성은 양수이고 삼각 부등식을 지킨다."""
        for name in self.ps.names():
            m, cz, ixx, iyy, izz = self.ps.mass_properties(name)
            inertial = self.pallet(name).find("link/inertial")
            self.assertAlmostEqual(float(inertial.findtext("mass")), m, places=5)
            pose = floats(inertial.findtext("pose"))
            self.assertAlmostEqual(pose[2], cz, places=5)
            cx, cy = self.ps.mass_center_xy(name)
            self.assertAlmostEqual(pose[0], cx, places=5)
            self.assertAlmostEqual(pose[1], cy, places=5)
            self.assertGreater(m, 0)
            self.assertTrue(ixx > 0 and iyy > 0 and izz > 0)
            self.assertLessEqual(izz, ixx + iyy)
            self.assertLessEqual(ixx, iyy + izz)
            self.assertLessEqual(iyy, ixx + izz)

    def test_old_single_bin_models_unchanged_by_name(self):
        """옛 배치 모델(파레트 하나에 상자 하나)은 bool로 부른 옛 질량 계산과 같다(지금 배치 추가로 바뀌지 않음)."""
        self.assertEqual(self.ps.mass_properties(True), self.ps.mass_properties("pallet_bolt_a"))
        self.assertEqual(self.ps.mass_properties(False), self.ps.mass_properties("pallet"))
        self.assertAlmostEqual(self.ps.mass_properties("pallet_bolt_ab")[0],
                               self.ps.mass_properties("pallet")[0] + 2 * self.ps.BIN_MASS)

    def test_provisional_values_are_marked(self):
        """가안 치수·질량에 「가안」과 담당자 D와 정한다는 표시가 생성 SDF와 스크립트에 있다."""
        text = (MODELS / "pallet/model.sdf").read_text(encoding="utf-8")
        self.assertIn("가안", text)
        self.assertIn("담당자 D", text)
        src = (ROOT / "scripts/pallet_sdf.py").read_text(encoding="utf-8")
        self.assertIn("가안", src)
        self.assertIn("#470", src)


class PalletAttachHelper(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.helper = load("amr_sdf")

    def test_base_model_has_no_detachable_plugin(self):
        """기본 model.sdf에는 DetachableJoint가 없다(파레트 이름은 생성할 때 amr_sdf.py가 넣음)."""
        model = model_root(AMR_SDF)
        self.assertFalse([p for p in model.findall("plugin") if "detachable" in p.get("filename", "")])

    def test_one_plugin_per_pallet_under_namespace(self):
        """파레트마다 플러그인 하나, 부모 lift_link·자식 링크 link, 토픽 세 개가 amr1/pallet/<파레트>/ 아래다."""
        pallets = ["pallet_bolt_a", "pallet_bolt_b", "pallet_nut"]
        model = ET.fromstring(self.helper.namespaced_sdf_text("amr1", pallets=pallets)).find("model")
        plugs = [p for p in model.findall("plugin") if p.get("filename") == "gz-sim-detachable-joint-system"]
        self.assertEqual([p.findtext("child_model") for p in plugs], pallets)
        for p, name in zip(plugs, pallets):
            self.assertEqual(p.get("name"), "gz::sim::systems::DetachableJoint")
            self.assertEqual(p.findtext("parent_link"), "lift_link")
            self.assertEqual(p.findtext("child_link"), "link")
            for kind, tag in (("attach", "attach_topic"), ("detach", "detach_topic"), ("state", "output_topic")):
                self.assertEqual(p.findtext(tag), f"amr1/pallet/{name}/{kind}")
        self.assertIsNotNone(model.find("link[@name='lift_link']"))

    def test_no_pallets_keeps_old_output(self):
        """파레트를 주지 않으면 이름공간 사본은 #474 때와 같다(플러그인 없음)."""
        model = ET.fromstring(self.helper.namespaced_sdf_text("amr1")).find("model")
        self.assertFalse([p for p in model.findall("plugin") if "detachable" in p.get("filename", "")])
        self.assertEqual(self.helper.namespaced_sdf_text(""), AMR_SDF.read_text(encoding="utf-8"))

    def test_bridge_adds_pallet_topics(self):
        """브리지는 파레트마다 attach·detach(ROS→Gazebo, Empty)와 state(Gazebo→ROS, 문자열)를 더한다."""
        ents = {e["ros_topic_name"]: e for e in self.helper.bridge_entries("amr1", ["pallet_nut"])}
        self.assertEqual(len(ents), len(self.helper.TOPICS) + 3)
        for kind in ("attach", "detach"):
            e = ents[f"pallet/pallet_nut/{kind}"]
            self.assertEqual((e["direction"], e["ros_type_name"], e["gz_type_name"]),
                             ("ROS_TO_GZ", "std_msgs/msg/Empty", "gz.msgs.Empty"))
            self.assertEqual(e["gz_topic_name"], f"amr1/pallet/pallet_nut/{kind}")
        state = ents["pallet/pallet_nut/state"]
        self.assertEqual((state["direction"], state["ros_type_name"], state["gz_type_name"]),
                         ("GZ_TO_ROS", "std_msgs/msg/String", "gz.msgs.StringMsg"))
        self.assertEqual(len(self.helper.bridge_entries("amr1")), len(self.helper.TOPICS))

    def test_attach_request_uses_entity_id(self):
        """실행 중 붙이기 요청은 로봇을 엔티티 번호로 가리키고(이름은 8.15에서 실패) 플러그인과 토픽을 담는다."""
        req = self.helper.attach_system_request(12, "amr1", "pallet_bolt_a")
        self.assertTrue(req.startswith("entity { id: 12 }"))
        self.assertIn('filename: "gz-sim-detachable-joint-system"', req)
        self.assertIn("<child_model>pallet_bolt_a</child_model>", req)
        self.assertIn("amr1/pallet/pallet_bolt_a/attach", req)
        for bad in (0, -1, "amr1", True):
            with self.assertRaises(ValueError):
                self.helper.attach_system_request(bad, "amr1", "pallet_bolt_a")

    def test_model_entity_id_parsed_from_gz_model(self):
        """`gz model -m` 출력의 `Model: [번호]`를 읽고, 없으면 ValueError."""
        self.assertEqual(self.helper.model_entity_id("Requesting state for world [w]...\n\nModel: [12]\n  - Name: amr1\n"), 12)
        with self.assertRaises(ValueError):
            self.helper.model_entity_id("Requesting state ...\nNo model named <amr1> was found")

    def test_bad_pallet_names_rejected(self):
        """빈 이름·슬래시·공백이 든 파레트 이름과 모르는 토픽 종류는 ValueError."""
        for bad in ("", "a/b", "a b"):
            with self.assertRaises(ValueError):
                self.helper.pallet_topic("amr1", bad, "attach")
        with self.assertRaises(ValueError):
            self.helper.pallet_topic("amr1", "pallet_nut", "lift")
        self.assertEqual(self.helper.pallet_topic("", "pallet_nut", "state"), "pallet/pallet_nut/state")

    def test_launch_declares_pallet_arguments(self):
        """launch에 pallets·pallet_plugins_in_sdf 인자가 있고 기본은 SDF에 넣지 않음이다."""
        text = LAUNCH.read_text(encoding="utf-8")
        self.assertIn('DeclareLaunchArgument("pallets", default_value=""', text)
        self.assertIn('DeclareLaunchArgument("pallet_plugins_in_sdf", default_value="false"', text)


def turn(x, y, yaw):
    """모델 기준 (x, y)를 yaw만큼 돌린 값."""
    c, s = math.cos(yaw), math.sin(yaw)
    return c * x - s * y, s * x + c * y


def bin_centers(model):
    """{상자 앞부분(bin_a·bin_b): 모델 기준 바닥 조각 가운데 (x, y, 바닥 밑면 z)}."""
    out = {}
    for name, ((x, y, z), size) in collisions(model).items():
        if name.endswith("_floor"):
            out[name[: -len("_floor")]] = (x, y, z - size[2] / 2)
    return out


class PalletBoltAbModel(unittest.TestCase):
    """A·B 상자 둘을 얹은 파레트(지금 배치, A 결정 2026-12-02, 12/2 팀 회의 확정, 로봇 실행 상세설계 §4.2.1)."""

    @classmethod
    def setUpClass(cls):
        cls.ps = load("pallet_sdf")
        cls.model = model_root(MODELS / "pallet_bolt_ab/model.sdf")

    def test_bin_offsets_match_decision(self):
        """상자 가운데가 파레트 가운데 기준 B (−0.075, +0.15)·A (+0.075, +0.15) m(±1 mm), 바닥은 윗면 0.100 m."""
        got = bin_centers(self.model)
        self.assertEqual(set(got), {"bin_a", "bin_b"})
        for key, (ex, ey) in {"bin_b": (-0.075, 0.15), "bin_a": (0.075, 0.15)}.items():
            x, y, z = got[key]
            self.assertAlmostEqual(x, ex, delta=0.001, msg=key)
            self.assertAlmostEqual(y, ey, delta=0.001, msg=key)
            self.assertAlmostEqual(z, BELT_TOP_Z, delta=0.001, msg=key)
        self.assertAlmostEqual(self.ps.top_z(), BELT_TOP_Z)

    def test_bins_match_sort_bin_turned(self):
        """상자 조각은 sort_bin_* 를 yaw π/2 돌린 것과 같은 크기·상대 위치이고, 색은 A 파랑·B 초록 모델과 같다."""
        got = collisions(self.model)
        for prefix, kind, dx, dy in self.ps.MULTI_BINS["pallet_bolt_ab"]:
            bin_model = self.ps.BINS[kind][0]
            ref_root = model_root(MODELS / bin_model / "model.sdf")
            for part, ((rx, ry, rz), (sx, sy, sz)) in collisions(ref_root).items():
                (gx, gy, gz), gsize = got[f"{prefix}_{part}"]
                tx, ty = turn(rx, ry, math.pi / 2)
                self.assertAlmostEqual(gx, dx + tx, msg=(prefix, part))
                self.assertAlmostEqual(gy, dy + ty, msg=(prefix, part))
                self.assertAlmostEqual(gz - self.ps.top_z(), rz, msg=(prefix, part))
                for a, b in zip((sy, sx, sz), gsize):
                    self.assertAlmostEqual(a, b, msg=(prefix, part))
            ref_mat = ref_root.find("link/visual/material")
            vis = self.model.find(f"link/visual[@name='{prefix}_visual']")
            self.assertEqual(floats(vis.findtext("material/diffuse"))[:3], floats(ref_mat.findtext("diffuse"))[:3])
            self.assertAlmostEqual(floats(vis.findtext("pose"))[5], math.pi / 2, places=4)

    def test_bins_inside_top_with_margin(self):
        """두 상자는 윗판 안에 있고, 팔 쪽 변(+y)과 0.01 m, 서로 0.03 m 떨어져 있다."""
        got = collisions(self.model)
        def extent(prefix):
            xs, ys = [], []
            for name, ((x, y, _), (sx, sy, _)) in got.items():
                if name.startswith(prefix + "_"):
                    xs += [x - sx / 2, x + sx / 2]
                    ys += [y - sy / 2, y + sy / 2]
            return min(xs), max(xs), min(ys), max(ys)
        a, b = extent("bin_a"), extent("bin_b")
        for lo_x, hi_x, lo_y, hi_y in (a, b):
            self.assertGreaterEqual(lo_x, -self.ps.TOP_X / 2)
            self.assertLessEqual(hi_x, self.ps.TOP_X / 2)
            self.assertAlmostEqual(self.ps.TOP_Y / 2 - hi_y, 0.01)
        self.assertAlmostEqual(a[0] - b[1], 0.03)


class SortCellPalletsWorld(unittest.TestCase):
    """분류 셀 + 앞자리 파레트 둘 월드(sort_cell_pallets.sdf). 이동 로봇 없음, 분류 쪽 확인용."""

    BELT_X = (0.45, 0.65)      # 벨트 x 범위(m): conveyor_belt 폭 0.20, 가운데 x 0.55(sort_cell.sdf)
    BASE_R = 0.0756            # 팔 받침 충돌 반지름(m), UR5e base.stl(#527)
    GAP = 0.05                 # 벨트·파레트 틈(m). 셀 자리 x 0.16에서 0.05(D layout.yaml slots 주석, #588. 예전 x 0.19 때 0.02)

    @classmethod
    def setUpClass(cls):
        cls.ps = load("pallet_sdf")
        cls.world = ET.parse(PALLET_WORLD).getroot().find("world")
        cls.inc = {i.findtext("name"): (i.findtext("uri"), floats(i.findtext("pose")))
                   for i in cls.world.findall("include")}
        cls.bins = bin_centers(model_root(MODELS / "pallet_bolt_ab/model.sdf"))

    def world_bins(self, pallet):
        """{bin_a·bin_b: 월드 (x, y, 바닥 z)}."""
        _, (px, py, pz, _, _, yaw) = self.inc[pallet]
        out = {}
        for key, (x, y, z) in self.bins.items():
            wx, wy = turn(x, y, yaw)
            out[key] = (px + wx, py + wy, pz + z)
        return out

    def test_world_name_is_sort_cell(self):
        """월드 이름이 sort_cell이다(C 공급기·실행기·컨베이어가 /world/sort_cell/... 고정, #551)."""
        self.assertEqual(self.world.get("name"), "sort_cell")
        self.assertEqual(self.world.get("name"), ET.parse(SORT_WORLD).getroot().find("world").get("name"))

    def test_two_pallets_replace_fixed_bolt_bins(self):
        """고정 볼트 상자 두 개 대신 pallet_bolt_ab 두 개(P1·P2)가 있고, 너트 상자는 그대로다."""
        self.assertNotIn("bin_bolt_a", self.inc)
        self.assertNotIn("bin_bolt_b", self.inc)
        self.assertEqual(self.inc["pallet_p1"][0], "model://pallet_bolt_ab")
        self.assertEqual(self.inc["pallet_p2"][0], "model://pallet_bolt_ab")
        sort_inc = {i.findtext("name"): i for i in ET.parse(SORT_WORLD).getroot().find("world").findall("include")}
        self.assertEqual(self.inc["bin_nut"][1], floats(sort_inc["bin_nut"].findtext("pose")))
        self.assertFalse([n for n in self.inc if n.startswith("amr")], "이동 로봇은 넣지 않음")

    def test_rest_of_world_same_as_sort_cell(self):
        """볼트 상자·파레트 말고는 sort_cell.sdf와 같다(물리·벨트·경사판·부품·카메라)."""
        def items(world):
            out = []
            for el in world:
                if el.tag == "include" and el.findtext("name") in ("bin_bolt_a", "bin_bolt_b", "pallet_p1", "pallet_p2"):
                    continue
                out.append(ET.tostring(el))
            return out
        self.assertEqual(items(self.world), items(ET.parse(SORT_WORLD).getroot().find("world")))

    def test_pallet_centers_and_bins_match_decision(self):
        """파레트 가운데 P1 (0.16, −0.50)·P2 (0.16, 0.50), 상자 바닥 0.100 m, 상자 가운데 x {0.085, 0.235}·y ∓0.35(±1 mm).

        셀 자리 x 0.16(BD-05·BA-06, #588. 예전 0.19). P1은 B (0.085, −0.35)·A (0.235, −0.35). P2는 같은 모델을 yaw π로 돌린 것이라 A·B의 x 자리가 반대다."""
        self.assertEqual(self.inc["pallet_p1"][1][:2], [0.16, -0.50])
        self.assertEqual(self.inc["pallet_p2"][1][:2], [0.16, 0.50])
        expect = {"pallet_p1": {"bin_b": (0.085, -0.35), "bin_a": (0.235, -0.35)},
                  "pallet_p2": {"bin_a": (0.085, 0.35), "bin_b": (0.235, 0.35)}}
        for pallet, want in expect.items():
            got = self.world_bins(pallet)
            for key, (ex, ey) in want.items():
                x, y, z = got[key]
                self.assertAlmostEqual(x, ex, delta=0.001, msg=(pallet, key))
                self.assertAlmostEqual(y, ey, delta=0.001, msg=(pallet, key))
                self.assertAlmostEqual(z, BELT_TOP_Z, delta=0.001, msg=(pallet, key))

    def test_pallets_clear_of_belt_base_nut_bin(self):
        """파레트(0.48 m 사각)는 벨트와 0.05 m 이상, 팔 받침 원과 겹치지 않고, 너트 상자·서로와도 겹치지 않는다."""
        half = self.ps.TOP_X / 2
        boxes = {}
        for pallet in ("pallet_p1", "pallet_p2"):
            px, py = self.inc[pallet][1][:2]
            boxes[pallet] = (px - half, px + half, py - half, py + half)
        nut_x, nut_y = self.inc["bin_nut"][1][:2]   # 너트 상자 yaw 0: x 0.16, y 0.12
        nut = (nut_x - 0.08, nut_x + 0.08, nut_y - 0.06, nut_y + 0.06)
        for name, (x0, x1, y0, y1) in boxes.items():
            self.assertGreaterEqual(self.BELT_X[0] - x1, self.GAP - 1e-9, name)
            nearest = math.hypot(max(x0, min(0.0, x1)), max(y0, min(0.0, y1)))
            self.assertGreater(nearest, self.BASE_R, name)
            self.assertTrue(x1 <= nut[0] or nut[1] <= x0 or y1 <= nut[2] or nut[3] <= y0, name)
        p1, p2 = boxes["pallet_p1"], boxes["pallet_p2"]
        self.assertLess(p1[3], p2[2])


class ChargingStationAndWorld(unittest.TestCase):
    def test_station_static_with_one_post_collision(self):
        """충전소는 정적이고 충돌은 뒤 기둥 상자 하나뿐이다(패드는 겉모양만이라 로봇이 올라섬)."""
        model = model_root(STATION)
        self.assertEqual(model.findtext("static"), "true")
        cols = collisions(model)
        self.assertEqual(list(cols), ["post"])
        pad = model.find("link/visual[@name='pad']")
        self.assertIsNotNone(pad)

    def test_post_clear_of_parked_robot(self):
        """원점에 선 로봇(몸체 반 길이 0.20 m)과 기둥 앞면 사이에 틈이 있고, 기둥은 라이다 높이(0.04 m)를 덮는다."""
        (x, _, z), (sx, _, sz) = collisions(model_root(STATION))["post"]
        body = floats(model_root(AMR_SDF).find("link[@name='base_link']/collision[@name='body']/geometry/box/size").text)
        self.assertGreater(abs(x) - sx / 2, body[0] / 2)
        lidar = floats(model_root(AMR_SDF).find("link[@name='base_link']/sensor[@name='lidar']").findtext("pose"))[2]
        self.assertLessEqual(z - sz / 2, lidar)
        self.assertGreaterEqual(z + sz / 2, lidar)

    def test_station_notes_reference_radius(self):
        """충전 반경 참고값 0.8 m와 범위 밖(배터리 노드)이 주석에만 있다."""
        text = STATION.read_text(encoding="utf-8")
        self.assertIn("0.8 m", text)
        self.assertIn("범위 밖", text)

    def test_world_places_three_pallets_and_station(self):
        """시험 월드에 파레트 3개(상자 3색)와 충전소 1개가 있고, 볼트 A 파레트는 로봇 정면 +x 1.0 m다."""
        world = ET.parse(WORLD).getroot().find("world")
        inc = {i.findtext("name"): (i.findtext("uri"), floats(i.findtext("pose"))) for i in world.findall("include")}
        self.assertEqual(set(inc), {"pallet_bolt_a", "pallet_bolt_b", "pallet_nut", "charging_station"})
        for name, (uri, _) in inc.items():
            self.assertEqual(uri, f"model://{name}")
        self.assertEqual(inc["pallet_bolt_a"][1][:2], [1.0, 0.0])
        ys = sorted(inc[n][1][1] for n in ("pallet_bolt_a", "pallet_bolt_b", "pallet_nut"))
        self.assertTrue(all(b - a > 0.48 for a, b in zip(ys, ys[1:])), ys)
        self.assertEqual(float(world.find("physics/max_step_size").text), 0.001)
        self.assertEqual(float(world.find("physics/real_time_factor").text), 1.0)

    @unittest.skipUnless(shutil.which("gz"), "gz 명령 없음")
    def test_gz_sdf_check(self):
        """gz sdf -k가 파레트 5개·충전소·시험 월드·파레트 플러그인을 넣은 로봇 사본을 Valid로 보고, 분류 셀 파레트 월드는 sort_cell.sdf보다 오류가 늘지 않는다."""
        helper = load("amr_sdf")
        robot = Path(helper.make_robot_sdf("amr1", pallets=["pallet_bolt_a", "pallet_bolt_b", "pallet_nut"]))
        env = dict(os.environ, SDF_PATH=str(MODELS))
        files = [MODELS / n / "model.sdf" for n in load("pallet_sdf").names()] + [STATION, WORLD, robot]
        try:
            for f in files:
                done = subprocess.run(["gz", "sdf", "-k", str(f)], capture_output=True, text=True, timeout=60, env=env)
                self.assertEqual(done.returncode, 0, f"{f}: {done.stdout}{done.stderr}")
                self.assertIn("Valid", done.stdout)
        finally:
            robot.unlink()

        # 분류 셀 월드는 sort_cell.sdf에 원래 있는 오류(경사판 bin_chute의 collision·visual 이름이 둘 다 plate)를
        # 그대로 물려받는다. 그 파일은 이 작업 범위 밖이라 고치지 않고, 새 월드가 오류를 더 만들지 않는지만 본다.
        def errors(path):
            done = subprocess.run(["gz", "sdf", "-k", str(path)], capture_output=True, text=True, timeout=60, env=env)
            return sorted(line.split("]", 1)[-1].strip() for line in (done.stdout + done.stderr).splitlines()
                          if "Error" in line)
        self.assertEqual(errors(PALLET_WORLD), errors(SORT_WORLD))


if __name__ == "__main__":
    unittest.main()
