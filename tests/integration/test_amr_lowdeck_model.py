"""이동 로봇 모델(simulation/models/amr_lowdeck) 파일 회귀 시험(4~5주차 C 기능).

SDF 글을 직접 읽어 필수 링크·관절·플러그인·센서와 충돌 모양 수를 확인하고, scripts/amr_sdf.py의 이름공간 사본·브리지 설정을
확인한다. `gz sdf -k` 검사는 gz 명령이 있는 환경(WSL)에서만 돈다. Gazebo는 띄우지 않는다.
"""

import importlib.util
import shutil
import subprocess
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
MODEL_DIR = ROOT / "simulation/models/amr_lowdeck"
SDF = MODEL_DIR / "model.sdf"
WORLD = ROOT / "simulation/worlds/amr_empty.sdf"


def load_helper():
    """scripts/amr_sdf.py를 모듈로 읽는다(scripts는 패키지가 아님)."""
    spec = importlib.util.spec_from_file_location("amr_sdf", ROOT / "scripts/amr_sdf.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def floats(text):
    """공백으로 나뉜 수 글을 실수 목록으로."""
    return [float(v) for v in text.split()]


class AmrLowdeckModel(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = ET.parse(SDF).getroot().find("model")
        cls.helper = load_helper()

    def plugin(self, filename):
        """파일 이름이 같은 플러그인 요소."""
        found = [p for p in self.model.findall("plugin") if p.get("filename") == filename]
        self.assertEqual(len(found), 1, filename)
        return found[0]

    def test_links_and_joints(self):
        """필수 링크 4개와 관절(바퀴 회전 2, 들기 판 프리스매틱 1)이 있다."""
        links = {l.get("name") for l in self.model.findall("link")}
        self.assertEqual(links, {"base_link", "left_wheel", "right_wheel", "lift_link"})
        joints = {j.get("name"): j for j in self.model.findall("joint")}
        self.assertEqual(joints["left_wheel_joint"].get("type"), "revolute")
        self.assertEqual(joints["right_wheel_joint"].get("type"), "revolute")
        lift = joints["lift_joint"]
        self.assertEqual(lift.get("type"), "prismatic")
        self.assertEqual(lift.findtext("child"), "lift_link")
        self.assertEqual(floats(lift.findtext("axis/xyz")), [0, 0, 1])
        self.assertEqual(float(lift.findtext("axis/limit/lower")), 0.0)
        self.assertAlmostEqual(float(lift.findtext("axis/limit/upper")), 0.05)   # #542 r1: 0.03 → 0.05

    def test_collision_shapes_are_few_and_simple(self):
        """충돌 모양은 5개(상자 1·원기둥 2·구 2)이고 메시가 없으며, 들기 판에는 충돌이 없다."""
        shapes = []
        for link in self.model.findall("link"):
            for col in link.findall("collision"):
                shapes.append((link.get("name"), next(iter(col.find("geometry"))).tag))
        self.assertEqual(sorted(s for _, s in shapes), ["box", "cylinder", "cylinder", "sphere", "sphere"])
        self.assertNotIn("lift_link", {l for l, _ in shapes})

    def test_plugins_use_gz_sim_names(self):
        """플러그인은 gz sim 8 이름이고 옛 ignition 이름이 남아 있지 않다."""
        text = SDF.read_text(encoding="utf-8")
        self.assertNotIn("ignition", text)
        drive = self.plugin("gz-sim-diff-drive-system")
        self.assertEqual(drive.get("name"), "gz::sim::systems::DiffDrive")
        self.assertEqual(drive.findtext("left_joint"), "left_wheel_joint")
        self.assertEqual(drive.findtext("right_joint"), "right_wheel_joint")
        self.assertEqual(drive.findtext("child_frame_id"), "base_link")
        self.assertEqual(self.plugin("gz-sim-joint-state-publisher-system").get("name"),
                         "gz::sim::systems::JointStatePublisher")
        lift = self.plugin("gz-sim-joint-position-controller-system")
        self.assertEqual(lift.findtext("joint_name"), "lift_joint")

    def test_lift_gain_holds_loaded_pallet_within_3mm(self):
        """들기 이득 p만으로 들기 판 + 짐 실은 파레트 무게를 3 mm 오차 안에서 받친다(#509 이득 설계, 올림 확인 ±5 mm 안쪽 여유)."""
        lift = self.plugin("gz-sim-joint-position-controller-system")
        p_gain = float(lift.findtext("p_gain"))
        cmd_max = float(lift.findtext("cmd_max"))
        plate = float(self.model.find("link[@name='lift_link']").findtext("inertial/mass"))
        pallet_sdf = ET.parse(ROOT / "simulation/models/pallet_bolt_a/model.sdf").getroot()
        pallet = float(pallet_sdf.find("model/link").findtext("inertial/mass"))
        weight = (plate + pallet) * 9.81
        self.assertGreaterEqual(p_gain * 0.003, weight)
        self.assertGreater(cmd_max, weight)

    def test_wheel_geometry_matches_drive_plugin(self):
        """바퀴 반지름·간격이 구동 플러그인 값과 같다."""
        drive = self.plugin("gz-sim-diff-drive-system")
        wheels = {l.get("name"): l for l in self.model.findall("link") if l.get("name").endswith("_wheel")}
        radius = float(wheels["left_wheel"].findtext("collision/geometry/cylinder/radius"))
        separation = floats(wheels["left_wheel"].findtext("pose"))[1] - floats(wheels["right_wheel"].findtext("pose"))[1]
        self.assertAlmostEqual(radius, float(drive.findtext("wheel_radius")))
        self.assertAlmostEqual(separation, float(drive.findtext("wheel_separation")))

    def test_lidar_inside_front_sees_rail_and_legs(self):
        """라이다는 gpu_lidar, 10 Hz 이하, 몸체 앞쪽 안이고 들기 판 앞 끝보다 앞이며, 레일과 놓인 다리를 함께 보는 높이다."""
        base = self.model.find("link[@name='base_link']")
        lidar = base.find("sensor[@name='lidar']")
        self.assertEqual(lidar.get("type"), "gpu_lidar")
        self.assertLessEqual(float(lidar.findtext("update_rate")), 10)
        x, _, z = floats(lidar.findtext("pose"))[:3]
        body = floats(base.find("collision[@name='body']/geometry/box/size").text)
        self.assertLessEqual(x, body[0] / 2)

        # 내린 들기 판 밑면(0.060)과 같은 높이라도 판 앞 끝(0.18)보다 앞이면 판이 빛줄기를 가리지 않는다(#581)
        lift = self.model.find("link[@name='lift_link']")
        plate_front = floats(lift.findtext("pose"))[0] + floats(lift.find("visual[@name='plate']/geometry/box/size").text)[0] / 2
        self.assertGreater(x, plate_front)

        # 높이: 벨트 받침 레일 아래 끝 0.040 m보다 높고(0.04는 레일을 비스듬히 보면 놓침, DA-17·#581)
        # 놓인 파레트 다리 위 끝 = 밑면 0.085 m보다 낮다(놓인 다리를 봄). A 로봇 실행 상세설계 §4.1 「운반 상태에 따른 감지」 4번
        self.assertGreater(z, 0.040)
        self.assertLess(z, 0.085)

    def test_lidar_visual_at_sensor_height(self):
        """라이다 겉모양 원기둥 가운데 높이가 센서 높이와 같다(높이를 바꿀 때 하나만 바뀌지 않게)."""
        base = self.model.find("link[@name='base_link']")
        sensor_z = floats(base.find("sensor[@name='lidar']").findtext("pose"))[2]
        visual_z = floats(base.find("visual[@name='lidar_visual']").findtext("pose"))[2]
        self.assertAlmostEqual(visual_z, sensor_z)

    def test_sensor_frames_match_helper(self):
        """센서 pose가 launch가 발행하는 고정 TF(amr_sdf.SENSOR_FRAMES)와 같다."""
        base = self.model.find("link[@name='base_link']")
        frames = {f: (x, y, z) for f, x, y, z in self.helper.SENSOR_FRAMES}
        for sensor in base.findall("sensor"):
            frame = sensor.findtext("gz_frame_id")
            self.assertIn(frame, frames)
            self.assertEqual(floats(sensor.findtext("pose"))[:3], list(frames[frame]))

    def test_namespace_prefixes_every_topic(self):
        """이름공간 사본은 모든 Gazebo 토픽에 amr1/을 붙이고 다른 글은 바꾸지 않는다."""
        plain = SDF.read_text(encoding="utf-8")
        spaced = self.helper.namespaced_sdf_text("amr1")
        model = ET.fromstring(spaced).find("model")
        topics = [e.text for e in model.iter() if e.tag in ("topic", "odom_topic", "tf_topic")]
        self.assertEqual(len(topics), len(self.helper.TOPICS))
        self.assertTrue(all(t.startswith("amr1/") for t in topics), topics)
        self.assertEqual(self.helper.namespaced_sdf_text(""), plain)

    def test_joint_state_rate_cap_is_opt_in(self):
        """관절 상태 상한: 기본 0은 글이 그대로, 50이면 JointStatePublisher에만 <update_rate>가 생긴다."""
        base = self.helper.namespaced_sdf_text("amr1")
        self.assertEqual(self.helper.namespaced_sdf_text("amr1", joint_state_rate_hz=0), base)
        self.assertEqual(self.helper.namespaced_sdf_text("amr1", joint_state_rate_hz="0"), base)
        capped = self.helper.namespaced_sdf_text("amr1", joint_state_rate_hz="50")
        model = ET.fromstring(capped).find("model")
        before = {(p.get("name"), ET.tostring(p)) for p in ET.fromstring(base).find("model").iter("plugin")}
        changed = [p for p in model.iter("plugin") if (p.get("name"), ET.tostring(p)) not in before]
        self.assertEqual([p.get("name") for p in changed], ["gz::sim::systems::JointStatePublisher"])
        self.assertEqual(changed[0].findtext("update_rate"), "50")
        self.assertEqual(changed[0].findtext("topic"), "amr1/joint_states")
        # 센서(LiDAR·IMU)·주행·물리 설정은 그대로: 상한 줄 하나 말고는 같은 글
        self.assertEqual(capped.replace("\n      <update_rate>50</update_rate>", "", 1), base)
        with_pallets = self.helper.namespaced_sdf_text("amr1", pallets=["pallet_bolt_a"], joint_state_rate_hz=12.5)
        self.assertEqual(with_pallets.count("<update_rate>12.5</update_rate>"), 1)
        for bad in (-1, "nan", "inf", "abc", None):
            with self.assertRaises(ValueError, msg=bad):
                self.helper.namespaced_sdf_text("amr1", joint_state_rate_hz=bad)

    def test_bridge_covers_required_topics(self):
        """브리지 설정에 cmd_vel·odom·tf·scan·imu·관절 상태·들기 판 명령이 있고 방향이 맞다."""
        ents = {e["ros_topic_name"]: e for e in self.helper.bridge_entries("amr1")}
        self.assertEqual(set(ents), set(self.helper.TOPICS))
        for name in ("cmd_vel", "lift/cmd_pos"):
            self.assertEqual(ents[name]["direction"], "ROS_TO_GZ")
        self.assertTrue(all(e["gz_topic_name"] == "amr1/" + e["ros_topic_name"] for e in ents.values()))
        self.assertIn('gz_topic_name: "amr1/scan"', self.helper.bridge_yaml("amr1"))

    def test_model_config_names_sdf_and_source(self):
        """model.config가 model.sdf를 가리키고 구조 참고 출처(ARNav-bot, MIT)를 적는다."""
        config = ET.parse(MODEL_DIR / "model.config").getroot()
        self.assertEqual(config.findtext("sdf"), "model.sdf")
        self.assertIn("ARNav-bot", config.findtext("description"))
        self.assertIn("MIT", config.findtext("description"))

    @unittest.skipUnless(shutil.which("gz"), "gz 명령 없음")
    def test_gz_sdf_check(self):
        """gz sdf -k가 모델·빈 월드·이름공간 사본을 모두 Valid로 본다."""
        path = Path(self.helper.make_robot_sdf("amr1"))
        try:
            for f in (SDF, WORLD, path):
                done = subprocess.run(["gz", "sdf", "-k", str(f)], capture_output=True, text=True, timeout=60)
                self.assertEqual(done.returncode, 0, done.stdout + done.stderr)
                self.assertIn("Valid", done.stdout)
        finally:
            path.unlink()


if __name__ == "__main__":
    unittest.main()
