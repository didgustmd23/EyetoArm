"""이동 로봇 카메라(A 결정 12-16) 모델·다리·launch 시험.

- amr_camera:=true면 생성 SDF base_link에 RGB-D 카메라 하나, 색·깊이 lazy 다리 노드 하나, 광학 프레임 고정 TF 하나가 더해진다.
- lazy 다리는 config_file YAML 항목마다 lazy: true 로 띄운다(실행 인자 방식은 ros_gz_bridge 1.0.24 가 lazy 를 무시함, 12-16 재현).
- 기본 false면 생성 SDF·다리·TF·중계 명령이 예전과 같다.
앞부분(모델 SDF)은 ROS 없이 돈다. launch 부분은 ROS launch 패키지가 없으면 건너뛴다(건너뜀은 미검증으로 보고).
"""
import importlib.util
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_integration_stack_launch as base  # noqa: E402  (launch 모듈·인자 도우미를 같이 씀)
from test_752b_sim_time_args import _flat_params  # noqa: E402

_ROOT = base._ROOT
_SPEC = importlib.util.spec_from_file_location("amr_sdf_camera_under_test", _ROOT / "scripts" / "amr_sdf.py")
amr_sdf = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(amr_sdf)


def _model(text):
    """SDF 글에서 <model> 요소."""
    return ET.fromstring(text).find("model")


def _sensors(model):
    """{센서 이름: (붙은 링크, 센서 요소)}."""
    return {sensor.get("name"): (link.get("name"), sensor)
            for link in model.findall("link") for sensor in link.findall("sensor")}


# ── 모델 SDF(ROS 없이) ─────────────────────────────────────────────

@pytest.mark.parametrize("ns", ["", "amr1", "amr2"])
def test_camera_off_text_is_unchanged(ns):
    """camera 거짓(기본)은 예전 호출과 글이 같고 카메라 글이 없다. model.sdf 원본에도 카메라가 없다."""
    plain = amr_sdf.namespaced_sdf_text(ns)

    assert amr_sdf.namespaced_sdf_text(ns, camera=False) == plain
    assert "rgbd_camera" not in plain and "amr_camera" not in plain
    assert "rgbd_camera" not in amr_sdf.MODEL.read_text(encoding="utf-8")


def test_camera_on_adds_one_rgbd_sensor_on_base_link():
    """camera 참이면 base_link에 rgbd_camera 하나(640×480·15 Hz·자리·이름공간 토픽·광학 프레임 이름)가 더해진다."""
    model = _model(amr_sdf.namespaced_sdf_text("amr1", camera=True))
    sensors = _sensors(model)

    link, cam = sensors["amr_camera"]
    assert link == "base_link" and cam.get("type") == "rgbd_camera"
    assert [s.get("type") for _l, s in sensors.values()].count("rgbd_camera") == 1
    assert cam.findtext("topic") == "amr1/camera" and cam.findtext("gz_frame_id") == "amr_cam_optical_frame"
    assert cam.findtext("update_rate") == "15"
    assert (cam.findtext("camera/image/width"), cam.findtext("camera/image/height")) == ("640", "480")
    assert [float(v) for v in cam.findtext("pose").split()] == [0.205, 0.0, 0.04, 0.0, 0.0, 0.0]
    assert float(cam.findtext("camera/depth_camera/clip/near")) == amr_sdf.DEPTH_RANGE_M[0]
    assert float(cam.findtext("camera/depth_camera/clip/far")) == amr_sdf.DEPTH_RANGE_M[1]


def test_camera_on_keeps_lidar_imu_and_everything_else():
    """카메라를 넣어도 라이다·IMU 센서와 다른 링크·관절·플러그인 글은 그대로다(더한 줄만 다르다)."""
    off, on = amr_sdf.namespaced_sdf_text("amr1"), amr_sdf.namespaced_sdf_text("amr1", camera=True)
    s_off, s_on = _sensors(_model(off)), _sensors(_model(on))

    assert set(s_on) - set(s_off) == {"amr_camera"}
    for name, (link, sensor) in s_off.items():
        assert s_on[name][0] == link
        sensor.tail = s_on[name][1].tail = None   # 뒤따르는 빈칸(다음 요소 들여쓰기)은 비교하지 않는다
        assert ET.tostring(s_on[name][1]) == ET.tostring(sensor)

    added = [line for line in on.splitlines() if line not in off.splitlines()]
    assert len(on.splitlines()) - len(off.splitlines()) == len(added) == 3
    assert "".join(line for line in on.splitlines(keepends=True) if line.rstrip("\n") not in added) == off


def test_camera_sits_in_front_of_bumper_below_lidar_and_pallet():
    """카메라 자리는 앞 범퍼 앞면(x 0.20) 바로 앞, 라이다 평면(0.06)·든 파레트 밑(0.05)보다 아래다."""
    x, y, z = amr_sdf.CAMERA_POSE
    lidar_z = next(z0 for frame, _x, _y, z0 in amr_sdf.SENSOR_FRAMES if frame == "lidar_link")

    assert 0.20 <= x <= 0.21 and y == 0.0
    assert 0.03 <= z < 0.05 < lidar_z
    assert amr_sdf.CAMERA_OPTICAL_RPY == (-math.pi / 2, 0.0, -math.pi / 2)


def test_camera_on_works_with_pallet_plugins():
    """파레트 플러그인과 함께 넣어도 카메라 하나, 플러그인 수는 그대로다."""
    pallets = ["pallet_p1", "pallet_p2"]
    off = amr_sdf.namespaced_sdf_text("amr2", pallets=pallets)
    on = amr_sdf.namespaced_sdf_text("amr2", pallets=pallets, camera=True)

    assert on.count("<sensor name=\"amr_camera\"") == 1 and on.count("<plugin") == off.count("<plugin")
    assert _sensors(_model(on))["amr_camera"][1].findtext("topic") == "amr2/camera"


def test_insert_rejects_model_without_single_base_link(tmp_path):
    """base_link가 없거나 둘이면 카메라를 넣지 않고 멈춘다."""
    bad = tmp_path / "bad.sdf"
    bad.write_text("<sdf><model name='m'><link name='x'></link></model></sdf>", encoding="utf-8")

    with pytest.raises(ValueError, match="base_link"):
        amr_sdf.namespaced_sdf_text("amr1", base_sdf=bad, camera=True)


def _camera_entry(topic):
    """기대하는 카메라 다리 YAML 항목 하나(Gazebo→ROS, 같은 절대 이름, lazy 참)."""
    return {"ros_topic_name": topic, "gz_topic_name": topic, "ros_type_name": "sensor_msgs/msg/Image",
            "gz_type_name": "gz.msgs.Image", "direction": "GZ_TO_ROS", "lazy": True}


def test_camera_bridge_yaml_entries_are_lazy():
    """카메라 다리 YAML은 색·깊이 두 항목이고 항목마다 토픽·형식·방향이 맞고 lazy: true(불 값)다."""
    yaml = pytest.importorskip("yaml")
    expected = [_camera_entry("/amr1/camera/image"), _camera_entry("/amr1/camera/depth_image")]

    assert amr_sdf.camera_bridge_entries("amr1") == expected
    assert yaml.safe_load(amr_sdf.camera_bridge_yaml("amr1")) == expected
    assert amr_sdf.camera_bridge_yaml("amr1").count("  lazy: true\n") == 2
    assert not hasattr(amr_sdf, "camera_bridge_args")


def test_camera_bridge_yaml_files_do_not_overwrite(monkeypatch, tmp_path):
    """임시 폴더에 쓰는 카메라 다리 YAML은 로봇마다·실행마다 다른 파일이라 서로 덮어쓰지 않는다."""
    yaml = pytest.importorskip("yaml")
    monkeypatch.setattr(amr_sdf.tempfile, "tempdir", str(tmp_path))

    paths = [amr_sdf.write_camera_bridge_yaml(ns) for ns in ("amr1", "amr2", "amr1")]

    assert len(set(paths)) == 3
    assert all(Path(p).parent == tmp_path and Path(p).suffix == ".yaml" for p in paths)
    loaded = [yaml.safe_load(Path(p).read_text(encoding="utf-8")) for p in paths]
    assert loaded[0] == loaded[2] == amr_sdf.camera_bridge_entries("amr1")
    assert loaded[1] == [_camera_entry("/amr2/camera/image"), _camera_entry("/amr2/camera/depth_image")]


def test_camera_relay_table_and_topics():
    """중계 표는 일련번호=카메라 토픽이고, 늘 받는 다리에는 카메라 항목이 없다."""
    assert amr_sdf.camera_relay_table([("amr_1", "amr1"), ("amr_2", "amr2")]) == "amr_1=/amr1/camera,amr_2=/amr2/camera"
    assert all("camera" not in e["gz_topic_name"] for e in amr_sdf.bridge_entries("amr1", ["pallet_p1"]))
    with pytest.raises(ValueError):
        amr_sdf.camera_topic("amr1", "infrared")


# ── amr_spawn.launch.py(ROS launch 필요) ─────────────────────────────

def _spawn_nodes(monkeypatch, tmp_path, **values):
    """amr_spawn robot()이 만드는 노드와 make_robot_sdf 호출 인자 목록."""
    launch, _ = base._ros()
    spawn = base._load("amr_spawn_camera_under_test", _ROOT / "scripts" / "amr_spawn.launch.py")
    calls, camera_yaml = [], []

    def fake_camera_yaml(ns):
        """카메라 다리 YAML을 tmp_path에 쓰고 이름공간을 남긴다."""
        camera_yaml.append(ns)
        path = tmp_path / f"camera_{ns}_{len(camera_yaml)}.yaml"
        path.write_text(spawn.amr_sdf.camera_bridge_yaml(ns), encoding="utf-8")
        return str(path)

    def fake_sdf(ns, pallets=(), **kwargs):
        """임시 SDF를 만들지 않고 호출 인자만 남긴다."""
        calls.append((ns, tuple(pallets), kwargs))
        return str(tmp_path / "r.sdf")

    monkeypatch.setattr(spawn.amr_sdf, "make_robot_sdf", fake_sdf)
    monkeypatch.setattr(spawn.amr_sdf, "write_bridge_yaml", lambda ns, pallets: str(tmp_path / "b.yaml"))
    monkeypatch.setattr(spawn.amr_sdf, "write_camera_bridge_yaml", fake_camera_yaml)
    context = launch.LaunchContext()
    context.launch_configurations.update({"namespace": "amr1", "world_name": "w", "pallets": "",
                                          "pallet_plugins_in_sdf": "false", "x": "0", "y": "0", "yaw": "0",
                                          "bridge_sim_time": "false", "static_tf_sim_time": "false", **values})
    nodes = spawn.robot(context)
    calls.append(("camera_yaml", tuple(camera_yaml), {}))
    return spawn, nodes, calls


def _node_summary(node):
    """비교용 노드 요약(실행 파일·이름·이름공간·인자·매개변수)."""
    args = [base._text(a) for a in node._Node__arguments or ()]
    return (node.node_executable, base._text(node._Node__node_name or ""), base._text(node._Node__node_namespace or ""),
            args, _flat_params(node))


def test_spawn_declares_amr_camera_default_false():
    """amr_spawn은 amr_camera를 기본 false로 선언한다."""
    _, acts = base._ros()
    spawn = base._load("amr_spawn_camera_decl", _ROOT / "scripts" / "amr_spawn.launch.py")
    declared = {e.name: base._text(e.default_value) for e in spawn.generate_launch_description().entities
                if isinstance(e, acts.DeclareLaunchArgument)}

    assert declared["amr_camera"] == "false"


def test_spawn_camera_off_or_missing_is_previous_set(monkeypatch, tmp_path):
    """amr_camera 없음·false: 예전과 같은 노드 묶음(생성·다리 하나·센서 TF), SDF는 camera 인자 없이 부른다."""
    _, missing, calls_missing = _spawn_nodes(monkeypatch, tmp_path)
    spawn, off, calls_off = _spawn_nodes(monkeypatch, tmp_path, amr_camera="false")

    assert calls_missing == calls_off == [("amr1", (), {}), ("camera_yaml", (), {})]
    assert [_node_summary(n) for n in missing] == [_node_summary(n) for n in off]
    assert [n.node_executable for n in off].count("parameter_bridge") == 1
    assert len(off) == 2 + len(spawn.amr_sdf.SENSOR_FRAMES)
    assert not any("amr_cam" in str(_node_summary(n)) or "/camera/" in str(_node_summary(n)) for n in off)


def test_spawn_camera_on_adds_lazy_bridge_and_optical_tf(monkeypatch, tmp_path):
    """amr_camera:=true: SDF에 카메라, 늘 받는 다리는 그대로, YAML lazy 카메라 다리 하나와 광학 프레임 TF 하나가 더해진다."""
    yaml = pytest.importorskip("yaml")
    spawn, on, calls = _spawn_nodes(monkeypatch, tmp_path, amr_camera="true")
    _, off, _ = _spawn_nodes(monkeypatch, tmp_path, amr_camera="false")

    assert calls == [("amr1", (), {"camera": True}), ("camera_yaml", ("amr1",), {})]
    assert [_node_summary(n) for n in on[:len(off)]] == [_node_summary(n) for n in off]

    bridge, tf = on[len(off):]
    name, ns, args, params = _node_summary(bridge)[1:]
    assert (bridge.node_executable, name, ns) == ("parameter_bridge", "amr_camera_bridge", "amr1")
    assert args == []
    assert "lazy" not in params and params["use_sim_time"] is False
    assert yaml.safe_load(Path(params["config_file"]).read_text(encoding="utf-8")) == [
        _camera_entry("/amr1/camera/image"), _camera_entry("/amr1/camera/depth_image")]

    tf_args = _node_summary(tf)[3]
    assert tf.node_executable == "static_transform_publisher"
    assert tf_args[tf_args.index("--child-frame-id") + 1] == "amr_cam_optical_frame"
    assert tf_args[tf_args.index("--frame-id") + 1] == "base_link"
    assert [float(tf_args[tf_args.index(k) + 1]) for k in ("--x", "--z", "--roll", "--yaw")] == [
        0.205, 0.04, -math.pi / 2, -math.pi / 2]


def test_spawn_rejects_bad_camera_value(monkeypatch, tmp_path):
    """amr_camera 오타는 조용히 끄지 않고 오류로 멈춘다."""
    from launch.conditions import InvalidConditionExpressionError

    with pytest.raises(InvalidConditionExpressionError):
        _spawn_nodes(monkeypatch, tmp_path, amr_camera="yes please")


# ── integration_stack·c_stack(ROS launch 필요) ───────────────────────

def _spawn_and_cstack(tmp_path, **overrides):
    """통합 계획에서 (c_stack 인자, [amr_spawn 인자…])."""
    mod = base._launch_module()
    _, acts = base._ros()
    actions = mod.plan(base._context(mod, **overrides), tmp_path)
    spawns = []
    for action in base._after_world_actions(actions):
        if isinstance(action, acts.GroupAction):
            for inner in action.get_sub_entities():
                if (isinstance(inner, acts.IncludeLaunchDescription)
                        and "amr_spawn" in base._text(inner.launch_description_source._LaunchDescriptionSource__location)):
                    spawns.append({base._text(k): base._text(v) for k, v in inner.launch_arguments})
    return base._includes(actions)["c_stack.launch.py"], spawns


def test_integration_default_keeps_camera_off(tmp_path):
    """통합 기본값: amr_camera false를 이동 로봇 생성에 넘기고, 중계 표는 비운다."""
    c, spawns = _spawn_and_cstack(tmp_path)

    assert dict((n, d) for n, d, _t in base._launch_module().ARGUMENTS)["amr_camera"] == "false"
    assert [s["amr_camera"] for s in spawns] == ["false"]
    assert c["relay_amr_cameras"] == ""


def test_integration_camera_on_with_two_robots(tmp_path):
    """amr_camera:=true·2대: 로봇마다 카메라를 켜고 중계 표에 두 대를 일련번호로 넣는다."""
    c, spawns = _spawn_and_cstack(tmp_path, amr_camera="true", amr_count="2")

    assert [(s["namespace"], s["amr_camera"]) for s in spawns] == [("amr1", "true"), ("amr2", "true")]
    assert c["relay_amr_cameras"] == "amr_1=/amr1/camera,amr_2=/amr2/camera"


def test_integration_camera_without_amr_has_empty_table_and_typo_stops(tmp_path):
    """amr:=false면 카메라를 켜도 중계 표가 비고, amr_camera 오타는 amr:=false여도 멈춘다."""
    from launch.conditions import InvalidConditionExpressionError

    c, spawns = _spawn_and_cstack(tmp_path, amr="false", amr_camera="true")
    assert spawns == [] and c["relay_amr_cameras"] == ""

    mod = base._launch_module()
    with pytest.raises(InvalidConditionExpressionError):
        mod.plan(base._context(mod, amr="false", amr_camera="maybe"), tmp_path)


def test_c_stack_relay_command_unchanged_and_table_goes_by_env():
    """c_stack: 중계 명령은 예전 그대로(--aux-cameras만)이고, 카메라 표는 환경 변수 ETV_AMR_CAMERAS(기본 빈 값)로 간다."""
    launch, acts = base._ros()
    pytest.importorskip("ament_index_python.packages")
    c_stack = base._load("c_stack_amr_camera_under_test", _ROOT / "scripts" / "c_stack.launch.py")
    entities = c_stack.generate_launch_description().entities

    declared = {e.name: base._text(e.default_value) for e in entities if isinstance(e, acts.DeclareLaunchArgument)}
    assert declared["relay_amr_cameras"] == ""

    relay = [e for e in entities if isinstance(e, acts.ExecuteProcess)
             and any("display_relay" in base._text(part) for part in e.cmd)]
    assert len(relay) == 1
    context = launch.LaunchContext()
    context.launch_configurations.update({"relay_aux_cameras": "on-demand", "relay_amr_cameras": ""})
    cmd = ["".join(sub.perform(context) for sub in part) for part in relay[0].cmd]
    env = {"".join(s.perform(context) for s in k): "".join(s.perform(context) for s in v)
           for k, v in relay[0].additional_env}
    assert cmd[1:] == ["--aux-cameras", "on-demand"]
    assert env == {"ETV_AMR_CAMERAS": ""}
