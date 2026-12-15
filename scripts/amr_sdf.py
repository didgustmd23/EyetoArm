"""이동 로봇(amr_lowdeck) SDF에 이름공간을 붙인 사본과 ros_gz_bridge 설정을 만든다(4~5주차 C 기능).

amr_ws_ref `amr_bringup/launch/robot_sdf.py`와 같은 방식이다(읽고 다시 씀, 파일 복사 아님).
- Gazebo 쪽 토픽 앞에 `<namespace>/`를 붙인다(예: amr1/cmd_vel, amr1/scan, amr1/lift/cmd_pos).
- TF는 토픽만 `/<namespace>/tf`로 나누고 프레임 이름(odom, base_link, lidar_link, imu_link)은 그대로 둔다.
  여러 대일 때 Nav2를 로봇마다 이름공간 안에서 띄우고 /tf를 그 이름공간의 tf로 바꿔 쓰는 방식을 전제로 한다.
- ROS 쪽 브리지 토픽은 상대 이름이라 브리지 노드를 `<namespace>` 안에서 띄우면 /amr1/cmd_vel처럼 된다.

파레트 붙이기(DetachableJoint, 로봇 실행 상세설계 §4.3): 플러그인 하나가 파레트 하나에 묶이므로(child_model 고정)
파레트 이름 목록을 받아 파레트마다 플러그인을 하나씩 만든다. 토픽은 `<namespace>/pallet/<파레트>/attach|detach|state`이다.
붙이는 방법은 두 가지다(#506 Gazebo 확인 결과에 따라 고름, 보고서 _workspace/506_builder3_report.md).
- `pallet_plugins_xml`: 생성할 때 SDF에 넣는다(`namespaced_sdf_text(..., pallets=...)`).
- `attach_system_request`: 실행 중에 `/world/<월드>/entity/system/add` 서비스로 로봇 모델에 붙인다.
  붙이는 그 순간 관절이 생기므로 도킹한 파레트에만 쓴다. 같은 파레트를 다시 붙일 때는 attach 토픽을 쓴다.
"""
import os
import tempfile
from math import pi
from pathlib import Path

MODEL = Path(__file__).resolve().parent.parent / "simulation" / "models" / "amr_lowdeck" / "model.sdf"
TOPICS = ("cmd_vel", "odom", "tf", "scan", "imu", "joint_states", "lift/cmd_pos")
# 몸체 링크에 붙은 센서 프레임: (이름, x, y, z) — model.sdf 센서 pose와 같아야 한다(시험이 대조함)
SENSOR_FRAMES = (("lidar_link", 0.19, 0.0, 0.06), ("imu_link", 0.0, 0.0, 0.03))
# 파레트 붙이기 플러그인 설정(model.sdf 끝 주석의 예와 같은 값)
PALLET_PARENT_LINK = "lift_link"
PALLET_CHILD_LINK = "link"            # scripts/pallet_sdf.py가 만드는 파레트 링크 이름
PALLET_TOPICS = ("attach", "detach", "state")

# 이동 로봇 RGB-D 카메라(A 결정 12-16, amr_camera:=true일 때만 생성 SDF·다리·TF에 넣음).
# model.sdf에는 넣지 않는다: 월드가 모델을 직접 include하는 경로(amr_empty·창고 월드)와 끈 상태의 생성 SDF가 지금과 같게.
# 자리: 앞 범퍼 위·아래 띠 사이(z 0.03~0.05) 앞면, 라이다 평면(0.06)과 든 파레트 다리 밑(0.05)보다 아래에서 수평으로 본다.
CAMERA_TOPIC = "camera"                       # rgbd_camera가 <topic>/image·/depth_image를 낸다
CAMERA_OPTICAL_FRAME = "amr_cam_optical_frame"
CAMERA_POSE = (0.205, 0.0, 0.04)              # base_link 기준 센서 자리(m), 센서 축은 base_link와 같음(+x 앞)
CAMERA_OPTICAL_RPY = (-pi / 2, 0.0, -pi / 2)  # base_link → 광학 프레임(Z 앞·X 오른쪽·Y 아래) 회전
CAMERA_WIDTH_PX, CAMERA_HEIGHT_PX, CAMERA_RATE_HZ = 640, 480, 15
CAMERA_HFOV_RAD = 1.2
CAMERA_CLIP_M = (0.05, 10.0)                  # 색 영상 clip
DEPTH_RANGE_M = (0.05, 5.0)                   # 깊이 clip이자 중계가 깊이를 색으로 칠하는 범위(밖은 +inf → 가장 먼 색)
CAMERA_STREAMS = {"color": "image", "depth": "depth_image"}   # 대시보드 선택 → 토픽 끝 이름


def pallet_topic(namespace: str, pallet: str, kind: str) -> str:
    """파레트 붙이기 Gazebo 토픽 이름(예: amr1/pallet/pallet_bolt_a/attach). 이름공간이 없으면 pallet/...."""
    if kind not in PALLET_TOPICS:
        raise ValueError(f"unknown pallet topic kind: {kind}")
    if not pallet or "/" in pallet or " " in pallet:
        raise ValueError(f"bad pallet model name: {pallet!r}")
    p = namespace.strip("/") + "/" if namespace.strip("/") else ""
    return f"{p}pallet/{pallet}/{kind}"


def pallet_plugin_inner(namespace: str, pallet: str) -> str:
    """DetachableJoint 플러그인 안쪽 XML(부모 링크·자식 모델·링크·토픽 세 개)."""
    return (f"<parent_link>{PALLET_PARENT_LINK}</parent_link>"
            f"<child_model>{pallet}</child_model>"
            f"<child_link>{PALLET_CHILD_LINK}</child_link>"
            f"<attach_topic>{pallet_topic(namespace, pallet, 'attach')}</attach_topic>"
            f"<detach_topic>{pallet_topic(namespace, pallet, 'detach')}</detach_topic>"
            f"<output_topic>{pallet_topic(namespace, pallet, 'state')}</output_topic>")


def pallet_plugins_xml(namespace: str, pallets) -> str:
    """파레트마다 DetachableJoint 플러그인 요소 하나씩(모델 SDF 안에 넣는 글)."""
    return "".join(f'\n    <plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">'
                   f"{pallet_plugin_inner(namespace, p)}</plugin>" for p in pallets)


def attach_system_request(robot_entity_id: int, namespace: str, pallet: str) -> str:
    """실행 중 붙이기: `gz service -s /world/<월드>/entity/system/add --reqtype gz.msgs.EntityPlugin_V
    --reptype gz.msgs.Boolean --req <이 글>`. 로봇 모델에 파레트 하나의 DetachableJoint를 더한다(더하는 순간 붙음).
    로봇은 엔티티 번호로 준다. Harmonic 8.15에서 이름(`entity { name: ... type: MODEL }`)으로 주면 서비스는 true를 돌려주지만
    플러그인이 「DetachableJoint should be attached to a model entity」로 초기화에 실패했다(#506 Gazebo 확인).
    번호는 `gz model -m <로봇>` 출력의 `Model: [번호]`에서 얻는다(model_entity_id)."""
    if not isinstance(robot_entity_id, int) or isinstance(robot_entity_id, bool) or robot_entity_id <= 0:
        raise ValueError(f"robot entity id must be a positive int: {robot_entity_id!r}")
    inner = pallet_plugin_inner(namespace, pallet).replace('"', '\\"')
    return (f'entity {{ id: {robot_entity_id} }} '
            f'plugins {{ name: "gz::sim::systems::DetachableJoint" filename: "gz-sim-detachable-joint-system" '
            f'innerxml: "{inner}" }}')


def model_entity_id(gz_model_output: str) -> int:
    """`gz model -m <모델>` 출력에서 모델 엔티티 번호를 꺼낸다. 없으면 ValueError."""
    import re
    m = re.search(r"Model: \[(\d+)\]", gz_model_output)
    if not m:
        raise ValueError("no 'Model: [id]' in gz model output")
    return int(m.group(1))


def camera_topic(namespace: str, stream: str = "") -> str:
    """카메라 Gazebo 토픽(앞 / 없음). stream이 없으면 센서 <topic>, 있으면 color·depth 영상 토픽(예: amr1/camera/image)."""
    p = namespace.strip("/") + "/" if namespace.strip("/") else ""
    if not stream:
        return f"{p}{CAMERA_TOPIC}"
    if stream not in CAMERA_STREAMS:
        raise ValueError(f"unknown camera stream: {stream}")
    return f"{p}{CAMERA_TOPIC}/{CAMERA_STREAMS[stream]}"


def camera_sensor_xml(namespace: str) -> str:
    """몸체 링크(base_link)에 넣을 RGB-D 센서와 작은 겉모양 XML. 토픽은 이름공간을 붙인 이름이다."""
    x, y, z = CAMERA_POSE
    near, far = CAMERA_CLIP_M
    depth_near, depth_far = DEPTH_RANGE_M
    return (f'      <!-- 이동 로봇 RGB-D 카메라(amr_camera:=true, scripts/amr_sdf.py가 넣음) -->'
            f'\n      <visual name="camera_visual">'
            f'<pose>{x - 0.0025:.4f} {y} {z} 0 0 0</pose>'
            f'<geometry><box><size>0.01 0.03 0.015</size></box></geometry>'
            f'<material><ambient>0.1 0.1 0.12 1</ambient><diffuse>0.12 0.12 0.14 1</diffuse></material></visual>'
            f'\n      <sensor name="amr_camera" type="rgbd_camera">'
            f'<pose>{x} {y} {z} 0 0 0</pose>'
            f'<always_on>1</always_on>'
            f'<update_rate>{CAMERA_RATE_HZ}</update_rate>'
            f'<topic>{camera_topic(namespace)}</topic>'
            f'<gz_frame_id>{CAMERA_OPTICAL_FRAME}</gz_frame_id>'
            f'<camera><horizontal_fov>{CAMERA_HFOV_RAD}</horizontal_fov>'
            f'<image><width>{CAMERA_WIDTH_PX}</width><height>{CAMERA_HEIGHT_PX}</height><format>R8G8B8</format></image>'
            f'<clip><near>{near}</near><far>{far}</far></clip>'
            f'<depth_camera><clip><near>{depth_near}</near><far>{depth_far}</far></clip></depth_camera></camera>'
            f'</sensor>\n')


def _insert_camera(text: str, namespace: str) -> str:
    """base_link 닫는 태그 바로 앞에 카메라 XML을 넣는다. base_link가 정확히 하나여야 한다."""
    start = text.find('<link name="base_link">')
    if start < 0 or text.count('<link name="base_link">') != 1:
        raise ValueError("model SDF must have exactly one base_link")

    end = text.find("</link>", start)
    if end < 0:
        raise ValueError("base_link is not closed")

    line_start = text.rfind("\n", start, end) + 1   # 닫는 태그 줄 앞(들여쓰기 포함)에 넣는다
    return text[:line_start] + camera_sensor_xml(namespace) + text[line_start:]


def namespaced_sdf_text(namespace: str, base_sdf: Path = MODEL, pallets=(), camera: bool = False) -> str:
    """모델 SDF 글을 읽어 Gazebo 토픽에 이름공간 접두어를 붙인 글을 돌려준다. 빈 이름공간이면 토픽은 그대로.
    pallets(파레트 모델 이름들)가 있으면 파레트마다 DetachableJoint 플러그인을 모델 끝에 넣는다.
    camera가 참이면 base_link에 RGB-D 카메라를 넣는다(거짓이면 넣지 않아 글이 예전과 같다)."""
    text = base_sdf.read_text(encoding="utf-8")
    if namespace:
        p = namespace.strip("/") + "/"
        for tag in ("topic", "odom_topic", "tf_topic"):
            for name in TOPICS:
                text = text.replace(f"<{tag}>{name}</{tag}>", f"<{tag}>{p}{name}</{tag}>")
    if camera:
        text = _insert_camera(text, namespace)
    if pallets:
        if text.count("</model>") != 1:
            raise ValueError("model SDF must have exactly one </model>")
        text = text.replace("</model>", pallet_plugins_xml(namespace, pallets) + "\n  </model>")
    return text


def make_robot_sdf(namespace: str, base_sdf: Path = MODEL, pallets=(), camera: bool = False) -> str:
    """이름공간을 붙인 SDF를 임시 파일로 쓰고 그 경로를 돌려준다(ros_gz_sim create -file 용)."""
    fd, path = tempfile.mkstemp(prefix=f"amr_{namespace.strip('/') or 'robot'}_", suffix=".sdf")
    with os.fdopen(fd, "w", encoding="utf-8") as f:
        f.write(namespaced_sdf_text(namespace, base_sdf, pallets, camera=camera))
    return path


def camera_bridge_entries(namespace: str) -> list[dict]:
    """카메라 다리 항목(parameter_bridge config_file 형식, Gazebo→ROS). 색·깊이 영상 두 개, 이름은 절대 이름.

    항목마다 lazy: true 를 둔다: ROS 쪽 구독자가 없으면 다리가 Gazebo 토픽을 구독하지 않아 Gazebo가 카메라를
    그리지 않는다. 그래서 늘 받는 amr_bridge 설정(bridge_entries)에는 넣지 않는다.
    주의: ros_gz_bridge 1.0.24 는 항목을 실행 인자로 주면 노드 매개변수 lazy 를 무시한다(로그 「Lazy 0」, 12-16 재현).
    lazy 는 config_file YAML 항목에 써야 한다."""
    return [{"ros_topic_name": f"/{camera_topic(namespace, stream)}",
             "gz_topic_name": f"/{camera_topic(namespace, stream)}",
             "ros_type_name": "sensor_msgs/msg/Image", "gz_type_name": "gz.msgs.Image",
             "direction": "GZ_TO_ROS", "lazy": True}
            for stream in CAMERA_STREAMS]


def camera_bridge_yaml(namespace: str) -> str:
    """camera_bridge_entries 를 config_file 형식(YAML 목록) 글로 만든다. lazy 는 따옴표 없는 불 값."""
    lines = []
    for ent in camera_bridge_entries(namespace):
        lines.append(f"- ros_topic_name: \"{ent['ros_topic_name']}\"")
        for key in ("gz_topic_name", "ros_type_name", "gz_type_name", "direction"):
            lines.append(f"  {key}: \"{ent[key]}\"")
        lines.append(f"  lazy: {'true' if ent['lazy'] else 'false'}")
    return "\n".join(lines) + "\n"


def write_camera_bridge_yaml(namespace: str) -> str:
    """카메라 다리 설정을 임시 YAML 파일로 쓰고 경로를 돌려준다.

    늘 받는 다리 YAML·생성 SDF(write_bridge_yaml·make_robot_sdf)와 같이 시스템 임시 폴더에 mkstemp 로 만든다:
    이름이 매번 달라 여러 대·여러 번 실행해도 서로 덮어쓰지 않고, 저장소에 고정 파일이 생기지 않는다."""
    fd, path = tempfile.mkstemp(prefix=f"amr_{namespace.strip('/') or 'robot'}_camera_bridge_", suffix=".yaml")
    with os.fdopen(fd, "w", encoding="utf-8") as f:
        f.write(camera_bridge_yaml(namespace))
    return path


def camera_relay_table(robots) -> str:
    """영상 중계 --amr-cameras 값: [(VDA 일련번호, 이름공간)] → "amr_1=/amr1/camera,amr_2=/amr2/camera"."""
    return ",".join(f"{serial}=/{camera_topic(ns)}" for serial, ns in robots)


def bridge_entries(namespace: str, pallets=()) -> list[dict]:
    """parameter_bridge 설정 목록. ROS 쪽은 상대 이름(노드 이름공간 아래), Gazebo 쪽은 접두어를 붙인 이름.
    pallets가 있으면 파레트마다 attach·detach(ROS→Gazebo, Empty)와 state(Gazebo→ROS, 문자열)를 더한다."""
    p = namespace.strip("/") + "/" if namespace else ""

    def e(ros, gz, rtype, gtype, direction="GZ_TO_ROS"):
        return {"ros_topic_name": ros, "gz_topic_name": p + gz, "ros_type_name": rtype,
                "gz_type_name": gtype, "direction": direction}

    out = [
        e("cmd_vel", "cmd_vel", "geometry_msgs/msg/TwistStamped", "gz.msgs.Twist", "ROS_TO_GZ"),
        e("odom", "odom", "nav_msgs/msg/Odometry", "gz.msgs.Odometry"),
        e("tf", "tf", "tf2_msgs/msg/TFMessage", "gz.msgs.Pose_V"),
        e("scan", "scan", "sensor_msgs/msg/LaserScan", "gz.msgs.LaserScan"),
        e("imu", "imu", "sensor_msgs/msg/Imu", "gz.msgs.IMU"),
        e("joint_states", "joint_states", "sensor_msgs/msg/JointState", "gz.msgs.Model"),
        e("lift/cmd_pos", "lift/cmd_pos", "std_msgs/msg/Float64", "gz.msgs.Double", "ROS_TO_GZ"),
    ]
    for pallet in pallets:
        for kind in PALLET_TOPICS:
            rel = pallet_topic("", pallet, kind)
            if kind == "state":
                out.append(e(rel, rel, "std_msgs/msg/String", "gz.msgs.StringMsg"))
            else:
                out.append(e(rel, rel, "std_msgs/msg/Empty", "gz.msgs.Empty", "ROS_TO_GZ"))
    return out


def bridge_yaml(namespace: str, pallets=()) -> str:
    """bridge_entries를 parameter_bridge config_file 형식(YAML 목록) 글로 만든다(외부 라이브러리 없이)."""
    lines = []
    for ent in bridge_entries(namespace, pallets):
        lines.append(f"- ros_topic_name: \"{ent['ros_topic_name']}\"")
        for key in ("gz_topic_name", "ros_type_name", "gz_type_name", "direction"):
            lines.append(f"  {key}: \"{ent[key]}\"")
    return "\n".join(lines) + "\n"


def write_bridge_yaml(namespace: str, pallets=()) -> str:
    """브리지 설정을 임시 YAML 파일로 쓰고 경로를 돌려준다."""
    fd, path = tempfile.mkstemp(prefix=f"amr_{namespace.strip('/') or 'robot'}_bridge_", suffix=".yaml")
    with os.fdopen(fd, "w", encoding="utf-8") as f:
        f.write(bridge_yaml(namespace, pallets))
    return path
