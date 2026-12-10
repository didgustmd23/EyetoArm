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
import math
import os
import re
import tempfile
from pathlib import Path

MODEL = Path(__file__).resolve().parent.parent / "simulation" / "models" / "amr_lowdeck" / "model.sdf"
TOPICS = ("cmd_vel", "odom", "tf", "scan", "imu", "joint_states", "lift/cmd_pos")
# 몸체 링크에 붙은 센서 프레임: (이름, x, y, z) — model.sdf 센서 pose와 같아야 한다(시험이 대조함)
SENSOR_FRAMES = (("lidar_link", 0.19, 0.0, 0.06), ("imu_link", 0.0, 0.0, 0.03))
# 파레트 붙이기 플러그인 설정(model.sdf 끝 주석의 예와 같은 값)
PALLET_PARENT_LINK = "lift_link"
PALLET_CHILD_LINK = "link"            # scripts/pallet_sdf.py가 만드는 파레트 링크 이름
PALLET_TOPICS = ("attach", "detach", "state")
# 관절 상태 발행 플러그인 블록(주기 상한을 이 블록 안에만 넣는다)
JSP_PLUGIN = re.compile(r'<plugin[^>]*name="gz::sim::systems::JointStatePublisher"[^>]*>.*?</plugin>', re.S)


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


def check_joint_state_rate_hz(value) -> float:
    """관절 상태 발행 주기 상한(Hz) 검사. 0이면 상한 없음(매 물리 단계 발행, 기존 동작). 음수·NaN·무한대는 거절."""
    try:
        hz = float(value)
    except (TypeError, ValueError):
        raise ValueError(f"joint_state_rate_hz는 숫자여야 함: {value!r}") from None
    if not math.isfinite(hz) or hz < 0:
        raise ValueError(f"joint_state_rate_hz는 0 이상 유한한 수여야 함(0 = 상한 없음): {value!r}")
    return hz


def cap_joint_state_rate(text: str, hz) -> str:
    """JointStatePublisher 플러그인에만 `<update_rate>`를 넣는다(Gazebo가 시뮬 시간 기준으로 발행을 거름).
    0이면 글을 그대로 돌려준다. odom·TF·LiDAR·IMU·물리 단계는 건드리지 않는다."""
    hz = check_joint_state_rate_hz(hz)
    if hz == 0:
        return text
    blocks = JSP_PLUGIN.findall(text)
    if len(blocks) != 1:
        raise ValueError(f"model SDF must have exactly one JointStatePublisher plugin, found {len(blocks)}")
    if "<update_rate>" in blocks[0]:
        raise ValueError("JointStatePublisher plugin already has <update_rate>")
    return JSP_PLUGIN.sub(lambda m: m.group(0).replace(
        "</plugin>", f"  <update_rate>{hz:g}</update_rate>\n    </plugin>"), text)


def namespaced_sdf_text(namespace: str, base_sdf: Path = MODEL, pallets=(), joint_state_rate_hz=0.0) -> str:
    """모델 SDF 글을 읽어 Gazebo 토픽에 이름공간 접두어를 붙인 글을 돌려준다. 빈 이름공간이면 토픽은 그대로.
    pallets(파레트 모델 이름들)가 있으면 파레트마다 DetachableJoint 플러그인을 모델 끝에 넣는다.
    joint_state_rate_hz > 0이면 관절 상태 발행 주기에 상한을 둔다(기본 0 = 상한 없음, 기존 글과 같음)."""
    text = base_sdf.read_text(encoding="utf-8")
    if namespace:
        p = namespace.strip("/") + "/"
        for tag in ("topic", "odom_topic", "tf_topic"):
            for name in TOPICS:
                text = text.replace(f"<{tag}>{name}</{tag}>", f"<{tag}>{p}{name}</{tag}>")
    text = cap_joint_state_rate(text, joint_state_rate_hz)
    if pallets:
        if text.count("</model>") != 1:
            raise ValueError("model SDF must have exactly one </model>")
        text = text.replace("</model>", pallet_plugins_xml(namespace, pallets) + "\n  </model>")
    return text


def make_robot_sdf(namespace: str, base_sdf: Path = MODEL, pallets=(), joint_state_rate_hz=0.0) -> str:
    """이름공간을 붙인 SDF를 임시 파일로 쓰고 그 경로를 돌려준다(ros_gz_sim create -file 용)."""
    text = namespaced_sdf_text(namespace, base_sdf, pallets, joint_state_rate_hz)   # 잘못된 값이면 파일을 만들기 전에 거절
    fd, path = tempfile.mkstemp(prefix=f"amr_{namespace.strip('/') or 'robot'}_", suffix=".sdf")
    with os.fdopen(fd, "w", encoding="utf-8") as f:
        f.write(text)
    return path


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
