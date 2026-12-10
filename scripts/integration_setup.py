"""통합 실행(scripts/integration_stack.launch.py)이 시작 전에 만드는 사본 파일과 검사.

ROS 없이 불러 쓸 수 있게 launch 파일과 나눴다(단위시험 tests/unit/test_integration_stack_launch.py).
모든 사본은 실행 폴더(logs/integration_<시각>/)에만 쓰고, 저장소의 원본 파일(B Nav2 설정·D 월드·D 지도·
E 설정·A 이동 로봇 설정)은 고치지 않는다.

- 월드 사본: D 창고 월드에 들어 있는 이동 로봇 include(이름 amr1)를 뺀다. 로봇은 launch가 이름공간 토픽을
  붙여 따로 생성하므로(amr_spawn.launch.py), 월드에 같은 이름이 있으면 생성이 실패한다.
  카메라 주기를 기본(40 Hz)과 다르게 주면 전경 카메라 모델(overview_camera) 사본의 주기를 바꾸고 월드 사본의
  include가 그 사본을 가리키게 한다(팔 카메라 둘은 xacro 인자로 같은 값을 받음). 기본값이면 월드 글은 그대로다.
- 이동 로봇 노드 설정 사본: 창고 판 amr_nodes_warehouse.yaml에 통합 실행 값(MQTT 포트, 도킹 방식, 파레트 이름,
  구역 잠금, 길 그래프 layout 절대 경로)만 덮어쓴다.
- Nav2 설정 사본: B 설정에 전역 keepout 필터, 장애물 스캔 토픽(다리 지우기 필터 출력), AMCL 프로필을 덮어쓴다.
- keepout 필터 서버 설정, 시험용 MQTT 브로커 설정.
- 중앙 에이전트 설정 폴더의 MQTT 포트가 통합 실행 포트와 같은지 확인한다(E 설정은 고치지 않으므로).
"""

from __future__ import annotations

import re
from pathlib import Path

import yaml

# 월드에서 뺄 로봇 include: <include> … <name>이름</name> … </include> 한 덩어리(다른 include를 넘지 않음)
_INCLUDE_RE = r"<include>(?:(?!</include>).)*?<name>\s*{name}\s*</name>(?:(?!</include>).)*?</include>"


def resolve(value: str, root: Path) -> Path:
    """launch 인자 경로를 절대 경로로 바꾼다. 상대 경로는 저장소 최상위(root) 기준."""
    path = Path(str(value).strip()).expanduser()
    return path if path.is_absolute() else Path(root) / path


def require_file(value: str, root: Path, what: str) -> Path:
    """경로를 풀고 파일이 없으면 받은 값·찾아본 경로를 담은 FileNotFoundError를 낸다."""
    if not str(value).strip():
        raise FileNotFoundError(f"{what} 경로가 비어 있습니다")

    path = resolve(value, root)
    if not path.is_file():
        raise FileNotFoundError(f"{what} 파일이 없습니다: 받은 값 {value!r}, 찾아본 경로 {path}")
    return path


def strip_world_model(world_text: str, name: str) -> str:
    """월드 SDF 글에서 이름이 name인 include 하나를 뺀 글을 돌려준다.

    정확히 하나가 아니면(없거나 둘 이상) ValueError를 낸다. 월드가 바뀌어 로봇 include가 없어졌는데
    조용히 넘어가거나, 엉뚱한 덩어리를 지우지 않으려는 것이다.
    """
    pattern = re.compile(_INCLUDE_RE.format(name=re.escape(name)), re.S)
    found = pattern.findall(world_text)
    if len(found) != 1:
        raise ValueError(f"월드에서 이름 {name!r}인 include를 정확히 하나 찾아야 하는데 {len(found)}개를 찾았습니다")

    return pattern.sub(f"<!-- 통합 실행 사본: {name} include 뺌(launch가 이름공간을 붙여 따로 생성) -->", world_text, count=1)


def start_parts(source_text: str) -> list[str]:
    """월드 SDF 글에서 시작 부품(이름이 part_로 시작하는 include) 덩어리들을 순서대로 돌려준다."""
    pattern = re.compile(_INCLUDE_RE.format(name=r"part_\w+"), re.S)
    return [m.group(0) for m in pattern.finditer(source_text)]


def add_start_parts(world_text: str, parts: list[str]) -> str:
    """월드에 part_ 모형이 하나도 없으면 시작 부품을 </world> 바로 앞에 넣은 글을 돌려준다.

    C 공급기(gazebo_part_feeder)는 자세 정보에 part_ 모형이 하나는 보여야 첫 부품을 만든다. 창고 월드에는 시작
    부품이 없어서 그대로 띄우면 부품이 나오지 않는다. 이미 part_ 모형이 있으면 손대지 않는다.
    """
    if re.search(r"<name>\s*part_\w+\s*</name>", world_text):
        return world_text
    if not parts:
        raise ValueError("넣을 시작 부품(part_ include)이 없습니다")

    end = world_text.rfind("</world>")
    if end < 0:
        raise ValueError("월드 SDF에 </world>가 없습니다")
    block = "    <!-- 통합 실행 사본: 공급기 첫 부품용 시작 부품(C 분류 셀 월드와 같은 이름·자리) -->\n"
    block += "".join(f"    {part}\n" for part in parts)
    return world_text[:end] + block + world_text[end:]


# 카메라 주기: 모든 카메라를 같은 주기로 맞춘다(주기가 섞이면 렌더 작업이 오히려 는다, 부하 분석 보고서 5.2절).
# 고를 수 있는 값은 측정한 것만: 40(기본, 이전 값)·20. 둘 다 1 ms로 나누어떨어지고 라이다 10 Hz(100 ms) 격자에 겹친다.
CAMERA_RATES_HZ = (40, 20)
DEFAULT_CAMERA_RATE_HZ = 40
OVERVIEW_MODEL = "overview_camera"
_OVERVIEW_URI_RE = re.compile(r"<uri>\s*model://" + OVERVIEW_MODEL + r"\s*</uri>")
_UPDATE_RATE_RE = re.compile(r"<update_rate>\s*[^<]*?\s*</update_rate>")


def camera_rate(value: str) -> int:
    """launch 인자 camera_rate_hz 글을 정수 Hz로. 고를 수 있는 값(CAMERA_RATES_HZ)이 아니면 ValueError."""
    try:
        rate = float(value)
    except ValueError:
        rate = None
    if rate is None or not rate.is_integer() or int(rate) not in CAMERA_RATES_HZ:
        raise ValueError(f"camera_rate_hz는 {', '.join(map(str, CAMERA_RATES_HZ))} 중 하나여야 합니다: 받은 값 {value!r}")
    return int(rate)


def joint_state_rate(value: str) -> str:
    """launch 인자 amr_joint_state_rate_hz 글을 검사해 그대로 돌려준다(0 = 매 걸음 발행, 이전 동작). 음수·숫자 아님은 ValueError."""
    try:
        rate = float(value)
    except ValueError:
        rate = None
    if rate is None or not rate >= 0 or rate == float("inf"):
        raise ValueError(f"amr_joint_state_rate_hz는 0 이상의 수여야 합니다(0 = 매 걸음): 받은 값 {value!r}")
    return value


def overview_camera_copy(model_dir: Path, out_dir: Path, rate_hz: int) -> Path:
    """전경 카메라 모델 폴더를 out_dir에 복사하면서 센서 주기만 rate_hz로 바꾸고 out_dir를 돌려준다.

    model.sdf에 update_rate가 정확히 하나가 아니면 ValueError(센서가 늘거나 빠졌는데 조용히 넘어가지 않게).
    """
    text = (model_dir / "model.sdf").read_text(encoding="utf-8")
    if len(_UPDATE_RATE_RE.findall(text)) != 1:
        raise ValueError(f"{model_dir / 'model.sdf'}에서 update_rate를 정확히 하나 찾아야 합니다")
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "model.config").write_text((model_dir / "model.config").read_text(encoding="utf-8"), encoding="utf-8")
    (out_dir / "model.sdf").write_text(_UPDATE_RATE_RE.sub(f"<update_rate>{rate_hz}</update_rate>", text),
                                       encoding="utf-8")
    return out_dir


def point_overview_camera(world_text: str, model_dir: Path) -> str:
    """월드 글의 전경 카메라 include(model://overview_camera)를 model_dir(절대 경로) 사본으로 바꾼 글을 돌려준다.

    정확히 하나가 아니면 ValueError(전경 카메라만 기본 주기로 남아 격자가 섞이는 것을 막음).
    """
    if len(_OVERVIEW_URI_RE.findall(world_text)) != 1:
        raise ValueError(f"월드에서 model://{OVERVIEW_MODEL} include를 정확히 하나 찾아야 합니다")
    return _OVERVIEW_URI_RE.sub(f"<uri>{model_dir.resolve()}</uri>", world_text, count=1)


def write_world_copy(world: Path, out: Path, *, strip: str | None = None, parts_from: Path | None = None,
                     overview_model: Path | None = None) -> Path:
    """월드 사본을 out에 쓰고 경로를 돌려준다(strip: 뺄 include 이름, parts_from: 시작 부품을 가져올 월드,
    overview_model: 전경 카메라 include가 가리킬 모델 사본 폴더. None이면 그대로)."""
    text = world.read_text(encoding="utf-8")
    if strip:
        text = strip_world_model(text, strip)
    if parts_from is not None:
        text = add_start_parts(text, start_parts(parts_from.read_text(encoding="utf-8")))
    if overview_model is not None:
        text = point_overview_camera(text, overview_model)

    out.write_text(text, encoding="utf-8")
    return out


def _section(data: dict, key: str) -> dict:
    """노드 설정 YAML에서 key 절의 ros__parameters(없으면 만들어 붙임)."""
    return data.setdefault(key, {}).setdefault("ros__parameters", {})


def amr_params_copy(src: Path, out: Path, *, root: Path, mqtt_port: int, pallets: list[str],
                    dock_mode: str, dock_check: str, zone_lock: bool, route_layout: str = "") -> Path:
    """창고 판 이동 로봇 노드 설정에 통합 실행 값을 덮어쓴 사본을 쓴다.

    route_layout이 비어 있으면 원본의 route_layout_file을 쓰되, 상대 경로면 저장소 최상위 기준 절대 경로로 바꾼다
    (원본은 저장소 최상위에서 띄워야만 파일을 찾는 상대 경로라, 다른 폴더에서 띄워도 되게 함).
    """
    data = yaml.safe_load(src.read_text(encoding="utf-8"))

    # 도킹 방식은 연결부·들기 노드가 같은 값을 써야 해서 원본처럼 모든 노드 공통 절에 둔다
    _section(data, "/**")["dock_mode"] = dock_mode

    conn = _section(data, "/**/vda_connector")
    conn["mqtt_port"] = int(mqtt_port)
    conn["zone_lock_enabled"] = bool(zone_lock)
    layout = route_layout.strip() or str(conn.get("route_layout_file", "") or "")
    if layout:
        conn["route_layout_file"] = str(resolve(layout, root))

    lift = _section(data, "/**/lift")
    lift["pallets"] = list(pallets)
    lift["dock_check"] = dock_check

    out.write_text("# 통합 실행 사본(scripts/integration_stack.launch.py가 만듦). 원본: "
                   f"{src.name}\n" + yaml.safe_dump(data, sort_keys=False, allow_unicode=True), encoding="utf-8")
    return out


def nav2_params_copy(src: Path, out: Path, *, namespace: str, scan_topic: str, keepout: bool,
                     amcl_profile: Path | None) -> Path:
    """B Nav2 설정에 창고 실행 값을 덮어쓴 사본을 쓴다.

    - 지역·전역 비용 지도 장애물 층과 충돌 감시의 스캔 토픽을 scan_topic으로 바꾼다(AMCL은 원래 스캔 그대로).
    - keepout이면 전역 비용 지도에 keepout 필터를 붙인다. 토픽은 절대 이름(/<이름공간>/…)이어야 한다:
      상대 이름은 비용 지도 노드 이름공간(/amr1/global_costmap/…)으로 풀려 필터 정보 서버와 어긋난다.
    - amcl_profile이 있으면 그 YAML의 값으로 AMCL 매개변수를 바꾼다(B 원본에 없는 키면 거부).
    """
    data = yaml.safe_load(src.read_text(encoding="utf-8"))
    ns = namespace.strip("/")

    # 장애물 스캔 토픽: 들어 올린 파레트 다리가 장애물로 잡히지 않게 다리 지우기 필터 출력을 본다
    local = data["local_costmap"]["local_costmap"]["ros__parameters"]
    glob = data["global_costmap"]["global_costmap"]["ros__parameters"]
    local["voxel_layer"]["scan"]["topic"] = scan_topic
    glob["obstacle_layer"]["scan"]["topic"] = scan_topic
    data["collision_monitor"]["ros__parameters"]["scan"]["topic"] = scan_topic

    if keepout:
        glob["filters"] = ["keepout_filter"]
        glob["keepout_filter"] = {"plugin": "nav2_costmap_2d::KeepoutFilter", "enabled": True,
                                  "filter_info_topic": f"/{ns}/costmap_filter_info"}

    if amcl_profile is not None:
        profile = yaml.safe_load(amcl_profile.read_text(encoding="utf-8")) or {}
        amcl = data["amcl"]["ros__parameters"]
        unknown = sorted(k for k in profile if k not in amcl)
        if unknown:
            raise ValueError(f"AMCL 프로필 키 {unknown}가 B Nav2 설정 amcl에 없습니다({amcl_profile})")
        amcl.update(profile)

    out.write_text("# 통합 실행 사본(scripts/integration_stack.launch.py가 만듦). 원본: "
                   f"{src}\n" + yaml.safe_dump(data, sort_keys=False, allow_unicode=True), encoding="utf-8")
    return out


def keepout_server_params(out: Path, *, namespace: str, mask_yaml: Path) -> Path:
    """keepout 마스크 서버·필터 정보 서버·수명 관리자의 설정 파일을 쓴다(노드 이름은 launch와 같게)."""
    ns = namespace.strip("/")
    mask_topic = f"/{ns}/keepout_filter_mask"
    data = {
        f"/{ns}/filter_mask_server": {"ros__parameters": {
            "use_sim_time": True, "frame_id": "map", "topic_name": mask_topic, "yaml_filename": str(mask_yaml)}},
        f"/{ns}/costmap_filter_info_server": {"ros__parameters": {
            "use_sim_time": True, "type": 0, "filter_info_topic": f"/{ns}/costmap_filter_info",
            "mask_topic": mask_topic, "base": 0.0, "multiplier": 1.0}},
        f"/{ns}/lifecycle_manager_filters": {"ros__parameters": {
            "use_sim_time": True, "autostart": True,
            "node_names": ["filter_mask_server", "costmap_filter_info_server"]}},
    }
    out.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    return out


def broker_conf(out: Path, port: int) -> Path:
    """이 PC 안(127.0.0.1)에서만 받는 시험용 MQTT 브로커 설정을 쓴다."""
    out.write_text(f"# 통합 실행 시험 브로커(127.0.0.1만)\nlistener {int(port)} 127.0.0.1\n"
                   "allow_anonymous true\npersistence false\n", encoding="utf-8")
    return out


def agent_mqtt_port(config_dir: Path) -> int:
    """중앙 에이전트 설정 폴더의 agent.yaml mqtt.port."""
    data = yaml.safe_load((config_dir / "agent.yaml").read_text(encoding="utf-8"))
    return int(data["mqtt"]["port"])


def check_agent_port(config_dir: Path, mqtt_port: int) -> None:
    """에이전트 설정의 MQTT 포트가 통합 실행 포트와 다르면 ValueError(E 설정은 launch가 바꾸지 못함)."""
    port = agent_mqtt_port(config_dir)
    if port != int(mqtt_port):
        raise ValueError(f"중앙 에이전트 설정 {config_dir / 'agent.yaml'}의 mqtt.port {port}가 통합 실행 mqtt_port "
                         f"{mqtt_port}와 다릅니다. 같은 포트의 설정 폴더를 agent_config_dir:=로 넘기세요")


def parse_names(text: str) -> list[str]:
    """쉼표로 나눈 이름 목록(빈 칸 제거)."""
    return [p.strip() for p in str(text).split(",") if p.strip()]
