"""통합 실행(scripts/integration_stack.launch.py)이 시작 전에 만드는 사본 파일과 검사.

ROS 없이 불러 쓸 수 있게 launch 파일과 나눴다(단위시험 tests/unit/test_integration_stack_launch.py).
모든 사본은 실행 폴더(logs/integration_<시각>/)에만 쓰고, 저장소의 원본 파일(B Nav2 설정·D 월드·D 지도·
E 설정·A 이동 로봇 설정)은 고치지 않는다.

- 월드 사본: D 창고 월드에 들어 있는 이동 로봇 include(이름 amr1)를 뺀다. 로봇은 launch가 이름공간 토픽을
  붙여 따로 생성하므로(amr_spawn.launch.py), 월드에 같은 이름이 있으면 생성이 실패한다.
  #752 부하 줄이기용 그림자 끄기·물리 걸음 바꾸기도 사본에서만 한다(기본값이면 글을 바꾸지 않음).
- 이동 로봇 노드 설정 사본: 창고 판 amr_nodes_warehouse.yaml에 통합 실행 값(MQTT 포트, 도킹 방식, 파레트 이름,
  구역 잠금, 길 그래프 layout 절대 경로)만 덮어쓴다.
- Nav2 설정 사본: B 설정에 전역 keepout 필터, 장애물 스캔 토픽(다리 지우기 필터 출력), AMCL 프로필을 덮어쓴다.
- keepout 필터 서버 설정, 시험용 MQTT 브로커 설정.
- 중앙 에이전트 설정 폴더의 MQTT 포트가 통합 실행 포트와 같은지 확인한다(E 설정은 고치지 않으므로).
- 이동 로봇 두 대(#746): 둘째 로봇(amr2)은 노드 설정 사본의 VDA 일련번호만 amr_2로 바꾸고, E 설정 폴더는 실행 폴더에
  통째로 복사해 amr.serials만 [amr_1, amr_2]로 바꾼다(slots.yaml layout_file은 절대 경로로).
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


# #752 물리 걸음 인자의 허용 범위(ms). 0.5 미만은 지금보다 무겁기만 하고, 10 넘으면 잡기 접촉이 깨질 것이 뻔하다
SIM_STEP_MS_RANGE = (0.5, 10.0)
DEFAULT_SIM_STEP_MS = 1.0


def parse_sim_step_ms(value) -> float:
    """launch 인자 sim_step_ms를 숫자로 바꾼다. 숫자가 아니거나 범위 밖이면 ValueError(오타로 조용히 기본값이 되지 않게)."""
    try:
        step = float(str(value).strip())
    except ValueError:
        raise ValueError(f"sim_step_ms는 숫자여야 합니다: {value!r}") from None

    low, high = SIM_STEP_MS_RANGE
    if not low <= step <= high:
        raise ValueError(f"sim_step_ms {step}는 {low}~{high} ms 범위여야 합니다")
    return step


# #754 물리 접촉 수 상한 인자. 0 = 넣지 않음(지금 동작 그대로). 근거: 서버 단독 벨트 측정에서 4로 실시간 비율 0.712→0.784.
# 2는 너트가 벨트를 뚫고 떨어져 쓰지 못했다. 부품 모델마다 <max_contacts>를 넣는 방법은 dartsim이 무시해서 월드
# <physics>에 넣는다. 위쪽 한도는 오타(예: 400) 막기용
SIM_MAX_CONTACTS_RANGE = (1, 100)
DEFAULT_SIM_MAX_CONTACTS = 0


def parse_sim_max_contacts(value) -> int:
    """launch 인자 sim_max_contacts를 정수로 바꾼다. 0은 넣지 않음, 그 밖에는 범위 안 정수만(오타가 조용히 기본값이 되지 않게)."""
    text = str(value).strip()
    try:
        count = int(text)
    except ValueError:
        raise ValueError(f"sim_max_contacts는 정수여야 합니다: {value!r}") from None

    low, high = SIM_MAX_CONTACTS_RANGE
    if count != DEFAULT_SIM_MAX_CONTACTS and not low <= count <= high:
        raise ValueError(f"sim_max_contacts {count}는 0(넣지 않음) 또는 {low}~{high} 범위여야 합니다")
    return count


def apply_sim_options(world_text: str, *, shadows: bool = True, step_ms: float = DEFAULT_SIM_STEP_MS,
                      max_contacts: int = DEFAULT_SIM_MAX_CONTACTS) -> str:
    """#752·#754 부하 줄이기: 그림자·물리 걸음·접촉 수 상한을 바꾼 월드 글을 돌려준다. 기본값이면 글을 그대로 돌려준다.

    - shadows=False: 모든 <light>의 <cast_shadows>를 false로 바꾼다. 카메라마다 그림자 그리기가 빠진다.
    - step_ms: <physics>의 <max_step_size>를 step_ms/1000 s로 바꾼다. <real_time_update_rate>가 있으면 1000/step_ms로
      맞춘다(gz-sim은 걸음 주기를 max_step_size ÷ real_time_factor로 정하므로, 없으면 넣지 않는다).
    - max_contacts>0: <physics>에 <max_contacts>N</max_contacts>를 넣는다(이미 있으면 그 값을 바꾼다).
    바꿀 곳이 하나도 없으면 ValueError를 낸다. 월드가 바뀌어 인자가 조용히 먹히지 않는 것을 막으려는 것이다.
    """
    text = world_text

    # 1) 그림자: <light> 덩어리 안의 cast_shadows만 고친다(모델 visual의 cast_shadows는 건드리지 않음)
    if not shadows:
        lights = re.findall(r"<light\b.*?</light>", text, re.S)
        if not any(re.search(r"<cast_shadows>\s*(true|1)\s*</cast_shadows>", block) for block in lights):
            raise ValueError("그림자를 끌 <light><cast_shadows>true</cast_shadows>가 월드에 없습니다")

        def no_shadow(match: re.Match) -> str:
            return re.sub(r"<cast_shadows>\s*(true|1)\s*</cast_shadows>", "<cast_shadows>false</cast_shadows>",
                          match.group(0))

        text = re.sub(r"<light\b.*?</light>", no_shadow, text, flags=re.S)

    # 2) 물리 걸음: 기본값(1 ms)이면 손대지 않는다
    if step_ms != DEFAULT_SIM_STEP_MS:
        step_ms = parse_sim_step_ms(step_ms)
        found = re.findall(r"<max_step_size>[^<]*</max_step_size>", text)
        if len(found) != 1:
            raise ValueError(f"월드에서 <max_step_size>를 정확히 하나 찾아야 하는데 {len(found)}개를 찾았습니다")

        text = text.replace(found[0], f"<max_step_size>{step_ms / 1000:g}</max_step_size>")
        text = re.sub(r"<real_time_update_rate>[^<]*</real_time_update_rate>",
                      f"<real_time_update_rate>{1000 / step_ms:g}</real_time_update_rate>", text)

    # 3) 접촉 수 상한: 0(기본)이면 손대지 않는다. <physics> 덩어리가 정확히 하나여야 한다
    if max_contacts != DEFAULT_SIM_MAX_CONTACTS:
        max_contacts = parse_sim_max_contacts(max_contacts)
        blocks = re.findall(r"<physics\b[^>]*>.*?</physics>", text, re.S)
        if len(blocks) != 1:
            raise ValueError(f"월드에서 <physics>를 정확히 하나 찾아야 하는데 {len(blocks)}개를 찾았습니다")

        old = blocks[0]
        tag = f"<max_contacts>{max_contacts}</max_contacts>"
        if re.search(r"<max_contacts>[^<]*</max_contacts>", old):
            new = re.sub(r"<max_contacts>[^<]*</max_contacts>", tag, old)
        else:
            new = re.sub(r"(<physics\b[^>]*>)", lambda m: f"{m.group(1)}\n      {tag}", old, count=1)
        text = text.replace(old, new)

    return text


def write_world_copy(world: Path, out: Path, *, strip: str | None = None, parts_from: Path | None = None,
                     shadows: bool = True, step_ms: float = DEFAULT_SIM_STEP_MS,
                     max_contacts: int = DEFAULT_SIM_MAX_CONTACTS) -> Path:
    """월드 사본을 out에 쓰고 경로를 돌려준다.

    strip: 뺄 include 이름, parts_from: 시작 부품을 가져올 월드,
    shadows·step_ms·max_contacts: #752·#754 부하 줄이기 옵션(apply_sim_options).
    """
    text = world.read_text(encoding="utf-8")
    if strip:
        text = strip_world_model(text, strip)
    if parts_from is not None:
        text = add_start_parts(text, start_parts(parts_from.read_text(encoding="utf-8")))
    text = apply_sim_options(text, shadows=shadows, step_ms=step_ms, max_contacts=max_contacts)

    out.write_text(text, encoding="utf-8")
    return out


def _section(data: dict, key: str) -> dict:
    """노드 설정 YAML에서 key 절의 ros__parameters(없으면 만들어 붙임)."""
    return data.setdefault(key, {}).setdefault("ros__parameters", {})


def amr_params_copy(src: Path, out: Path, *, root: Path, mqtt_port: int, pallets: list[str],
                    dock_mode: str, dock_check: str, zone_lock: bool, route_layout: str = "",
                    serial: str = "") -> Path:
    """창고 판 이동 로봇 노드 설정에 통합 실행 값을 덮어쓴 사본을 쓴다.

    route_layout이 비어 있으면 원본의 route_layout_file을 쓰되, 상대 경로면 저장소 최상위 기준 절대 경로로 바꾼다
    (원본은 저장소 최상위에서 띄워야만 파일을 찾는 상대 경로라, 다른 폴더에서 띄워도 되게 함).
    serial이 있으면 연결부 VDA 일련번호(MQTT 토픽 vda5050/v3/eyetoarm/<serial>/…)를 그 값으로 바꾼다(#746 둘째 로봇).
    비어 있으면 원본 값(amr_1) 그대로.
    """
    data = yaml.safe_load(src.read_text(encoding="utf-8"))

    # 도킹 방식은 연결부·들기 노드가 같은 값을 써야 해서 원본처럼 모든 노드 공통 절에 둔다
    _section(data, "/**")["dock_mode"] = dock_mode

    conn = _section(data, "/**/vda_connector")
    conn["mqtt_port"] = int(mqtt_port)
    conn["zone_lock_enabled"] = bool(zone_lock)
    if serial.strip():
        conn["serial_number"] = serial.strip()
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
            "node_names": ["filter_mask_server", "costmap_filter_info_server"],
            # BA-23: 기본 4 s(벽시계)면 낮은 RTF에서 bond가 끊겨 keepout 지도가 사라진다. Nav2 쪽 관리자와 같은 30 s
            "bond_timeout": 30.0}},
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


def agent_config_copy(src_dir: Path, out_dir: Path, *, serials: list[str]) -> Path:
    """E 설정 폴더 사본을 out_dir에 만들고 경로를 돌려준다(#746 이동 로봇 두 대, E 원본은 그대로).

    agent.yaml·slots.yaml·thresholds.yaml 셋을 복사하되 두 곳만 바꾼다.
    - agent.yaml amr.serials = serials(E는 이 목록의 로봇에만 작업을 준다).
    - slots.yaml layout_file이 상대 경로면 절대 경로로: E는 설정 폴더에서 위로 올라가며 찾는데(config.find_layout),
      사본 폴더(logs/…)에서는 원본 폴더 기준으로 찾던 파일을 못 찾을 수 있다. 원본 폴더 기준으로 같은 규칙으로 찾는다.
    serials가 비었거나 이름이 겹치면 ValueError.
    """
    names = [s.strip() for s in serials]
    if not names or any(not s for s in names) or len(set(names)) != len(names):
        raise ValueError(f"이동 로봇 일련번호 목록이 비었거나 겹칩니다: {serials}")

    out_dir.mkdir(parents=True, exist_ok=True)
    head = f"# 통합 실행 사본(scripts/integration_stack.launch.py가 만듦). 원본: {src_dir}\n"

    # 1) agent.yaml: 일련번호 목록만 바꾼다
    agent = yaml.safe_load((src_dir / "agent.yaml").read_text(encoding="utf-8"))
    agent["amr"]["serials"] = names
    (out_dir / "agent.yaml").write_text(head + yaml.safe_dump(agent, sort_keys=False, allow_unicode=True),
                                        encoding="utf-8")

    # 2) slots.yaml: layout_file을 원본 폴더 기준으로 찾아 절대 경로로
    slots = yaml.safe_load((src_dir / "slots.yaml").read_text(encoding="utf-8"))
    rel = Path(str(slots.get("layout_file", "") or ""))
    if str(rel) and not rel.is_absolute():
        here = src_dir.resolve()
        found = next((d / rel for d in (here, *here.parents) if (d / rel).exists()), None)
        if found is None:
            raise FileNotFoundError(f"E slots.yaml layout_file {rel}을 {src_dir}에서 위로 찾지 못했습니다")
        slots["layout_file"] = str(found)
    (out_dir / "slots.yaml").write_text(head + yaml.safe_dump(slots, sort_keys=False, allow_unicode=True),
                                        encoding="utf-8")

    # 3) thresholds.yaml: 그대로(주석까지)
    (out_dir / "thresholds.yaml").write_text((src_dir / "thresholds.yaml").read_text(encoding="utf-8"),
                                             encoding="utf-8")
    return out_dir


def parse_names(text: str) -> list[str]:
    """쉼표로 나눈 이름 목록(빈 칸 제거)."""
    return [p.strip() for p in str(text).split(",") if p.strip()]
