"""scripts/integration_stack.launch.py·integration_setup.py 단위시험.

앞부분(사본 만들기·검사)은 ROS 없이 돈다. 뒷부분(launch 인자·포함 관계)은 ROS launch 패키지가 있어야 하며,
없으면 건너뛴다(건너뜀은 미검증으로 보고).
"""
import importlib.util
import re
import sys
from pathlib import Path

import pytest
import yaml

_ROOT = Path(__file__).resolve().parents[2]
_WORLD = _ROOT / "simulation" / "rack_preview" / "worlds" / "sort_warehouse_racks.sdf"
_AMR_NODES = _ROOT / "robot_ws" / "src" / "eyetoarm_amr" / "config" / "amr_nodes_warehouse.yaml"
_NAV2 = _ROOT / "config" / "nav2" / "amr_nav2_params.yaml"
_D_WH = _ROOT / "evaluation" / "logistics" / "map_coords" / "warehouse_slam_v1"
_AGENT_CFG = _ROOT / "robot_ws" / "src" / "central_agent" / "config"
_AGENT_WH = _ROOT / "robot_ws" / "src" / "central_agent" / "config_warehouse"   # agent_config_dir 기본값(창고 판)
_CHANGED = ["scripts/integration_stack.launch.py", "scripts/integration_setup.py", "scripts/c_stack.launch.py",
            "scripts/sim_sort_cell.launch.py", "tests/unit/test_integration_stack_launch.py", "README.md"]


def _load(name, path):
    """파일 경로로 모듈을 불러 돌려준다."""
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


setup = _load("integration_setup_under_test", _ROOT / "scripts" / "integration_setup.py")


# ── 사본 만들기·검사(ROS 없이) ─────────────────────────────────────────────

def test_world_copy_drops_only_amr1_include():
    """D 창고 월드에서 amr1 include 하나만 빠지고 파레트·고정 카메라는 남는다."""
    text = _WORLD.read_text(encoding="utf-8")
    out = setup.strip_world_model(text, "amr1")

    assert "<name>amr1</name>" in text
    assert "<name>amr1</name>" not in out
    for kept in ("<name>pallet_p1</name>", "<name>pallet_p2</name>", "<name>overview_cam</name>"):
        assert kept in out
    assert out.count("<include>") == text.count("<include>") - 1


@pytest.mark.parametrize("count", [0, 2])
def test_world_copy_rejects_missing_or_duplicate(count):
    """빼려는 include가 없거나 둘 이상이면 거부한다."""
    block = "<include><uri>model://amr_lowdeck</uri><name>amr1</name></include>\n"
    text = "<sdf><world name='w'>\n" + block * count + "</world></sdf>"

    with pytest.raises(ValueError, match="정확히 하나"):
        setup.strip_world_model(text, "amr1")


def test_world_copy_does_not_cross_includes():
    """다른 include와 이어 붙은 글에서도 amr1 덩어리만 지운다."""
    text = ("<include><uri>model://a</uri><name>keep</name></include>"
            "<include><uri>model://amr_lowdeck</uri><name>amr1</name><pose>0 0 0 0 0 0</pose></include>")

    out = setup.strip_world_model(text, "amr1")

    assert "<name>keep</name>" in out and "amr_lowdeck" not in out


def test_start_parts_added_only_when_world_has_none():
    """창고 월드에는 C 분류 셀 월드의 시작 부품 셋이 들어가고, 이미 part_ 모형이 있는 월드는 그대로다."""
    cell_world = (_ROOT / "simulation" / "worlds" / "sort_cell_pallets.sdf").read_text(encoding="utf-8")
    parts = setup.start_parts(cell_world)
    text = _WORLD.read_text(encoding="utf-8")

    out = setup.add_start_parts(text, parts)

    assert [p.split("<name>")[1].split("</name>")[0] for p in parts] == ["part_00", "part_01", "part_02"]
    assert "<name>part_" not in text
    assert all(part in out for part in parts) and out.rstrip().endswith("</sdf>")
    assert out.index("<name>part_02</name>") < out.rindex("</world>")
    assert setup.add_start_parts(cell_world, parts) == cell_world


def test_start_parts_requires_parts():
    """넣을 시작 부품이 없으면 거부한다(부품 없이 조용히 띄우지 않게)."""
    with pytest.raises(ValueError, match="시작 부품"):
        setup.add_start_parts("<sdf><world name='w'></world></sdf>", [])


def test_amr_params_copy_sets_integration_values(tmp_path):
    """이동 로봇 노드 설정 사본에 포트·도킹·파레트·구역 잠금이 들어가고 나머지는 원본 그대로다."""
    src = yaml.safe_load(_AMR_NODES.read_text(encoding="utf-8"))

    out = setup.amr_params_copy(_AMR_NODES, tmp_path / "n.yaml", root=_ROOT, mqtt_port=18830,
                                pallets=["pallet_p1", "pallet_p2"], dock_mode="nav2", dock_check="topic",
                                zone_lock=True)
    got = yaml.safe_load(out.read_text(encoding="utf-8"))

    conn = got["/**/vda_connector"]["ros__parameters"]
    assert got["/**"]["ros__parameters"]["dock_mode"] == "nav2"
    assert conn["mqtt_port"] == 18830 and conn["zone_lock_enabled"] is True
    assert got["/**/lift"]["ros__parameters"]["pallets"] == ["pallet_p1", "pallet_p2"]
    assert got["/**/lift"]["ros__parameters"]["dock_check"] == "topic"
    assert conn["map_id"] == src["/**/vda_connector"]["ros__parameters"]["map_id"]
    assert got["/**/battery"] == src["/**/battery"]


def test_amr_params_copy_makes_layout_absolute(tmp_path):
    """원본의 상대 route_layout_file은 저장소 최상위 기준 절대 경로가 된다(어느 폴더에서 띄워도 찾음)."""
    src = tmp_path / "src.yaml"
    src.write_text(yaml.safe_dump({"/**/vda_connector": {"ros__parameters": {
        "route_layout_file": "evaluation/x/layout.yaml"}}}), encoding="utf-8")

    got = yaml.safe_load(setup.amr_params_copy(src, tmp_path / "o.yaml", root=_ROOT, mqtt_port=1883, pallets=[],
                                               dock_mode="none", dock_check="distance", zone_lock=False)
                         .read_text(encoding="utf-8"))

    assert got["/**/vda_connector"]["ros__parameters"]["route_layout_file"] == str(_ROOT / "evaluation/x/layout.yaml")


def test_amr_params_copy_route_layout_argument_wins(tmp_path):
    """route_layout 인자를 주면 원본 값 대신 그 경로를 쓴다."""
    got = yaml.safe_load(setup.amr_params_copy(_AMR_NODES, tmp_path / "o.yaml", root=_ROOT, mqtt_port=1883,
                                               pallets=[], dock_mode="none", dock_check="distance",
                                               zone_lock=False, route_layout="/abs/layout.yaml")
                         .read_text(encoding="utf-8"))

    assert got["/**/vda_connector"]["ros__parameters"]["route_layout_file"] == "/abs/layout.yaml"


def test_nav2_copy_changes_obstacle_scan_but_not_amcl(tmp_path):
    """장애물 스캔 토픽 세 곳만 바뀌고 AMCL 스캔은 원래 scan 그대로다."""
    got = yaml.safe_load(setup.nav2_params_copy(_NAV2, tmp_path / "n.yaml", namespace="amr1",
                                                scan_topic="scan_filtered", keepout=False, amcl_profile=None)
                         .read_text(encoding="utf-8"))

    assert got["local_costmap"]["local_costmap"]["ros__parameters"]["voxel_layer"]["scan"]["topic"] == "scan_filtered"
    assert got["global_costmap"]["global_costmap"]["ros__parameters"]["obstacle_layer"]["scan"]["topic"] == "scan_filtered"
    assert got["collision_monitor"]["ros__parameters"]["scan"]["topic"] == "scan_filtered"
    assert got["amcl"]["ros__parameters"]["scan_topic"] == "scan"
    assert "filters" not in got["global_costmap"]["global_costmap"]["ros__parameters"]


def test_nav2_copy_keepout_uses_absolute_topic_and_profile(tmp_path):
    """keepout 필터는 절대 토픽(/amr1/…)으로 전역 비용 지도에만 붙고, D AMCL 프로필 값이 들어간다."""
    profile = _D_WH / "nav2" / "amcl_profile_v1.yaml"

    got = yaml.safe_load(setup.nav2_params_copy(_NAV2, tmp_path / "n.yaml", namespace="/amr1/",
                                                scan_topic="scan", keepout=True, amcl_profile=profile)
                         .read_text(encoding="utf-8"))

    glob = got["global_costmap"]["global_costmap"]["ros__parameters"]
    assert glob["filters"] == ["keepout_filter"]
    assert glob["keepout_filter"]["filter_info_topic"] == "/amr1/costmap_filter_info"
    assert "filters" not in got["local_costmap"]["local_costmap"]["ros__parameters"]
    for key, value in yaml.safe_load(profile.read_text(encoding="utf-8")).items():
        assert got["amcl"]["ros__parameters"][key] == value


def test_nav2_copy_rejects_unknown_amcl_key(tmp_path):
    """B 설정 amcl에 없는 키를 가진 프로필은 거부한다(오타가 조용히 무시되지 않게)."""
    bad = tmp_path / "p.yaml"
    bad.write_text("alpha9: 0.1\n", encoding="utf-8")

    with pytest.raises(ValueError, match="alpha9"):
        setup.nav2_params_copy(_NAV2, tmp_path / "n.yaml", namespace="amr1", scan_topic="scan",
                               keepout=False, amcl_profile=bad)


def test_keepout_servers_share_topics(tmp_path):
    """마스크 서버·정보 서버가 같은 마스크 토픽을 쓰고, 정보 토픽은 Nav2 사본의 필터 토픽과 같다."""
    mask = _D_WH / "keepout" / "sort_warehouse_racks_v1_keepout.yaml"

    got = yaml.safe_load(setup.keepout_server_params(tmp_path / "k.yaml", namespace="amr1", mask_yaml=mask)
                         .read_text(encoding="utf-8"))

    server = got["/amr1/filter_mask_server"]["ros__parameters"]
    info = got["/amr1/costmap_filter_info_server"]["ros__parameters"]
    assert server["topic_name"] == info["mask_topic"] == "/amr1/keepout_filter_mask"
    assert info["filter_info_topic"] == "/amr1/costmap_filter_info"
    assert server["yaml_filename"] == str(mask)
    assert got["/amr1/lifecycle_manager_filters"]["ros__parameters"]["node_names"] == [
        "filter_mask_server", "costmap_filter_info_server"]


def test_broker_listens_on_loopback_only(tmp_path):
    """시험용 브로커는 127.0.0.1에서만 받는다."""
    text = setup.broker_conf(tmp_path / "m.conf", 18830).read_text(encoding="utf-8")

    assert "listener 18830 127.0.0.1" in text


def test_agent_port_check(tmp_path):
    """에이전트 설정 포트가 같으면 통과, 다르면 거부한다."""
    setup.check_agent_port(_AGENT_CFG, setup.agent_mqtt_port(_AGENT_CFG))

    with pytest.raises(ValueError, match="agent_config_dir"):
        setup.check_agent_port(_AGENT_CFG, setup.agent_mqtt_port(_AGENT_CFG) + 1)


def test_require_file_reports_path(tmp_path):
    """없는 파일은 받은 값과 찾아본 경로를 담아 거부한다."""
    with pytest.raises(FileNotFoundError, match="찾아본 경로"):
        setup.require_file("no/such.yaml", tmp_path, "지도")


def test_changed_files_have_no_local_paths():
    """바꾸거나 새로 만든 파일에 작업 폴더·홈 경로가 없다."""
    banned = ("_work" + "space", "/ho" + "me/")   # 이 시험 파일 자신에 걸리지 않게 나눠 씀
    for rel in _CHANGED:
        text = (_ROOT / rel).read_text(encoding="utf-8")
        for word in banned:
            assert word not in text, (rel, word)


# ── launch 인자·포함 관계(ROS launch 필요) ────────────────────────────────

def _ros():
    """ROS launch 모듈들. 없으면 이 시험을 건너뛴다."""
    pytest.importorskip("launch_ros.actions")
    import launch
    import launch.actions
    return launch, launch.actions


def _launch_module():
    """통합 launch 모듈."""
    _ros()
    return _load("integration_stack_under_test", _ROOT / "scripts" / "integration_stack.launch.py")


def _context(mod, **overrides):
    """기본 인자 값(+덮어쓰기)을 넣은 LaunchContext."""
    launch, _ = _ros()
    context = launch.LaunchContext()
    for name, default, _text in mod.ARGUMENTS:
        context.launch_configurations[name] = default
    # A 인식 Python은 실제 저장소 .venv에 기대지 않게 PATH의 python3로 둔다(#657)
    context.launch_configurations["a_python"] = "python3"
    for name, value in overrides.items():
        context.launch_configurations[name] = value
    return context


def _text(value):
    """문자열·치환 목록을 한 문자열로(실행 전 launch 객체의 값 확인용)."""
    if isinstance(value, str):
        return value
    if isinstance(value, (list, tuple)):
        return "".join(_text(v) for v in value)
    return value.text


def _includes(actions):
    """plan 결과 안의 하위 launch(묶음 include와 `ros2 launch` 프로세스): {파일 이름: 넘긴 인자 사전}."""
    _, acts = _ros()
    found = {}
    for action in actions:
        # Node도 ExecuteProcess의 하위 클래스라 명령 첫 부분이 글자인 것(ros2 launch 등)만 본다
        if isinstance(action, acts.ExecuteProcess) and all(hasattr(p, "text") for p in action.cmd[0]):
            cmd = [_text(part) for part in action.cmd]
            if cmd[:2] == ["ros2", "launch"]:
                found[Path(cmd[2]).name] = dict(arg.split(":=", 1) for arg in cmd[3:])
        if isinstance(action, acts.GroupAction):
            for inner in action.get_sub_entities():
                if isinstance(inner, acts.IncludeLaunchDescription):
                    name = Path(_text(inner.launch_description_source._LaunchDescriptionSource__location)).name
                    args = {_text(k): _text(v) for k, v in inner.launch_arguments}
                    found[name] = args
    return found


def _after_world_actions(actions):
    """월드 대기 뒤에 띄우는 동작들(OnProcessExit 처리기를 성공 코드로 불러서 꺼냄)."""
    launch, acts = _ros()
    handlers = [a for a in actions if isinstance(a, acts.RegisterEventHandler)]
    assert len(handlers) == 1
    event = type("Exit", (), {"returncode": 0})()
    return handlers[0].event_handler._OnActionEventBase__on_event(event, launch.LaunchContext())


def test_declared_arguments_and_default_paths_exist():
    """필요한 켜고 끄기 인자가 모두 있고, 경로 기본값은 저장소 안의 실제 파일이다."""
    mod = _launch_module()
    names = {n for n, _d, _t in mod.ARGUMENTS}

    assert {"cell", "amr", "agent", "broker", "gui", "mqtt_port", "ros_domain_id", "gz_partition"} <= names
    for name in ("world", "start_parts", "bin_layout", "map", "keepout_mask", "docks", "nav2_params", "amcl_profile",
                 "amr_params", "connector_config"):
        default = dict((n, d) for n, d, _t in mod.ARGUMENTS)[name]
        assert not Path(default).is_absolute(), name
        assert (_ROOT / default).is_file(), name
    assert (_ROOT / dict((n, d) for n, d, _t in mod.ARGUMENTS)["agent_config_dir"] / "agent.yaml").is_file()

    _, acts = _ros()
    declared = [e.name for e in mod.generate_launch_description().entities
                if isinstance(e, acts.DeclareLaunchArgument)]
    assert sorted(declared) == sorted(names)


def test_default_plan_includes_everything_with_explicit_arguments(tmp_path):
    """기본값: c_stack(물류 연동·구역 잠금·월드 사본)과 이동 로봇 launch 셋을 범위를 막은 묶음으로 넘긴다."""
    mod = _launch_module()
    _, acts = _ros()

    actions = mod.plan(_context(mod), tmp_path)
    inc = _includes(actions)
    later = _after_world_actions(actions)
    later_inc = _includes(later)

    for action in actions + later:
        if isinstance(action, acts.GroupAction):
            # 범위는 막되 환경은 물려받아야 한다(forwarding을 끄면 ResetEnvironment로 도메인·파티션이 지워짐)
            assert action._GroupAction__scoped and action._GroupAction__forwarding

    c = inc["c_stack.launch.py"]
    assert c["logistics"] == "true" and c["zone_lock"] == "true"
    assert c["world"] == str(tmp_path / "sort_warehouse_racks_integration.sdf")
    world_copy = Path(c["world"]).read_text(encoding="utf-8")
    assert "<name>amr1</name>" not in world_copy and "<name>part_00</name>" in world_copy
    assert c["run_state"] == str(tmp_path / "sort_run.sqlite3")
    assert c["bin_count_file"] == str(tmp_path / "bin_counts.json")
    assert c["place_layout"] == str(_ROOT / "config" / "logistics" / "layout.yaml")

    # B 색 상자 관측기: 같은 자리 표로 띄워야 B --place-table이 놓는 점을 정한다
    observer = [a for a in actions if isinstance(a, acts.ExecuteProcess) and "b_color_bin_observer.py" in _text(a.cmd)]
    assert len(observer) == 1
    assert [_text(p) for p in observer[0].cmd][-2:] == ["--layout", c["place_layout"]]

    spawn, nav2, amr = (later_inc[n] for n in ("amr_spawn.launch.py", "amr_nav2.launch.py", "eyetoarm_amr.launch.py"))
    assert spawn["start_world"] == "false" and spawn["pallets"] == "pallet_p1,pallet_p2"
    assert nav2["spawn"] == "false" and nav2["params_file"] == str(tmp_path / "amr_nav2_params.yaml")
    assert nav2["map"].endswith("sort_warehouse_racks_v1.yaml") and Path(nav2["map"]).is_absolute()
    assert amr["params_file"] == str(tmp_path / "amr_nodes.yaml") and amr["scan_filter"] == "true"
    for args in (spawn, nav2, amr):
        assert args["namespace"] == "amr1"

    # Nav2는 타이머(nav2_delay_s)가 인자를 늦게 읽으므로 묶음 include가 아니라 별도 launch 프로세스여야 한다
    nav2_proc = [a for a in later if isinstance(a, acts.ExecuteProcess) and not isinstance(a, mod.Node)
                 and "amr_nav2.launch.py" in _text(a.cmd)]
    assert len(nav2_proc) == 1 and _text(nav2_proc[0].cmd[0]) == "ros2"
    for args in (spawn, nav2):
        assert (args["x"], args["y"], args["yaw"]) == ("-2.975", "1.0", "0.0")
        assert args["world_name"] == "sort_cell"
        assert args["world"] == c["world"]   # 묶음이 환경을 물려받으므로 바깥 world가 흘러들지 않게 명시

    # 이 launch 인자와 이름이 같은 하위 launch 인자는 모두 명시해서 넘긴다(물려받은 값이 기본값을 덮지 않게)
    mine = {n for n, _d, _t in mod.ARGUMENTS}
    for path in (mod.C_STACK, mod.AMR_SPAWN, mod.AMR_NAV2, mod.AMR_LAUNCH):
        declared = set(re.findall(r'DeclareLaunchArgument\(\s*["\'](\w+)["\']', path.read_text(encoding="utf-8")))
        missing = (declared & mine) - set({**inc, **later_inc}[path.name])
        assert not missing, (path.name, missing)

    executables = sorted(a.node_executable for a in later if isinstance(a, mod.Node))
    assert executables == ["agent_node", "costmap_filter_info_server", "lifecycle_manager", "map_server"]
    assert not any(isinstance(a, acts.ExecuteProcess) and "mosquitto" in _text(a.cmd) for a in actions)


def test_cell_off_starts_world_without_arm(tmp_path):
    """cell:=false면 c_stack 대신 sim_sort_cell을 arm:=false로 띄우고 시작 부품은 넣지 않는다."""
    mod = _launch_module()

    inc = _includes(mod.plan(_context(mod, cell="false"), tmp_path))

    assert "c_stack.launch.py" not in inc
    assert inc["sim_sort_cell.launch.py"]["arm"] == "false"
    assert "<name>part_" not in Path(inc["sim_sort_cell.launch.py"]["world"]).read_text(encoding="utf-8")


def test_no_copy_when_nothing_to_change(tmp_path):
    """amr:=false·start_parts:=(빈 값)이면 사본 없이 원본 월드를 넘긴다."""
    mod = _launch_module()

    inc = _includes(mod.plan(_context(mod, amr="false", start_parts=""), tmp_path))

    assert inc["c_stack.launch.py"]["world"] == str(_WORLD)


def test_agent_off_turns_off_logistics_and_zone_lock(tmp_path):
    """agent:=false면 C 물류 연동·구역 잠금·B 놓는 자리 표·상자 관측기와 연결부 구역 잠금을 끈다."""
    mod = _launch_module()
    _, acts = _ros()

    actions = mod.plan(_context(mod, agent="false"), tmp_path)

    c = _includes(actions)["c_stack.launch.py"]
    assert c["logistics"] == "false" and c["zone_lock"] == "false" and c["place_layout"] == ""
    assert not any(isinstance(a, acts.ExecuteProcess) and "b_color_bin_observer.py" in _text(a.cmd) for a in actions)
    nodes = yaml.safe_load((tmp_path / "amr_nodes.yaml").read_text(encoding="utf-8"))
    assert nodes["/**/vda_connector"]["ros__parameters"]["zone_lock_enabled"] is False


def test_amr_off_keeps_amr1_in_world(tmp_path):
    """amr:=false면 월드 사본에 amr1을 남기고(시작 부품만 넣음), 월드 대기 뒤에는 에이전트만 뜬다."""
    mod = _launch_module()

    actions = mod.plan(_context(mod, amr="false"), tmp_path)

    world_copy = Path(_includes(actions)["c_stack.launch.py"]["world"]).read_text(encoding="utf-8")
    assert "<name>amr1</name>" in world_copy and "<name>part_00</name>" in world_copy
    later = _after_world_actions(actions)
    assert [a.node_executable for a in later if isinstance(a, mod.Node)] == ["agent_node"]


def test_broker_and_port_reach_connector(tmp_path):
    """broker:=true면 mosquitto를 띄우고 같은 포트가 연결부 설정 사본에 들어간다(에이전트는 끔)."""
    mod = _launch_module()
    _, acts = _ros()

    actions = mod.plan(_context(mod, broker="true", mqtt_port="18830", agent="false"), tmp_path)

    procs = [a for a in actions if isinstance(a, acts.ExecuteProcess) and _text(a.cmd).startswith("mosquitto")]
    assert len(procs) == 1
    assert "listener 18830 127.0.0.1" in (tmp_path / "mosquitto.conf").read_text(encoding="utf-8")
    nodes = yaml.safe_load((tmp_path / "amr_nodes.yaml").read_text(encoding="utf-8"))
    assert nodes["/**/vda_connector"]["ros__parameters"]["mqtt_port"] == 18830


def test_agent_port_mismatch_stops_before_anything(tmp_path):
    """에이전트 설정 포트와 mqtt_port가 다르면 실행 폴더도 만들지 않고 멈춘다."""
    mod = _launch_module()
    run_dir = tmp_path / "run"

    with pytest.raises(ValueError, match="mqtt.port"):
        mod.plan(_context(mod, mqtt_port="18830"), run_dir)
    assert not run_dir.exists()


def test_missing_map_stops_before_anything(tmp_path):
    """지도 파일이 없으면 아무것도 띄우지 않고 멈춘다."""
    mod = _launch_module()

    with pytest.raises(FileNotFoundError, match="지도"):
        mod.plan(_context(mod, map="no/such_map.yaml"), tmp_path / "run")
    assert not (tmp_path / "run").exists()


def test_domain_and_partition_are_set_first(tmp_path):
    """ros_domain_id·gz_partition을 주면 어떤 하위 launch보다 먼저 환경에 넣는다."""
    mod = _launch_module()
    _, acts = _ros()

    actions = mod.plan(_context(mod, ros_domain_id="77", gz_partition="p77"), tmp_path)

    names = [_text(a.name) if isinstance(a, acts.SetEnvironmentVariable) else None for a in actions]
    first_group = min(i for i, a in enumerate(actions) if isinstance(a, acts.GroupAction))
    assert names.index("ROS_DOMAIN_ID") < first_group and names.index("GZ_PARTITION") < first_group


def test_switch_typo_stops(tmp_path):
    """켜고 끄기 인자에 true·false·1·0 밖의 값(오타)을 주면 아무것도 띄우지 않고 멈춘다."""
    mod = _launch_module()

    with pytest.raises(Exception, match="yes"):
        mod.plan(_context(mod, agent="yes"), tmp_path / "run")
    assert not (tmp_path / "run").exists()


def test_c_stack_sort_receiver_flags():
    """c_stack: 물류 연동 인자를 켰을 때만 sort_goal_receiver 옵션이 붙고, 기본값은 예전 명령 그대로다."""
    launch, _ = _ros()
    pytest.importorskip("ament_index_python.packages")
    c_stack = _load("c_stack_integration_under_test", _ROOT / "scripts" / "c_stack.launch.py")
    context = launch.LaunchContext()
    defaults = {"bin_layout": "", "logistics": "false", "zone_lock": "false", "bin_count_file": "",
                "run_state": str(_ROOT / "logs" / "sort_run.sqlite3")}
    context.launch_configurations.update(defaults)

    base = c_stack.sort_receiver_command(context, "sgr")
    assert base == ["sgr", "--gazebo-project-root", str(_ROOT), "--moving-belt", "--pose-source", "track",
                    "--feed-parts", "--run-state", str(_ROOT / "logs" / "sort_run.sqlite3"), "--bin-layout="]

    context.launch_configurations.update({"logistics": "True", "zone_lock": "1",
                                          "bin_count_file": "/r/b.json", "run_state": "logs/x.sqlite3"})
    cmd = c_stack.sort_receiver_command(context, "sgr")
    assert cmd[-3:] == ["--logistics", "--zone-lock-enabled", "--bin-count-file=/r/b.json"]
    assert cmd[cmd.index("--run-state") + 1] == str(_ROOT / "logs" / "x.sqlite3")


def test_c_stack_place_table_only_with_logistics_and_sorting():
    """c_stack: logistics·auto_sort가 둘 다 켜졌을 때만 A·B 명령에 --place-table(+자리 표 경로)이 붙는다."""
    launch, acts = _ros()
    pytest.importorskip("ament_index_python.packages")
    c_stack = _load("c_stack_place_under_test", _ROOT / "scripts" / "c_stack.launch.py")

    def a_command(**values):
        """주어진 인자로 만든 A 실행 명령(문자열 목록)."""
        context = launch.LaunchContext()
        context.launch_configurations.update({"start_a": "true", "start_b": "true", "auto_sort": "true",
                                              "a_python": "python3", "ai_config": str(c_stack.AI_CONFIG), **values})
        procs = [a for a in c_stack._live_pipeline_actions(context, _ROOT, c_stack.LIVE_CONFIG, Path("/r/a.jsonl"), "s")
                 if isinstance(a, acts.ExecuteProcess)]
        assert len(procs) == 1
        return [_text(part) for part in procs[0].cmd]

    cmd = a_command(logistics="true", place_layout="/r/layout.yaml")
    assert cmd[cmd.index("--place-table") + 1:cmd.index("--place-table") + 3] == ["--place-layout", "/r/layout.yaml"]
    assert "--live-sort-part" in cmd   # run_pipeline은 --place-table에 --live-sort-part를 요구

    assert "--place-layout" not in a_command(logistics="1", place_layout="")    # 비우면 run_pipeline 기본값
    assert "--place-table" in a_command(logistics="1", place_layout="")
    assert "--place-table" not in a_command(logistics="false", place_layout="/r/layout.yaml")
    assert "--place-table" not in a_command()                                  # 인자가 없으면 끈 것으로
    with pytest.raises(Exception):
        a_command(logistics="yes")                                             # 오타는 멈춤


def test_default_place_layout_matches_c_pallet_bins():
    """기본 D 자리 표의 CELL 볼트 상자 중심이 C 파레트 상자 표와 같다(어긋나면 C가 B 목표를 INVALID_TARGET으로 거절)."""
    mod_args = {n: d for n, d, _t in _launch_module().ARGUMENTS}
    layout = yaml.safe_load((_ROOT / mod_args["place_layout"]).read_text(encoding="utf-8"))
    bins = yaml.safe_load((_ROOT / mod_args["bin_layout"]).read_text(encoding="utf-8"))["bins"]
    half_h = layout["bin_size_m"][2] / 2

    # C 상자 표: 종류별 (x, y, 바닥 z) 목록
    c_spots = {}
    for b in bins:
        c_spots.setdefault(b["part_class"], []).append((*b["center_xy_m"], b["floor_z_m"]))

    refs = [(s["slot_id"], b) for s in layout["slots"] if s["slot_id"] in ("CELL_1", "CELL_2")
            for b in s.get("bins") or [] if b["part_class"] in ("BOLT_A", "BOLT_B")]
    assert len(refs) == 4
    for slot_id, b in refs:
        x, y, z = b["ref_center_m"]
        assert any(abs(x - cx) < 1e-6 and abs(y - cy) < 1e-6 and abs(z - (fz + half_h)) < 1e-6
                   for cx, cy, fz in c_spots[b["part_class"]]), (slot_id, b)


def test_default_place_target_is_accepted_by_c_pallet_bins():
    """기본 자리 표로 B 해석기가 낸 놓는 점(윗면 + frames place.height_above_bin)을 C 파레트 상자 표가 받는다."""
    from eyetoarm.logistics.place_target import PLACE_OK, resolve_place_target

    # C 상자 판정은 robot_server_package 안의 순수 Python 모듈(ROS 불필요)이라 파일 경로로 읽는다
    spec = importlib.util.spec_from_file_location(
        "bin_layout_for_test", _ROOT / "robot_ws/src/robot_server_package/robot_server_package/bin_layout.py")
    bin_layout = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = bin_layout   # dataclass가 모듈을 찾으므로 실행 전에 등록
    spec.loader.exec_module(bin_layout)

    mod_args = {n: d for n, d, _t in _launch_module().ARGUMENTS}
    layout = yaml.safe_load((_ROOT / mod_args["place_layout"]).read_text(encoding="utf-8"))
    c_layout = bin_layout.load_layout(_ROOT / mod_args["bin_layout"])
    lift = yaml.safe_load((_ROOT / "config/robot/frames.yaml").read_text(encoding="utf-8"))["place"]["height_above_bin"]
    now = 10_000_000_000

    # 12-09 Gazebo에서 E가 낸 표와 같은 모양(자리 CELL_1·2, BOLT_A 파랑·BOLT_B 초록), 관측은 기준 가운데·바닥 높이
    cases = [("BOLT_A", "CELL_1", "blue"), ("BOLT_B", "CELL_1", "green"),
             ("BOLT_A", "CELL_2", "blue"), ("BOLT_B", "CELL_2", "green")]
    for part_class, slot_id, color in cases:
        ref = next(b["ref_center_m"] for s in layout["slots"] if s["slot_id"] == slot_id
                   for b in s["bins"] if b["part_class"] == part_class)
        table = {"publish_stamp_ns": now, "entries": [{"part_class": part_class, "active": True, "generation": 1,
                                                       "bin_id": f"P/{part_class}", "pallet_id": "P",
                                                       "slot_id": slot_id, "color": color}]}
        obs = [{"found": True, "frame_id": "world", "part_class": part_class, "color": color, "slot_id": slot_id,
                "generation": 1, "stamp_ns": now, "center_m": [ref[0], ref[1], 0.10],
                "top_z_m": None, "yaw_rad": None}]

        decision = resolve_place_target(part_class, table=table, observations=obs, layout=layout, now_ns=now)
        assert decision.reason == PLACE_OK, (slot_id, part_class, decision)

        t = decision.target
        spot = c_layout.match_place(part_class, (*t.center_xy_m, t.top_z_m + lift))
        assert spot is not None, (slot_id, part_class, t)


def test_a_python_goes_to_c_stack(tmp_path):
    """통합 실행 파일의 a_python이 고른 절대 경로로 c_stack에 그대로 넘어간다(#657)."""
    mod = _launch_module()
    python = tmp_path / "venv" / "bin" / "python"
    python.parent.mkdir(parents=True)
    python.write_text("#!/bin/sh\n", encoding="utf-8")
    python.chmod(0o755)

    inc = _includes(mod.plan(_context(mod, a_python=str(python)), tmp_path / "run"))

    assert inc["c_stack.launch.py"]["a_python"] == str(python)


def test_missing_a_python_stops_before_anything(tmp_path):
    """start_a:=true인데 준 a_python이 없으면 실행 폴더도 만들기 전에(아무것도 띄우기 전에) 멈춘다(#657)."""
    mod = _launch_module()
    missing = tmp_path / "no_such" / "python"
    run_dir = tmp_path / "run"

    with pytest.raises(FileNotFoundError, match="start_a:=false"):
        mod.plan(_context(mod, a_python=str(missing)), run_dir)

    assert not run_dir.exists()


def test_start_a_false_skips_a_python_check(tmp_path):
    """start_a:=false면 a_python을 검사하지 않고 c_stack에는 빈 값을 넘긴다(#657)."""
    mod = _launch_module()

    inc = _includes(mod.plan(_context(mod, start_a="false", start_b="false", auto_sort="false",
                                      a_python=str(tmp_path / "no_such")), tmp_path / "run"))

    assert inc["c_stack.launch.py"]["a_python"] == ""


def _yaml_file(path):
    """YAML 파일을 읽어 돌려준다."""
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def test_warehouse_agent_config_matches_robot_pallets():
    """창고 판 E 설정의 파레트는 P1·P2(+옮기지 않는 너트)뿐이고, load_id가 이동 로봇 들기 노드의 파레트 이름과 같다(#658)."""
    slots = _yaml_file(_AGENT_WH / "slots.yaml")
    lift = _yaml_file(_AMR_NODES)["/**/lift"]["ros__parameters"]

    moved = [p for p in slots["initial_pallets"] if p["pallet_id"] != "PN"]
    assert [p["pallet_id"] for p in moved] == ["P1", "P2"]
    assert [p["load_id"] for p in moved] == lift["pallets"] == ["pallet_p1", "pallet_p2"]
    assert slots["temporary_slots"] == []
    assert (_ROOT / slots["layout_file"]).is_file()


def test_default_agent_config_is_warehouse():
    """agent_config_dir 기본값은 창고 판 폴더이고, 그 agent.yaml 포트가 mqtt_port 기본값과 같으며 파레트 이름 인자와도 맞는다(#658)."""
    mod = _launch_module()
    defaults = {n: d for n, d, _t in mod.ARGUMENTS}

    assert _ROOT / defaults["agent_config_dir"] == _AGENT_WH
    assert (_AGENT_WH / "slots.yaml").is_file()
    assert setup.agent_mqtt_port(_AGENT_WH) == int(defaults["mqtt_port"])
    setup.check_agent_port(_AGENT_WH, int(defaults["mqtt_port"]))

    loads = [p["load_id"] for p in _yaml_file(_AGENT_WH / "slots.yaml")["initial_pallets"] if p["pallet_id"] != "PN"]
    assert defaults["pallets"].split(",") == loads


def test_log_handoff_frames_goes_to_c_stack(tmp_path):
    """통합 실행 파일의 log_handoff_frames(기본 false)가 c_stack에 그대로 넘어간다(#660)."""
    mod = _launch_module()

    assert dict((n, d) for n, d, _t in mod.ARGUMENTS)["log_handoff_frames"] == "false"
    assert _includes(mod.plan(_context(mod), tmp_path / "off"))["c_stack.launch.py"]["log_handoff_frames"] == "false"

    inc = _includes(mod.plan(_context(mod, log_handoff_frames="true"), tmp_path / "on"))
    assert inc["c_stack.launch.py"]["log_handoff_frames"] == "true"


# ── 카메라 주기·이동 로봇 관절 상태 주기(선택 프로필) ─────────────────────────

_OVERVIEW = _ROOT / "simulation" / "models" / "overview_camera"
_ARM_XACRO = _ROOT / "simulation" / "models" / "ur5e_2f85"


@pytest.mark.parametrize("value, rate", [("40", 40), ("20", 20), ("20.0", 20)])
def test_camera_rate_accepts_measured_rates(value, rate):
    """camera_rate_hz는 측정한 값(40·20)만 받는다."""
    assert setup.camera_rate(value) == rate


@pytest.mark.parametrize("value", ["30", "0", "-20", "20.5", "", "fast"])
def test_camera_rate_rejects_others(value):
    """30 Hz(33 ms 격자는 라이다 100 ms와 어긋남)·0·음수·소수·글은 거부한다."""
    with pytest.raises(ValueError, match="camera_rate_hz"):
        setup.camera_rate(value)


@pytest.mark.parametrize("value", ["0", "50", "100.0"])
def test_joint_state_rate_accepts_non_negative(value):
    assert setup.joint_state_rate(value) == value


@pytest.mark.parametrize("value", ["-1", "", "x", "nan", "inf"])
def test_joint_state_rate_rejects_others(value):
    with pytest.raises(ValueError, match="amr_joint_state_rate_hz"):
        setup.joint_state_rate(value)


def test_overview_copy_changes_only_rate(tmp_path):
    """전경 카메라 사본은 update_rate 한 줄만 다르고, 월드 사본은 그 사본을 가리키는 uri 한 줄만 다르다."""
    out = setup.overview_camera_copy(_OVERVIEW, tmp_path / "models" / "overview_camera", 20)
    old = (_OVERVIEW / "model.sdf").read_text(encoding="utf-8").splitlines()
    new = (out / "model.sdf").read_text(encoding="utf-8").splitlines()
    changed = [(a, b) for a, b in zip(old, new) if a != b]
    assert len(old) == len(new) and len(changed) == 1
    assert changed[0][0].strip() == "<update_rate>40</update_rate>"
    assert changed[0][1].strip() == "<update_rate>20</update_rate>"
    assert (out / "model.config").read_text(encoding="utf-8") == (_OVERVIEW / "model.config").read_text(encoding="utf-8")

    text = _WORLD.read_text(encoding="utf-8")
    moved = setup.point_overview_camera(text, out)
    assert "model://overview_camera" not in moved and f"<uri>{out.resolve()}</uri>" in moved
    assert len(moved.splitlines()) == len(text.splitlines())


def test_overview_pointer_requires_exactly_one_include(tmp_path):
    with pytest.raises(ValueError, match="정확히 하나"):
        setup.point_overview_camera("<sdf><world name='w'></world></sdf>", tmp_path)


def _sensor_rates(urdf_text):
    """xacro 결과에서 {센서 이름: update_rate}."""
    import xml.etree.ElementTree as ET
    root = ET.fromstring(urdf_text)
    return {s.get("name"): s.findtext("update_rate").strip() for s in root.iter("sensor")}


@pytest.mark.parametrize("args, expected", [([], "40"), (["camera_rate_hz:=20"], "20")])
def test_arm_cameras_take_xacro_rate(args, expected):
    """팔 카메라 둘은 xacro 인자 camera_rate_hz를 받고, 주지 않으면 이전 값 40이다(해상도는 그대로)."""
    import shutil
    import subprocess
    if shutil.which("xacro") is None:
        pytest.skip("xacro 없음(ROS 환경 필요)")
    result = subprocess.run(["xacro", str(_ARM_XACRO / "ur5e_2f85.urdf.xacro"), "simulation_controllers:=/x.yaml",
                             *args], capture_output=True, text=True, check=False)
    if result.returncode != 0:
        pytest.skip(f"xacro 실패(ROS 패키지 경로 필요): {result.stderr[-200:]}")
    assert _sensor_rates(result.stdout) == {"link_cam": expected, "gripper_rgbd": expected}
    assert "<width>1280</width>" in result.stdout and "<width>640</width>" in result.stdout


def test_default_rates_keep_previous_plan(tmp_path):
    """기본값(40·0): 월드 사본은 이전처럼 전경 카메라 model:// 그대로, c_stack에 40, amr_spawn에 0."""
    mod = _launch_module()

    actions = mod.plan(_context(mod), tmp_path)
    inc = _includes(actions)
    spawn = _includes(_after_world_actions(actions))["amr_spawn.launch.py"]

    assert inc["c_stack.launch.py"]["camera_rate_hz"] == "40"
    assert spawn["amr_joint_state_rate_hz"] == "0"
    world_copy = Path(inc["c_stack.launch.py"]["world"]).read_text(encoding="utf-8")
    assert "<uri>model://overview_camera</uri>" in world_copy
    assert not (tmp_path / "models").exists()
    # 이전 동작과 같은 사본: amr1 뺌 + 시작 부품만
    expected = setup.add_start_parts(setup.strip_world_model(_WORLD.read_text(encoding="utf-8"), "amr1"),
                                     setup.start_parts(
                                         (_ROOT / "simulation" / "worlds" / "sort_cell_pallets.sdf").read_text(
                                             encoding="utf-8")))
    assert world_copy == expected


def test_camera_rate_20_reaches_all_three_cameras(tmp_path):
    """camera_rate_hz:=20이면 c_stack(→ 팔 카메라 xacro)에 20, 월드 사본의 전경 카메라는 20 Hz 사본을 가리킨다."""
    mod = _launch_module()

    actions = mod.plan(_context(mod, camera_rate_hz="20", amr_joint_state_rate_hz="50"), tmp_path)
    inc = _includes(actions)
    spawn = _includes(_after_world_actions(actions))["amr_spawn.launch.py"]

    assert inc["c_stack.launch.py"]["camera_rate_hz"] == "20"
    assert spawn["amr_joint_state_rate_hz"] == "50"
    model = tmp_path / "models" / "overview_camera"
    world_copy = Path(inc["c_stack.launch.py"]["world"]).read_text(encoding="utf-8")
    assert f"<uri>{model.resolve()}</uri>" in world_copy and "model://overview_camera" not in world_copy
    assert "<update_rate>20</update_rate>" in (model / "model.sdf").read_text(encoding="utf-8")


def test_camera_rate_20_copies_world_even_without_amr(tmp_path):
    """이동 로봇·시작 부품이 없어도 주기를 바꾸면 월드 사본을 만든다(cell:=false면 sim_sort_cell에 같은 값)."""
    mod = _launch_module()

    inc = _includes(mod.plan(_context(mod, amr="false", start_parts="", cell="false", camera_rate_hz="20"), tmp_path))

    sim = inc["sim_sort_cell.launch.py"]
    assert sim["camera_rate_hz"] == "20" and sim["world"] != str(_WORLD)
    assert "<update_rate>20</update_rate>" in (tmp_path / "models" / "overview_camera" / "model.sdf").read_text(
        encoding="utf-8")


@pytest.mark.parametrize("overrides", [{"camera_rate_hz": "30"}, {"amr_joint_state_rate_hz": "-5"}])
def test_bad_rates_stop_before_anything(tmp_path, overrides):
    """틀린 주기는 실행 폴더를 만들기 전에 멈춘다."""
    mod = _launch_module()
    run_dir = tmp_path / "run"

    with pytest.raises(ValueError):
        mod.plan(_context(mod, **overrides), run_dir)
    assert not run_dir.exists()


def test_c_stack_and_sim_forward_camera_rate():
    """c_stack은 camera_rate_hz를 sim_sort_cell에, sim_sort_cell은 xacro camera_rate_hz로 넘긴다(기본 40)."""
    c_stack = (_ROOT / "scripts" / "c_stack.launch.py").read_text(encoding="utf-8")
    sim = (_ROOT / "scripts" / "sim_sort_cell.launch.py").read_text(encoding="utf-8")
    assert re.search(r'DeclareLaunchArgument\("camera_rate_hz", default_value="40"', c_stack)
    assert '"camera_rate_hz": LaunchConfiguration("camera_rate_hz")' in c_stack
    assert re.search(r'DeclareLaunchArgument\("camera_rate_hz", default_value="40"', sim)
    assert '" camera_rate_hz:=", LaunchConfiguration("camera_rate_hz")' in sim
