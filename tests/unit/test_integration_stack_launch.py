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
            "scripts/sim_sort_cell.launch.py", "tests/unit/test_integration_stack_launch.py", "README.md",
            "scripts/gz_scene_wait.py", "tests/unit/test_gz_scene_wait.py"]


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


def test_keepout_lifecycle_manager_bond_timeout(tmp_path):
    """keepout 수명 관리자의 bond_timeout이 Nav2 쪽 관리자와 같은 30 s다(BA-23, 기본 4 s면 낮은 RTF에서 꺼짐)."""
    mask = _D_WH / "keepout" / "sort_warehouse_racks_v1_keepout.yaml"

    got = yaml.safe_load(setup.keepout_server_params(tmp_path / "k.yaml", namespace="amr1", mask_yaml=mask)
                         .read_text(encoding="utf-8"))

    assert got["/amr1/lifecycle_manager_filters"]["ros__parameters"]["bond_timeout"] == 30.0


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
    # 명령 로그 초기화(#719)는 기본 꺼짐, 운영자가 켠 값을 그대로 c_stack에 넘긴다
    assert c["init_command_log"] == "false"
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
    assert nav2["pallets"] == spawn["pallets"]   # B가 pallets를 선언해도 바깥 값이 기본값을 덮지 않게 명시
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


def test_nav2_process_waits_15_plus_5_s_on_shutdown(tmp_path):
    """BA-25: B Nav2 launch 프로세스는 끌 때 SIGTERM까지 15 s, SIGKILL까지 5 s를 더 기다린다."""
    mod = _launch_module()
    _, acts = _ros()

    later = _after_world_actions(mod.plan(_context(mod), tmp_path))
    nav2_proc = [a for a in later if isinstance(a, acts.ExecuteProcess) and not isinstance(a, mod.Node)
                 and "amr_nav2.launch.py" in _text(a.cmd)]

    assert len(nav2_proc) == 1
    assert _text(nav2_proc[0].sigterm_timeout) == "15"
    assert _text(nav2_proc[0].sigkill_timeout) == "5"

    # B launch 안쪽 기다림(8+2 s)보다 바깥 SIGTERM까지가 길어야 고아가 생기지 않는다
    assert float(mod.SUBLAUNCH_SIGTERM_TIMEOUT_S) > 8 + 2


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


def test_init_command_log_true_passes_through_to_c_stack(tmp_path):
    """init_command_log:=true를 주면 c_stack에도 true로 넘긴다(#719, 서버 앞 명령 로그 초기화)."""
    mod = _launch_module()

    inc = _includes(mod.plan(_context(mod, init_command_log="true"), tmp_path))

    assert inc["c_stack.launch.py"]["init_command_log"] == "true"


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


# ── Gazebo 화면을 이동 로봇 생성 뒤에 띄우기(#741) ─────────────────────────

def _exit_event(cmd, returncode=0):
    """처리기에 넘길 프로세스 종료 사건(명령·종료 코드만)."""
    return type("Exit", (), {"cmd": cmd, "returncode": returncode})()


def _gui_handlers(actions):
    """동작 목록 안의 화면 처리기(RegisterEventHandler) 목록."""
    _, acts = _ros()
    return [a for a in actions if isinstance(a, acts.RegisterEventHandler)]


def _call(handler, event):
    """처리기를 사건 하나로 불러 돌려준 동작 목록(없으면 None)."""
    launch, _ = _ros()
    return handler.event_handler._OnActionEventBase__on_event(event, launch.LaunchContext())


def _gui_processes(entities):
    """돌려받은 동작(묶음 안 포함) 가운데 Gazebo 화면 프로세스."""
    _, acts = _ros()
    found = []
    for entity in entities or []:
        inner = entity.get_sub_entities() if isinstance(entity, acts.GroupAction) else [entity]
        found += [a for a in inner if isinstance(a, acts.ExecuteProcess) and _text(a.name) == "gazebo_gui"]
    return found


_AMR_CREATE = ["/opt/ros/jazzy/lib/ros_gz_sim/create", "-world", "sort_cell", "-file", "/x/amr.sdf", "-name", "amr1",
               "--ros-args"]
_ARM_CREATE = ["/opt/ros/jazzy/lib/ros_gz_sim/create", "-topic", "robot_description", "-name", "ur5e_2f85"]


def test_is_amr_create_matches_only_amr_spawn():
    """이동 로봇 생성 명령만 맞고, 팔 생성·다른 프로세스·빈 명령은 아니다."""
    mod = _launch_module()

    assert mod._is_amr_create(_AMR_CREATE)
    assert not mod._is_amr_create(_ARM_CREATE)
    assert not mod._is_amr_create(["/usr/bin/gz", "sim", "-name", "amr1"])
    assert not mod._is_amr_create(["/opt/ros/jazzy/lib/ros_gz_sim/create", "-name"])
    assert not mod._is_amr_create([])
    assert not mod._is_amr_create(None)


def test_gui_cmd_matches_sim_sort_cell():
    """통합 launch가 띄우는 화면 명령은 sim_sort_cell.launch.py gazebo_gui 명령과 같다."""
    mod = _launch_module()

    text = (_ROOT / "scripts" / "sim_sort_cell.launch.py").read_text(encoding="utf-8")
    assert f'cmd={list(mod.GUI_CMD)!r}'.replace("'", '"') in text


def _scene_wait(started):
    """생성 종료 처리기가 돌려준 동작에서 (장면 기다림 프로세스, 그 종료 처리기)."""
    _, acts = _ros()
    waits = [a for a in started if isinstance(a, acts.ExecuteProcess) and _text(a.name) == "wait_amr_scene"]
    handlers = _gui_handlers(started)
    assert len(waits) == 1 and len(handlers) == 1
    return waits[0], handlers[0]


@pytest.mark.parametrize("cell, world_launch", [("true", "c_stack.launch.py"), ("false", "sim_sort_cell.launch.py")])
def test_gui_with_amr_starts_after_amr_in_scene(tmp_path, cell, world_launch):
    """gui·amr 둘 다 켜면 월드 launch 화면은 끄고, 이동 로봇 생성이 끝나면 장면 기다림 뒤 화면을 한 번만 띄운다(#758)."""
    mod = _launch_module()
    _, acts = _ros()

    actions = mod.plan(_context(mod, gui="true", cell=cell, world_name="w758"), tmp_path)
    later = _after_world_actions(actions)
    handlers = _gui_handlers(later)

    assert _includes(actions)[world_launch]["gui"] == "false"
    assert len(handlers) == 1
    # 처리기는 로봇 생성 묶음보다 앞에 있어야 생성 종료를 놓치지 않는다
    spawn_at = next(i for i, a in enumerate(later) if "amr_spawn.launch.py" in _includes([a]))
    assert later.index(handlers[0]) < spawn_at

    # 1) 생성 종료 때는 화면이 아니라 장면 기다림을 띄운다
    assert _call(handlers[0], _exit_event(_ARM_CREATE)) is None
    started = _call(handlers[0], _exit_event(_AMR_CREATE))
    assert not _gui_processes(started)
    wait, on_wait = _scene_wait(started)
    cmd = [_text(c) for c in wait.cmd]
    assert Path(cmd[1]).name == "gz_scene_wait.py" and Path(cmd[1]).is_file()
    assert cmd[2:] == ["--world", "w758", "--model", mod.NS, "--timeout-s", str(mod.GUI_WAIT_S)]

    # 2) 기다림이 찾으면 화면을 띄운다
    gui = _gui_processes(_call(on_wait, _exit_event(cmd, returncode=0)))
    assert len(gui) == 1 and [_text(p) for p in gui[0].cmd] == list(mod.GUI_CMD)
    assert isinstance(gui[0]._ExecuteLocal__on_exit, acts.Shutdown)   # 창을 닫으면 전체를 끔(sim_sort_cell과 같음)

    # 두 번째 생성 종료에는 다시 띄우지 않는다
    assert _call(handlers[0], _exit_event(_AMR_CREATE)) is None


def test_gui_starts_with_error_when_scene_wait_times_out(tmp_path):
    """장면 기다림이 상한을 넘겨도 화면은 띄우고, 오류 줄에 상한·종료 코드를 남긴다(#758)."""
    mod = _launch_module()
    _, acts = _ros()

    handler = _gui_handlers(_after_world_actions(mod.plan(_context(mod, gui="true"), tmp_path)))[0]
    _wait, on_wait = _scene_wait(_call(handler, _exit_event(_AMR_CREATE)))
    started = _call(on_wait, _exit_event(["python3"], returncode=1))

    assert len(_gui_processes(started)) == 1
    notes = [_text(a.msg) for a in started if isinstance(a, acts.LogInfo)]
    assert any(n.startswith("오류:") and f"{mod.GUI_WAIT_S} s" in n and "종료 코드 1" in n for n in notes)


def test_gui_starts_even_when_amr_create_fails(tmp_path):
    """생성이 실패하면 장면 기다림 없이 화면을 바로 띄우고, 실패 종료 코드를 기록 줄에 남긴다."""
    mod = _launch_module()
    _, acts = _ros()

    handler = _gui_handlers(_after_world_actions(mod.plan(_context(mod, gui="true"), tmp_path)))[0]
    started = _call(handler, _exit_event(_AMR_CREATE, returncode=1))

    assert len(_gui_processes(started)) == 1
    assert not _gui_handlers(started)
    notes = [_text(a.msg) for a in started if isinstance(a, acts.LogInfo)]
    assert any("종료 코드 1" in n for n in notes)


@pytest.mark.parametrize("gui, amr, cell, world_launch, expected", [
    ("true", "false", "true", "c_stack.launch.py", "true"),
    ("true", "false", "false", "sim_sort_cell.launch.py", "true"),
    ("false", "true", "true", "c_stack.launch.py", "false"),
    ("false", "false", "false", "sim_sort_cell.launch.py", "false"),
])
def test_gui_stays_in_world_launch_otherwise(tmp_path, gui, amr, cell, world_launch, expected):
    """amr:=false거나 gui:=false면 전처럼 월드 launch가 gui 값을 그대로 받고, 늦게 띄우는 처리기는 없다."""
    mod = _launch_module()

    actions = mod.plan(_context(mod, gui=gui, amr=amr, cell=cell), tmp_path)

    assert _includes(actions)[world_launch]["gui"] == expected
    assert not _gui_handlers(_after_world_actions(actions))


# ── 영상 부하 줄이기: 보조 카메라 lazy 다리·중계 구독 방식(#747) ─────────────

def test_aux_camera_arguments_default_to_previous_bridge_and_on_demand_relay(tmp_path):
    """기본값은 lazy 꺼짐(이전 다리)·중계 on-demand이고 c_stack에 그대로 넘어간다."""
    mod = _launch_module()
    defaults = dict((n, d) for n, d, _t in mod.ARGUMENTS)

    assert defaults["aux_camera_lazy"] == "false"
    assert defaults["relay_aux_cameras"] == "on-demand"
    c = _includes(mod.plan(_context(mod), tmp_path))["c_stack.launch.py"]
    assert c["aux_camera_lazy"] == "false"
    assert c["relay_aux_cameras"] == "on-demand"


def test_aux_camera_arguments_pass_through_to_c_stack(tmp_path):
    """lazy 1(=참)은 true로, always는 그대로 c_stack에 넘어간다."""
    mod = _launch_module()

    c = _includes(mod.plan(_context(mod, aux_camera_lazy="1", relay_aux_cameras="always"), tmp_path))["c_stack.launch.py"]

    assert c["aux_camera_lazy"] == "true"
    assert c["relay_aux_cameras"] == "always"


@pytest.mark.parametrize("name, value", [("relay_aux_cameras", "lazy"), ("relay_aux_cameras", ""),
                                         ("aux_camera_lazy", "maybe")])
def test_bad_aux_camera_values_stop_before_launch(tmp_path, name, value):
    """중계 구독 방식·lazy 오타는 실행 폴더 사본을 만들기 전에 오류로 멈춘다."""
    mod = _launch_module()
    run_dir = tmp_path / "run"
    run_dir.mkdir()

    with pytest.raises(Exception, match=name if name == "relay_aux_cameras" else "maybe"):
        mod.plan(_context(mod, **{name: value}), run_dir)

    assert list(run_dir.iterdir()) == []


# ── #752 월드 부하 옵션(그림자·물리 걸음) ─────────────────────────────────

def test_sim_options_default_leaves_world_text_unchanged():
    """기본값(그림자 켬, 걸음 1 ms)이면 월드 글을 한 글자도 바꾸지 않는다."""
    text = _WORLD.read_text(encoding="utf-8")

    assert setup.apply_sim_options(text) == text
    assert setup.apply_sim_options(text, shadows=True, step_ms=1.0) == text


def test_sim_options_shadows_off_changes_only_lights():
    """그림자를 끄면 <light> 안의 cast_shadows만 false가 되고 나머지 글은 그대로다."""
    text = ("<world><light type='directional' name='sun'><cast_shadows>true</cast_shadows></light>"
            "<model><visual><cast_shadows>true</cast_shadows></visual></model></world>")

    out = setup.apply_sim_options(text, shadows=False)

    assert "<light type='directional' name='sun'><cast_shadows>false</cast_shadows></light>" in out
    assert "<visual><cast_shadows>true</cast_shadows></visual>" in out


def test_sim_options_shadows_off_on_real_world():
    """D 창고 월드에서 그림자를 끄면 그림자 켠 빛이 하나도 남지 않는다."""
    out = setup.apply_sim_options(_WORLD.read_text(encoding="utf-8"), shadows=False)

    lights = re.findall(r"<light\b.*?</light>", out, re.S)
    assert lights and not any(re.search(r"<cast_shadows>\s*(true|1)\s*<", b) for b in lights)


def test_sim_options_shadows_off_rejects_world_without_shadow_light():
    """끌 그림자가 없으면(월드가 바뀜) 조용히 넘어가지 않고 거부한다."""
    with pytest.raises(ValueError, match="그림자"):
        setup.apply_sim_options("<world><light><cast_shadows>false</cast_shadows></light></world>", shadows=False)


def test_sim_options_step_two_ms():
    """걸음 2 ms면 max_step_size가 0.002가 되고, real_time_update_rate가 있으면 500으로 맞춘다."""
    out = setup.apply_sim_options(_WORLD.read_text(encoding="utf-8"), step_ms=2.0)
    assert re.findall(r"<max_step_size>([^<]*)<", out) == ["0.002"]

    text = "<physics><max_step_size>0.001</max_step_size><real_time_update_rate>1000</real_time_update_rate></physics>"
    out = setup.apply_sim_options(text, step_ms=2.0)
    assert "<max_step_size>0.002</max_step_size>" in out and "<real_time_update_rate>500</real_time_update_rate>" in out


@pytest.mark.parametrize("count", [0, 2])
def test_sim_options_step_rejects_missing_or_duplicate(count):
    """max_step_size가 없거나 둘 이상이면 거부한다."""
    text = "<world>" + "<max_step_size>0.001</max_step_size>" * count + "</world>"

    with pytest.raises(ValueError, match="정확히 하나"):
        setup.apply_sim_options(text, step_ms=2.0)


@pytest.mark.parametrize("value", ["abc", "", "0", "0.4", "11", "-2"])
def test_parse_sim_step_ms_rejects_bad_values(value):
    """숫자가 아니거나 0.5~10 ms 밖이면 거부한다."""
    with pytest.raises(ValueError, match="sim_step_ms"):
        setup.parse_sim_step_ms(value)


def test_parse_sim_step_ms_accepts_range():
    """범위 안 숫자는 그대로 받는다(정수 글도)."""
    assert setup.parse_sim_step_ms("2") == 2.0
    assert setup.parse_sim_step_ms(" 0.5 ") == 0.5
    assert setup.parse_sim_step_ms("10") == 10.0


def test_launch_default_sim_options_keep_world(tmp_path):
    """launch 기본값이면 월드 사본의 그림자·걸음이 원본과 같다(지금 동작 그대로)."""
    mod = _launch_module()

    inc = _includes(mod.plan(_context(mod), tmp_path))

    out = Path(inc["c_stack.launch.py"]["world"]).read_text(encoding="utf-8")
    assert re.findall(r"<max_step_size>([^<]*)<", out) == ["0.001"]
    assert "<cast_shadows>true</cast_shadows>" in out


def test_launch_sim_options_reach_world_copy(tmp_path):
    """sim_shadows:=false·sim_step_ms:=2를 주면 하위 launch에 넘기는 월드 사본에 반영된다."""
    mod = _launch_module()

    inc = _includes(mod.plan(_context(mod, sim_shadows="false", sim_step_ms="2"), tmp_path))

    out = Path(inc["c_stack.launch.py"]["world"]).read_text(encoding="utf-8")
    assert re.findall(r"<max_step_size>([^<]*)<", out) == ["0.002"]
    assert "<cast_shadows>true</cast_shadows>" not in out


def test_launch_sim_options_alone_make_copy(tmp_path):
    """다른 사본 이유가 없어도(amr:=false, 시작 부품 없음) 그림자를 끄면 사본을 만들어 넘긴다."""
    mod = _launch_module()

    inc = _includes(mod.plan(_context(mod, amr="false", start_parts="", sim_shadows="false"), tmp_path))

    world = Path(inc["c_stack.launch.py"]["world"])
    assert world != _WORLD and world.parent == tmp_path
    assert "<cast_shadows>false</cast_shadows>" in world.read_text(encoding="utf-8")


@pytest.mark.parametrize("over", [{"sim_step_ms": "abc"}, {"sim_step_ms": "20"}, {"sim_shadows": "maybe"}])
def test_launch_rejects_bad_sim_options_before_copy(tmp_path, over):
    """오타·범위 밖이면 사본을 만들기 전에 멈춘다."""
    mod = _launch_module()

    with pytest.raises(Exception):
        mod.plan(_context(mod, **over), tmp_path)
    assert not list(tmp_path.glob("*.sdf"))


# ── #754 월드 접촉 수 상한(sim_max_contacts) ─────────────────────────────

def test_sim_max_contacts_default_leaves_world_text_unchanged():
    """기본값 0이면 월드 글을 바꾸지 않고 <max_contacts>도 넣지 않는다."""
    text = _WORLD.read_text(encoding="utf-8")

    out = setup.apply_sim_options(text, max_contacts=0)

    assert out == text and "<max_contacts>" not in out


def test_sim_max_contacts_inserted_into_physics_on_real_world():
    """D 창고 월드에 4를 주면 <physics> 안에 <max_contacts>4</max_contacts>가 하나 들어가고 나머지는 그대로다."""
    text = _WORLD.read_text(encoding="utf-8")

    out = setup.apply_sim_options(text, max_contacts=4)

    physics = re.findall(r"<physics\b.*?</physics>", out, re.S)
    assert len(physics) == 1 and re.findall(r"<max_contacts>([^<]*)<", physics[0]) == ["4"]
    assert out.count("<max_contacts>") == 1
    assert re.sub(r"\s*<max_contacts>4</max_contacts>", "", out) == text


def test_sim_max_contacts_replaces_existing_value():
    """월드 <physics>에 이미 <max_contacts>가 있으면 새로 더하지 않고 값만 바꾼다."""
    text = "<world><physics name='1ms' type='ignored'><max_contacts>20</max_contacts></physics></world>"

    out = setup.apply_sim_options(text, max_contacts=4)

    assert out == "<world><physics name='1ms' type='ignored'><max_contacts>4</max_contacts></physics></world>"


@pytest.mark.parametrize("count", [0, 2])
def test_sim_max_contacts_rejects_missing_or_duplicate_physics(count):
    """<physics>가 없거나 둘 이상이면 거부한다."""
    text = "<world>" + "<physics name='p'><max_step_size>0.001</max_step_size></physics>" * count + "</world>"

    with pytest.raises(ValueError, match="physics"):
        setup.apply_sim_options(text, max_contacts=4)


@pytest.mark.parametrize("value", ["abc", "", "4.0", "-1", "101", "4x"])
def test_parse_sim_max_contacts_rejects_bad_values(value):
    """정수가 아니거나 0·1~100 밖이면 거부한다(오타가 조용히 기본값이 되지 않게)."""
    with pytest.raises(ValueError, match="sim_max_contacts"):
        setup.parse_sim_max_contacts(value)


def test_parse_sim_max_contacts_accepts_off_and_range():
    """0(넣지 않음)과 1~100 정수는 그대로 받는다."""
    assert setup.parse_sim_max_contacts("0") == 0
    assert setup.parse_sim_max_contacts(" 4 ") == 4
    assert setup.parse_sim_max_contacts("1") == 1
    assert setup.parse_sim_max_contacts("100") == 100


def test_launch_default_has_no_max_contacts(tmp_path):
    """launch 기본값이면 하위 launch에 넘기는 월드 사본에 <max_contacts>가 없다(지금 동작 그대로)."""
    mod = _launch_module()

    inc = _includes(mod.plan(_context(mod), tmp_path))

    out = Path(inc["c_stack.launch.py"]["world"]).read_text(encoding="utf-8")
    assert "<max_contacts>" not in out


def test_launch_sim_max_contacts_reaches_world_copy(tmp_path):
    """sim_max_contacts:=4를 주면 하위 launch에 넘기는 월드 사본 <physics>에 들어간다."""
    mod = _launch_module()

    inc = _includes(mod.plan(_context(mod, sim_max_contacts="4"), tmp_path))

    out = Path(inc["c_stack.launch.py"]["world"]).read_text(encoding="utf-8")
    physics = re.findall(r"<physics\b.*?</physics>", out, re.S)
    assert len(physics) == 1 and "<max_contacts>4</max_contacts>" in physics[0]


def test_launch_sim_max_contacts_alone_makes_copy(tmp_path):
    """다른 사본 이유가 없어도(amr:=false, 시작 부품 없음) 접촉 수 상한을 주면 사본을 만들어 넘기고 원본은 그대로다."""
    mod = _launch_module()
    original = _WORLD.read_text(encoding="utf-8")

    inc = _includes(mod.plan(_context(mod, amr="false", start_parts="", sim_max_contacts="4"), tmp_path))

    world = Path(inc["c_stack.launch.py"]["world"])
    assert world != _WORLD and world.parent == tmp_path
    assert "<max_contacts>4</max_contacts>" in world.read_text(encoding="utf-8")
    assert _WORLD.read_text(encoding="utf-8") == original


@pytest.mark.parametrize("value", ["abc", "4.5", "-1", "500"])
def test_launch_rejects_bad_sim_max_contacts_before_copy(tmp_path, value):
    """sim_max_contacts 오타·범위 밖이면 사본을 만들기 전에 멈춘다."""
    mod = _launch_module()

    with pytest.raises(ValueError, match="sim_max_contacts"):
        mod.plan(_context(mod, sim_max_contacts=value), tmp_path)
    assert not list(tmp_path.glob("*.sdf"))


# ── #765 Mesa 우회(MESA_EXTENSION_OVERRIDE) ───────────────────────────────

def _mesa_env(actions):
    """동작 목록에서 MESA_EXTENSION_OVERRIDE를 넣는 SetEnvironmentVariable 값들."""
    _, acts = _ros()
    return [_text(a.value) for a in actions
            if isinstance(a, acts.SetEnvironmentVariable) and _text(a.name) == "MESA_EXTENSION_OVERRIDE"]


def _logs(actions):
    """동작 목록의 LogInfo 글 모음."""
    _, acts = _ros()
    return [_text(a.msg) for a in actions if isinstance(a, acts.LogInfo)]


def test_mesa_workaround_default_on():
    """mesa_mdi_workaround 기본값은 true다."""
    mod = _launch_module()

    assert dict((n, d) for n, d, _t in mod.ARGUMENTS)["mesa_mdi_workaround"] == "true"


def test_mesa_workaround_sets_env_before_children(tmp_path, monkeypatch):
    """셸 값이 없으면 우회 값을 하위 launch보다 먼저 넣고, 켰다는 기록을 한 줄 남긴다."""
    monkeypatch.delenv("MESA_EXTENSION_OVERRIDE", raising=False)
    mod = _launch_module()
    _, acts = _ros()

    actions = mod.plan(_context(mod), tmp_path)

    assert _mesa_env(actions) == ["-GL_ARB_multi_draw_indirect -GL_ARB_draw_indirect"]
    index = next(i for i, a in enumerate(actions) if isinstance(a, acts.SetEnvironmentVariable)
                 and _text(a.name) == "MESA_EXTENSION_OVERRIDE")
    assert index < min(i for i, a in enumerate(actions) if isinstance(a, acts.GroupAction))
    assert sum("Mesa 우회 켬" in m for m in _logs(actions)) == 1


def test_mesa_workaround_false_leaves_env(tmp_path, monkeypatch):
    """mesa_mdi_workaround:=false면 변수를 넣지 않고 껐다는 기록만 남긴다."""
    monkeypatch.delenv("MESA_EXTENSION_OVERRIDE", raising=False)
    mod = _launch_module()

    actions = mod.plan(_context(mod, mesa_mdi_workaround="false"), tmp_path)

    assert _mesa_env(actions) == []
    assert sum("Mesa 우회 끔" in m for m in _logs(actions)) == 1


def test_mesa_workaround_keeps_shell_value(tmp_path, monkeypatch):
    """셸에 MESA_EXTENSION_OVERRIDE가 있으면(빈 값 포함) 덮지 않고 그대로 뒀다고 기록한다."""
    mod = _launch_module()
    for shell_value in ("-GL_ARB_foo", ""):
        monkeypatch.setenv("MESA_EXTENSION_OVERRIDE", shell_value)

        actions = mod.plan(_context(mod), tmp_path)

        assert _mesa_env(actions) == []
        assert sum("그대로 둠" in m for m in _logs(actions)) == 1


def test_mesa_workaround_typo_stops(tmp_path):
    """mesa_mdi_workaround에 오타를 주면 사본을 만들기 전에 멈춘다."""
    mod = _launch_module()

    with pytest.raises(Exception, match="ture"):
        mod.plan(_context(mod, mesa_mdi_workaround="ture"), tmp_path / "run")
    assert not (tmp_path / "run").exists()


# ── 이동 로봇 두 대(amr_count, #746을 #804에서 지금 구조에 다시 맞춤) ─────────

_PARK_A = ("-0.30", "3.85", "1.5708")   # 대기 자리 PARK_A, 앞이 벽 쪽(#797 안 2, 12-13 확정)
_PARK_B = ("-1.05", "3.85", "1.5708")
_AMR2_CREATE = [*_AMR_CREATE[:-2], "amr2", "--ros-args"]


def _all_includes(actions):
    """plan 결과 안의 하위 launch 목록: [(파일 이름, 넘긴 인자 사전)]. 같은 파일이 여러 번 나와도 모두 담는다."""
    found = []
    for action in actions:
        found += list(_includes([action]).items())
    return found


def _by_namespace(actions):
    """하위 launch를 이름공간별로 묶는다: {이름공간: {파일 이름: 인자 사전}}."""
    by_ns = {}
    for name, args in _all_includes(actions):
        by_ns.setdefault(args["namespace"], {})[name] = args
    return by_ns


def _nodes(actions):
    """동작 목록 안의 ROS 노드: [(이름공간, 실행 파일)]."""
    mod = _launch_module()
    return sorted((_text(a._Node__node_namespace or ""), a.node_executable) for a in actions if isinstance(a, mod.Node))


def _agent_config_dir(actions):
    """동작 목록 안의 에이전트 노드 하나가 받은 config_dir 매개변수.

    launch_ros는 매개변수 값을 치환 묶음(YAML 글)으로 바꿔 두므로 글자로 이은 뒤 YAML로 읽는다.
    """
    mod = _launch_module()
    agents = [a for a in actions if isinstance(a, mod.Node) and a.node_executable == "agent_node"]
    assert len(agents) == 1
    params = {_text(k): v for k, v in agents[0]._Node__parameters[0].items()}
    return yaml.safe_load(_text(params["config_dir"]))


def _scene_waits(started):
    """생성 종료 처리기가 돌려준 동작에서 {장면 기다림 프로세스 이름: (프로세스, 그 종료 처리기)}."""
    _, acts = _ros()
    waits = [a for a in started if isinstance(a, acts.ExecuteProcess) and _text(a.name).startswith("wait_")]
    handlers = _gui_handlers(started)
    assert len(waits) == len(handlers)
    return {_text(w.name): (w, h) for w, h in zip(waits, handlers)}


def test_amr_params_copy_serial_only_when_given(tmp_path):
    """serial을 주면 연결부 VDA 일련번호만 바뀌고, 안 주면 원본 amr_1 그대로다."""
    common = dict(root=_ROOT, mqtt_port=1883, pallets=["pallet_p1"], dock_mode="nav2", dock_check="topic",
                  zone_lock=True)

    one = setup.amr_params_copy(_AMR_NODES, tmp_path / "one.yaml", **common)
    two = setup.amr_params_copy(_AMR_NODES, tmp_path / "two.yaml", serial="amr_2", **common)

    conn_one = yaml.safe_load(one.read_text(encoding="utf-8"))["/**/vda_connector"]["ros__parameters"]
    conn_two = yaml.safe_load(two.read_text(encoding="utf-8"))["/**/vda_connector"]["ros__parameters"]
    assert conn_one["serial_number"] == "amr_1"
    assert conn_two["serial_number"] == "amr_2"
    conn_two["serial_number"] = "amr_1"
    assert conn_one == conn_two   # 일련번호 말고는 같다


def test_agent_config_copy_changes_only_serials_and_layout_path(tmp_path):
    """E 설정 사본: amr.serials만 바뀌고, slots.yaml layout_file은 같은 파일을 가리키는 절대 경로, 나머지는 원본과 같다."""
    out = setup.agent_config_copy(_AGENT_WH, tmp_path / "agent_config", serials=["amr_1", "amr_2"])

    agent_src, agent = _yaml_file(_AGENT_WH / "agent.yaml"), _yaml_file(out / "agent.yaml")
    assert agent["amr"]["serials"] == ["amr_1", "amr_2"]
    agent["amr"]["serials"] = agent_src["amr"]["serials"]
    assert agent == agent_src

    slots_src, slots = _yaml_file(_AGENT_WH / "slots.yaml"), _yaml_file(out / "slots.yaml")
    assert Path(slots["layout_file"]).is_absolute()
    assert Path(slots["layout_file"]) == (_ROOT / slots_src["layout_file"]).resolve()
    slots["layout_file"] = slots_src["layout_file"]
    assert slots == slots_src

    assert (out / "thresholds.yaml").read_text(encoding="utf-8") == \
        (_AGENT_WH / "thresholds.yaml").read_text(encoding="utf-8")
    assert setup.agent_mqtt_port(out) == setup.agent_mqtt_port(_AGENT_WH)


@pytest.mark.parametrize("serials", [[], ["amr_1", "amr_1"], ["amr_1", " "]])
def test_agent_config_copy_rejects_bad_serials(tmp_path, serials):
    """일련번호 목록이 비었거나 겹치거나 빈 이름이면 사본을 만들지 않고 멈춘다."""
    with pytest.raises(ValueError):
        setup.agent_config_copy(_AGENT_WH, tmp_path / "agent_config", serials=serials)
    assert not (tmp_path / "agent_config" / "agent.yaml").exists()


def test_agent_config_copy_reports_missing_layout(tmp_path):
    """slots.yaml layout_file을 원본 폴더에서 위로 찾지 못하면 FileNotFoundError."""
    src = tmp_path / "src"
    src.mkdir()
    for name in ("agent.yaml", "thresholds.yaml"):
        (src / name).write_text((_AGENT_WH / name).read_text(encoding="utf-8"), encoding="utf-8")
    (src / "slots.yaml").write_text("layout_file: no/such/layout.yaml\n", encoding="utf-8")

    with pytest.raises(FileNotFoundError, match="no/such/layout.yaml"):
        setup.agent_config_copy(src, tmp_path / "out", serials=["amr_1", "amr_2"])


def test_amr_count_arguments_declared():
    """amr_count 기본값은 1이고, 자세 인자는 비워 두며(대수별 기본값), 로봇 표와 시작 자세 표가 맞다."""
    mod = _launch_module()
    defaults = {n: d for n, d, _t in mod.ARGUMENTS}

    assert defaults["amr_count"] == "1"
    for name in ("amr_x", "amr_y", "amr_yaw", "amr2_x", "amr2_y", "amr2_yaw"):
        assert defaults[name] == "", name
    assert mod.ROBOTS == (("amr1", "amr_1"), ("amr2", "amr_2"))
    assert mod.START_POSES == {1: (("-2.975", "1.0", "0.0"),), 2: (_PARK_A, _PARK_B)}


def test_amr_count_one_makes_no_second_robot(tmp_path):
    """amr_count:=1(기본): 하위 launch·노드는 amr1 하나뿐, 예전 자리, amr2 사본·E 설정 사본은 없고 에이전트는 E 원본 폴더."""
    mod = _launch_module()

    later = _after_world_actions(mod.plan(_context(mod), tmp_path))

    by_ns = _by_namespace(later)
    assert sorted(by_ns) == ["amr1"]
    for name in ("amr_spawn.launch.py", "amr_nav2.launch.py"):
        args = by_ns["amr1"][name]
        assert (args["x"], args["y"], args["yaw"]) == ("-2.975", "1.0", "0.0")
    assert {ns for ns, _exe in _nodes(later) if ns} == {"amr1"}
    assert sorted(p.name for p in tmp_path.glob("*.yaml")) == ["amr_nav2_params.yaml", "amr_nodes.yaml",
                                                              "keepout_filter_servers.yaml"]
    assert not (tmp_path / "agent_config").exists()
    assert _agent_config_dir(later) == str(_AGENT_WH)


def test_amr_count_one_ignores_amr2_pose(tmp_path):
    """amr_count:=1이면 amr2 자세 인자를 줘도 둘째 로봇을 띄우지 않는다."""
    mod = _launch_module()

    later = _after_world_actions(mod.plan(_context(mod, amr2_x="1.0", amr2_y="2.0"), tmp_path))

    assert sorted(_by_namespace(later)) == ["amr1"]


def test_amr_count_two_starts_amr2_with_own_copies(tmp_path):
    """amr_count:=2: 로봇마다 생성·Nav2·연결부·keepout 서버를 자기 이름공간·자기 사본으로, 자리는 PARK_A·PARK_B로 띄운다."""
    mod = _launch_module()
    _, acts = _ros()

    later = _after_world_actions(mod.plan(_context(mod, amr_count="2"), tmp_path))
    by_ns = _by_namespace(later)

    # 1) 하위 launch: 로봇마다 생성·Nav2·연결부 하나씩
    assert sorted(by_ns) == ["amr1", "amr2"]
    for ns in by_ns:
        assert sorted(by_ns[ns]) == ["amr_nav2.launch.py", "amr_spawn.launch.py", "eyetoarm_amr.launch.py"]

    # 2) 자리: 생성과 AMCL 초기 자세가 같고, amr1 = PARK_A, amr2 = PARK_B
    for ns, pose in (("amr1", _PARK_A), ("amr2", _PARK_B)):
        for name in ("amr_spawn.launch.py", "amr_nav2.launch.py"):
            assert (by_ns[ns][name]["x"], by_ns[ns][name]["y"], by_ns[ns][name]["yaw"]) == pose, (ns, name)

    # 3) 사본: amr1은 예전 이름, amr2는 앞글자 amr2_. 월드·연결부 표·시계 인자는 같다
    a1, a2 = by_ns["amr1"], by_ns["amr2"]
    assert a1["amr_nav2.launch.py"]["params_file"] == str(tmp_path / "amr_nav2_params.yaml")
    assert a1["eyetoarm_amr.launch.py"]["params_file"] == str(tmp_path / "amr_nodes.yaml")
    assert a2["amr_nav2.launch.py"]["params_file"] == str(tmp_path / "amr2_amr_nav2_params.yaml")
    assert a2["eyetoarm_amr.launch.py"]["params_file"] == str(tmp_path / "amr2_amr_nodes.yaml")
    assert a2["eyetoarm_amr.launch.py"]["connector_config"] == a1["eyetoarm_amr.launch.py"]["connector_config"]
    for key in ("world", "start_world", "clock_rate_hz", "bridge_sim_time", "static_tf_sim_time"):
        assert a2["amr_spawn.launch.py"][key] == a1["amr_spawn.launch.py"][key], key
    assert a2["amr_spawn.launch.py"]["start_world"] == "false"   # 둘째도 월드·/clock 다리를 새로 띄우지 않음

    # 4) Nav2 프로세스는 로봇마다 따로(이름도 다름)
    nav2_names = sorted(_text(a.name) for a in later if isinstance(a, acts.ExecuteProcess)
                        and not isinstance(a, mod.Node) and "amr_nav2.launch.py" in _text(a.cmd))
    assert nav2_names == ["amr2_nav2", "amr_nav2"]

    # 5) keepout 서버 셋이 로봇마다 자기 이름공간에, 에이전트는 이름공간 없이 하나
    nodes = _nodes(later)
    for ns in ("amr1", "amr2"):
        assert sorted(exe for n, exe in nodes if n == ns) == ["costmap_filter_info_server", "lifecycle_manager",
                                                               "map_server"]
    assert [exe for n, exe in nodes if not n] == ["agent_node"]

    # 6) 월드 사본은 amr1 include만 뺀다(amr2는 월드에 없음)
    world_copy = Path(a1["amr_spawn.launch.py"]["world"]).read_text(encoding="utf-8")
    assert "<name>amr1</name>" not in world_copy and "<name>amr2</name>" not in world_copy


def test_amr_count_two_pose_arguments_override_park(tmp_path):
    """amr_count:=2에서 자세 인자를 주면 그 값이 PARK 기본값보다 앞서고, 비운 축만 PARK 값을 쓴다."""
    mod = _launch_module()

    later = _after_world_actions(mod.plan(_context(mod, amr_count="2", amr_x="-2.975", amr_y="1.0",
                                                   amr2_yaw="-1.5708"), tmp_path))
    by_ns = _by_namespace(later)

    spawn1, spawn2 = by_ns["amr1"]["amr_spawn.launch.py"], by_ns["amr2"]["amr_spawn.launch.py"]
    assert (spawn1["x"], spawn1["y"], spawn1["yaw"]) == ("-2.975", "1.0", _PARK_A[2])
    assert (spawn2["x"], spawn2["y"], spawn2["yaw"]) == (_PARK_B[0], _PARK_B[1], "-1.5708")


def test_amr_count_two_copies_use_own_namespace_and_serial(tmp_path):
    """amr_count:=2 사본: amr2 연결부 일련번호 amr_2, Nav2 keepout 토픽·keepout 서버 이름이 /amr2/…, amr1 사본은 amr_1·/amr1/…."""
    mod = _launch_module()

    mod.plan(_context(mod, amr_count="2"), tmp_path)

    for prefix, ns, serial in (("", "amr1", "amr_1"), ("amr2_", "amr2", "amr_2")):
        conn = _yaml_file(tmp_path / f"{prefix}amr_nodes.yaml")["/**/vda_connector"]["ros__parameters"]
        assert conn["serial_number"] == serial and conn["mqtt_port"] == 1883
        glob = _yaml_file(tmp_path / f"{prefix}amr_nav2_params.yaml")["global_costmap"]["global_costmap"]
        assert glob["ros__parameters"]["keepout_filter"]["filter_info_topic"] == f"/{ns}/costmap_filter_info"
        servers = _yaml_file(tmp_path / f"{prefix}keepout_filter_servers.yaml")
        assert sorted(servers) == sorted(f"/{ns}/{n}" for n in ("filter_mask_server", "costmap_filter_info_server",
                                                                  "lifecycle_manager_filters"))

    # 두 사본은 일련번호 말고는 같다(Nav2 사본은 keepout 토픽 이름공간 말고 같다)
    one = _yaml_file(tmp_path / "amr_nodes.yaml")
    two = _yaml_file(tmp_path / "amr2_amr_nodes.yaml")
    two["/**/vda_connector"]["ros__parameters"]["serial_number"] = "amr_1"
    assert one == two
    nav_one = (tmp_path / "amr_nav2_params.yaml").read_text(encoding="utf-8")
    nav_two = (tmp_path / "amr2_amr_nav2_params.yaml").read_text(encoding="utf-8")
    assert nav_two.replace("/amr2/", "/amr1/") == nav_one


def test_amr_count_two_agent_uses_config_copy(tmp_path):
    """amr_count:=2·agent:=true면 에이전트는 실행 폴더 E 설정 사본(serials [amr_1, amr_2])을 쓰고, E 원본은 그대로다."""
    mod = _launch_module()
    before = (_AGENT_WH / "agent.yaml").read_text(encoding="utf-8")

    later = _after_world_actions(mod.plan(_context(mod, amr_count="2"), tmp_path))

    config_dir = Path(_agent_config_dir(later))
    assert config_dir == tmp_path / "agent_config"
    assert _yaml_file(config_dir / "agent.yaml")["amr"]["serials"] == ["amr_1", "amr_2"]
    assert (_AGENT_WH / "agent.yaml").read_text(encoding="utf-8") == before


def test_amr_count_two_without_amr_changes_nothing(tmp_path):
    """amr:=false면 amr_count:=2여도 이동 로봇·E 설정 사본을 만들지 않는다(에이전트는 E 원본 폴더)."""
    mod = _launch_module()

    later = _after_world_actions(mod.plan(_context(mod, amr="false", amr_count="2"), tmp_path))

    assert not _all_includes(later)
    assert not (tmp_path / "agent_config").exists()
    assert _agent_config_dir(later) == str(_AGENT_WH)


def test_amr_count_two_without_agent_makes_no_config_copy(tmp_path):
    """agent:=false면 amr_count:=2여도 E 설정 사본을 만들지 않는다(로봇 두 대는 띄움)."""
    mod = _launch_module()

    later = _after_world_actions(mod.plan(_context(mod, agent="false", amr_count="2"), tmp_path))

    assert sorted(_by_namespace(later)) == ["amr1", "amr2"]
    assert not (tmp_path / "agent_config").exists()


@pytest.mark.parametrize("count", ["0", "3", "two", "", "1.0"])
def test_amr_count_bad_value_stops_before_anything(tmp_path, count):
    """amr_count가 1·2가 아니면(amr:=false여도) 실행 폴더도 만들지 않고 멈춘다."""
    mod = _launch_module()

    for amr in ("true", "false"):
        with pytest.raises(ValueError, match="amr_count"):
            mod.plan(_context(mod, amr=amr, amr_count=count), tmp_path / amr)
        assert not (tmp_path / amr).exists()


def test_amr_create_name_matches_given_names():
    """생성 명령에서 이동 로봇 이름을 찾는다: 기본은 amr1만, names를 주면 그 이름들만."""
    mod = _launch_module()

    assert mod._amr_create_name(_AMR_CREATE) == "amr1"
    assert mod._amr_create_name(_AMR2_CREATE) is None
    assert mod._amr_create_name(_AMR2_CREATE, ("amr1", "amr2")) == "amr2"
    assert mod._amr_create_name(_ARM_CREATE, ("amr1", "amr2")) is None
    assert mod._is_amr_create(_AMR2_CREATE, ("amr1", "amr2"))


def test_gui_with_two_amrs_waits_for_both_creates_then_both_scenes(tmp_path):
    """amr_count:=2·gui:=true: 두 생성이 모두 끝나야 장면 기다림 둘을 띄우고, 둘 다 끝나야 화면을 한 번 띄운다."""
    mod = _launch_module()

    handlers = _gui_handlers(_after_world_actions(mod.plan(_context(mod, gui="true", amr_count="2",
                                                                    world_name="w804"), tmp_path)))
    assert len(handlers) == 1

    # 1) 생성: 하나만 끝나면 기록만, 같은 로봇 다시·팔 생성은 무시
    first = _call(handlers[0], _exit_event(_AMR2_CREATE))
    assert first and not _gui_processes(first) and not _gui_handlers(first)
    assert _call(handlers[0], _exit_event(_AMR2_CREATE)) is None
    assert _call(handlers[0], _exit_event(_ARM_CREATE)) is None

    # 2) 둘 다 끝남: 화면이 아니라 로봇마다 장면 기다림
    started = _call(handlers[0], _exit_event(_AMR_CREATE))
    assert not _gui_processes(started)
    waits = _scene_waits(started)
    assert sorted(waits) == ["wait_amr2_scene", "wait_amr_scene"]
    for name, model in (("wait_amr_scene", "amr1"), ("wait_amr2_scene", "amr2")):
        cmd = [_text(c) for c in waits[name][0].cmd]
        assert cmd[2:] == ["--world", "w804", "--model", model, "--timeout-s", str(mod.GUI_WAIT_S)]
    assert _call(handlers[0], _exit_event(_AMR_CREATE)) is None   # 화면 단계로 넘어간 뒤 생성 종료는 무시

    # 3) 기다림: 하나만 끝나면 아직 화면 없음, 둘 다 끝나면 한 번
    assert _call(waits["wait_amr_scene"][1], _exit_event(["python3"])) is None
    gui = _gui_processes(_call(waits["wait_amr2_scene"][1], _exit_event(["python3"])))
    assert len(gui) == 1 and [_text(p) for p in gui[0].cmd] == list(mod.GUI_CMD)


def test_gui_with_two_amrs_reports_scene_wait_timeout_per_robot(tmp_path):
    """두 로봇 장면 기다림 가운데 하나가 상한을 넘기면 그 로봇만 오류 줄로 남기고 화면은 띄운다."""
    mod = _launch_module()
    _, acts = _ros()

    handler = _gui_handlers(_after_world_actions(mod.plan(_context(mod, gui="true", amr_count="2"), tmp_path)))[0]
    _call(handler, _exit_event(_AMR_CREATE))
    waits = _scene_waits(_call(handler, _exit_event(_AMR2_CREATE)))

    _call(waits["wait_amr2_scene"][1], _exit_event(["python3"], returncode=1))
    started = _call(waits["wait_amr_scene"][1], _exit_event(["python3"], returncode=0))

    assert len(_gui_processes(started)) == 1
    notes = [_text(a.msg) for a in started if isinstance(a, acts.LogInfo)]
    assert [n for n in notes if n.startswith("오류:")] == [
        f"오류: {mod.GUI_WAIT_S} s 안에 서버 장면에서 amr2를 못 봄(종료 코드 1), 화면에 로봇이 안 보일 수 있음. "
        "Gazebo 화면은 띄움"]
    assert any("amr1 확인" in n for n in notes)


def test_gui_with_two_amrs_reports_failed_create(tmp_path):
    """두 로봇 가운데 하나가 생성에 실패하면 둘 다 끝났을 때 장면 기다림 없이 화면을 띄우고, 실패한 로봇과 종료 코드를 남긴다."""
    mod = _launch_module()
    _, acts = _ros()

    handler = _gui_handlers(_after_world_actions(mod.plan(_context(mod, gui="true", amr_count="2"), tmp_path)))[0]
    _call(handler, _exit_event(_AMR_CREATE))
    started = _call(handler, _exit_event(_AMR2_CREATE, returncode=2))

    assert len(_gui_processes(started)) == 1
    assert not _gui_handlers(started)
    notes = [_text(a.msg) for a in started if isinstance(a, acts.LogInfo)]
    assert any("amr2(종료 코드 2)" in n for n in notes)
    assert not any("amr1(종료 코드" in n for n in notes)


def test_gui_with_two_amrs_handler_registered_before_spawns(tmp_path):
    """amr_count:=2에서도 화면 처리기는 두 로봇 생성 묶음보다 앞에 하나만 있다(생성 종료를 놓치지 않게)."""
    mod = _launch_module()

    later = _after_world_actions(mod.plan(_context(mod, gui="true", amr_count="2"), tmp_path))
    handlers = _gui_handlers(later)
    spawns = [i for i, a in enumerate(later) if "amr_spawn.launch.py" in _includes([a])]

    assert len(handlers) == 1 and len(spawns) == 2
    assert later.index(handlers[0]) < min(spawns)


# --- #808 부하 줄이기 기본값 ---

def test_load_saving_defaults_808():
    """#808 기본값: 시계 줄이기 넷은 켜고, Gazebo 화면은 끄고, 물리 걸음은 1 ms 그대로. 설명에 되돌리는 값이 있다."""
    mod = _launch_module()
    defaults = {n: d for n, d, _t in mod.ARGUMENTS}
    helps = {n: t for n, _d, t in mod.ARGUMENTS}

    # 1) 줄이기 넷과 그대로 두는 값
    assert defaults["clock_rate_hz"] == "100"
    assert defaults["c_single_clock"] == "true"
    assert defaults["amr_trim_sim_time"] == "true"
    assert defaults["agent_inbox_wakeup"] == "event"
    assert defaults["gui"] == "false"
    assert defaults["sim_step_ms"] == "1"

    # 2) 인자 설명마다 예전 동작으로 되돌리는 값을 적었다
    for name, old in (("clock_rate_hz", "0 ="), ("c_single_clock", "false ="), ("amr_trim_sim_time", "false ="),
                      ("agent_inbox_wakeup", "timer(")):
        assert old in helps[name], name
