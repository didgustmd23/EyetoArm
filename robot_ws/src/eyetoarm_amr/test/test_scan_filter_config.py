"""다리 지우기 필터 설정 파일(config/scan_filter.yaml)과 launch 인자(켬·끔, 입출력 토픽) 시험(ROS 실행 없음)."""
import importlib.util
from pathlib import Path

import pytest
import yaml

from eyetoarm_amr.scan_footprint import parse_polygon

PKG = Path(__file__).resolve().parents[1]
CONFIG = PKG / 'config' / 'scan_filter.yaml'
NAV2_PARAMS = PKG.parents[2] / 'config' / 'nav2' / 'amr_nav2_params.yaml'   # 저장소의 B Nav2 설정
B_SWITCHER = PKG.parents[2] / 'scripts' / 'b_footprint_switcher.py'


def params():
    """설정 파일의 필터 노드 매개변수."""
    data = yaml.safe_load(CONFIG.read_text(encoding='utf-8'))
    return data['/**/scan_footprint_filter']['ros__parameters']


def test_config_has_required_parameters():
    """필수 매개변수(외곽 토픽·시작 다각형·외곽 프레임·여유)가 있고 노드가 선언한 이름과 같다."""
    p = params()
    assert set(p) == {'footprint_topic', 'polygon', 'polygon_frame', 'polygon_padding'}
    assert p['polygon_padding'] == 0.015


def test_footprint_topic_is_b_local_footprint_relative():
    """외곽 토픽은 B 외곽 노드가 내는 이름공간 상대 이름 local_costmap/footprint다."""
    assert params()['footprint_topic'] == 'local_costmap/footprint'
    assert '{c}/footprint' in B_SWITCHER.read_text(encoding='utf-8')     # B 노드가 local_costmap/footprint에 냄


def test_start_polygon_is_robot_body_same_as_nav2():
    """시작 다각형은 로봇 몸체 0.40 x 0.30이고 Nav2 설정 외곽(지역·전역)과 같다."""
    body = parse_polygon(params()['polygon'])
    xs, ys = [p[0] for p in body], [p[1] for p in body]
    assert (max(xs) - min(xs), max(ys) - min(ys)) == pytest.approx((0.40, 0.30))
    nav2 = yaml.safe_load(NAV2_PARAMS.read_text(encoding='utf-8'))
    for costmap in ('local_costmap', 'global_costmap'):
        assert parse_polygon(nav2[costmap][costmap]['ros__parameters']['footprint']) == body


def test_polygon_frame_matches_costmap_base_frame():
    """외곽 프레임은 B 외곽을 받는 costmap의 robot_base_frame(base_link)과 같다."""
    nav2 = yaml.safe_load(NAV2_PARAMS.read_text(encoding='utf-8'))
    frame = params()['polygon_frame']
    assert frame == 'base_link'
    for costmap in ('local_costmap', 'global_costmap'):
        assert nav2[costmap][costmap]['ros__parameters']['robot_base_frame'] == frame


def load_launch(monkeypatch):
    """launch 파일을 모듈로 읽고 패키지 경로 찾기를 이 소스 폴더로 바꾼다(설치 없이)."""
    spec = importlib.util.spec_from_file_location('amr_launch', PKG / 'launch' / 'eyetoarm_amr.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _name: str(PKG))
    return module


def evaluate(monkeypatch, **args):
    """기본값 + 주어진 인자로 launch를 풀어 필터 노드가 켜지는지와 매개변수 사전을 돌려준다."""
    pytest.importorskip('launch_ros')
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch_ros.actions import Node

    ld = load_launch(monkeypatch).generate_launch_description()
    context = LaunchContext()
    for entity in ld.entities:
        if isinstance(entity, DeclareLaunchArgument):
            context.launch_configurations[entity.name] = args.get(entity.name, entity.default_value[0].perform(context)
                                                                  if entity.default_value else '')
    nodes = [e for e in ld.entities if isinstance(e, Node) and e.node_executable == 'scan_footprint_filter']
    assert len(nodes) == 1
    node = nodes[0]
    enabled = node.condition.evaluate(context)
    # launch_ros Node는 매개변수를 공개 속성으로 내주지 않아 정규화된 내부 값(설정 파일, 덮어쓰기 사전)을 푼다
    config, overrides = node._Node__parameters
    resolved = {k[0].perform(context): (v[0].perform(context) if isinstance(v, tuple) else str(v))
                for k, v in overrides.items()}
    return enabled, str(config.evaluate(context)), resolved


def test_launch_filter_on_by_default(monkeypatch):
    """인자 없이 띄우면 필터가 켜지고 scan → scan_filtered, 설정은 패키지 scan_filter.yaml이다."""
    enabled, config, p = evaluate(monkeypatch)
    assert enabled is True
    assert Path(config) == CONFIG
    assert (p['input_topic'], p['output_topic']) == ('scan', 'scan_filtered')
    assert p['use_sim_time'] == 'False'      # 필터는 시뮬 /clock을 받지 않음(CPU, #581)


def test_launch_filter_off_and_topics(monkeypatch):
    """scan_filter:=false면 끄고, scan_in·scan_out 인자가 입출력 토픽으로 간다."""
    enabled, _, _ = evaluate(monkeypatch, scan_filter='false')
    assert enabled is False
    enabled, _, p = evaluate(monkeypatch, scan_in='scan_raw', scan_out='scan_legs_removed')
    assert enabled is True
    assert (p['input_topic'], p['output_topic']) == ('scan_raw', 'scan_legs_removed')
