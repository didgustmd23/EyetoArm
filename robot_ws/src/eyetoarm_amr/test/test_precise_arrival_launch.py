"""launch의 정밀 도착 기본값 시험(#620, ROS 실행 없음): 기본 켬(패키지에 설치한 B BT), 빈 값이면 끔."""
import importlib.util
import re
from pathlib import Path

import pytest

from eyetoarm_amr.settings import load_settings, make_precise_arrival

PKG = Path(__file__).resolve().parents[1]
REPO_BT = PKG.parents[2] / 'config' / 'nav2' / 'bt' / 'b_nav_to_pose_precise.xml'   # B 원본
CONNECTOR_CFG = PKG / 'config' / 'vda_connector.yaml'


def connector_params(monkeypatch, share: Path, **args) -> dict:
    """launch를 패키지 경로 share로 풀어 연결부 노드의 덮어쓰기 매개변수 사전을 돌려준다."""
    pytest.importorskip('launch_ros')
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch_ros.actions import Node

    spec = importlib.util.spec_from_file_location('amr_launch_pa', PKG / 'launch' / 'eyetoarm_amr.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _name: str(share))
    ld = module.generate_launch_description()

    context = LaunchContext()
    for entity in ld.entities:
        if isinstance(entity, DeclareLaunchArgument):
            context.launch_configurations[entity.name] = args.get(entity.name, entity.default_value[0].perform(context)
                                                                  if entity.default_value else '')
    nodes = [e for e in ld.entities if isinstance(e, Node) and e.node_executable == 'vda_connector']
    assert len(nodes) == 1

    # launch_ros Node는 매개변수를 공개 속성으로 내주지 않아 정규화된 내부 값(설정 파일, 덮어쓰기 사전)을 푼다
    _, overrides = nodes[0]._Node__parameters
    out = {}
    for k, v in overrides.items():
        name = k[0].perform(context)
        if hasattr(v, 'evaluate'):          # ParameterValue(형을 정한 값)는 launch가 하듯 평가
            out[name] = v.evaluate(context)
        elif isinstance(v, tuple):
            out[name] = ''.join(s.perform(context) for s in v)
        else:
            out[name] = v
    return out


def test_setup_installs_repo_precise_bt():
    """setup.py가 저장소 B 정밀 BT를 share/eyetoarm_amr/bt/에 설치한다(원본 파일이 있음)."""
    text = (PKG / 'setup.py').read_text(encoding='utf-8')
    m = re.search(r"\('share/' \+ package_name \+ '/bt', \['([^']+)'\]\)", text)
    assert m is not None
    assert (PKG / m.group(1)).resolve() == REPO_BT.resolve()
    assert REPO_BT.is_file()


def test_launch_precise_arrival_on_by_default(monkeypatch, tmp_path):
    """인자 없이 띄우면 연결부 precise_arrival_bt = <share>/bt/b_nav_to_pose_precise.xml이고, 그 값으로 정밀 도착이 켜진다."""
    bt = tmp_path / 'bt' / 'b_nav_to_pose_precise.xml'
    bt.parent.mkdir()
    bt.write_text(REPO_BT.read_text(encoding='utf-8'), encoding='utf-8')

    p = connector_params(monkeypatch, tmp_path)

    assert p['precise_arrival_bt'] == str(bt)
    arrival = make_precise_arrival(load_settings(str(CONNECTOR_CFG), 'map').precise_nodes, p['precise_arrival_bt'])
    assert arrival.enabled
    assert 'CELL_1' in arrival.nodes


def test_launch_precise_arrival_off_with_empty(monkeypatch, tmp_path):
    """precise_arrival_bt:=''이면 연결부에 빈 값이 가고 정밀 도착이 꺼진다."""
    p = connector_params(monkeypatch, tmp_path, precise_arrival_bt='')

    assert p['precise_arrival_bt'] == ''
    arrival = make_precise_arrival(load_settings(str(CONNECTOR_CFG), 'map').precise_nodes, p['precise_arrival_bt'])
    assert not arrival.enabled


def test_installed_share_has_precise_bt():
    """설치된 패키지(colcon build 뒤)의 share/eyetoarm_amr/bt에 B 원본과 같은 BT가 있다."""
    ament = pytest.importorskip('ament_index_python.packages')
    try:
        share = Path(ament.get_package_share_directory('eyetoarm_amr'))
    except ament.PackageNotFoundError:
        pytest.skip('eyetoarm_amr가 설치되지 않음')
    installed = share / 'bt' / 'b_nav_to_pose_precise.xml'
    assert installed.read_text(encoding='utf-8') == REPO_BT.read_text(encoding='utf-8')
