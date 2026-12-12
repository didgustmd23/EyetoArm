"""eyetoarm_amr 노드(연결부·배터리·들기·다리 지우기 필터)를 로봇 이름공간 안에 띄운다. Gazebo·Nav2·MQTT 브로커는 따로.

다리 지우기 필터(scan_footprint_filter, A 로봇 실행 상세설계 §4.1 1번)는 기본으로 켠다(scan_filter:=false로 끔).
입력 scan_in(기본 scan) → 출력 scan_out(기본 scan_filtered), 설정 scan_filter_config.

정밀 도착(#598)도 기본으로 켠다(A 결정 2026-12-08, #620: 라이다 0.06 m에서는 정밀 도착 없이 셀 집기가 자주 실패).
연결부 매개변수 precise_arrival_bt를 launch 인자 precise_arrival_bt로 주며, 기본값은 빌드 때 패키지에 함께 설치한
B 정밀 도착 BT(share/eyetoarm_amr/bt/b_nav_to_pose_precise.xml, 원본 config/nav2/bt/)다. precise_arrival_bt:=''이면 끈다.
이 인자가 params_file의 precise_arrival_bt보다 앞선다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """노드 4개와 인자(namespace, params_file, connector_config, 정밀 도착 BT, 필터 켜기·설정·입출력 토픽)."""
    share = get_package_share_directory('eyetoarm_amr')
    ns = LaunchConfiguration('namespace')
    params = LaunchConfiguration('params_file')
    connector_cfg = LaunchConfiguration('connector_config')
    remap_tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='amr1', description='로봇 이름공간 = Gazebo 모델 이름'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'config', 'amr_nodes.yaml')),
        DeclareLaunchArgument('connector_config', default_value=os.path.join(share, 'config', 'vda_connector.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('lift_service_sim_time', default_value='true',
                              description='#752b: false면 들기 서비스 노드만 /clock을 받지 않음(입력 노드는 use_sim_time 그대로)'),
        DeclareLaunchArgument('precise_arrival_bt', default_value=os.path.join(share, 'bt', 'b_nav_to_pose_precise.xml'),
                              description="정밀 도착 BT 절대 경로(기본 = 패키지에 설치한 B BT). ''이면 정밀 도착 끔"),
        DeclareLaunchArgument('scan_filter', default_value='true', description='true면 다리 지우기 필터를 띄움'),
        DeclareLaunchArgument('scan_filter_config', default_value=os.path.join(share, 'config', 'scan_filter.yaml')),
        DeclareLaunchArgument('scan_in', default_value='scan', description='필터 입력 스캔(이름공간 상대)'),
        DeclareLaunchArgument('scan_out', default_value='scan_filtered', description='필터 출력 스캔(이름공간 상대)'),
        Node(package='eyetoarm_amr', executable='battery', namespace=ns, name='battery', output='screen',
             parameters=[params, {'use_sim_time': LaunchConfiguration('use_sim_time')}], remappings=remap_tf),
        Node(package='eyetoarm_amr', executable='lift', namespace=ns, name='lift', output='screen',
             parameters=[params, {'use_sim_time': LaunchConfiguration('use_sim_time'),
                                  'service_use_sim_time': ParameterValue(LaunchConfiguration('lift_service_sim_time'),
                                                                         value_type=bool)}],
             remappings=remap_tf),
        Node(package='eyetoarm_amr', executable='vda_connector', namespace=ns, name='vda_connector', output='screen',
             # precise_arrival_bt는 빈 값도 문자열로 넘기도록 형을 정함(빈 값 = 끔)
             parameters=[params, {'config_file': connector_cfg, 'use_sim_time': LaunchConfiguration('use_sim_time'),
                                  'precise_arrival_bt': ParameterValue(LaunchConfiguration('precise_arrival_bt'),
                                                                       value_type=str)}],
             remappings=remap_tf),
        Node(package='eyetoarm_amr', executable='scan_footprint_filter', namespace=ns, name='scan_footprint_filter',
             output='screen', condition=IfCondition(LaunchConfiguration('scan_filter')),
             parameters=[LaunchConfiguration('scan_filter_config'),
                         {'input_topic': LaunchConfiguration('scan_in'),
                          'output_topic': LaunchConfiguration('scan_out'),
                          # 시계를 쓰지 않으므로(입력 스캔 시각을 그대로 내고 TF는 최신 값) 시뮬 /clock(약 1 kHz)을 받지 않음.
                          # 받으면 그것만으로 CPU 약 25 %(#581 측정, 스캔 처리 자체는 1 % 안팎)
                          'use_sim_time': False}],
             remappings=remap_tf),
    ])
