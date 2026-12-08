from glob import glob

from setuptools import setup

package_name = 'eyetoarm_amr'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        # B 정밀 도착 BT(원본 저장소 config/nav2/bt/, B 파일)를 그대로 복사해 launch 기본값으로 씀(#620)
        ('share/' + package_name + '/bt', ['../../../config/nav2/bt/b_nav_to_pose_precise.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='EyetoArm 담당자 A (로봇 실행)',
    maintainer_email='todo@example.com',
    description='EyetoArm 이동 로봇 쪽: VDA 5050 3.0.0 연결부, 모의 배터리, 파레트 들기',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'vda_connector = eyetoarm_amr.vda_connector_node:main',
            'battery = eyetoarm_amr.battery_node:main',
            'lift = eyetoarm_amr.lift_node:main',
            'scan_footprint_filter = eyetoarm_amr.scan_footprint_filter_node:main',
        ],
    },
)
