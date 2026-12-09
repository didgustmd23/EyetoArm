from glob import glob

from setuptools import setup

package_name = 'central_agent'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name, package_name + '.tools'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/config_warehouse', glob('config_warehouse/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='EyetoArm E 담당 (TODO)',
    maintainer_email='todo@example.com',
    description='EyetoArm 중앙 에이전트(E) 패키지',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'agent_node = central_agent.agent_node:main',
            'fake_amr = central_agent.tools.fake_amr:main',
            'fake_bin_counts = central_agent.tools.fake_bin_counts:main',
            'run_scenarios = central_agent.tools.run_scenarios:main',
            'agent_cmd = central_agent.tools.agent_cmd:main',
            'eval_report = central_agent.tools.eval_report:main',
        ],
    },
)
