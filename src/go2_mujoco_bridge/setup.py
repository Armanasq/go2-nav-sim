from glob import glob
from setuptools import setup

package_name = 'go2_mujoco_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'bridge = go2_mujoco_bridge.bridge:main',
            'bridge_lifecycle = go2_mujoco_bridge.bridge:main_lifecycle',
            'probe = go2_mujoco_bridge.probe:main',
            'tf_check = go2_mujoco_bridge.clients:tf_main',
            'action_check = go2_mujoco_bridge.clients:action_main',
        ],
    },
)
