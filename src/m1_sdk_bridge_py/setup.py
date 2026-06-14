from setuptools import setup
import os
from glob import glob

package_name = 'm1_sdk_bridge_py'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nvidia',
    maintainer_email='nvidia@todo.todo',
    description='M1 SDK Bridge - Python ROS2 node for stable robot control',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'm1_sdk_bridge = m1_sdk_bridge_py.m1_sdk_bridge_node:main',
            'm1_sdk_simple = m1_sdk_bridge_py.m1_sdk_bridge_simple:main',
            'm1_sdk_full = m1_sdk_bridge_py.m1_sdk_bridge_full:main',
            'm1_ros_controller = m1_sdk_bridge_py.m1_ros_controller:main'
        ],
    },
)
