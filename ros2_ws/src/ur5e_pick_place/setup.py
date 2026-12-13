from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'ur5e_pick_place'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'config', 'iodd'), glob('config/iodd/*.xml')),
        (os.path.join('share', package_name, 'config', 'iodd', 'fixtures'), glob('test/fixtures/*.xml')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'web_ui'), glob('web_ui/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robotics Developer',
    maintainer_email='developer@example.com',
    description='Containerized ROS 2 Lyrical UR5e pick-and-place system with Gazebo, MoveIt 2, MQTT, and dynamic IODD gripper control.',
    license='Apache-2.0',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'vision_publisher_node = ur5e_pick_place.vision.vision_publisher_node:main',
            'gripper_iodd_node = ur5e_pick_place.gripper.gripper_iodd_node:main',
            'pick_place_node = ur5e_pick_place.pick_place.pick_place_node:main',
            'web_ui_node = ur5e_pick_place.web_ui.web_ui_node:main',
            'console_monitor_node = ur5e_pick_place.console.console_monitor_node:main',
        ],
    },
)
