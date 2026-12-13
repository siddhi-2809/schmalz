"""Launch file for the simulated vision publisher node."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue



def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('ur5e_pick_place')
    default_params = os.path.join(pkg_share, 'config', 'vision_params.yaml')

    scenario_arg = DeclareLaunchArgument(
        'scenario',
        default_value='all',
        description='Detection scenario: all, valid, low_confidence, invalid, out_of_workspace',
    )
    confidence_arg = DeclareLaunchArgument(
        'confidence_threshold',
        default_value='0.70',
        description='Minimum detection confidence in [0.0, 1.0]',
    )
    #condition for the vision to work in simulat
    vision_node = Node(
        package='ur5e_pick_place',
        executable='vision_publisher_node',
        name='vision_publisher_node',
        output='screen',
        parameters=[
            default_params,
            {
                'scenario': LaunchConfiguration('scenario'),
                'confidence_threshold': ParameterValue(
                    LaunchConfiguration('confidence_threshold'), value_type=float
                ),
            },
        ],
    )

    return LaunchDescription([
        scenario_arg,
        confidence_arg,
        vision_node,
    ])
