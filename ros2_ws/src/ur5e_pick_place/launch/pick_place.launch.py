"""Integrated launch file for UR5e Gazebo simulation, MoveIt 2, Vision, Gripper, and Pick-Place."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('ur5e_pick_place')
    ur_sim_share = get_package_share_directory('ur_simulation_gz')
    ur_moveit_share = get_package_share_directory('ur_moveit_config')

    world_path = os.path.join(pkg_share, 'worlds', 'pick_place_workcell.sdf')
    urdf_path = os.path.join(pkg_share, 'urdf', 'ur5e_workcell.urdf.xacro')
    controllers_path = os.path.join(ur_sim_share, 'config', 'ur_controllers.yaml')

    vision_params_path = os.path.join(pkg_share, 'config', 'vision_params.yaml')
    gripper_params_path = os.path.join(pkg_share, 'config', 'gripper_params.yaml')
    pick_place_params_path = os.path.join(pkg_share, 'config', 'pick_place_params.yaml')

    gazebo_gui_arg = DeclareLaunchArgument(
        'gazebo_gui',
        default_value='false',
        description='Start Gazebo GUI when true (headless server when false)',
    )
    launch_rviz_arg = DeclareLaunchArgument(
        'launch_rviz',
        default_value='false',
        description='Start RViz2 MoveIt visualization when true',
    )
    simulation_mode_arg = DeclareLaunchArgument(
        'simulation_mode',
        default_value='true',
        description='Enable simulated gripper adapter when TwoGrip XML is absent',
    )
    iodd_file_arg = DeclareLaunchArgument(
        'iodd_file',
        default_value='',
        description='Optional override path to TwoGrip-TG200-IODD1.1.xml',
    )
    auto_start_arg = DeclareLaunchArgument(
        'auto_start',
        default_value='true',
        description='Automatically run pick-and-place cycle once simulation is ready',
    )
    scenario_arg = DeclareLaunchArgument(
        'scenario',
        default_value='all',
        description='Vision detection scenario: all, valid, low_confidence, invalid, out_of_workspace',
    )
    launch_web_ui_arg = DeclareLaunchArgument(
        'launch_web_ui',
        default_value='true',
        description='Start lightweight HMI Web UI dashboard on port 8080',
    )
    web_ui_port_arg = DeclareLaunchArgument(
        'web_ui_port',
        default_value='8080',
        description='HTTP/SSE port for the Web UI dashboard',
    )
    launch_console_arg = DeclareLaunchArgument(
        'launch_console',
        default_value='true',
        description='Start clean HMI console monitor node',
    )
    log_mode_arg = DeclareLaunchArgument(
        'log_mode',
        default_value='normal',
        description='Logging mode: normal or debug',
    )

    ur_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ur_sim_share, 'launch', 'ur_sim_control.launch.py')
        ),
        launch_arguments={
            'ur_type': 'ur5e',
            'safety_limits': 'true',
            'controllers_file': controllers_path,
            'description_file': urdf_path,
            'launch_rviz': 'false',
            'gazebo_gui': LaunchConfiguration('gazebo_gui'),
            'world_file': world_path,
        }.items(),
    )

    ur_moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ur_moveit_share, 'launch', 'ur_moveit.launch.py')
        ),
        launch_arguments={
            'ur_type': 'ur5e',
            'use_sim_time': 'true',
            'launch_rviz': LaunchConfiguration('launch_rviz'),
            'launch_servo': 'false',
        }.items(),
    )

    vision_node = Node(
        package='ur5e_pick_place',
        executable='vision_publisher_node',
        name='vision_publisher_node',
        output='screen',
        parameters=[
            vision_params_path,
            {
                'use_sim_time': True,
                'publish_static_camera_tf': False,
                'scenario': LaunchConfiguration('scenario'),
            },
        ],
    )

    gripper_node = Node(
        package='ur5e_pick_place',
        executable='gripper_iodd_node',
        name='gripper_iodd_node',
        output='screen',
        parameters=[
            gripper_params_path,
            {
                'use_sim_time': True,
                'simulation_mode': ParameterValue(
                    LaunchConfiguration('simulation_mode'), value_type=bool
                ),
                'iodd_file': LaunchConfiguration('iodd_file'),
            },
        ],
    )

    pick_place_node = Node(
        package='ur5e_pick_place',
        executable='pick_place_node',
        name='pick_place_node',
        output='screen',
        parameters=[
            pick_place_params_path,
            {
                'use_sim_time': True,
                'auto_start': ParameterValue(
                    LaunchConfiguration('auto_start'), value_type=bool
                ),
            },
        ],
    )

    web_ui_node = Node(
        package='ur5e_pick_place',
        executable='web_ui_node',
        name='web_ui_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_web_ui')),
        parameters=[{
            'use_sim_time': True,
            'host': '0.0.0.0',
            'port': ParameterValue(LaunchConfiguration('web_ui_port'), value_type=int),
            'base_frame_id': 'base_link',
            'ee_frame_id': 'gripper_tcp',
        }],
    )

    console_monitor_node = Node(
        package='ur5e_pick_place',
        executable='console_monitor_node',
        name='console_monitor_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_console')),
        parameters=[{
            'log_mode': LaunchConfiguration('log_mode'),
        }],
    )

    # Give Gazebo and MoveIt time to spawn robot_state_publisher and controllers cleanly
    delayed_app_nodes = TimerAction(
        period=4.0,
        actions=[vision_node, gripper_node, pick_place_node],
    )

    return LaunchDescription([
        gazebo_gui_arg,
        launch_rviz_arg,
        simulation_mode_arg,
        iodd_file_arg,
        auto_start_arg,
        scenario_arg,
        launch_web_ui_arg,
        web_ui_port_arg,
        launch_console_arg,
        log_mode_arg,
        ur_control_launch,
        ur_moveit_launch,
        console_monitor_node,
        web_ui_node,
        delayed_app_nodes,
    ])
