import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('sam_bot_description')
    nav2_pkg = get_package_share_directory('nav2_bringup')

    map_yaml    = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    rviz_config = LaunchConfiguration('rviz_config')
    use_rviz    = LaunchConfiguration('rviz')
    delay       = LaunchConfiguration('nav_delay')
    robot_name  = LaunchConfiguration('robot')

    args = [
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'floor1.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(pkg, 'config', 'nav2_params_two_floors.yaml')),
        DeclareLaunchArgument('rviz', default_value='True'),
        DeclareLaunchArgument('rviz_config',
                              default_value=os.path.join(nav2_pkg, 'rviz', 'nav2_default_view.rviz')),
        DeclareLaunchArgument('nav_delay', default_value='40.0'),
        DeclareLaunchArgument('robot', default_value='sam_bot'),
    ]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'gazebo.launch.py'))
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_pkg, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_yaml,
            'params_file': params_file,
            'use_sim_time': 'true',
            'use_composition': 'False',
            'autostart': 'true',
            'log_level': 'warn',
        }.items(),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        output='log',
        condition=IfCondition(use_rviz),
    )

    elevator = ExecuteProcess(
        cmd=['python3', os.path.join(pkg, 'scripts', 'elevator_simple.py')],
        output='screen',
        additional_env={
            'ROBOT': robot_name,
            'MAPS_DIR': os.path.join(pkg, 'maps'),
            'TELEPORT_YAW': '-1.5708',   
            'INITIAL_POSE_YAW': '0.0',
        },
    )

    mask_yaml = os.path.join(pkg, 'maps', 'floor1_keepout.yaml')

    keepout_mask_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='keepout_filter_mask_server',
        output='screen',
        parameters=[{
            'yaml_filename': mask_yaml,
            'topic_name': '/keepout_mask',
            'frame_id': 'map',
            'use_sim_time': True,
        }],
    )

    filter_info_server = Node(
        package='nav2_map_server',
        executable='costmap_filter_info_server',
        name='costmap_filter_info_server',
        output='screen',
        parameters=[{
            'type': 0,
            'filter_info_topic': '/costmap_filter_info',
            'mask_topic': '/keepout_mask',
            'base': 0.0,
            'multiplier': 1.0,
            'use_sim_time': True,
        }],
    )

    keepout_lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_keepout',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': [
                'keepout_filter_mask_server',
                'costmap_filter_info_server',
            ],
        }],
    )

    delayed = TimerAction(
        period=delay,
        actions=[
            nav2_launch,
            keepout_mask_server,
            filter_info_server,
            keepout_lifecycle,
            rviz,
            elevator,
        ],
    )

    return LaunchDescription(args + [sim, delayed])
