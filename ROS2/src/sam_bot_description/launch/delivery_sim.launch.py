import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('sam_bot_description')
    nav2_pkg = get_package_share_directory('nav2_bringup')
    slam_pkg = get_package_share_directory('slam_toolbox')

    slam = LaunchConfiguration('slam')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    slam_params = LaunchConfiguration('slam_params_file')
    rviz_config = LaunchConfiguration('rviz_config')
    use_rviz = LaunchConfiguration('rviz')
    delay = LaunchConfiguration('nav_delay')

    args = [
        DeclareLaunchArgument('slam', default_value='False',
                              description='true = map with SLAM Toolbox, false = navigate with Nav2/AMCL'),
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'hospital.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(pkg, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('slam_params_file', default_value=os.path.join(pkg, 'config', 'slam_params.yaml')),
        DeclareLaunchArgument('rviz', default_value='True'),
        DeclareLaunchArgument('rviz_config',
                              default_value=os.path.join(nav2_pkg, 'rviz', 'nav2_default_view.rviz')),
        DeclareLaunchArgument('nav_delay', default_value='40.0',
                              description='seconds to wait for the robot and controllers before Nav2/SLAM'),
    ]

    
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'gazebo.launch.py'))
    )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_pkg, 'launch', 'online_async_launch.py')),
        launch_arguments={'slam_params_file': slam_params, 'use_sim_time': 'true'}.items(),
        condition=IfCondition(slam),
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_pkg, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_yaml,
            'params_file': params_file,
            'use_sim_time': 'true',
            'log_level': 'warn',
        }.items(),
        condition=UnlessCondition(slam),
        
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        output='log',
        condition=IfCondition(use_rviz),
    )

    delayed = TimerAction(period=delay, actions=[slam_launch, nav2_launch, rviz])

    return LaunchDescription(args + [sim, delayed])