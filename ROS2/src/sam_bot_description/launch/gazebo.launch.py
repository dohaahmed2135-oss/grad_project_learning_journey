import os
from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.actions import AppendEnvironmentVariable
pkg_share = get_package_share_directory('sam_bot_description')

def generate_launch_description():
    pkg = get_package_share_directory('sam_bot_description')
    urdf = os.path.join(pkg, 'src', 'description', 'sam_bot_description.urdf')

    desc = ParameterValue(
        Command(['xacro', ' ', urdf]),
        value_type=str,
    )

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py',
            )
        ),
        launch_arguments={'gz_args': ['-r -v 1 ', os.path.join(pkg_share, 'world', 'hospital_lite.sdf')]}.items()
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': desc, 'use_sim_time': True}],
        output='log',
    )

    spawn_node = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', '/robot_description',
            '-name', 'sam_bot',
            '-x', '-0.44',
            '-y', '14.11',
            '-z', '0.2',
            '-Y', '-1.62',
        ],
        output='log',
    )

    delayed_spawn = TimerAction(
        period=7.0,
        actions=[spawn_node],
    )

    bridge = Node(
    package='ros_gz_bridge',
    executable='parameter_bridge',
    parameters=[{
        'config_file': os.path.join(pkg_share, 'config', 'bridge.yaml'),
        'use_sim_time': True,
    }],
    output='log',
)

    jsb = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='log',
    )

    ddc = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'diff_drive_controller',
            '--controller-ros-args',
            '-r /diff_drive_controller/cmd_vel:=/cmd_vel_stamped -r /diff_drive_controller/odom:=/odom',
        ],
        output='log',
    )

    stamper = Node(
        package='twist_stamper',
        executable='twist_stamper',
        parameters=[{'use_sim_time': True}],
        remappings=[
            ('cmd_vel_in', '/cmd_vel'),
            ('cmd_vel_out', '/cmd_vel_stamped'),
        ],
        output='log',
    )

    after_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_node,
            on_exit=[jsb, ddc],
        )
    )
    set_gz_path = AppendEnvironmentVariable(
    'GZ_SIM_RESOURCE_PATH',
    os.path.join(pkg_share, 'models'),
    )
 
    ekf = Node(
    package='robot_localization',
    executable='ekf_node',
    name='ekf_filter_node',
    output='log',
    parameters=[os.path.join(pkg_share, 'config', 'ekf.yaml'),
                {'use_sim_time': True}],
    )

    return LaunchDescription([
        set_gz_path,
        gz,
        rsp,
        bridge,
        stamper,
        delayed_spawn,
        after_spawn,
        ekf,
        
    ])