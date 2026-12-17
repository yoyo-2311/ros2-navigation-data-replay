from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup = FindPackageShare('academy_robot_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('gz_flags', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([bringup, 'launch', 'simulation.launch.py'])),
            launch_arguments={name: LaunchConfiguration(name) for name in ('gz_flags', 'rviz')}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py',
            ])),
            launch_arguments={
                'slam_params_file': PathJoinSubstitution([bringup, 'config', 'slam.yaml']),
                'use_sim_time': 'true',
            }.items(),
        ),
    ])
