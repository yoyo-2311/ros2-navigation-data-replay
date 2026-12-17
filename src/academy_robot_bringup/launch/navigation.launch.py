from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup = FindPackageShare('academy_robot_bringup')
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([bringup, 'launch', 'simulation.launch.py'])),
        launch_arguments={name: LaunchConfiguration(name) for name in ('gz_flags', 'rviz')}.items(),
    )
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('nav2_bringup'), 'launch', 'bringup_launch.py',
        ])),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'params_file': PathJoinSubstitution([bringup, 'config', 'nav2.yaml']),
            'use_sim_time': 'true', 'autostart': 'true',
            'use_composition': LaunchConfiguration('use_composition'),
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=PathJoinSubstitution([bringup, 'maps', 'academy.yaml'])),
        DeclareLaunchArgument('gz_flags', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('dashboard', default_value='true'),
        DeclareLaunchArgument('use_composition', default_value='False'),
        DeclareLaunchArgument('csv', default_value='path.csv'),
        simulation, nav2,
        Node(package='path_recorder', executable='path_to_csv_recorder',
             parameters=[{'use_sim_time': True, 'csv_file': LaunchConfiguration('csv'),
                          'autostart': False}]),
        Node(package='navigation_dashboard', executable='dashboard',
             condition=IfCondition(LaunchConfiguration('dashboard')),
             parameters=[{'use_sim_time': True}]),
    ])
