from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    description = FindPackageShare('academy_robot_description')
    bringup = FindPackageShare('academy_robot_bringup')
    world = PathJoinSubstitution([description, 'worlds', 'edges_academy.world'])
    robot = PathJoinSubstitution([description, 'urdf', 'academy_robot.urdf.xacro'])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py',
        ])),
        launch_arguments={'gz_args': ['-r ', LaunchConfiguration('gz_flags'), ' "', world, '"']}.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument('gz_flags', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', [
            PathJoinSubstitution([description, 'models']), ':',
            EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value=''),
        ]),
        gazebo,
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'use_sim_time': True, 'robot_description': ParameterValue(
                 Command(['xacro "', robot, '"']), value_type=str)}]),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-world', 'edges_academy', '-topic', '/robot_description',
                        '-name', 'academy_robot', '-x', '5.255', '-y', '-0.223', '-z', '0.05']),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': PathJoinSubstitution([
                 bringup, 'config', 'gazebo_bridge.yaml',
             ])}]),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', PathJoinSubstitution([bringup, 'rviz', 'nav2_default_view.rviz'])],
             parameters=[{'use_sim_time': True}]),
    ])
