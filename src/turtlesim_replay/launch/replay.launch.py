from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('csv', default_value='path.csv'),
        DeclareLaunchArgument('skip_seconds', default_value='5.0'),
        DeclareLaunchArgument('delay', default_value='5.0'),
        Node(package='turtlesim', executable='turtlesim_node'),
        Node(package='turtlesim_replay', executable='turtlesim_player', parameters=[{
            'input_file': LaunchConfiguration('csv'),
            'skip_seconds': ParameterValue(LaunchConfiguration('skip_seconds'), value_type=float),
            'startup_delay': ParameterValue(LaunchConfiguration('delay'), value_type=float),
        }]),
    ])
