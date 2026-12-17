from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('csv', default_value='path.csv'),
        Node(package='path_recorder', executable='path_to_csv_recorder',
             parameters=[{'use_sim_time': True, 'csv_file': LaunchConfiguration('csv')}]),
    ])
