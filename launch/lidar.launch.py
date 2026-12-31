from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('XiaomiLidar_cpp'), 'config', 'lidar.yaml'])
    return LaunchDescription([
        Node(
            package='XiaomiLidar_cpp',
            executable='lidar_node',
            name='lidar_node',
            parameters=[config],
            output='screen',
        ),
    ])
