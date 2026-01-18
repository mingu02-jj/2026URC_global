from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_dir = get_package_share_directory('localization_path_publisher')
    yaml_path = os.path.join(pkg_dir, 'config', 'odom_paths.yaml')

    return LaunchDescription([
        Node(
            package='localization_path_publisher',
            executable='odom_to_path_node',
            name='odom_to_path_node',
            output='screen',
            parameters=[yaml_path],
        )
    ])
