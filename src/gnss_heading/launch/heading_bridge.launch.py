from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_share = get_package_share_directory('gnss_heading')
    params = os.path.join(pkg_share, 'config', 'gnss_heading.yaml')

    return LaunchDescription([
        Node(
            package='gnss_heading',
            executable='heading_bridge',
            name='gnss_heading_bridge',
            output='screen',
            parameters=[params],
        )
    ])
