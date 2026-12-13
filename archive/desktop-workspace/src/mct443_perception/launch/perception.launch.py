from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg = get_package_share_directory('mct443_perception')
    params = os.path.join(pkg, 'config', 'perception.yaml')
    return LaunchDescription([
        Node(package='mct443_perception', executable='lane_detector', name='lane_detector', output='screen', parameters=[params]),
        Node(package='mct443_perception', executable='obstacle_detector', name='obstacle_detector', output='screen', parameters=[params]),
    ])
