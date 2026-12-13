from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg = get_package_share_directory('mct443_localization')
    params = os.path.join(pkg, 'config', 'localization.yaml')
    return LaunchDescription([
        Node(package='mct443_localization', executable='pose_estimator', name='pose_estimator', output='screen', parameters=[params]),
    ])
