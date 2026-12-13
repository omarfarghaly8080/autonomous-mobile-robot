from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg = get_package_share_directory('mct443_control')
    default_params = os.path.join(pkg, 'config', 'control.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=default_params),
        Node(package='mct443_control', executable='task_state_machine', name='task_state_machine', output='screen', parameters=[LaunchConfiguration('params')]),
        Node(package='mct443_control', executable='motion_controller', name='motion_controller', output='screen', parameters=[LaunchConfiguration('params')]),
    ])
