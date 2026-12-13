from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('mct443_bringup'), 'rviz', 'amr.rviz'])
    return LaunchDescription([
        Node(package='rviz2', executable='rviz2', arguments=['-d', config],
             parameters=[{'use_sim_time': True}]),
    ])
