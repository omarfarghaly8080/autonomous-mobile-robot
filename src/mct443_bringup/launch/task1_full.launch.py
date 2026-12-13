from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([FindPackageShare('mct443_gazebo'), '/launch/task1.launch.py']),
        launch_arguments={'gz_options': LaunchConfiguration('gz_options')}.items(),
    )
    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([FindPackageShare('mct443_perception'), '/launch/perception.launch.py'])
    )
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([FindPackageShare('mct443_localization'), '/launch/localization.launch.py'])
    )
    control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([FindPackageShare('mct443_control'), '/launch/control.launch.py']),
        launch_arguments={'params': PathJoinSubstitution([FindPackageShare('mct443_control'), 'config', 'control_task1.yaml'])}.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument('gz_options', default_value='-s --headless-rendering'),
        sim,
        perception, localization, control,
    ])
