from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    task = 'task2'
    world_name = 'task1_lane_following.sdf' if task == 'task1' else 'task2_obstacle_avoidance.sdf'

    world = PathJoinSubstitution([FindPackageShare('mct443_gazebo'), 'worlds', world_name])
    robot_desc = Command(['xacro ', PathJoinSubstitution([FindPackageShare('mct443_description'), 'urdf', 'amr.urdf.xacro'])])
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
        output='screen',
    )

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])
        ]),
        launch_arguments={'gz_args': [world, ' -r ', LaunchConfiguration('gz_options')], 'on_exit_shutdown': 'true'}.items(),
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-world', 'mct443_task2', '-name', 'mct443_amr', '-topic', 'robot_description',
                   '-x', '0.0', '-y', '0.0', '-z', '0.002', '-Y', '0.0'],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/model/mct443_amr/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/model/mct443_amr/odometry_ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/metrics/contact/right@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
            '/metrics/contact/left@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
            '/model/mct443_amr/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/model/mct443_amr/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/model/mct443_amr/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/model/mct443_amr/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/model/mct443_amr/ultrasonic/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        ],
        remappings=[
            ('/model/mct443_amr/joint_state', '/joint_states'),
            ('/model/mct443_amr/odometry', '/odom'),
            ('/model/mct443_amr/imu', '/imu'),
            ('/model/mct443_amr/camera/image', '/camera/image'),
            ('/model/mct443_amr/ultrasonic/scan', '/ultrasonic/scan'),
        ],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('gz_options', default_value='-s --headless-rendering'),
        gz, rsp,
        spawn, bridge,
    ])
