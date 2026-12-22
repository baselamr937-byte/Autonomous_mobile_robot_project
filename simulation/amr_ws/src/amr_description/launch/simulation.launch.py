import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    TimerAction
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):

    task = LaunchConfiguration('task').perform(context)

    noisy = LaunchConfiguration('noise').perform(context) == 'true'
    if task not in ['task1', 'task2']:
        raise ValueError('Choose task1 or task2')

    pkg = get_package_share_directory('amr_description')

    urdf = os.path.join(pkg, 'urdf', 'robot.urdf')
    world = os.path.join(pkg, 'worlds', task + '.sdf')

    with open(urdf, 'r') as file:
        robot_description = file.read()

    start_y = '0.0' if task == 'task1' else '-0.2'

    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world],
        output='screen'
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', task,
            '-name', 'amr',
            '-file', urdf,
            '-x', '0.15',
            '-y', start_y,
            '-z', '0.1'
        ],
        output='screen'
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        remappings=[('/odom', '/sim/odom'), ('/imu', '/sim/imu')] if noisy else [],
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',

            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',

            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',

            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',

            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',

            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',

            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',

            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',

            '/ultrasonic/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'
        ],
        output='screen'
    )

    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }],
        output='screen'
    )

    ultrasonic = Node(
        package='amr_description',
        executable='ultrasonic_converter.py',
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    sensors = []
    if noisy:
        sensors.append(Node(package='amr_description', executable='sensor_noise.py',
                            output='screen'))
    localization = Node(package='amr_description', executable='localization.py', output='screen',
                        parameters=[{'integrated_heading': noisy}])
    return [
        *sensors,
        TimerAction(period=6.5, actions=[localization]),
        gazebo,
        state_publisher,
        bridge,
        ultrasonic,
        TimerAction(
            period=5.0,
            actions=[spawn_robot]
        )
    ]


def generate_launch_description():

    return LaunchDescription([
        DeclareLaunchArgument(
            'task',
            default_value='task1'
        ),
        DeclareLaunchArgument('noise', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=launch_setup)
    ])
