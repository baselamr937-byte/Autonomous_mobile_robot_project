import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    task = LaunchConfiguration('task').perform(context)
    vision = LaunchConfiguration('vision').perform(context)
    viewer = LaunchConfiguration('viewer').perform(context)

    if task not in ['task1', 'task2']:
        raise ValueError('Choose task1 or task2')

    if vision not in ['legacy', 'esp32']:
        raise ValueError('Choose vision:=esp32 or vision:=legacy')

    if viewer not in ['none', 'rviz', 'rqt', 'both']:
        raise ValueError('Choose viewer:=none, rviz, rqt, or both')

    pkg = get_package_share_directory('amr_description')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'simulation.launch.py')
        ),
        launch_arguments={'task': task, 'noise': LaunchConfiguration('noise')}.items(),
    )

    robot_driver = Node(
        package='amr_description',
        executable='robot_driver.py',
        output='screen',
    )

    if vision == 'esp32':
        lane_detection = Node(
            package='amr_description',
            executable='esp32_vision_node.py',
            parameters=[{
                'task': task,
                'source': 'ros',
                'sim_width': 320,
                'sim_height': 240,
                'sim_jpeg_quality': 80,
            }],
            output='screen',
        )
    else:
        lane_detection = Node(
            package='amr_description',
            executable='lane_detection.py',
            output='screen',
        )

    environment_rep = Node(
        package='amr_description',
        executable='environment_representation.py',
        parameters=[{'task': task}],
        output='screen',
    )

    actions = [
        simulation,
        TimerAction(period=6.5, actions=[robot_driver]),
        TimerAction(period=7.0, actions=[lane_detection, environment_rep]),
    ]

    if task == 'task1':
        controller = Node(
            package='amr_description',
            executable='controller_task1.py',
            output='screen',
        )
        actions.append(TimerAction(period=10.0, actions=[controller]))
    else:
        obstacle_detection = Node(
            package='amr_description',
            executable='obstacle_detection.py',
            output='screen',
        )
        decision_making = Node(
            package='amr_description',
            executable='decision_making.py',
            output='screen',
        )
        controller = Node(
            package='amr_description',
            executable='controller_task2.py',
            output='screen',
        )
        actions.extend([
            TimerAction(period=7.0, actions=[obstacle_detection]),
            TimerAction(period=9.0, actions=[decision_making]),
            TimerAction(period=12.0, actions=[controller]),
        ])

    if viewer in ['rviz', 'both']:
        rviz_cfg = os.path.join(pkg, 'rviz', 'camera_view.rviz')
        rviz = Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_cfg],
            parameters=[{'use_sim_time': True}],
            output='screen',
        )
        actions.append(TimerAction(period=8.0, actions=[rviz]))

    if viewer in ['rqt', 'both']:
        rqt = Node(
            package='rqt_image_view',
            executable='rqt_image_view',
            arguments=['/camera/processed'],
            output='screen',
        )
        actions.append(TimerAction(period=8.0, actions=[rqt]))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('noise', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('task', default_value='task1'),
        DeclareLaunchArgument('vision', default_value='esp32'),
        DeclareLaunchArgument('viewer', default_value='none'),
        OpaqueFunction(function=launch_setup),
    ])
