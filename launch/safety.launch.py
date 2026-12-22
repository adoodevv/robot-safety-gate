"""Robot simulation with the safety gate between all commands and the wheels."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('diff_drive_robot')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'robot.launch.py'))),
        Node(package='diff_drive_robot', executable='safety_gate_node.py',
             name='safety_gate', output='screen',
             parameters=[os.path.join(share, 'config', 'safety_gate.yaml')]),
        Node(package='diff_drive_robot', executable='gate_watchdog_node.py',
             name='gate_watchdog', output='screen'),
    ])
