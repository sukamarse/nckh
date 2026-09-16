"""Launch file for AGV Robot — starts all nodes with shared config."""

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_share = get_package_share_directory('agv_robot')
    params_file = os.path.join(pkg_share, 'config', 'agv_params.yaml')

    return LaunchDescription([
        Node(
            package='agv_robot',
            executable='motor_control',
            name='motor_control',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='agv_robot',
            executable='rfid_node',
            name='rfid_node',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='agv_robot',
            executable='logic_core',
            name='logic_core',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='agv_robot',
            executable='web_bridge',
            name='web_bridge',
            parameters=[params_file],
            output='screen',
        ),
    ])
