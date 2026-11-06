#!/usr/bin/env python3

import os

from launch import LaunchDescription
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    motor_arbiter_share = get_package_share_directory(
        'motor_arbiter'
    )

    config_file = os.path.join(
        motor_arbiter_share,
        'config',
        'motor_arbiter.yaml'
    )

    return LaunchDescription([

        Node(
            package='motor_arbiter',
            executable='motor_arbiter',
            name='motor_arbiter',
            output='screen',
            parameters=[config_file],
        ),

    ])