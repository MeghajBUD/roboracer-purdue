#!/usr/bin/env python3

import os

from ament_index_python.packages import (
    get_package_share_directory
)

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    package_share = get_package_share_directory(
        'joy_safety'
    )

    config_file = os.path.join(
        package_share,
        'config',
        'joy_safety.yaml'
    )

    joy_safety_node = Node(

        package='joy_safety',

        executable='joy_safety_node',

        name='joy_safety',

        output='screen',

        parameters=[
            config_file
        ]
    )

    return LaunchDescription([
        joy_safety_node
    ])