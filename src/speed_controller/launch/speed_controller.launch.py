#!/usr/bin/env python3

import os

from launch import LaunchDescription

from launch_ros.actions import Node

from ament_index_python.packages import (
    get_package_share_directory
)


def generate_launch_description():

    package_share = get_package_share_directory(
        'speed_controller'
    )

    config_file = os.path.join(
        package_share,
        'config',
        'speed_controller.yaml'
    )

    return LaunchDescription([

        Node(
            package='speed_controller',
            executable='speed_controller',
            name='speed_controller',
            output='screen',
            parameters=[
                config_file
            ],
        ),

    ])