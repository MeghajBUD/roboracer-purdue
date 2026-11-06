#!/usr/bin/env python3

import os

from launch import LaunchDescription

from launch_ros.actions import Node

from ament_index_python.packages import (
    get_package_share_directory
)


def generate_launch_description():

    package_share = get_package_share_directory(
        'brake_controller'
    )

    config_file = os.path.join(
        package_share,
        'config',
        'brake_controller.yaml'
    )

    return LaunchDescription([

        Node(
            package='brake_controller',
            executable='brake_controller',
            name='brake_controller',
            output='screen',
            parameters=[
                config_file
            ],
        ),

    ])