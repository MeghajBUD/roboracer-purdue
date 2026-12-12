#!/usr/bin/env python3

import os

from ament_index_python.packages import (
    get_package_share_directory
)

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    package_share = get_package_share_directory(
        'follow_the_gap'
    )

    config_file = os.path.join(

        package_share,

        'config',

        'follow_the_gap.yaml'
    )

    follow_the_gap_node = Node(

        package='follow_the_gap',

        executable='follow_the_gap_node',

        name='follow_the_gap',

        output='screen',

        parameters=[

            config_file

        ]
    )

    return LaunchDescription([

        follow_the_gap_node

    ])