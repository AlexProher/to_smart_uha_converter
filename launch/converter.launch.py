from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from ament_index_python.packages import get_package_share_directory

import os
import sys

pkg_name = 'to_smart_uha_converter'

def generate_launch_description():

    converter_config = os.path.join(
        get_package_share_directory(pkg_name),
        'config',
        'converter_config.yaml'
    )

    converter_config_la = DeclareLaunchArgument(
        name='converter_config',
        default_value=converter_config,
        description='Description for converter config')


    ld = LaunchDescription([converter_config_la])

    converter_node = Node(
        package=pkg_name,
        executable='to_smart_uha_converter',
        name='converter_node',
        parameters=[
            LaunchConfiguration('converter_config')
            ]
    )

    ld.add_action(converter_node)
    return ld
