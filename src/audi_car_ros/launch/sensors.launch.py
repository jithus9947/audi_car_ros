import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('audi_car_ros'), 'config', 'sensors.yaml')
    enabled = LaunchConfiguration('enabled')
    nodes = []
    for name, executable in (('ultrasonic_node', 'ultrasonic_node'), ('ego_motion_node', 'ego_motion_node'), ('battery_node', 'battery_node')):
        nodes.append(Node(package='audi_car_ros', executable=executable, name=name, output='screen',
                          parameters=[LaunchConfiguration('config'), {
                              'enabled': ParameterValue(enabled, value_type=bool)}]))
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=config),
        DeclareLaunchArgument('enabled', default_value='false', choices=['false', 'true']),
        *nodes,
    ])
