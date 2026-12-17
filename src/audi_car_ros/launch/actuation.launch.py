import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('audi_car_ros'), 'config', 'actuation.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=config),
        DeclareLaunchArgument('hardware', default_value='mock', choices=['mock', 'serial']),
        DeclareLaunchArgument('serial_port', default_value=''),
        Node(package='audi_car_ros', executable='actuation_node', name='vehicle_actuation', output='screen',
             parameters=[LaunchConfiguration('config'), {
                 'hardware': ParameterValue(LaunchConfiguration('hardware'), value_type=str),
                 'serial_port': ParameterValue(LaunchConfiguration('serial_port'), value_type=str),
             }]),
    ])
