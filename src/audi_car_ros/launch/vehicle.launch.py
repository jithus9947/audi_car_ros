import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('audi_car_ros')
    actuation = os.path.join(share, 'config', 'actuation.yaml')
    sensors = os.path.join(share, 'config', 'sensors.yaml')
    hardware = LaunchConfiguration('hardware')
    sensor_enabled = ParameterValue(LaunchConfiguration('sensors'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('hardware', default_value='mock', choices=['mock', 'serial']),
        DeclareLaunchArgument('serial_port', default_value=''),
        DeclareLaunchArgument('sensors', default_value='false'),
        Node(package='audi_car_ros', executable='actuation_node', name='vehicle_actuation', output='screen',
             parameters=[actuation, {'hardware': ParameterValue(hardware, value_type=str),
                                    'serial_port': ParameterValue(LaunchConfiguration('serial_port'), value_type=str)}]),
        Node(package='audi_car_ros', executable='ultrasonic_node', name='ultrasonic_node', output='screen',
             parameters=[sensors, {'enabled': sensor_enabled}],
             condition=IfCondition(LaunchConfiguration('sensors'))),
        Node(package='audi_car_ros', executable='ego_motion_node', name='ego_motion_node', output='screen',
             parameters=[sensors, {'enabled': sensor_enabled}],
             condition=IfCondition(LaunchConfiguration('sensors'))),
        Node(package='audi_car_ros', executable='battery_node', name='battery_node', output='screen',
             parameters=[sensors, {'enabled': sensor_enabled}],
             condition=IfCondition(LaunchConfiguration('sensors'))),
    ])
