"""Actuation plus the sensor nodes, from the same launch files used separately."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory('audi_car_ros')
    launch, config = os.path.join(share, 'launch'), os.path.join(share, 'config')
    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value=''),
        DeclareLaunchArgument('sensors', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch, 'actuation.launch.py')),
            launch_arguments={'config': os.path.join(config, 'actuation.yaml'),
                              'serial_port': LaunchConfiguration('serial_port')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch, 'sensors.launch.py')),
            launch_arguments={'config': os.path.join(config, 'sensors.yaml'),
                              'enabled': LaunchConfiguration('sensors')}.items()),
    ])
