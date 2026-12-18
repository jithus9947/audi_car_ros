"""RPLIDAR A2M8 only: publishes sensor_msgs/LaserScan on /scan. Never touches vehicle nodes.

Runs on the Jetson through lidar.sh, which puts the user-space driver on the ROS paths.
No transform is published: the LiDAR mounting position has not been measured on this car.
"""
from launch import LaunchDescription
from launch_ros.actions import Node

PORT = '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'


def generate_launch_description():
    return LaunchDescription([
        Node(package='rplidar_ros', executable='rplidar_composition', name='rplidar_node',
             output='screen', parameters=[{
                 'serial_port': PORT,
                 'serial_baudrate': 115200,
                 'frame_id': 'lidar_link',
                 'inverted': False,
                 'angle_compensate': True,
             }]),
    ])
