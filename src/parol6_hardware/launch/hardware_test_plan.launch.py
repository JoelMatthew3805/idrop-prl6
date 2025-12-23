from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='parol6_hardware',
            executable='hardware_interface',
            name='parol6_hardware_interface',
            parameters=[
                {'serial_port': '/dev/ttyACM0'},
                {'baudrate': 115200}
            ]
        )
    ])
