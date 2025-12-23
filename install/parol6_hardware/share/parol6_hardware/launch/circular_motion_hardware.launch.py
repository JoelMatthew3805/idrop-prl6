from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Circular Motion Controller - combines planning, IK, and hardware control
        Node(
            package='parol6_hardware',
            executable='circular_motion_controller',
            name='circular_motion_controller',
            output='screen',
            parameters=[{
                'circle_center': [0.25, 0.0, 0.25],
                'circle_radius': 0.08,
                'circle_duration': 15.0,
                'num_points': 60,
                'execute_motion': True,
                'port': '/dev/ttyACM0',
                'baud': 115200,
                'duration': 3.0
            }]
        ),
    ])