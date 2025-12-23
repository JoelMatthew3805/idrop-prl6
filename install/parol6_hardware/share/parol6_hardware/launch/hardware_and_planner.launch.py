from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    hardware_node = Node(
        package='parol6_hardware',
        executable='hardware_interface',
        name='parol6_hardware_interface',
        parameters=[{
            'port': '/dev/ttyACM0',
            'baud': 115200,
            'duration': 3.0
        }]
    )

    ik_node = Node(
        package='parol6_ik',
        executable='ik_node',
        name='parol6_ik',
        output='screen'
    )

    planner_node = Node(
        package='parol6_ik',
        executable='circular_motion_planner',
        name='circular_motion_planner',
        parameters=[{
            'circle_center': [0.2, 0.0, 0.2],
            'circle_radius': 0.05,
            'circle_duration': 20.0,
            'num_points': 50,
            'execute_motion': True
        }]
    )

    trajectory_converter_node = Node(
        package='parol6_ik',
        executable='joint_trajectory_to_joint_command',
        name='joint_trajectory_to_joint_command',
        output='screen'
    )

    joint_state_converter_node = Node(
        package='parol6_ik',
        executable='joint_trajectory_to_joint_state',
        name='joint_trajectory_to_joint_state',
        output='screen'
    )

    return LaunchDescription([
        hardware_node,
        ik_node,
        planner_node,
        trajectory_converter_node,
        joint_state_converter_node
    ])
