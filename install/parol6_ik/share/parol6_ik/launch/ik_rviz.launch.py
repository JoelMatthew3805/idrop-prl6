from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # Get package paths
    parol6_arm_pkg = get_package_share_directory('parol6_arm')
    parol6_ik_pkg = get_package_share_directory('parol6_ik')

    # URDF path
    urdf_path = os.path.join(parol6_arm_pkg, 'urdf', 'PAROL6.urdf')

    # Read URDF
    with open(urdf_path, 'r') as f:
        robot_description = f.read()

    return LaunchDescription([
        # Robot State Publisher - publishes robot transforms
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': False
            }]
        ),

        # IK Node - computes inverse kinematics
        Node(
            package='parol6_ik',
            executable='ik_node',
            name='parol6_ik_node',
            output='screen',
            parameters=[{
                'joint_names': ['L1', 'L2', 'L3', 'L4', 'L5', 'L6']
            }]
        ),

        # Joint Trajectory to Joint State Converter
        Node(
            package='parol6_ik',
            executable='joint_trajectory_to_joint_state',
            name='joint_trajectory_to_joint_state',
            output='screen',
            remappings=[
                ('/joint_trajectory', '/joint_trajectory'),
                ('/joint_states', '/joint_states')
            ]
        ),

        # Hardware Interface Node
        Node(
            package='parol6_hardware',
            executable='hardware_interface',
            name='parol6_hardware_interface',
            output='screen',
            parameters=[{
                'port': '/dev/ttyACM0',
                'baud': 115200,
                'duration': 3.0
            }]
        ),

        # Vision to Arm Node
        Node(
            package='parol6_hardware',
            executable='vision_to_arm',
            name='vision_to_arm_node',
            output='screen'
        ),

        # RViz2 for visualization
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen'
        )
    ])