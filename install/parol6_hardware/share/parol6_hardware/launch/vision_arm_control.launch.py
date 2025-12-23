#!/usr/bin/env python3

import launch
import launch_ros.actions


def generate_launch_description():
    return launch.LaunchDescription([
        # IK Node
        # L1: negative values rotate left, positive rotate right
        # L2: positive values move forward, negative move backward
        # L3: positive values move upward, negative move downward
        # L4: negative values rotate left, positive rotate right
        # L6: negative values rotate left, positive rotate right
        # Note: L4 and L6 movement is heavily minimized during end-effector movements
        launch_ros.actions.Node(
            package='parol6_ik',
            executable='ik_node',
            name='parol6_ik_node',
            output='screen',
            parameters=[{
                'joint_names': ['L1', 'L2', 'L3', 'L4', 'L5', 'L6']
            }]
        ),

        # Hardware Interface Node
        launch_ros.actions.Node(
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
        launch_ros.actions.Node(
            package='parol6_hardware',
            executable='vision_to_arm',
            name='vision_to_arm_node',
            output='screen'
        ),
    ])