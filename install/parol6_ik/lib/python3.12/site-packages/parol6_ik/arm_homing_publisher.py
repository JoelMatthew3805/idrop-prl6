#!/usr/bin/env python3
"""
Arm Homing Publisher Node
Publishes a JointTrajectory message to home the PAROL6 arm to predefined positions.
L2: -0.691 radians, L3: 0.787 radians, others: 0.0 radians
"""

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Header
import time

class ArmHomingPublisher(Node):
    def __init__(self):
        super().__init__('arm_homing_publisher')

        # Publisher for joint_trajectory
        self.publisher = self.create_publisher(JointTrajectory, 'joint_trajectory', 10)

        # Home positions in radians
        self.home_positions = [0.0, -0.642, 0.625, 0.0, 0.0, 0.0]  # L1, L2, L3, L4, L5, L6
        self.joint_names = ['L1', 'L2', 'L3', 'L4', 'L5', 'L6']

        # Publish home position once on startup
        self.publish_home_position()

        self.get_logger().info('Arm homing publisher initialized and home position published')

    def publish_home_position(self):
        # Create JointTrajectory message
        traj = JointTrajectory()
        traj.header = Header()
        traj.header.stamp = self.get_clock().now().to_msg()
        traj.joint_names = self.joint_names

        # Create trajectory point
        pt = JointTrajectoryPoint()
        pt.positions = self.home_positions
        pt.time_from_start.sec = 2  # 2 seconds to reach home position

        traj.points = [pt]

        # Publish the trajectory
        self.publisher.publish(traj)
        self.get_logger().info(f'Published home trajectory: {self.home_positions}')

def main(args=None):
    rclpy.init(args=args)
    node = ArmHomingPublisher()

    try:
        # Spin once to publish, then shutdown
        rclpy.spin_once(node, timeout_sec=1.0)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()