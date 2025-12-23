#!/usr/bin/env python3
"""
JointTrajectory to JointState converter node for Parol6 arm
Converts JointTrajectory messages from IK node to JointState for RViz visualization
"""

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory
from sensor_msgs.msg import JointState
from std_msgs.msg import Header


class JointTrajectoryToJointState(Node):
    def __init__(self):
        super().__init__('joint_trajectory_to_joint_state')
        
        # Subscribe to joint_trajectory from IK node
        self.subscription = self.create_subscription(
            JointTrajectory,
            'joint_trajectory',
            self.trajectory_callback,
            10
        )
        
        # Publish joint_states for RViz
        self.publisher = self.create_publisher(
            JointState,
            'joint_states',
            10
        )

        # Publish joint commands to hardware interface (in degrees)
        self.hardware_publisher = self.create_publisher(
            JointState,
            '/parol6/joint_command',
            10
        )

        self.get_logger().info('JointTrajectory to JointState converter ready')

    def trajectory_callback(self, msg: JointTrajectory):
        if not msg.points:
            self.get_logger().warn('Received empty JointTrajectory')
            return
        
        # Take the first (and typically only) trajectory point
        trajectory_point = msg.points[0]
        
        self.get_logger().info(f'Received JointTrajectory with {len(trajectory_point.positions)} joints: {msg.joint_names}')
        self.get_logger().info(f'Joint positions: {[f"{p:.3f}" for p in trajectory_point.positions]}')
        
        # Create JointState message
        joint_state = JointState()
        joint_state.header = Header()
        joint_state.header.stamp = self.get_clock().now().to_msg()
        joint_state.header.frame_id = ""
        
        # Copy joint names and positions
        joint_state.name = msg.joint_names
        joint_state.position = trajectory_point.positions
        
        # Set velocities and efforts to zero (not provided by IK node)
        joint_state.velocity = [0.0] * len(trajectory_point.positions)
        joint_state.effort = [0.0] * len(trajectory_point.positions)
        
        # Publish the joint state
        self.publisher.publish(joint_state)
        self.get_logger().info(f'Published JointState to /joint_states topic')

        # Also publish to hardware interface (convert to degrees)
        hardware_joint_state = JointState()
        hardware_joint_state.header = joint_state.header
        hardware_joint_state.name = joint_state.name
        # Convert radians to degrees for hardware
        hardware_joint_state.position = [p * 180.0 / 3.141592653589793 for p in joint_state.position]
        hardware_joint_state.velocity = joint_state.velocity
        hardware_joint_state.effort = joint_state.effort

        self.hardware_publisher.publish(hardware_joint_state)
        self.get_logger().info(f'Published JointState to /parol6/joint_command topic (degrees)')


def main(args=None):
    rclpy.init(args=args)
    node = JointTrajectoryToJointState()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()