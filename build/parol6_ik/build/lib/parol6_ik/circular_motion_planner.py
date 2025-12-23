#!/usr/bin/env python3
"""
Circular motion planner for PAROL6 arm end-effector
Generates a circular trajectory and publishes target poses for IK
"""

#!/usr/bin/env python3
"""
Circular motion planner for PAROL6 arm end-effector
Generates a circular trajectory and publishes target poses for IK
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, Point
from std_msgs.msg import Header
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
import numpy as np
from math import sin, cos, pi
import threading
import time


class CircularMotionPlanner(Node):
    def __init__(self):
        super().__init__('circular_motion_planner')
        
        # Parameters
        self.declare_parameter('circle_center', [0.25, 0.0, 0.25])
        self.declare_parameter('circle_radius', 0.08)
        self.declare_parameter('circle_duration', 15.0)
        self.declare_parameter('num_points', 60)
        self.declare_parameter('execute_motion', True)
        
        self.center = self.get_parameter('circle_center').value
        self.radius = self.get_parameter('circle_radius').value
        self.duration = self.get_parameter('circle_duration').value
        self.num_points = self.get_parameter('num_points').value
        self.execute_motion = self.get_parameter('execute_motion').value
        
        # Publishers
        self.target_pose_pub = self.create_publisher(Pose, 'target_pose', 10)
        self.trajectory_pub = self.create_publisher(JointTrajectory, 'joint_trajectory', 10)
        
        # State
        self.current_joint_state = np.zeros(6)
        self.is_moving = False
        
        # Subscribe to joint states for current position
        self.joint_state_sub = self.create_subscription(
            JointState, 'joint_states', self.joint_state_cb, 10
        )
        
        self.get_logger().info('Circular motion planner ready')
        self.get_logger().info(f'Circle: center={self.center}, radius={self.radius}m, duration={self.duration}s')
        
        # Start motion in a separate thread
        if self.execute_motion:
            self.motion_thread = threading.Thread(target=self.execute_circular_motion, daemon=True)
            self.motion_thread.start()

    def joint_state_cb(self, msg: JointState):
        """Store current joint state for IK seed"""
        if msg.name == ['L1', 'L2', 'L3', 'L4', 'L5', 'L6']:
            self.current_joint_state = np.array(msg.position)

    def generate_circle_points(self):
        """Generate points on a circle in the XZ plane (x-axis motion)"""
        points = []
        for i in range(self.num_points):
            angle = 2 * pi * i / self.num_points
            x = self.center[0] + self.radius * cos(angle)
            y = self.center[1]  # y stays constant
            z = self.center[2] + self.radius * sin(angle)
            points.append([x, y, z])
        return points

    def execute_circular_motion(self):
        """Execute the circular motion"""
        # Wait for initial joint state
        time.sleep(1.0)

        # First, move to home position (L2: -0.691, L3: 0.787, others: 0.0)
        self.get_logger().info('Moving to home position...')
        home_traj = JointTrajectory()
        home_traj.header = Header()
        home_traj.header.stamp = self.get_clock().now().to_msg()
        home_traj.joint_names = ['L1', 'L2', 'L3', 'L4', 'L5', 'L6']
        home_pt = JointTrajectoryPoint()
        home_pt.positions = [0.0, -0.642, 0.625, 0.0, 0.0, 0.0]
        home_pt.time_from_start.sec = 2  # 2 seconds to reach home
        home_traj.points = [home_pt]
        self.trajectory_pub.publish(home_traj)
        time.sleep(3.0)  # Wait for home movement to complete

        # Ensure joints are at home position before starting motion
        tolerance = 0.01  # radians
        while (abs(self.current_joint_state[1] - (-0.642)) > tolerance or
               abs(self.current_joint_state[2] - 0.625) > tolerance or
               abs(self.current_joint_state[4]) > tolerance or
               abs(self.current_joint_state[5]) > tolerance):
            self.get_logger().info(f'Waiting for joints to reach home position. Current: L2={self.current_joint_state[1]:.3f}, L3={self.current_joint_state[2]:.3f}, L5={self.current_joint_state[4]:.3f}, L6={self.current_joint_state[5]:.3f}')
            time.sleep(0.1)

        self.get_logger().info('At home position. Moving to starting coordinate of circular motion...')
        self.is_moving = True

        # Generate circle points
        circle_points = self.generate_circle_points()

        # First, move to the starting coordinate of the circle
        start_point = circle_points[0]
        start_pose = Pose()
        start_pose.position.x = start_point[0]
        start_pose.position.y = start_point[1]
        start_pose.position.z = start_point[2]
        start_pose.orientation.x = 0.0
        start_pose.orientation.y = -0.707
        start_pose.orientation.z = 0.0
        start_pose.orientation.w = 0.707
        self.target_pose_pub.publish(start_pose)
        self.get_logger().info(f'Moving to starting coordinate: [{start_point[0]:.3f}, {start_point[1]:.3f}, {start_point[2]:.3f}]')
        time.sleep(2.0)  # Wait for movement to starting position

        self.get_logger().info('At starting coordinate. Starting looping circular motion...')

        while self.is_moving:
            # For this demo, we'll publish target poses and let IK handle it
            # This creates a smoother demonstration
            start_time = time.time()

            for i, point in enumerate(circle_points):
                if not self.is_moving:
                    break

                # Create pose message
                pose = Pose()
                pose.position.x = point[0]
                pose.position.y = point[1]
                pose.position.z = point[2]
                # Keep orientation constant (facing forward)
                pose.orientation.x = 0.0
                pose.orientation.y = -0.707
                pose.orientation.z = 0.0
                pose.orientation.w = 0.707

                # Publish target pose
                self.target_pose_pub.publish(pose)

                # Log progress
                if i % 10 == 0:
                    self.get_logger().info(f'Moving to point {i}/{self.num_points}: [{point[0]:.3f}, {point[1]:.3f}, {point[2]:.3f}]')

                # Wait for next point
                time.sleep(self.duration / self.num_points)

            if self.is_moving:
                self.get_logger().info('Circular motion loop completed, continuing to next loop...')

        self.get_logger().info('Circular motion stopped!')

    def stop_motion(self):
        """Stop the circular motion"""
        self.is_moving = False
        self.get_logger().info('Motion stopped')


def main(args=None):
    rclpy.init(args=args)
    
    # Use the motion planner that publishes target poses
    node = CircularMotionPlanner()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.stop_motion()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
