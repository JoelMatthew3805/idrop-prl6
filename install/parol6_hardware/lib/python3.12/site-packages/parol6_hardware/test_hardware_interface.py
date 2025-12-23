#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory
import serial
import time
import numpy as np
import threading
from math import sin, cos, pi

class Parol6HardwareInterface(Node):

    def __init__(self):
        super().__init__('parol6_hardware_interface')

        # === Parameters ===
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('duration', 3.0)  # Default T=3.0
        self.declare_parameter('enable_circular_motion', False)
        self.declare_parameter('circle_duration', 20.0)
        self.declare_parameter('circle_radius_deg', 30.0)  # degrees for L1 and L2

        port = self.get_parameter('port').get_parameter_value().string_value
        baud = self.get_parameter('baud').get_parameter_value().integer_value
        self.enable_circular = self.get_parameter('enable_circular_motion').value
        self.circle_duration = self.get_parameter('circle_duration').value
        self.circle_radius_deg = self.get_parameter('circle_radius_deg').value

        # === Serial connection ===
        try:
            self.ser = serial.Serial(port, baud, timeout=1)
            time.sleep(2)  # allow ESP32 reboot
            self.get_logger().info(f'Connected to ESP32 on {port}')
        except Exception as e:
            self.get_logger().error(f'Failed to connect to ESP32: {e}')
            self.ser = None

        # === Subscription to joint commands ===
        self.subscription = self.create_subscription(
            JointTrajectory,
            'joint_trajectory',  # topic where IK or motion planner sends joint angles
            self.trajectory_callback,
            10
        )

        # Start circular motion if enabled
        if self.enable_circular:
            self.circular_thread = threading.Thread(target=self.run_circular_motion, daemon=True)
            self.circular_thread.start()

    # ========== MAIN CALLBACK ==========
    def trajectory_callback(self, msg: JointTrajectory):
        """
        Expects JointTrajectory with points[0].positions = [q1_rad ... q6_rad]
        Converts to degrees and sends: MOVE q1 q2 q3 q4 q5 q6 T=3.0
        """
        if not msg.points:
            self.get_logger().error("JointTrajectory must have at least one point!")
            return

        positions = msg.points[0].positions
        if len(positions) != 6:
            self.get_logger().error("JointTrajectory point must have 6 positions!")
            return

        # Convert radians to degrees
        q_deg = np.degrees(positions)

        # Read duration from params
        T = self.get_parameter("duration").value

        cmd = f"MOVE {q_deg[0]:.2f} {q_deg[1]:.2f} {q_deg[2]:.2f} {q_deg[3]:.2f} {q_deg[4]:.2f} {q_deg[5]:.2f} T={T:.1f}"

        self.get_logger().info(f"Sending: {cmd}")

        if self.ser:
            try:
                self.ser.write((cmd + "\n").encode())
            except Exception as e:
                self.get_logger().error(f"Serial write failed: {e}")

    def run_circular_motion(self):
        """Run a simple circular motion in joint space"""
        self.get_logger().info('Starting circular motion in joint space')

        # Home position first
        home_deg = [0.0, 36.81, 35.81, 0.0, 0.0, 0.0]  # approximate home in degrees
        T = self.get_parameter("duration").value
        cmd = f"MOVE {home_deg[0]:.2f} {home_deg[1]:.2f} {home_deg[2]:.2f} {home_deg[3]:.2f} {home_deg[4]:.2f} {home_deg[5]:.2f} T={T:.1f}"
        if self.ser:
            self.ser.write((cmd + "\n").encode())
        time.sleep(T + 1.0)

        # Circular motion for L1 and L2
        num_points = 50
        for i in range(num_points):
            angle = 2 * pi * i / num_points
            l1 = self.circle_radius_deg * cos(angle)
            l2 = -39.6 + self.circle_radius_deg * sin(angle)  # offset from home
            q_deg = [l1, l2, 45.1, 0.0, 0.0, 0.0]
            cmd = f"MOVE {q_deg[0]:.2f} {q_deg[1]:.2f} {q_deg[2]:.2f} {q_deg[3]:.2f} {q_deg[4]:.2f} {q_deg[5]:.2f} T={self.circle_duration / num_points:.1f}"
            self.get_logger().info(f"Sending circular: {cmd}")
            if self.ser:
                self.ser.write((cmd + "\n").encode())
            time.sleep(self.circle_duration / num_points)

        self.get_logger().info('Circular motion completed')

def main(args=None):
    rclpy.init(args=args)
    node = Parol6HardwareInterface()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
