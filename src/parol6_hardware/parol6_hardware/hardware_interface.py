#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import std_msgs.msg
import serial
import time

class Parol6HardwareInterface(Node):

    def __init__(self):
        super().__init__('parol6_hardware_interface')

        # === Parameters ===
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('duration', 3.0)  # Default T=3.0

        port = self.get_parameter('port').get_parameter_value().string_value
        baud = self.get_parameter('baud').get_parameter_value().integer_value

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
            JointState,
            '/parol6/joint_command',  # topic where IK or motion planner sends joint angles
            self.joint_callback,
            10
        )

        # === Subscription to zero steppers command ===
        self.zero_subscription = self.create_subscription(
            std_msgs.msg.Empty,
            '/parol6/zero_steppers',
            self.zero_callback,
            10
        )

    # ========== MAIN CALLBACK ==========
    def joint_callback(self, msg: JointState):
        """
        Expects msg.position = [q1_deg ... q6_deg]
        Sends: MOVE q1 q2 q3 q4 q5 q6 T=3.0
        """
        if len(msg.position) != 6:
            self.get_logger().error("JointState must have 6 positions!")
            return

        # Read duration from params
        T = self.get_parameter("duration").value

        q = [float(a) for a in msg.position]  # assume already DEG
        # Flip signs for joints L3-L6 to match hardware vs URDF axis directions
        q[2] = -q[2]  # L3
        q[3] = -q[3]  # L4
        q[4] = -q[4]  # L5
        q[5] = -q[5]  # L6
        cmd = f"MOVE {q[0]:.2f} {q[1]:.2f} {q[2]:.2f} {q[3]:.2f} {q[4]:.2f} {q[5]:.2f} T={T:.1f}"

        self.get_logger().info(f"Sending: {cmd}")

        if self.ser:
            try:
                self.ser.write((cmd + "\n").encode())
            except Exception as e:
                self.get_logger().error(f"Serial write failed: {e}")

    def zero_callback(self, msg):
        """Send ZERO command to set all steppers to zero at current position."""
        cmd = "ZERO"
        self.get_logger().info(f"Sending: {cmd}")
        if self.ser:
            try:
                self.ser.write((cmd + "\n").encode())
            except Exception as e:
                self.get_logger().error(f"Serial write failed: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = Parol6HardwareInterface()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()