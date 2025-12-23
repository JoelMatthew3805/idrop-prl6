#!/usr/bin/env python3
"""
Publisher node to send angle commands as string messages to ESP32-S3 via serial for stepper motor control
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import serial
import time

class StepperAnglePublisher(Node):
    def __init__(self):
        super().__init__('stepper_angle_publisher')

        # Declare parameters
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)

        # Get parameters
        self.serial_port = self.get_parameter('serial_port').get_parameter_value().string_value
        self.baud_rate = self.get_parameter('baud_rate').get_parameter_value().integer_value

        # Publisher for angle strings
        self.publisher = self.create_publisher(String, 'stepper_angle', 10)

        # Test angles sequence (degrees)
        self.test_angles = [
            '0',    # Home
            '45',   # 45 degrees
            '90',   # 90 degrees
            '135',  # 135 degrees
            '180',  # 180 degrees
            '0',    # Back to home
        ]

        self.current_test = 0

        # Try to open serial port
        try:
            self.ser = serial.Serial(self.serial_port, self.baud_rate, timeout=1)
            self.get_logger().info(f'Serial port {self.serial_port} opened at {self.baud_rate} baud')
        except serial.SerialException as e:
            self.get_logger().error(f'Failed to open serial port {self.serial_port}: {e}')
            self.ser = None

        # Timer to publish every 2 seconds
        self.timer = self.create_timer(2.0, self.timer_callback)

        self.get_logger().info('Stepper angle publisher started - will cycle through test angles')
        self.get_logger().info('Publishing to /stepper_angle topic and sending via serial')

    def timer_callback(self):
        if self.current_test >= len(self.test_angles):
            self.get_logger().info('Test sequence complete!')
            return

        angle_str = self.test_angles[self.current_test]

        # Create string message
        msg = String()
        msg.data = angle_str

        # Publish to ROS topic
        self.publisher.publish(msg)
        self.get_logger().info(f'Publishing angle: {angle_str} degrees')

        # Send via serial if port is open
        if self.ser:
            try:
                self.ser.write((angle_str + '\n').encode())
                self.get_logger().info(f'Sent via serial: {angle_str}')
            except serial.SerialException as e:
                self.get_logger().error(f'Serial write error: {e}')

        self.current_test += 1

    def __del__(self):
        if self.ser:
            self.ser.close()

def main(args=None):
    rclpy.init(args=args)
    node = StepperAnglePublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if hasattr(node, 'ser') and node.ser:
            node.ser.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()