#!/usr/bin/env python3
"""
Circular Motion Controller for PAROL6 Hardware
Combines trajectory planning, IK solving, and hardware control in one node
"""

import rclpy
from rclpy.node import Node
import numpy as np
from math import sin, cos, pi
import serial
import time
import threading


# math 
def dh_transform(alpha, a, d, theta):
    """
    Standard DH transform (alpha, a, d, theta).
    """
    ca = cos(alpha); sa = sin(alpha)
    ct = cos(theta); st = sin(theta)
    T = np.array([
        [ct, -st*ca,  st*sa, a*ct],
        [st,  ct*ca, -ct*sa, a*st],
        [0.0,    sa,     ca,    d],
        [0.0,   0.0,    0.0,  1.0]
    ], dtype=float)
    return T


def pose_to_vec(T):
    """Convert 4x4 homogeneous transform to a 6-vector: [x,y,z, rx,ry,rz] where r is axis-angle (rotation vector)."""
    p = T[0:3, 3]
    R = T[0:3, 0:3]
    # Convert R to rotation vector (axis-angle) using Rodrigues formula
    angle = np.arccos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0)))
    if abs(angle) < 1e-8:
        rvec = np.zeros(3)
    else:
        rx = (R[2,1] - R[1,2]) / (2*np.sin(angle))
        ry = (R[0,2] - R[2,0]) / (2*np.sin(angle))
        rz = (R[1,0] - R[0,1]) / (2*np.sin(angle))
        axis = np.array([rx, ry, rz])
        rvec = axis * angle
    return np.concatenate((p, rvec))


def vec_to_pose_vec(vec):
    """Utility to keep consistent ordering for errors (x,y,z, rx,ry,rz)."""
    return np.array(vec, dtype=float)


def translate(xyz):
    """Create translation matrix from xyz vector."""
    x, y, z = xyz
    return np.array([[1, 0, 0, x], [0, 1, 0, y], [0, 0, 1, z], [0, 0, 0, 1]], dtype=float)


def rotate_rpy(rpy):
    """Create rotation matrix from roll-pitch-yaw angles."""
    r, p, y = rpy
    cr = cos(r); sr = sin(r)
    cp = cos(p); sp = sin(p)
    cy = cos(y); sy = sin(y)
    Rx = np.array([[1, 0, 0, 0], [0, cr, -sr, 0], [0, sr, cr, 0], [0, 0, 0, 1]])
    Ry = np.array([[cp, 0, sp, 0], [0, 1, 0, 0], [-sp, 0, cp, 0], [0, 0, 0, 1]])
    Rz = np.array([[cy, -sy, 0, 0], [sy, cy, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
    return Rz @ Ry @ Rx


def rotation_from_axis_angle(axis, angle):
    """Create rotation matrix from axis-angle representation."""
    axis = np.array(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    a = axis
    theta = angle
    R = np.eye(3) * cos(theta) + (1 - cos(theta)) * np.outer(a, a) + sin(theta) * np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    T = np.eye(4)
    T[0:3, 0:3] = R
    return T


# -------------------- Robot URDF params --------------------
# Joint origins and axes from PAROL6.urdf for exact kinematics
joint_origins = [
    # (xyz, rpy) for each joint's origin transform
    ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]),  # L1
    ([0.0234207210610375, 0.0, 0.1105], [-pi/2, 0.0, 0.0]),  # L2
    ([0.0, -0.18, 0.0], [pi, 0.0, -pi/2]),  # L3
    ([0.0435, 0.0, 0.0], [pi/2, 0.0, pi]),  # L4
    ([0.0, 0.0, -0.17635], [-pi/2, 0.0, 0.0]),  # L5
    ([0.0, 0.0, 0.0], [pi/2, 0.0, 0.0]),  # L6
]

joint_axes = [
    [0, 0, 1],   # L1
    [0, 0, 1],   # L2
    [0, 0, -1],  # L3
    [0, 0, -1],  # L4
    [0, 0, -1],  # L5
    [0, 0, -1],  # L6
]

NUM_JOINTS = len(joint_origins)


# Kinematics
def forward_kinematics(joint_angles):
    """
    joint_angles: array-like length NUM_JOINTS
    returns: 4x4 numpy homogeneous transform of end-effector in base frame
    Based on PAROL6.urdf joint origins and axes.
    """
    T = np.eye(4, dtype=float)
    for i, q in enumerate(joint_angles):
        xyz, rpy = joint_origins[i]
        T_origin = translate(xyz) @ rotate_rpy(rpy)
        axis = joint_axes[i]
        T_joint = rotation_from_axis_angle(axis, q)
        T = T @ T_origin @ T_joint
    return T


def numeric_jacobian(joint_angles, eps=1e-6):
    """
    Compute numeric Jacobian (6xN) where first 3 rows are linear velocity,
    last 3 rows are angular (rotation vector) velocity.
    """
    q = np.array(joint_angles, dtype=float)
    T0 = forward_kinematics(q)
    x0 = pose_to_vec(T0)
    n = len(q)
    J = np.zeros((6, n), dtype=float)
    for i in range(n):
        dq = np.zeros_like(q)
        dq[i] = eps
        Ti = forward_kinematics(q + dq)
        xi = pose_to_vec(Ti)
        J[:, i] = (xi - x0) / eps
    return J


# IK solver 
def solve_ik(target_pose_mat, q_seed, max_iters=200, tol_pos=1e-3, tol_rot=1e-2, lambd=0.01):
    """
    Damped least squares numeric IK.
    target_pose_mat: 4x4 homogeneous target transform
    q_seed: initial joint guess (array-like)
    returns: q_solution or None
    tol_pos: meters
    tol_rot: rotation vector magnitude (radians)
    """
    q = np.array(q_seed, dtype=float)
    target_vec = pose_to_vec(target_pose_mat)

    for it in range(max_iters):
        T = forward_kinematics(q)
        current_vec = pose_to_vec(T)
        err = target_vec - current_vec
        pos_err = np.linalg.norm(err[0:3])
        rot_err = np.linalg.norm(err[3:6])
        if pos_err < tol_pos and rot_err < tol_rot:
            return q, True, it
        J = numeric_jacobian(q, eps=1e-6)
        # Damped least squares inverse
        JT = J.T
        damping = (lambd**2) * np.eye(J.shape[0])
        # compute inverse as: dq = JT * (J*JT + lambda^2 I)^-1 * err
        try:
            inv_term = np.linalg.inv(J @ JT + damping)
            dq = JT @ (inv_term @ err)
        except np.linalg.LinAlgError:
            # fallback small-step gradient
            dq = JT @ np.linalg.pinv(J @ JT + damping) @ err
        # limit step size
        max_step = 0.2  # radians per iteration
        if np.linalg.norm(dq) > max_step:
            dq = dq * (max_step / np.linalg.norm(dq))
        q = q + dq
    return q, False, max_iters


# quaternion -> rotation matrix 
def quat_to_rot_matrix(q):
    qx, qy, qz, qw = q
    # normalize
    n = np.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
    if n == 0.0:
        return np.eye(3)
    qx, qy, qz, qw = qx/n, qy/n, qz/n, qw/n
    R = np.array([
        [1 - 2*(qy*qy + qz*qz),     2*(qx*qy - qz*qw),     2*(qx*qz + qy*qw)],
        [    2*(qx*qy + qz*qw), 1 - 2*(qx*qx + qz*qz),     2*(qy*qz - qx*qw)],
        [    2*(qx*qz - qy*qw),     2*(qy*qz + qx*qw), 1 - 2*(qx*qx + qy*qy)],
    ], dtype=float)
    return R


class CircularMotionController(Node):
    def __init__(self):
        super().__init__('circular_motion_controller')

        # Parameters
        self.declare_parameter('circle_center', [0.25, 0.0, 0.25])
        self.declare_parameter('circle_radius', 0.08)
        self.declare_parameter('circle_duration', 15.0)
        self.declare_parameter('num_points', 60)
        self.declare_parameter('execute_motion', True)
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('duration', 3.0)

        self.center = self.get_parameter('circle_center').value
        self.radius = self.get_parameter('circle_radius').value
        self.duration = self.get_parameter('circle_duration').value
        self.num_points = self.get_parameter('num_points').value
        self.execute_motion = self.get_parameter('execute_motion').value

        port = self.get_parameter('port').value
        baud = self.get_parameter('baud').value

        # Serial connection
        try:
            self.ser = serial.Serial(port, baud, timeout=1)
            time.sleep(2)  # allow ESP32 reboot
            self.get_logger().info(f'Connected to ESP32 on {port}')
        except Exception as e:
            self.get_logger().error(f'Failed to connect to ESP32: {e}')
            self.ser = None

        # State
        self.current_joint_state = np.zeros(6)
        self.is_moving = False

        self.get_logger().info('Circular motion controller ready')
        self.get_logger().info(f'Circle: center={self.center}, radius={self.radius}m, duration={self.duration}s')

        # Start motion in a separate thread
        if self.execute_motion:
            self.motion_thread = threading.Thread(target=self.execute_circular_motion, daemon=True)
            self.motion_thread.start()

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
        # Wait for initial setup
        time.sleep(1.0)

        # First, move to home position (L2: -0.691, L3: 0.787, others: 0.0)
        self.get_logger().info('Moving to home position...')
        home_angles = [0.0, -0.642, 0.625, 0.0, 0.0, 0.0]  # radians
        self.send_to_hardware(home_angles)
        time.sleep(3.0)  # Wait for home movement to complete

        self.get_logger().info('At home position. Moving to starting coordinate of circular motion...')
        self.is_moving = True

        # Generate circle points
        circle_points = self.generate_circle_points()

        # First, move to the starting coordinate of the circle
        start_point = circle_points[0]
        start_pose = self.create_pose_matrix(start_point)
        q_start, success, _ = solve_ik(start_pose, self.current_joint_state)
        if success:
            self.send_to_hardware(q_start)
            self.current_joint_state = q_start
            self.get_logger().info(f'Moving to starting coordinate: [{start_point[0]:.3f}, {start_point[1]:.3f}, {start_point[2]:.3f}]')
            time.sleep(2.0)  # Wait for movement to starting position
        else:
            self.get_logger().error('Failed to find IK solution for starting position')
            return

        self.get_logger().info('At starting coordinate. Starting looping circular motion...')

        while self.is_moving:
            # For this demo, we'll compute IK for each point and send to hardware
            start_time = time.time()

            for i, point in enumerate(circle_points):
                if not self.is_moving:
                    break

                # Create pose matrix
                pose_mat = self.create_pose_matrix(point)

                # Solve IK
                q_sol, success, iters = solve_ik(pose_mat, self.current_joint_state,
                                                max_iters=300, tol_pos=5e-4, tol_rot=5e-3, lambd=0.02)
                if success:
                    self.send_to_hardware(q_sol)
                    self.current_joint_state = q_sol

                    # Log progress
                    if i % 10 == 0:
                        self.get_logger().info(f'Moving to point {i}/{self.num_points}: [{point[0]:.3f}, {point[1]:.3f}, {point[2]:.3f}]')
                else:
                    self.get_logger().warn(f'IK failed for point {i}, skipping...')

                # Wait for next point
                time.sleep(self.duration / self.num_points)

            if self.is_moving:
                self.get_logger().info('Circular motion loop completed, continuing to next loop...')

        self.get_logger().info('Circular motion stopped!')

    def create_pose_matrix(self, point):
        """Create 4x4 pose matrix from position and fixed orientation"""
        px, py, pz = point
        # Fixed orientation (facing forward)
        qx, qy, qz, qw = 0.0, -0.707, 0.0, 0.707
        R = quat_to_rot_matrix([qx, qy, qz, qw])
        T = np.eye(4)
        T[0:3, 0:3] = R
        T[0:3, 3] = np.array([px, py, pz])
        return T

    def send_to_hardware(self, joint_angles_rad):
        """Send joint angles in degrees to hardware"""
        if self.ser is None:
            return

        # Convert to degrees
        joint_angles_deg = [q * 180.0 / pi for q in joint_angles_rad]

        # Read duration from params
        T = self.get_parameter("duration").value

        cmd = f"MOVE {joint_angles_deg[0]:.2f} {joint_angles_deg[1]:.2f} {joint_angles_deg[2]:.2f} {joint_angles_deg[3]:.2f} {joint_angles_deg[4]:.2f} {joint_angles_deg[5]:.2f} T={T:.1f}"

        self.get_logger().info(f"Sending: {cmd}")

        try:
            self.ser.write((cmd + "\n").encode())
        except Exception as e:
            self.get_logger().error(f"Serial write failed: {e}")

    def stop_motion(self):
        """Stop the circular motion"""
        self.is_moving = False
        self.get_logger().info('Motion stopped')


def main(args=None):
    rclpy.init(args=args)

    node = CircularMotionController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.stop_motion()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()