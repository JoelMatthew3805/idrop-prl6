#!/usr/bin/env python3
"""
Circular motion executor for PAROL6 hardware
Uses IK functions to compute joint angles for circular trajectory and sends MOVE commands directly to hardware
"""

import numpy as np
from math import sin, cos, pi
import serial
import time
import sys
import os

# -------------------- Utility math (copied from ik_node.py) --------------------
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
joint_origins = [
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


# -------------------- Kinematics ops --------------------
def forward_kinematics(joint_angles):
    """
    joint_angles: array-like length NUM_JOINTS
    returns: 4x4 numpy homogeneous transform of end-effector in base frame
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


# -------------------- IK solver --------------------
def solve_ik(target_pose_mat, q_seed, max_iters=200, tol_pos=1e-3, tol_rot=1e-2, lambd=0.01):
    """
    Damped least squares numeric IK.
    target_pose_mat: 4x4 homogeneous target transform
    q_seed: initial joint guess (array-like)
    returns: q_solution or None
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
        try:
            inv_term = np.linalg.inv(J @ JT + damping)
            dq = JT @ (inv_term @ err)
        except np.linalg.LinAlgError:
            dq = JT @ np.linalg.pinv(J @ JT + damping) @ err
        # limit step size
        max_step = 0.2  # radians per iteration
        if np.linalg.norm(dq) > max_step:
            dq = dq * (max_step / np.linalg.norm(dq))
        q = q + dq
    return q, False, max_iters


def quat_to_rot_matrix(q):
    """Convert quaternion to rotation matrix."""
    qx, qy, qz, qw = q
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


# -------------------- Hardware interface --------------------
class HardwareInterface:
    def __init__(self, port='/dev/ttyACM0', baud=115200):
        self.port = port
        self.baud = baud
        try:
            self.ser = serial.Serial(port, baud, timeout=1)
            time.sleep(2)  # allow ESP32 reboot
            print(f'Connected to ESP32 on {port}')
        except Exception as e:
            print(f'Failed to connect to ESP32: {e}')
            self.ser = None

    def send_move_command(self, joint_angles, duration=3.0):
        """Send MOVE command with joint angles in degrees."""
        if len(joint_angles) != 6:
            print("Error: Must have 6 joint angles!")
            return False

        # Convert radians to degrees
        q_deg = [np.degrees(a) for a in joint_angles]
        cmd = f"MOVE {q_deg[0]:.2f} {q_deg[1]:.2f} {q_deg[2]:.2f} {q_deg[3]:.2f} {q_deg[4]:.2f} {q_deg[5]:.2f} T={duration:.1f}"

        print(f"Sending: {cmd}")

        if self.ser:
            try:
                self.ser.write((cmd + "\n").encode())
                return True
            except Exception as e:
                print(f"Serial write failed: {e}")
                return False
        return False


# -------------------- Circular motion executor --------------------
class CircularMotionExecutor:
    def __init__(self, hw_interface):
        self.hw = hw_interface
        # Parameters aligned with PAROL6 URDF workspace
        self.center = [0.25, 0.0, 0.25]  # circle center in XZ plane
        self.radius = 0.08  # circle radius (8cm)
        self.duration = 15.0  # total duration for one loop
        self.num_points = 60  # number of points in circle
        self.move_duration = 2.0  # duration per move command (seconds)

    def generate_circle_trajectory(self):
        """
        Generate a smooth circular trajectory for the end-effector
        Returns: list of (position, velocity, acceleration, time) tuples
        """
        trajectory = []

        # Time parameters
        total_time = self.duration
        dt = total_time / self.num_points

        # Velocity profile parameters (trapezoidal)
        max_velocity = 2 * pi * self.radius / (total_time * 0.8)  # 80% of time for constant velocity
        acceleration_time = total_time * 0.1  # 10% for acceleration/deceleration
        max_acceleration = max_velocity / acceleration_time

        for i in range(self.num_points):
            t = i * dt
            angle = 2 * pi * i / self.num_points

            # Position on circle
            x = self.center[0] + self.radius * cos(angle)
            y = self.center[1]  # y stays constant
            z = self.center[2] + self.radius * sin(angle)
            position = [x, y, z]

            # Velocity (tangential velocity around circle)
            # Use trapezoidal velocity profile
            if t < acceleration_time:
                # Acceleration phase
                velocity_magnitude = max_acceleration * t
            elif t < total_time - acceleration_time:
                # Constant velocity phase
                velocity_magnitude = max_velocity
            else:
                # Deceleration phase
                velocity_magnitude = max_acceleration * (total_time - t)

            # Velocity vector (tangential to circle)
            vx = -self.radius * sin(angle) * velocity_magnitude / self.radius
            vy = 0.0
            vz = self.radius * cos(angle) * velocity_magnitude / self.radius
            velocity = [vx, vy, vz]

            # Acceleration (simplified, could be more sophisticated)
            acceleration = [0.0, 0.0, 0.0]  # For now, assume constant velocity segments

            trajectory.append({
                'position': position,
                'velocity': velocity,
                'acceleration': acceleration,
                'time': t
            })

        return trajectory

    def create_target_pose(self, point):
        """Create 4x4 homogeneous transform from point aligned with PAROL6 workspace."""
        T = np.eye(4)
        T[0:3, 3] = np.array(point)
        # Fixed orientation matching PAROL6 end-effector orientation
        # Quaternion [0.0, -0.707, 0.0, 0.707] = 90° rotation around Y-axis (facing forward)
        R = quat_to_rot_matrix([0.0, -0.707, 0.0, 0.707])
        T[0:3, 0:3] = R
        return T

    def execute_homing(self):
        """Move to home position."""
        print("Moving to home position...")
        home_angles = [0.0, -0.642, 0.625, 0.0, 0.0, 0.0]  # radians
        success = self.hw.send_move_command(home_angles, duration=3.0)
        if success:
            time.sleep(4.0)  # wait for movement
        return success

    def execute_circular_motion(self):
        """Execute the circular motion."""
        # Generate circular trajectory
        trajectory = self.generate_circle_trajectory()

        # Move to starting point first (within PAROL6 workspace)
        start_point = trajectory[0]['position']
        start_pose = self.create_target_pose(start_point)
        q_seed = [0.0, -0.642, 0.625, 0.0, 0.0, 0.0]  # start from home position
        q_sol, success, iters = solve_ik(start_pose, q_seed)
        if not success:
            print(f"Failed to find IK solution for starting point after {iters} iterations")
            print(f"Start point: {start_point}, may be outside PAROL6 workspace")
            return False

        print(f"Moving to starting trajectory point: {start_point}")
        success = self.hw.send_move_command(q_sol, duration=self.move_duration)
        if not success:
            return False
        time.sleep(self.move_duration + 0.5)

        print("Starting circular trajectory execution...")
        start_time = time.time()

        for i, waypoint in enumerate(trajectory):
            # Extract trajectory point
            point = waypoint['position']
            velocity = waypoint['velocity']
            acceleration = waypoint['acceleration']
            trajectory_time = waypoint['time']

            # Create target pose for end-effector
            target_pose = self.create_target_pose(point)

            # Solve IK for this trajectory point
            q_sol, success, iters = solve_ik(target_pose, q_sol)  # use previous solution as seed
            if not success:
                print(f"IK failed for trajectory point {i} after {iters} iterations, skipping...")
                continue

            # Send move command to PAROL6 hardware
            success = self.hw.send_move_command(q_sol, duration=self.move_duration)
            if not success:
                print(f"Failed to send move command for trajectory point {i}")
                return False

            # Log progress with trajectory information
            if i % 10 == 0:
                print(f"Trajectory point {i}/{self.num_points}: pos={point}, vel={velocity}, time={trajectory_time:.2f}s")

            # Wait for movement completion
            time.sleep(self.move_duration)

        elapsed = time.time() - start_time
        print(f"Circular motion completed in {elapsed:.2f} seconds")
        return True


def main():
    # Initialize hardware interface
    hw = HardwareInterface()

    if not hw.ser:
        print("Hardware not connected, exiting...")
        return

    # Create executor
    executor = CircularMotionExecutor(hw)

    try:
        # Execute homing
        if not executor.execute_homing():
            print("Homing failed!")
            return

        # Execute circular motion
        if not executor.execute_circular_motion():
            print("Circular motion failed!")
            return

        print("All operations completed successfully!")

    except KeyboardInterrupt:
        print("Interrupted by user")
    finally:
        if hw.ser:
            hw.ser.close()


if __name__ == '__main__':
    main()