#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import numpy as np
from math import sin, cos, atan2, pi, degrees
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
from std_msgs.msg import Header

# IK Logic
POSE_SCALE = 0.01
MAX_REACH = 0.45
NUM_JOINTS = 6
BASE_LINK_Z_OFFSET = 0.14285
JOINT_ZERO_OFFSETS = np.array([0.0, -0.642, 0.625, 0.0, 0.0, 0.0])
STANDBY_POSITION_RAD = np.array([0.0, -0.642, 0.652, 0.0, 0.0, 0.0])

joint_limits = [[-6.28, 6.28], [-0.98, 1.0], [-2.0, 1.3], [-2.0, 2.0], [-2.1, 2.1], [-3.1, 3.1]]

# --- Kinematics Core (Verified) ---
def translate(xyz):
    T = np.eye(4); T[:3, 3] = xyz; return T

def rotate_rpy(rpy):
    r, p, y = rpy
    cr, sr = cos(r), sin(r); cp, sp = cos(p), sin(p); cy, sy = cos(y), sin(y)
    Rx = np.array([[1,0,0,0],[0,cr,-sr,0],[0,sr,cr,0],[0,0,0,1]])
    Ry = np.array([[cp,0,sp,0],[0,1,0,0],[-sp,0,cp,0],[0,0,0,1]])
    Rz = np.array([[cy,-sy,0,0],[sy,cy,0,0],[0,0,1,0],[0,0,0,1]])
    return Rz @ Ry @ Rx

def rotation_from_axis_angle(axis, angle):
    axis = np.array(axis, dtype=float); axis /= np.linalg.norm(axis)
    a = axis
    R = cos(angle)*np.eye(3) + (1-cos(angle))*np.outer(a,a) + sin(angle)*np.array([[0,-a[2],a[1]],[a[2],0,-a[0]],[-a[1],a[0],0]])
    T = np.eye(4); T[:3,:3] = R; return T

joint_origins = [([0,0,0], [0,0,0]), ([0.02342,0,0.1105], [-pi/2,0,0]), ([0,-0.18,0], [pi,0,-pi/2]),
                 ([0.0435,0,0], [pi/2,0,pi]), ([0,0,-0.17635], [-pi/2,0,0]), ([0,0,0], [pi/2,0,0])]
joint_axes = [[0,0,1], [0,0,1], [0,0,-1], [0,0,-1], [0,0,-1], [0,0,-1]]

def fk_position(q):
    T = np.eye(4)
    for i in range(NUM_JOINTS):
        T = T @ translate(joint_origins[i][0]) @ rotate_rpy(joint_origins[i][1]) @ rotation_from_axis_angle(joint_axes[i], q[i])
    return T[:3, 3]

def solve_ik(p_target, q_seed):
    q = q_seed.copy(); lambd = 0.01
    for _ in range(300):
        p = fk_position(q); err = p_target - p
        if np.linalg.norm(err) < 5e-4: return q, True
        J = np.zeros((3, NUM_JOINTS))
        for i in range(NUM_JOINTS):
            dq = q.copy(); dq[i] += 1e-6
            J[:, i] = (fk_position(dq) - p) / 1e-6
        dq = J.T @ np.linalg.inv(J @ J.T + lambd**2 * np.eye(3)) @ err
        q += np.clip(dq, -0.2, 0.2)
        q = np.clip(q, [l[0] for l in joint_limits], [l[1] for l in joint_limits])
    return q, False

# ==================== MAIN CONTROL NODE ====================
class VisionToArmNode(Node):
    def __init__(self):
        super().__init__('vision_to_arm_node')

        # Hardware & Sim Publishers
        self.pub_hw = self.create_publisher(JointState, '/parol6/joint_command', 10)
        self.pub_sim = self.create_publisher(JointState, '/joint_states', 10)
        
        self.sub_vision = self.create_subscription(Point, 'vision_coordinates', self.vision_callback, 10)

        self.target_coords = None
        self.step_timer = None
        self.get_logger().info('4-Step Sequence Ready: Vision -> Standby -> X18/Z-7 -> Standby.')

    def calculate_pose_ik(self, x, y, z, mirror=True):
        p_raw = np.array([x, y, z]) * POSE_SCALE
        
        # Determine target position based on mirror flag
        if mirror:
            p = np.array([-p_raw[0], -p_raw[1], p_raw[2]])
        else:
            p = np.array([p_raw[0], p_raw[1], p_raw[2]])
            
        p[2] += BASE_LINK_Z_OFFSET
        
        q_sol, _ = solve_ik(p, JOINT_ZERO_OFFSETS.copy())
        
        # Base Yaw
        yaw = atan2(p[1], p[0])
        yaw_sign = 1.0 if yaw >= 0.0 else -1.0
        
        q_sol[0] = yaw
        
        # --- ORIENTATION CORRECTION ---
        if mirror:
            q_sol[3] = (yaw - (yaw_sign * 3.205))
        else:
            q_sol[3] = (yaw + pi) - (yaw_sign * 3.205)
            if q_sol[3] > 2.0: q_sol[3] -= 2*pi
            if q_sol[3] < -2.0: q_sol[3] += 2*pi

        # Joint 5 keeps gripper parallel to ground
        q_sol[4] = -(q_sol[1] + q_sol[2])
        q_sol[5] = 0.0
        
        return q_sol

    def broadcast_joint_states(self, q_abs_rad):
        # Hardware Msg (Degrees)
        q_stepper = q_abs_rad - JOINT_ZERO_OFFSETS
        hw_msg = JointState(header=Header(stamp=self.get_clock().now().to_msg()))
        hw_msg.name = ['L1','L2','L3','L4','L5','L6']
        hw_msg.position = [degrees(q) for q in q_stepper]
        self.pub_hw.publish(hw_msg)

        # RViz Sim Msg (Radians)
        sim_msg = JointState(header=Header(stamp=self.get_clock().now().to_msg()))
        sim_msg.name = ['L1','L2','L3','L4','L5','L6']
        sim_msg.position = q_abs_rad.tolist()
        self.pub_sim.publish(sim_msg)

        self.get_logger().info(f"Published: {[round(degrees(q),1) for q in q_stepper]} deg")

    def vision_callback(self, msg: Point):
        if self.step_timer is not None:
            return

        self.get_logger().info(f"--- Sequence Start: Vision Target ({msg.x}, {msg.y}) ---")
        self.target_coords = msg
        
        # Step 1: Reach Vision Coordinate
        q = self.calculate_pose_ik(msg.x, msg.y, msg.z, mirror=True)
        self.broadcast_joint_states(q)
        self.step_timer = self.create_timer(3.5, self.step_2)

    def step_2(self):
        self.step_timer.cancel()
        self.get_logger().info("--- Step 2: Stand-by ---")
        self.broadcast_joint_states(STANDBY_POSITION_RAD)
        self.step_timer = self.create_timer(3.5, self.step_3)

    def step_3(self):
        self.step_timer.cancel()
        self.get_logger().info("--- Step 3: x=18, z=-7 (Non-Mirrored) ---")
        q = self.calculate_pose_ik(20.0, 0.0, -6.0, mirror=False)
        self.broadcast_joint_states(q)
        self.step_timer = self.create_timer(3.5, self.step_4) # New delay for final move

    def step_4(self):
        self.step_timer.cancel()
        self.get_logger().info("--- Step 4: Final Return to Stand-by ---")
        self.broadcast_joint_states(STANDBY_POSITION_RAD)
        self.get_logger().info("--- FULL SEQUENCE COMPLETE ---")
        self.step_timer = None # Reset for next vision input

def main():
    rclpy.init(); node = VisionToArmNode(); rclpy.spin(node); rclpy.shutdown()

if __name__ == '__main__':
    main()