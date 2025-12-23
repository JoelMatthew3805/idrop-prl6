#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import numpy as np
from math import sin, cos, atan2, pi
from geometry_msgs.msg import Pose
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

# Constant
POSE_SCALE = 0.01
MAX_REACH = 0.45
NUM_JOINTS = 6
BASE_LINK_Z_OFFSET = 0.14285

# Stand-by position (zer0)
JOINT_ZERO_OFFSETS = np.array([
    0.0,
   -0.642,
    0.625,
    0.0,
    0.0,
    0.0
])

# Limits
joint_limits = [
    [-6.28,  6.28],   # L1 (Base)
    [-0.98, 1.0],     # L2 (Shoulder)
    [-2.0,  1.3],     # L3 (Elbow)
    [-2.0,  2.0],     # L4 (Forearm Roll)
    [-2.1,  2.1],     # L5 (Wrist Pitch)
    [-3.1,  3.1]      # L6 (Gripper Roll)
]

# Matrix stuff
def translate(xyz):
    T = np.eye(4)
    T[:3, 3] = xyz
    return T

def rotate_rpy(rpy):
    r, p, y = rpy
    cr, sr = cos(r), sin(r)
    cp, sp = cos(p), sin(p)
    cy, sy = cos(y), sin(y)
    Rx = np.array([[1,0,0,0],[0,cr,-sr,0],[0,sr,cr,0],[0,0,0,1]])
    Ry = np.array([[cp,0,sp,0],[0,1,0,0],[-sp,0,cp,0],[0,0,0,1]])
    Rz = np.array([[cy,-sy,0,0],[sy,cy,0,0],[0,0,1,0],[0,0,0,1]])
    return Rz @ Ry @ Rx

def rotation_from_axis_angle(axis, angle):
    axis = np.array(axis, dtype=float)
    axis /= np.linalg.norm(axis)
    a = axis
    R = cos(angle)*np.eye(3) + (1-cos(angle))*np.outer(a,a) + sin(angle)*np.array([
        [0,-a[2],a[1]],
        [a[2],0,-a[0]],
        [-a[1],a[0],0]
    ])
    T = np.eye(4)
    T[:3,:3] = R
    return T

def clamp_workspace(p):
    r = np.linalg.norm(p)
    return p * (MAX_REACH / r) if r > MAX_REACH else p

# Robot Model
joint_origins = [
    ([0,0,0],            [0,0,0]),
    ([0.02342,0,0.1105], [-pi/2,0,0]),
    ([0,-0.18,0],        [pi,0,-pi/2]),
    ([0.0435,0,0],       [pi/2,0,pi]),
    ([0,0,-0.17635],     [-pi/2,0,0]),
    ([0,0,0],            [pi/2,0,0])
]

joint_axes = [
    [0,0,1],
    [0,0,1],
    [0,0,-1],
    [0,0,-1],
    [0,0,-1],
    [0,0,-1]
]

# Fk position
def fk_position(q):
    T = np.eye(4)
    for i in range(NUM_JOINTS):
        T = T @ translate(joint_origins[i][0])
        T = T @ rotate_rpy(joint_origins[i][1])
        T = T @ rotation_from_axis_angle(joint_axes[i], q[i])
    return T[:3, 3]

# Inverse Kinematics
def numeric_jacobian(q, eps=1e-6):
    J = np.zeros((3, NUM_JOINTS))
    p0 = fk_position(q)
    for i in range(NUM_JOINTS):
        dq = q.copy()
        dq[i] += eps
        J[:, i] = (fk_position(dq) - p0) / eps
    return J

def solve_ik(T_target, q_seed, lambd=0.01):
    q = q_seed.copy()
    p_target = T_target[:3, 3]

    for _ in range(300):
        p = fk_position(q)
        err = p_target - p
        if np.linalg.norm(err) < 5e-4:
            return q, True

        J = numeric_jacobian(q)
        JT = J.T
        dq = JT @ np.linalg.inv(J @ JT + lambd*lambd*np.eye(3)) @ err
        q += np.clip(dq, -0.2, 0.2)

        q = np.clip(q,
                    [l[0] for l in joint_limits],
                    [l[1] for l in joint_limits])

    return q, False

# Node
class Parol6IKNode(Node):
    def __init__(self):
        super().__init__('parol6_ik_node')
        self.joint_names = ['L1','L2','L3','L4','L5','L6']
        self.q_home = JOINT_ZERO_OFFSETS.copy()
        self.create_subscription(Pose, 'target_pose', self.target_cb, 10)
        self.pub_traj = self.create_publisher(JointTrajectory, 'joint_trajectory', 10)
        self.get_logger().info("IK Node Online: Orientation Fixed for Straight Reach")

    def target_cb(self, msg: Pose):
        # ---- 1. Position and Heading ----
        p_raw = np.array([msg.position.x, msg.position.y, msg.position.z]) * POSE_SCALE
        p = np.array([-p_raw[0], -p_raw[1], p_raw[2]])
        p[2] += BASE_LINK_Z_OFFSET
        p = clamp_workspace(p)
        
        # Calculate base heading
        yaw = atan2(p[1], p[0])

        # ---- 2. Target Matrix ----
        T_target = np.eye(4)
        T_target[:3, 3] = p

        # ---- 3. Solve IK ----
        q_sol, ok = solve_ik(T_target, self.q_home)

        # ---- 4. Symmetric Orientation Logic ----
        yaw_sign = 1.0 if yaw >= 0.0 else -1.0
        q_sol[0] = yaw  
        q_sol[3] = (yaw - (yaw_sign * 3.205))
        q_sol[4] = -(q_sol[1] + q_sol[2])
        
        q_sol[5] = 0.0  

        # ---- 5. Apply Limits & Publish ----
        q_sol = np.clip(q_sol, [l[0] for l in joint_limits], [l[1] for l in joint_limits])
        q_stepper = q_sol - JOINT_ZERO_OFFSETS

        traj = JointTrajectory()
        traj.joint_names = self.joint_names
        pt = JointTrajectoryPoint()
        pt.positions = list(q_stepper)
        pt.time_from_start.sec = 1
        traj.points.append(pt)
        self.pub_traj.publish(traj)

def main():
    rclpy.init()
    node = Parol6IKNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()