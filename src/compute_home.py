import numpy as np
from math import sin, cos, pi

def translate(xyz):
    x, y, z = xyz
    return np.array([[1, 0, 0, x],
                     [0, 1, 0, y],
                     [0, 0, 1, z],
                     [0, 0, 0, 1]], dtype=float)

def rotate_rpy(rpy):
    r, p, y = rpy
    cr, sr = cos(r), sin(r)
    cp, sp = cos(p), sin(p)
    cy, sy = cos(y), sin(y)
    Rx = np.array([[1, 0, 0, 0],
                   [0, cr, -sr, 0],
                   [0, sr, cr, 0],
                   [0, 0, 0, 1]])
    Ry = np.array([[cp, 0, sp, 0],
                   [0, 1, 0, 0],
                   [-sp, 0, cp, 0],
                   [0, 0, 0, 1]])
    Rz = np.array([[cy, -sy, 0, 0],
                   [sy, cy, 0, 0],
                   [0, 0, 1, 0],
                   [0, 0, 0, 1]])
    return Rz @ Ry @ Rx

def rotation_from_axis_angle(axis, angle):
    axis = np.array(axis, dtype=float)
    axis /= np.linalg.norm(axis)
    a = axis
    R = np.eye(3) * cos(angle) \
        + (1 - cos(angle)) * np.outer(a, a) \
        + sin(angle) * np.array([[0, -a[2], a[1]],
                                 [a[2], 0, -a[0]],
                                 [-a[1], a[0], 0]])
    T = np.eye(4)
    T[0:3, 0:3] = R
    return T

joint_origins = [
    ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]),            # L1
    ([0.02342, 0.0, 0.1105], [-pi/2, 0.0, 0.0]),   # L2
    ([0.0, -0.18, 0.0], [pi, 0.0, -pi/2]),         # L3
    ([0.0435, 0.0, 0.0], [pi/2, 0.0, pi]),         # L4
    ([0.0, 0.0, -0.17635], [-pi/2, 0.0, 0.0]),     # L5
    ([0.0, 0.0, 0.0], [pi/2, 0.0, 0.0])            # L6
]

joint_axes = [
    [0, 0, 1],
    [0, 0, 1],
    [0, 0, -1],
    [0, 0, -1],
    [0, 0, -1],
    [0, 0, -1]
]

def forward_kinematics(q):
    T = np.eye(4)
    for i in range(6):
        xyz, rpy = joint_origins[i]
        T = T @ translate(xyz) @ rotate_rpy(rpy)
        T = T @ rotation_from_axis_angle(joint_axes[i], q[i])
    return T

q = [0.0, -0.642, 0.625, 0.0, 0.0, 0.0]
T = forward_kinematics(q)
p = T[0:3, 3]
print(f"Home position: x={p[0]:.4f}, y={p[1]:.4f}, z={p[2]:.4f}")