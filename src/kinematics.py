"""RX200 kinematics with lengths in millimetres and joint angles in radians."""

import numpy as np
from scipy.linalg import expm
import pdb


def clamp(angle):
    """Wrap an angle to (-pi, pi]."""
    while angle > np.pi:
        angle -= 2 * np.pi
    while angle <= -np.pi:
        angle += 2 * np.pi
    return angle


def FK_dh(dh_params, joint_angles, link):
    """Placeholder for the DH model. The arm uses FK_pox."""
    pass


def get_transform_from_dh(a, alpha, d, theta):
    pass


def get_euler_angles_from_T(T):
    pass


def get_pose_from_T(T):
    pass


def FK_pox(joint_angles, m_mat, s_lst):
    """Return the tool transform from space-frame screws and the home pose."""
    H = np.eye(4)

    for i in range(len(joint_angles)):
        # Each row stores the angular axis followed by its linear component.
        w = s_lst[i][:3]
        v = s_lst[i][3:]
        screw_matrix = to_s_matrix(w, v)
        theta = joint_angles[i]
        H = H @ expm(screw_matrix * theta)

    H = H @ m_mat
    return H


def to_s_matrix(w, v):
    """Pack angular and linear components into a 4 × 4 twist matrix."""
    screw_matrix = np.array(
        [[0, -w[2], w[1], v[0]], [w[2], 0, -w[0], v[1]], [-w[1], w[0], 0, v[2]], [0, 0, 0, 0]]
    )
    return screw_matrix


def IK_geometric(pose):
    """Return one five-joint solution for a downward grasp at the requested XYZ point."""
    l0 = 103.91
    l1 = 205.73
    l2 = 200.001
    l3 = 174.15
    x = pose[0]
    y = pose[1]
    z = pose[2]

    # Haozhe Zheng’s downward grasp places the wrist one tool length above the target.
    x_c = np.sqrt(np.square(x) + np.square(y))
    y_c = z + l3 - l0

    new_n = np.square(x_c) + np.square(y_c) - np.square(l1) - np.square(l2)
    new_d = 2 * l1 * l2
    theta2 = np.arccos(new_n / new_d)
    alpha1 = np.arctan2(l2 * np.sin(theta2), l1 + l2 * np.cos(theta2))
    theta1 = np.arctan2(y_c, x_c) + alpha1

    theta3 = theta2 - alpha1 + np.arctan2(x_c, y_c)
    theta3 = np.pi - theta3
    # Account for the 50 mm offset of the upper arm before applying the joint signs.
    theta2 = theta2 + np.arctan2(50, 200) - np.pi / 2
    theta1 = np.pi / 2 - (theta1 + np.arctan2(50, 200))
    # Waist rotation starts along +Y and increases toward -X.
    theta0 = -np.arctan2(x, y)

    # Apply the same trim to the three pitch joints and keep wrist rotation at zero.
    off = 0.03
    pointsIK = [theta0, theta1 - off, theta2 - off, theta3 - off, 0]
    return pointsIK
