"""RX200 forward and inverse kinematics. Lengths are in millimetres and angles in radians."""

import numpy as np


def clamp(angle):
    """Wrap an angle to (-pi, pi]."""
    while angle > np.pi:
        angle -= 2 * np.pi
    while angle <= -np.pi:
        angle += 2 * np.pi
    return angle


def FK_dh(dh_params, joint_angles, link):
    """Return the base-to-link transform, updating the joint rows of dh_params in place."""
    T = np.eye(4)
    theta1, theta2, theta3, theta4, theta5 = joint_angles

    # Rows use [theta, d, a, alpha]. Fixed offsets separate the five joint rows.
    # The shoulder, elbow and wrist pitch axes oppose the encoder signs.
    dh_params[0, 0] = theta1
    dh_params[3, 0] = -theta2
    dh_params[5, 0] = -theta3
    dh_params[6, 0] = -theta4
    dh_params[8, 0] = theta5

    if link == 1:
        dh_params = dh_params[0, :]
        theta, d, a, alpha = dh_params
        T = get_transform_from_dh(a, alpha, d, theta)

        return T
    elif link == 2:
        dh_params = dh_params[0:4, :]
    elif link == 3:
        dh_params = dh_params[0:6, :]
    elif link == 4:
        dh_params = dh_params[0:7, :]
    elif link >= 5:
        dh_params = dh_params

    for theta, d, a, alpha in dh_params:
        T0 = get_transform_from_dh(a, alpha, d, theta)
        T = T @ T0

    return T


def get_transform_from_dh(a, alpha, d, theta):
    """Build one homogeneous transform from the standard DH parameters."""
    T = np.array(
        [
            [
                np.cos(theta),
                -np.sin(theta) * np.cos(alpha),
                np.sin(theta) * np.sin(alpha),
                a * np.cos(theta),
            ],
            [
                np.sin(theta),
                np.cos(theta) * np.cos(alpha),
                -np.cos(theta) * np.sin(alpha),
                a * np.sin(theta),
            ],
            [0, np.sin(alpha), np.cos(alpha), d],
            [0, 0, 0, 1],
        ]
    )

    return T


def get_euler_angles_from_T(T):
    """Return yaw, pitch and roll for a Z-Y-X rotation sequence."""
    phi = np.arctan2(T[1, 0], T[0, 0])
    theta = np.arctan2(-T[2, 0], np.sqrt(T[2, 1] ** 2 + T[2, 2] ** 2))
    psi = np.arctan2(T[2, 1], T[2, 2])

    return [phi, theta, psi]


def get_pose_from_T(T):
    """Return [x, y, z, yaw, pitch, roll] from a homogeneous transform."""
    position = T[:3, -1]
    euler_angles = get_euler_angles_from_T(T)
    pose = np.hstack((position, euler_angles))

    return pose


def FK_pox(joint_angles, m_mat, s_lst):
    """Placeholder for product-of-exponentials forward kinematics."""
    pass


def to_s_matrix(w, v):
    """Placeholder for the screw-axis matrix used by FK_pox."""
    pass


def IK_geometric(pose, vertical=True, horizontal=False):
    """Return one five-joint solution for [x, y, z, yaw, pitch, roll].

    Only yaw contributes to the target orientation. The approach flags set
    the tool inclination. Horizontal takes priority over vertical, and clearing
    both selects 45 degrees. The reach check applies to the wrist center.
    """
    px, py, pz, yaw, pitch, roll = pose
    Pe = np.array([px, py, pz])

    # Base yaw is zero along +Y and increases toward -X.
    theta1 = np.arctan2(-Pe[0], Pe[1])
    theta1 = clamp(theta1)

    a5 = 174.15
    if pz < 0:
        pz = 0.1

    if horizontal:
        if theta1 >= 0:
            z = np.array([np.sin(theta1), -np.cos(theta1), 0])
        elif theta1 < 0:
            z = np.array([np.sin(theta1), -np.cos(np.abs(theta1)), 0])

    elif vertical:
        z = np.array([0, 0, 1])

    else:
        if theta1 >= 0:
            z = np.array(
                [
                    np.sin(theta1) * np.sin(np.pi / 4),
                    -np.cos(theta1) * np.sin(np.pi / 4),
                    np.sin(np.pi / 4),
                ]
            )
        elif theta1 < 0:
            z = np.array(
                [
                    np.sin(theta1) * np.sin(np.pi / 4),
                    -np.cos(np.abs(theta1)) * np.sin(np.pi / 4),
                    np.sin(np.pi / 4),
                ]
            )

    # Move one tool length back from the target to solve for the wrist center.
    Pw = Pe + a5 * z

    d1 = 103.91
    a2 = 200
    a3 = 50
    a4 = 200

    # After base rotation, the shoulder and wrist lie in a radial plane.
    r = np.sqrt(Pw[0] ** 2 + Pw[1] ** 2)
    s = Pw[2] - d1

    D = np.sqrt(r**2 + s**2)

    # The 200 mm and 50 mm offsets form one effective upper arm of length 206.155 mm.
    theta = 1.818
    cos_theta_theta3 = ((a2**2 + a3**2) + a4**2 - D**2) / (2 * np.sqrt(a2**2 + a3**2) * a4)
    if abs(cos_theta_theta3) > 1.0:
        raise ValueError("Position is unreachable.")
    theta_theta3 = np.arccos(cos_theta_theta3)
    theta3 = clamp(theta - theta_theta3)
    sin_theta_theta3 = np.sin(theta_theta3)

    alpha = np.arctan2(a4 * sin_theta_theta3, 206.155 - a4 * cos_theta_theta3)
    beta = np.arctan2(r, s)
    # Correct for the upper arm offset, approximately atan2(50, 200).
    gamma = 0.245
    theta2 = beta - alpha - gamma

    theta2 = clamp(theta2)

    # The approach sets wrist pitch. The final joint compensates for base yaw.
    if horizontal:
        theta4 = theta - gamma - theta2 - theta3 - np.pi / 2
        theta5 = np.pi + theta1 - yaw
    elif vertical:
        theta4 = theta - gamma - theta2 - theta3
        theta5 = np.pi + theta1 - yaw
    else:
        theta4 = theta - gamma - theta2 - theta3 - np.pi / 4
        theta5 = np.pi + theta1 - yaw

    theta4 = clamp(theta4)
    theta5 = clamp(theta5)

    return [theta1, theta2, theta3, theta4, theta5]
