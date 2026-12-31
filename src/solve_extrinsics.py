"""Compare camera transforms using twelve measured pixel, depth and board correspondences."""

import cv2
import numpy as np

K = np.array([[738.71, 0, 470.26], [0, 738.85, 398.76], [0, 0, 1]])

D = np.array([[0, 0, 0, 0, 0]])
K_inv = np.linalg.inv(K)

apriltag_bundle_pos = np.array([-0.013807435091499483, 0.21568357650940687, 0.9663106233532031])
apriltag_bundle_q = np.array(
    [0.013333316941655229, 0.999876058474133, -0.000517708831916245, -0.00876391002976392]
)

# Rows pair pixel coordinates (u, v) and depth in millimetres with points_world.
points_uvd = np.array(
    [
        [243, 151, 974],
        [246, 379, 1011],
        [293, 606, 990],
        [655, 155, 969],
        [655, 378, 1007],
        [1064, 153, 963],
        [1062, 381, 1000],
        [1061, 650, 1042],
        [381, 200, 902],
        [834, 515, 974],
        [972, 199, 909],
        [336, 518, 976],
    ]
)
points_uv = np.delete(points_uvd, -1, axis=1)
depths_camera = np.transpose(np.delete(points_uvd, (0, 1), axis=1))
points_world = np.array(
    [
        [-450, 425, 0.0],
        [-450, 175, 0.0],
        [-400, -75, 140.0],
        [0, 425, 0.0],
        [0, 175, 0.0],
        [450, 425, 0.0],
        [450, 175, 0.0],
        [450, -125, 0.0],
        [-300.0, 375.0, 140.0],
        [200.0, 25, 140.0],
        [350.0, 375.0, 150.0],
        [-350.0, 25.0, 140.0],
    ]
)
points_ones = np.ones(depths_camera.size)

# Scale each camera ray by its measured depth before fitting the 3D transforms.
points_camera = np.transpose(
    depths_camera * np.dot(K_inv, np.transpose(np.column_stack((points_uv, points_ones))))
)

A_ideal = np.matrix([[1.0, 0, 0, -14], [0, -1.0, 0, 195.0], [0, 0, -1.0, 985.0], [0, 0, 0, 1.0]])


def quaternion_rotation_matrix(Q):
    """Convert a scalar-first quaternion to a 3 × 3 rotation matrix."""
    q0 = Q[0]
    q1 = Q[1]
    q2 = Q[2]
    q3 = Q[3]

    r00 = 2 * (q0 * q0 + q1 * q1) - 1
    r01 = 2 * (q1 * q2 - q0 * q3)
    r02 = 2 * (q1 * q3 + q0 * q2)

    r10 = 2 * (q1 * q2 + q0 * q3)
    r11 = 2 * (q0 * q0 + q2 * q2) - 1
    r12 = 2 * (q2 * q3 - q0 * q1)

    r20 = 2 * (q1 * q3 - q0 * q2)
    r21 = 2 * (q2 * q3 + q0 * q1)
    r22 = 2 * (q0 * q0 + q3 * q3) - 1

    rot_matrix = np.array([[r00, r01, r02], [r10, r11, r12], [r20, r21, r22]])

    return rot_matrix


def recover_homogenous_transform_pnp(image_points, world_points, K):
    """Fit the world-to-camera pose from the image and world points."""
    distCoeffs = D
    [_, R_exp, t] = cv2.solvePnP(
        world_points, image_points, K, distCoeffs, flags=cv2.SOLVEPNP_ITERATIVE
    )
    R, _ = cv2.Rodrigues(R_exp)
    return np.row_stack((np.column_stack((R, t)), (0, 0, 0, 1)))


def recover_homogenous_transform_pnp_ransac(image_points, world_points, K):
    """Use RANSAC to select point correspondences for the pose estimate."""
    distCoeffs = D
    [_, R_exp, t, _] = cv2.solvePnPRansac(world_points, image_points, K, distCoeffs)
    R, _ = cv2.Rodrigues(R_exp)
    return np.row_stack((np.column_stack((R, t)), (0, 0, 0, 1)))


def recover_homogeneous_affine_opencv(src, dst):
    _, T, _ = cv2.estimateAffine3D(src, dst, confidence=0.99)
    return np.row_stack((T, (0.0, 0.0, 0.0, 1.0)))


# Three-point construction by robjohn, https://math.stackexchange.com/a/222170
def recover_homogenous_affine_transformation(p, p_prime):
    """Construct a transform from three corresponding 3D points in each frame."""
    Q = p[1:] - p[0]
    Q_prime = p_prime[1:] - p_prime[0]

    R = np.dot(
        np.linalg.inv(np.row_stack((Q, np.cross(*Q)))), np.row_stack((Q_prime, np.cross(*Q_prime)))
    )

    t = p_prime[0] - np.dot(p[0], R)

    return np.transpose(np.column_stack((np.row_stack((R, t)), (0, 0, 0, 1))))


# Eggert et al., http://graphics.stanford.edu/~smr/ICP/comparison/eggert_comparison_mva97.pdf
def recover_homogeneous_transform_svd(m, d):
    """Fit a rigid transform between two sets of 3D points."""
    d_bar = np.sum(d, axis=0) / np.shape(d)[0]
    m_bar = np.sum(m, axis=0) / np.shape(m)[0]

    H = np.dot(np.transpose(d - d_bar), m - m_bar)
    [U, S, V] = np.linalg.svd(H)

    R = np.matmul(V, np.transpose(U))
    # Reject a reflection by reversing the last singular direction.
    if np.linalg.det(R) < 0:
        V = [1, 1, -1] * V
        R = np.matmul(V, np.transpose(U))
    T = d_bar - np.dot(m_bar, R)
    return np.transpose(np.column_stack((np.row_stack((R, T)), (0, 0, 0, 1))))


points_transformed_ideal = np.dot(
    np.linalg.inv(A_ideal), np.transpose(np.column_stack((points_camera, points_ones)))
)

A_pnp = recover_homogenous_transform_pnp(
    points_uv.astype(np.float32), points_world.astype(np.float32), K
)
points_transformed_pnp = np.dot(
    np.linalg.inv(A_pnp), np.transpose(np.column_stack((points_camera, points_ones)))
)

A_pnp_r = recover_homogenous_transform_pnp_ransac(
    points_uv.astype(np.float32), points_world.astype(np.float32), K
)

points_transformed_pnp_r = np.dot(
    np.linalg.inv(A_pnp_r), np.transpose(np.column_stack((points_camera, points_ones)))
)

A_affine_cv = recover_homogeneous_affine_opencv(
    points_camera.astype(np.float32), points_world.astype(np.float32)
)
points_transformed_affine_cv = np.dot(
    np.linalg.inv(A_affine_cv), np.transpose(np.column_stack((points_camera, points_ones)))
)

# The three-point fit uses rows 0, 3 and 6 of both correspondence tables.
A_affine = recover_homogenous_affine_transformation(points_world[0:8:3], points_camera[0:8:3])
points_transformed_affine = np.dot(
    np.linalg.inv(A_affine), np.transpose(np.column_stack((points_camera, points_ones)))
)

A_svd = recover_homogeneous_transform_svd(points_world, points_camera)
points_transformed_svd = np.dot(
    np.linalg.inv(A_svd), np.transpose(np.column_stack((points_camera, points_ones)))
)

R_at = quaternion_rotation_matrix(apriltag_bundle_q)
# Convert the AprilTag translation from metres to millimetres.
T_at = 1000.0 * apriltag_bundle_pos
A_at = np.transpose(np.column_stack((np.row_stack((R_at, T_at)), (0, 0, 0, 1))))
points_transformed_at = np.dot(
    np.linalg.inv(A_at), np.transpose(np.column_stack((points_camera, points_ones)))
)

world_points = np.transpose(np.column_stack((points_world, points_ones)))

print("\nWorld Points: \n")
print(np.transpose(np.column_stack((points_world, points_ones))))

print("\nREPROJECTIONS OF PIXEL LOCATIONS")
print("\nIdeal Extrinsics: \n")
print(A_ideal)
print(points_transformed_ideal.astype(int))

print("\nSolvePnP RANSAC: \n")
print(A_pnp_r)
print(points_transformed_pnp_r.astype(int))

print("\nSolvePnP: \n")
print(A_pnp)
print(points_transformed_pnp.astype(int))

print("\nOpenCV 3D Affine: \n")
print(A_affine_cv)
print(points_transformed_affine_cv.astype(int))

print("\n3D Affine (StackExchange): \n")
print(A_affine)
print(points_transformed_affine.astype(int))

print("\nRigid Body (SVD): \n")
print(A_svd)
print(points_transformed_svd.astype(int))

print("\nApriltag Bundle: \n")
print(A_at)
print(points_transformed_at.astype(int))
