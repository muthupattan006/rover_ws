"""Rigid-body transform helpers built on numpy (no tf_transformations dependency)."""
import math

import numpy as np


def quaternion_to_matrix(x, y, z, w):
    """Return the 3x3 rotation matrix of a unit quaternion."""
    n = x * x + y * y + z * z + w * w
    if n < 1e-12:
        return np.eye(3)
    s = 2.0 / n
    xx, yy, zz = x * x * s, y * y * s, z * z * s
    xy, xz, yz = x * y * s, x * z * s, y * z * s
    wx, wy, wz = w * x * s, w * y * s, w * z * s
    return np.array([
        [1.0 - (yy + zz), xy - wz, xz + wy],
        [xy + wz, 1.0 - (xx + zz), yz - wx],
        [xz - wy, yz + wx, 1.0 - (xx + yy)],
    ])


def rpy_to_matrix(roll, pitch, yaw):
    """Fixed-axis XYZ (REP-103) roll/pitch/yaw to rotation matrix."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def yaw_to_quaternion(yaw):
    """Quaternion (x, y, z, w) for a pure rotation about z."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quaternion_to_yaw(x, y, z, w):
    """Extract yaw (rotation about z) from a quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def make_homogeneous(rotation, translation):
    """Build a 4x4 homogeneous matrix from a 3x3 rotation and 3-vector."""
    m = np.eye(4)
    m[:3, :3] = rotation
    m[:3, 3] = translation
    return m


def transform_msg_to_matrix(transform):
    """Convert geometry_msgs/Transform (or TransformStamped.transform) to 4x4."""
    t = transform.translation
    q = transform.rotation
    return make_homogeneous(quaternion_to_matrix(q.x, q.y, q.z, q.w), [t.x, t.y, t.z])


def apply_transform(matrix, points):
    """Apply a 4x4 transform to an (N, 3) array of points."""
    points = np.asarray(points, dtype=np.float64)
    if points.size == 0:
        return points.reshape(0, 3)
    return points @ matrix[:3, :3].T + matrix[:3, 3]


def normalize_angle(angle):
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi
