import math

import numpy as np
from rover_common import transforms as tf


def test_rpy_identity():
    assert np.allclose(tf.rpy_to_matrix(0, 0, 0), np.eye(3))


def test_yaw_roundtrip():
    for yaw in (-3.0, -1.0, 0.0, 0.5, 3.0):
        q = tf.yaw_to_quaternion(yaw)
        assert math.isclose(tf.quaternion_to_yaw(*q), yaw, abs_tol=1e-9)


def test_quaternion_matches_rpy():
    yaw = 0.7
    assert np.allclose(tf.quaternion_to_matrix(*tf.yaw_to_quaternion(yaw)),
                       tf.rpy_to_matrix(0, 0, yaw))


def test_apply_transform():
    m = tf.make_homogeneous(tf.rpy_to_matrix(0, 0, math.pi / 2), [1, 0, 0])
    out = tf.apply_transform(m, [[1, 0, 0]])
    assert np.allclose(out, [[1, 1, 0]])


def test_normalize_angle():
    assert math.isclose(tf.normalize_angle(3 * math.pi), -math.pi, abs_tol=1e-9)
    assert math.isclose(tf.normalize_angle(0.5), 0.5)
