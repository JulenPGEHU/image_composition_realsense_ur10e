"""Tests de transform_points con transformaciones cuyo resultado se conoce a mano."""

import math

import numpy as np
import pytest
from scan_perception.algorithms.transforms import (
    make_transform, rot_x, rot_y, rot_z, transform_points,
)
import tf_transformations

# Tres puntos cualesquiera (N×3)
POINTS = np.array([
    [0.0, 0.0, 0.0],
    [1.0, 2.0, 3.0],
    [-0.5, 0.25, 0.1],
])


def test_identity_leaves_points_unchanged():
    result = transform_points(POINTS, np.eye(4))

    assert result.shape == POINTS.shape
    np.testing.assert_allclose(result, POINTS)


def test_pure_translation_shifts_every_point():
    matrix = np.eye(4)
    matrix[:3, 3] = [0.1, -0.2, 0.3]

    result = transform_points(POINTS, matrix)

    np.testing.assert_allclose(result, POINTS + [0.1, -0.2, 0.3])


def test_rotation_90_deg_about_z():
    # Girar 90° en Z lleva X → Y e Y → −X
    matrix = tf_transformations.rotation_matrix(math.pi / 2, [0, 0, 1])
    points = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])

    result = transform_points(points, matrix)

    np.testing.assert_allclose(result, [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]], atol=1e-12)


def test_camera_tf_puts_plane_center_in_front_of_tool0():
    # La TF provisional tool0 → camera_link: z = 0.10, pitch = −π/2
    # (los mismos ángulos que en static_transform_publisher: roll, pitch, yaw)
    matrix = tf_transformations.euler_matrix(0.0, -math.pi / 2, 0.0)
    matrix[:3, 3] = [0.0, 0.0, 0.10]
    # Centro del plano de plane.pcd: 0.45 m delante de la cámara (X de camera_link)
    center_in_camera = np.array([[0.45, 0.0, 0.0]])

    result = transform_points(center_in_camera, matrix)

    # X de la cámara = +Z de tool0 → 0.10 (cámara) + 0.45 (plano) en Z
    np.testing.assert_allclose(result, [[0.0, 0.0, 0.55]], atol=1e-12)


# ------------- rot_x / rot_y / rot_z / make_transform ------------- #

@pytest.mark.parametrize('rot, axis', [(rot_x, [1, 0, 0]), (rot_y, [0, 1, 0]), (rot_z, [0, 0, 1])])
def test_elementary_rotations_match_tf_transformations(rot, axis):
    angle = 0.7
    expected = tf_transformations.rotation_matrix(angle, axis)[:3, :3]

    np.testing.assert_allclose(rot(angle), expected, atol=1e-12)


def test_rot_y_minus_90_deg_by_hand():
    # cos(−90°) = 0, sin(−90°) = −1
    expected = [[0.0, 0.0, -1.0],
                [0.0, 1.0, 0.0],
                [1.0, 0.0, 0.0]]

    np.testing.assert_allclose(rot_y(-math.pi / 2), expected, atol=1e-12)


def test_make_transform_matches_euler_matrix():
    roll, pitch, yaw = 0.3, -0.5, 1.2
    translation = np.array([0.1, -0.2, 0.3])
    expected = tf_transformations.euler_matrix(roll, pitch, yaw)
    expected[:3, 3] = translation

    np.testing.assert_allclose(make_transform(roll, pitch, yaw, translation), expected, atol=1e-12)


def test_make_transform_camera_tf_puts_plane_center_in_front_of_tool0():
    # Mismo caso que el test anterior de la cámara, pero con make_transform
    matrix = make_transform(0.0, -math.pi / 2, 0.0, np.array([0.0, 0.0, 0.10]))

    result = transform_points(np.array([[0.45, 0.0, 0.0]]), matrix)

    np.testing.assert_allclose(result, [[0.0, 0.0, 0.55]], atol=1e-12)
