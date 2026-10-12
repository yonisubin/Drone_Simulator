import numpy as np
import pytest

from dronesim.math3d import quat_from_euler, quat_to_rotmat
from dronesim.viz.transforms import panda_matrix_rows, rotation_to_ursina, rot_z, to_ursina


def test_up_and_north_map_to_ursina_axes():
    assert to_ursina((0, 0, 1)) == (0, 1, 0)   # physics up -> Ursina +y (up)
    assert to_ursina((0, 1, 0)) == (0, 0, 1)   # physics north -> Ursina +z (forward)
    assert to_ursina((1, 0, 0)) == (1, 0, 0)   # physics east -> Ursina +x (right)


def test_converted_rotation_is_proper():
    r = rotation_to_ursina(quat_to_rotmat(quat_from_euler(0.4, -0.3, 2.0)))
    assert r @ r.T == pytest.approx(np.eye(3))
    assert np.linalg.det(r) == pytest.approx(1.0)


def test_panda_matrix_places_body_points_like_the_physics():
    """Row-vector Mat4 applied to a body point (Ursina coords) == physics transform, converted."""
    rot = quat_to_rotmat(quat_from_euler(0.4, -0.3, 2.0))
    t = np.array([3.0, -2.0, 7.0])
    m = np.array(panda_matrix_rows(rot, t)).reshape(4, 4)
    for b in [np.array([0.225, 0, 0]), np.array([0, -0.1, 0.05]), np.array([1.0, 2.0, 3.0])]:
        expected = to_ursina(rot @ b + t)
        got = np.array([*to_ursina(b), 1.0]) @ m
        assert got[:3] == pytest.approx(expected)


def test_scale_applies_along_local_axes():
    m = np.array(panda_matrix_rows(rot_z(np.pi / 2), (0, 0, 0), scale=(2.0, 1.0, 1.0))).reshape(4, 4)
    # Local +x (the long axis) is rotated to world +y (north) -> Ursina +z, length 2.
    got = np.array([*to_ursina((1, 0, 0)), 1.0]) @ m
    assert got[:3] == pytest.approx(to_ursina((0, 2.0, 0)))
