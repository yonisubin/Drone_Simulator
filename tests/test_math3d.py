import numpy as np
import pytest

from dronesim.math3d import (
    cross3,
    quat_derivative,
    quat_from_axis_angle,
    quat_from_euler,
    quat_multiply,
    quat_to_euler,
    quat_to_rotmat,
    tilt_angle,
)


@pytest.mark.parametrize("rpy", [(0.1, -0.2, 0.3), (-1.0, 0.5, 2.5), (0.0, 0.0, -3.0)])
def test_euler_roundtrip(rpy):
    assert quat_to_euler(quat_from_euler(*rpy)) == pytest.approx(rpy, abs=1e-12)


def test_rotmat_matches_quaternion_rotation():
    q = quat_from_euler(0.3, -0.4, 1.1)
    v = np.array([0.5, -2.0, 1.5])
    q_conj = q * np.array([1, -1, -1, -1])
    rotated = quat_multiply(quat_multiply(q, np.array([0.0, *v])), q_conj)[1:]
    assert quat_to_rotmat(q) @ v == pytest.approx(rotated)


def test_rotmat_is_orthonormal():
    r = quat_to_rotmat(quat_from_euler(0.7, 0.2, -1.3))
    assert r @ r.T == pytest.approx(np.eye(3))
    assert np.linalg.det(r) == pytest.approx(1.0)


def test_positive_roll_tips_right_side_down():
    # FLU body: roll about +x (forward). Positive roll raises the left (+y) side,
    # so the body's up axis leans toward world -y.
    up_world = quat_to_rotmat(quat_from_euler(0.3, 0.0, 0.0)) @ np.array([0, 0, 1.0])
    assert up_world[1] < 0


def test_tilt_angle():
    assert tilt_angle(quat_from_euler(0, 0, 2.0)) == pytest.approx(0.0, abs=1e-7)
    assert tilt_angle(quat_from_axis_angle([1, 1, 0], 0.5)) == pytest.approx(0.5)
    assert tilt_angle(quat_from_euler(np.pi, 0, 0)) == pytest.approx(np.pi)


def test_cross3_matches_numpy():
    rng = np.random.default_rng(0)
    for a, b in rng.normal(size=(20, 2, 3)):
        assert cross3(a, b) == pytest.approx(np.cross(a, b))


def test_quat_derivative_is_half_q_times_omega():
    q, w = quat_from_euler(0.3, -0.4, 1.1), np.array([0.5, -2.0, 1.5])
    assert quat_derivative(q, w) == pytest.approx(0.5 * quat_multiply(q, np.array([0.0, *w])))
