import pytest

from dronesim.config import load_config


def test_default_config_loads():
    cfg = load_config()
    assert cfg.frame.mass > 0
    assert len(cfg.motor.layout) == 4
    assert cfg.sim.dt == pytest.approx(1.0 / cfg.sim.physics_hz)


def test_default_motors_can_lift_drone():
    cfg = load_config()
    max_thrust = len(cfg.motor.layout) * cfg.motor.k_thrust * cfg.motor.omega_max**2
    assert max_thrust > cfg.frame.mass * cfg.sim.gravity * 1.5


def test_default_layout_is_yaw_balanced():
    spins = [m.spin for m in load_config().motor.layout]
    assert spins.count("cw") == spins.count("ccw")
