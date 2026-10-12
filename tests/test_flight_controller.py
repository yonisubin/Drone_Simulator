"""Closed-loop flight: physics + sensors + firmware, headless."""

import numpy as np
import pytest

from conftest import airborne, hold_position, sample
from dronesim.firmware.flight_controller import Setpoint
from dronesim.math3d import quat_to_euler, tilt_angle

pytestmark = pytest.mark.flight


def euler_deg(sim) -> np.ndarray:
    return np.degrees(quat_to_euler(sim.world.drone.state.quat))


def test_hover_holds_setpoint_within_10cm():
    sim, _ = airborne(z=5.0)
    track = sample(sim, 5.0)
    assert np.abs(track[:, 2] - 5.0).max() < 0.1
    assert np.linalg.norm(track[:, :2], axis=1).max() < 0.25


def test_roll_step_settles():
    sim, fc = airborne()
    fc.setpoint = Setpoint(horizontal="attitude", roll=np.radians(20), heading="yaw_rate")
    roll = sample(sim, 1.0, every=0.01, fn=lambda s: euler_deg(s)[0])
    first_in_band = np.argmax(np.abs(roll - 20) < 2.0) * 0.01
    assert first_in_band < 0.5
    assert roll.max() < 20 * 1.2            # overshoot < 20 %
    assert np.abs(roll[50:] - 20).max() < 2.5  # stays settled


def test_holds_position_in_5ms_wind_by_tilting_into_it():
    sim, _ = airborne(wind=(5.0, 0.0, 0.0), settle=15.0)
    track = sample(sim, 5.0)
    assert np.linalg.norm(track - [0, 0, 5.0], axis=1).max() < 0.5
    _, pitch, _ = euler_deg(sim)
    assert pitch < -2.0  # nose up (FLU): thrust leans west, against the east-going wind


def test_position_hold_in_gusty_crosswind():
    sim, _ = airborne(wind=(0.0, -4.0, 0.0), gusts=1.5, settle=15.0)
    track = sample(sim, 10.0)
    assert np.linalg.norm(track - [0, 0, 5.0], axis=1).max() < 1.0


def test_goto_respects_speed_limit_and_arrives():
    sim, fc = airborne()
    fc.setpoint = hold_position(xy=(15.0, -5.0), z=8.0)
    fc.setpoint.max_speed = 3.0
    speeds = sample(sim, 12.0, fn=lambda s: np.linalg.norm(s.world.drone.state.velocity[:2]))
    assert speeds.max() < 3.0 * 1.15
    assert sim.world.drone.state.position == pytest.approx([15.0, -5.0, 8.0], abs=0.3)


def test_yaw_to_heading():
    sim, fc = airborne()
    fc.setpoint = hold_position(yaw=np.radians(90))
    sim.run_for(4.0)
    assert euler_deg(sim)[2] == pytest.approx(90, abs=3)
    assert sim.world.drone.state.position == pytest.approx([0, 0, 5.0], abs=0.3)


def test_hover_in_thin_air_without_knowing_the_altitude():
    sim, _ = airborne(altitude=3000.0)
    track = sample(sim, 3.0)
    assert np.abs(track[:, 2] - 5.0).max() < 0.15


def test_descend_and_land_softly():
    sim, fc = airborne(z=3.0)
    fc.setpoint = Setpoint(horizontal="position", vertical="climb_rate", climb_rate=-1.0, heading="yaw")
    sim.run_for(6.0)
    body = sim.world.drone.body
    assert fc.landed and body.on_ground and not body.crashed
    assert body.last_impact_speed < 1.5
    assert fc.motor_command == pytest.approx(np.full(4, sim.cfg.firmware.idle_command))


def test_recovers_from_violent_knock_midair():
    sim, fc = airborne(z=10.0)
    sim.world.drone.body.state.omega[:] = [8.0, -6.0, 3.0]  # rad/s: a hard hit
    max_tilt = sample(sim, 0.5, every=0.01, fn=lambda s: tilt_angle(s.world.drone.state.quat)).max()
    assert np.degrees(max_tilt) > 30  # it really was knocked over
    sim.run_for(4.0)
    assert not sim.world.drone.body.crashed
    assert np.degrees(tilt_angle(sim.world.drone.state.quat)) < 5
    assert sim.world.drone.state.position == pytest.approx([0, 0, 10.0], abs=1.0)


def test_disarm_cuts_motors():
    sim, fc = airborne()
    fc.disarm()
    sim.run_for(0.01)
    assert fc.motor_command == pytest.approx(np.zeros(4))
