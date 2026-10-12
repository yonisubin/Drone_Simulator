"""Keyboard flying through ManualPilot: RAW / ANGLE / POSITION modes and hand-overs."""

import numpy as np
import pytest

from conftest import HOME_WAIT, flight_config
from dronesim.control.manual import ManualPilot
from dronesim.firmware.flight_controller import FlightController
from dronesim.firmware.params import firmware_params
from dronesim.math3d import quat_to_euler, tilt_angle
from dronesim.physics.rigid_body import RigidBodyState
from dronesim.sim import Simulation

CFG = flight_config()
LABELS = [slot.position_label for slot in CFG.motor.layout]

pytestmark = pytest.mark.flight


def manual(mode="ANGLE", **env) -> tuple[Simulation, ManualPilot]:
    cfg = flight_config(**env)
    pilot = ManualPilot(FlightController(firmware_params(cfg)), LABELS, mode=mode)
    sim = Simulation(cfg, pilot, RigidBodyState())
    pilot.raw.hover_command = sim.world.hover_command
    return sim, pilot


def fly(sim, pilot, keys, seconds):
    pilot.set_held(keys)
    sim.run_for(seconds)
    pilot.set_held([])


def take_off(sim, pilot, climb=2.0):
    pilot.on_key("x")
    sim.run_for(HOME_WAIT)
    fly(sim, pilot, ["space"], climb)
    sim.run_for(2.0)


def state(sim):
    return sim.world.drone.state


def test_mode_cycle_and_arming():
    sim, pilot = manual(mode="RAW")
    assert pilot.mode == "RAW" and not pilot.armed
    for expected in ("ANGLE", "POSITION", "RAW"):
        pilot.on_key("m")
        assert pilot.mode == expected
    pilot.on_key("x")
    assert pilot.armed and pilot.fc.armed and pilot.raw.armed
    pilot.on_key("x")
    assert not pilot.armed and not pilot.fc.armed


def test_angle_mode_takeoff_and_altitude_hold():
    sim, pilot = manual("ANGLE")
    take_off(sim, pilot)
    z = state(sim).position[2]
    assert z > 2.0 and not pilot.fc.landed
    sim.run_for(5.0)  # sticks released: holds altitude
    assert state(sim).position[2] == pytest.approx(z, abs=0.25)


def test_angle_mode_forward_tilts_and_moves_forward_then_coasts():
    sim, pilot = manual("ANGLE")
    take_off(sim, pilot)
    fly(sim, pilot, ["w"], 1.0)
    _, pitch, _ = quat_to_euler(state(sim).quat)
    assert np.degrees(pitch) > 10           # nose down
    assert state(sim).velocity[0] > 1.0     # heading east (yaw 0) -> moving +x
    sim.run_for(1.0)                        # released: levels, but keeps drifting (no position hold)
    assert np.degrees(tilt_angle(state(sim).quat)) < 3
    assert state(sim).velocity[0] > 0.5


def test_position_mode_moves_then_stops_and_holds():
    sim, pilot = manual("POSITION")
    take_off(sim, pilot)
    fly(sim, pilot, ["d"], 2.0)             # right = -y when facing east
    assert state(sim).velocity[1] < -2.0
    sim.run_for(3.0)
    stopped_at = state(sim).position.copy()
    assert np.linalg.norm(state(sim).velocity) < 0.3
    sim.run_for(3.0)
    assert state(sim).position == pytest.approx(stopped_at, abs=0.3)


def test_yaw_keys_turn_and_position_mode_moves_along_heading():
    sim, pilot = manual("POSITION")
    take_off(sim, pilot)
    fly(sim, pilot, ["q"], 1.0)             # yaw left 90 deg/s for 1 s
    sim.run_for(1.0)
    assert np.degrees(quat_to_euler(state(sim).quat)[2]) == pytest.approx(90, abs=8)
    before = state(sim).position.copy()
    fly(sim, pilot, ["w"], 1.5)             # forward now means north (+y)
    moved = state(sim).position - before
    assert moved[1] > 2.0 and abs(moved[0]) < 0.6


def test_raw_tip_then_switch_to_angle_recovers():
    sim, pilot = manual("ANGLE")
    take_off(sim, pilot, climb=4.0)          # get some height first
    pilot.on_key("m")
    pilot.on_key("m")                        # ANGLE -> POSITION -> RAW
    assert pilot.mode == "RAW"
    assert pilot.raw.commands == pytest.approx(pilot.fc.motor_command)  # bumpless hand-over
    fly(sim, pilot, ["q"], 0.3)              # RAW: M1 up -> starts flipping
    sim.run_for(0.2)
    assert np.degrees(tilt_angle(state(sim).quat)) > 15
    pilot.on_key("m")                        # RAW -> ANGLE: FC takes over
    sim.run_for(3.0)
    assert not sim.world.drone.body.crashed
    assert np.degrees(tilt_angle(state(sim).quat)) < 5
    assert abs(state(sim).velocity[2]) < 0.5


def test_descend_to_land_in_angle_mode():
    sim, pilot = manual("ANGLE")
    take_off(sim, pilot)
    fly(sim, pilot, ["left shift"], 5.0)
    assert pilot.fc.landed and sim.world.drone.body.on_ground and not sim.world.drone.body.crashed


def test_reset_restores_everything():
    sim, pilot = manual("RAW")
    pilot.on_key("m")
    take_off(sim, pilot)
    sim.reset()
    assert pilot.mode == "RAW" and not pilot.armed and not pilot.fc.armed
    assert state(sim).position == pytest.approx(np.zeros(3))
