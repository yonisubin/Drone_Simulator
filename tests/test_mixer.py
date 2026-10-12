import numpy as np
import pytest

from dronesim.config import load_config
from dronesim.firmware.mixer import Mixer
from dronesim.firmware.params import firmware_params
from dronesim.physics.motor import MotorArray

CFG = load_config()
AF = firmware_params(CFG).airframe
WEIGHT = AF.mass * AF.gravity


def wrench_from_commands(commands) -> tuple[float, np.ndarray]:
    """What the *physics* motors would actually produce for these commands (steady state)."""
    motors = MotorArray(CFG.motor, CFG.frame.arm_length)
    motors.reset(np.asarray(commands) * CFG.motor.omega_max)
    force, torque = motors.wrench()
    return force[2], torque


@pytest.mark.parametrize("collective, torque", [
    (WEIGHT, [0, 0, 0]),
    (WEIGHT, [0.05, -0.03, 0.0]),
    (12.0, [0.0, 0.0, 0.02]),
    (8.0, [-0.1, 0.1, -0.01]),
])
def test_mixer_reproduces_requested_wrench_in_the_physics(collective, torque):
    mixer = Mixer(AF)
    commands = mixer.commands(collective, np.array(torque))
    assert not mixer.saturated
    thrust, actual_torque = wrench_from_commands(commands)
    assert thrust == pytest.approx(collective, rel=1e-6)
    assert actual_torque == pytest.approx(torque, abs=1e-9)


def test_hover_command_matches_physics():
    commands = Mixer(AF).commands(WEIGHT, np.zeros(3))
    assert commands == pytest.approx(np.full(4, MotorArray(CFG.motor, CFG.frame.arm_length).hover_command(WEIGHT)))


def test_full_throttle_keeps_roll_pitch_authority():
    mixer = Mixer(AF)
    torque = np.array([0.2, -0.1, 0.0])
    commands = mixer.commands(4 * AF.max_thrust_per_motor, torque)  # ask for 100% collective too
    assert mixer.saturated
    assert commands.max() == pytest.approx(1.0)
    _, actual = wrench_from_commands(commands)
    assert actual[:2] == pytest.approx(torque[:2], rel=1e-6)  # collective was sacrificed


def test_yaw_gives_way_before_roll_pitch():
    mixer = Mixer(AF)
    torque = np.array([0.3, 0.0, 0.5])  # far more yaw than the motors can make
    commands = mixer.commands(WEIGHT, torque)
    _, actual = wrench_from_commands(commands)
    assert actual[0] == pytest.approx(0.3, rel=1e-6)
    assert 0 < actual[2] < 0.5


def test_idle_floor():
    mixer = Mixer(AF, idle_command=0.05)
    commands = mixer.commands(0.0, np.zeros(3))
    assert commands == pytest.approx(np.full(4, 0.05))
