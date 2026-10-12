import numpy as np
import pytest

from dronesim.config import load_config
from dronesim.control.keyboard import RawKeyboardControl
from dronesim.math3d import tilt_angle
from dronesim.physics.rigid_body import RigidBodyState
from dronesim.sim import Simulation

CFG = load_config()
LABELS = [slot.position_label for slot in CFG.motor.layout]
DT = 1.0 / CFG.sim.firmware_hz


def control(hover=0.7) -> RawKeyboardControl:
    return RawKeyboardControl(LABELS, hover_command=lambda: hover)


def hold(kb: RawKeyboardControl, keys, seconds: float) -> np.ndarray:
    kb.set_held(keys)
    out = None
    for i in range(round(seconds / DT)):
        out = kb.tick(i * DT, DT)
    kb.set_held([])
    return out


def test_position_labels_from_layout():
    assert LABELS == ["FR", "RL", "FL", "RR"]


def test_disarmed_outputs_zero_whatever_is_held():
    kb = control()
    assert hold(kb, ["space", "q"], 1.0) == pytest.approx(np.zeros(4))


def test_arming_and_disarming_reset_to_zero_throttle():
    kb = control()
    kb.on_key("x")
    hold(kb, ["space"], 1.0)
    kb.on_key("x")
    assert not kb.armed and kb.tick(0, DT) == pytest.approx(np.zeros(4))
    kb.on_key("x")
    assert kb.armed and kb.tick(0, DT) == pytest.approx(np.zeros(4))


def test_per_motor_keys_ramp_one_motor():
    kb = control()
    kb.on_key("x")
    out = hold(kb, ["e"], 2.0)  # 'e' is M3 up
    assert out == pytest.approx([0, 0, 2.0 * kb.motor_rate, 0])
    out = hold(kb, ["d"], 1.0)  # 'd' is M3 down
    assert out == pytest.approx([0, 0, 1.0 * kb.motor_rate, 0])


def test_collective_up_down_and_clamping():
    kb = control()
    kb.on_key("x")
    assert hold(kb, ["space"], 10.0) == pytest.approx(np.ones(4))
    assert hold(kb, ["left shift"], 1.0) == pytest.approx(np.full(4, 1.0 - kb.collective_rate))
    assert hold(kb, ["shift"], 10.0) == pytest.approx(np.zeros(4))


def test_selected_motor_with_arrows_and_fine_mode():
    kb = control()
    kb.on_key("x")
    kb.on_key("4")
    out = hold(kb, ["up arrow"], 1.0)
    assert out == pytest.approx([0, 0, 0, kb.motor_rate])
    out = hold(kb, ["up arrow", "left control"], 1.0)
    assert out[3] == pytest.approx(kb.motor_rate * (1 + kb.fine_factor))


def test_hover_and_zero_presets():
    kb = control(hover=0.7)
    kb.on_key("h")  # ignored while disarmed
    assert kb.commands == pytest.approx(np.zeros(4))
    kb.on_key("x")
    kb.on_key("h")
    assert kb.tick(0, DT) == pytest.approx(np.full(4, 0.7))
    kb.on_key("z")
    assert kb.tick(0, DT) == pytest.approx(np.zeros(4))


def test_unknown_select_key_is_ignored_for_smaller_frames():
    kb = RawKeyboardControl(["A", "B"])
    kb.on_key("4")
    assert kb.selected == 0


# --- Flying it through the real simulation ---------------------------------------------------

def manual_sim() -> tuple[Simulation, RawKeyboardControl]:
    kb = RawKeyboardControl(LABELS)
    sim = Simulation(CFG, kb, RigidBodyState())
    kb.hover_command = sim.world.hover_command
    return sim, kb


def fly(sim: Simulation, kb: RawKeyboardControl, keys, seconds: float) -> None:
    kb.set_held(keys)
    sim.run_for(seconds)
    kb.set_held([])


def test_takeoff_climb_then_mismatch_tips_and_crashes():
    sim, kb = manual_sim()
    kb.on_key("x")
    kb.on_key("h")
    fly(sim, kb, ["space"], 0.3)        # a bit above hover throttle
    fly(sim, kb, [], 2.0)
    body = sim.world.drone.body
    assert body.state.position[2] > 1.0 and not body.on_ground
    assert tilt_angle(body.state.quat) < 1e-6   # perfectly balanced so far

    fly(sim, kb, ["q"], 0.2)            # push M1 (front-right) up briefly
    tilt_after_tap = tilt_angle(body.state.quat)
    assert tilt_after_tap > 0.01
    fly(sim, kb, [], 10.0)              # nobody corrects it...
    assert body.crashed
    assert sim.world.drone.motors.omega == pytest.approx(np.zeros(4), abs=1e-3)  # prop strike


def test_reset_disarms_the_pilot():
    sim, kb = manual_sim()
    kb.on_key("x")
    kb.on_key("h")
    sim.reset()
    assert not kb.armed
    assert kb.commands == pytest.approx(np.zeros(4))
