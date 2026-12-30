import numpy as np
import pytest

from dronesim.config import load_config
from dronesim.physics import RigidBodyState
from dronesim.sim import MAX_FRAME_TIME, Simulation, TimedCommandSequence

CFG = load_config()
DT = CFG.sim.dt
CONTROL_DT = 1.0 / CFG.sim.firmware_hz


class RecordingSource:
    """Command source that logs when it was ticked."""

    def __init__(self, command=(0.5, 0.5, 0.5, 0.5)) -> None:
        self.command = np.array(command)
        self.ticks: list[float] = []
        self.resets = 0

    def tick(self, t: float, dt: float, sensors) -> np.ndarray:
        assert dt == pytest.approx(CONTROL_DT)
        assert sensors.t == pytest.approx(t)
        self.ticks.append(t)
        return self.command

    def reset(self) -> None:
        self.resets += 1
        self.ticks.clear()


def make_sim(source=None, height=50.0) -> Simulation:
    return Simulation(CFG, source or RecordingSource(),
                      RigidBodyState(position=np.array([0, 0, height])))


def test_control_loop_runs_at_firmware_rate():
    src = RecordingSource()
    sim = make_sim(src)
    sim.run_for(1.0)
    assert len(src.ticks) == CFG.sim.firmware_hz
    assert np.diff(src.ticks) == pytest.approx(np.full(len(src.ticks) - 1, CONTROL_DT))


def test_commands_are_clamped_and_held_between_control_ticks():
    sim = make_sim(RecordingSource(command=(1.5, -1.0, 0.3, 0.3)))
    sim.step()
    assert sim.motor_command == pytest.approx([1.0, 0.0, 0.3, 0.3])
    assert sim.world.drone.motors.command == pytest.approx([1.0, 0.0, 0.3, 0.3])


def test_advance_converts_wall_time_to_whole_physics_ticks():
    sim = make_sim()
    total = sum(sim.advance(1 / 60) for _ in range(60))
    assert total == pytest.approx(CFG.sim.physics_hz, abs=1)
    assert sim.time == pytest.approx(1.0, abs=DT)


def test_time_scale_and_pause():
    sim = make_sim()
    sim.time_scale = 0.5
    for _ in range(60):
        sim.advance(1 / 60)
    assert sim.time == pytest.approx(0.5, abs=DT)
    sim.paused = True
    assert sim.advance(1.0) == 0
    assert sim.time == pytest.approx(0.5, abs=DT)


def test_long_frame_is_capped():
    sim = make_sim()
    sim.advance(5.0)  # e.g. window was dragged; don't try to catch up 5 s at once
    assert sim.time == pytest.approx(MAX_FRAME_TIME, abs=DT)


def test_reset_restores_initial_state_and_source():
    src = RecordingSource(command=(1, 1, 1, 1))
    sim = make_sim(src)
    sim.run_for(1.0)
    assert sim.world.drone.state.position[2] > 50.0
    sim.reset()
    assert sim.time == 0.0 and sim.steps == 0
    assert sim.world.drone.state.position == pytest.approx([0, 0, 50.0])
    assert sim.world.drone.motors.omega == pytest.approx(np.zeros(4))
    assert src.resets == 2  # once at construction, once now


def test_timed_sequence_switches_segments_and_holds_last():
    seq = TimedCommandSequence([(1.0, [0, 0, 0, 0]), (0.5, [1, 1, 1, 1]), (1.0, [0.5] * 4)])
    assert seq.tick(0.99, CONTROL_DT) == pytest.approx([0] * 4)
    assert seq.tick(1.0, CONTROL_DT) == pytest.approx([1] * 4)
    assert seq.tick(1.6, CONTROL_DT) == pytest.approx([0.5] * 4)
    assert seq.tick(99.0, CONTROL_DT) == pytest.approx([0.5] * 4)


def test_many_ticks_at_once_are_the_same_as_one_by_one():
    at_once, one_by_one = make_sim(), make_sim()
    at_once.run(7)      # not a whole number of control periods
    at_once.run(94)
    for _ in range(101):
        one_by_one.step()
    assert at_once.steps == one_by_one.steps == 101 and at_once.time == one_by_one.time
    assert at_once.source.ticks == one_by_one.source.ticks
    a, b = at_once.world.drone.state, one_by_one.world.drone.state
    assert (a.position == b.position).all() and (a.velocity == b.velocity).all() and (a.quat == b.quat).all()


def test_results_of_the_physics_cannot_be_changed_by_accident():
    world = make_sim().world
    with pytest.raises(ValueError, match="read-only"):
        world.drone.state.position[2] = 5.0
    world.drone.state.position = [0.0, 0.0, 5.0]
    assert world.drone.body.state.position[2] == 5.0
    kept = world.drone.state.copy()
    world.drone.motors.health[1] = 0.5              # a live view
    world.step([0.0] * 4, 10)
    assert kept.position[2] == 5.0 > world.drone.state.position[2]
    assert world.drone.motors.health == pytest.approx([1.0, 0.5, 1.0, 1.0])
