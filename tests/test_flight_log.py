"""Fleets computed in two stages (motor power, then positions) and played back (no window needed)."""

from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
import yaml

import main
import motors_to_positions
from dronesim.config import load_config
from dronesim.fleet.config import fleet_from_dict, load_fleet
from dronesim.fleet.coordinator import build_fleet
from dronesim.fleet.flight_log import (
    FleetReplay,
    FlightLogError,
    ReplayCoordinator,
    default_log_path,
    load_flight_log,
)
from dronesim.fleet.motor_log import (
    MotorLogRecorder,
    PositionRun,
    load_log,
    motor_log_path,
    position_log_path,
)
from dronesim.headless import FleetRun

CFG = load_config()
PAIR = {"name": "pair", "drones": [{"pad": [0, 0]}, {"pad": [3, 0], "role": "patrol"}]}


@pytest.fixture(scope="module")
def flight(tmp_path_factory):
    """5 s of two drones taking off, the true states along the way, and the log loaded from disk."""
    sim, coordinator = build_fleet(fleet_from_dict(PAIR), CFG)
    recorder = MotorLogRecorder(sim, coordinator)
    truth = []
    while sim.time < 5.0:
        sim.run_for(0.02)
        recorder.maybe_record()
        truth.append((sim.time, sim.positions.copy(), [s.world.drone.state.quat.copy() for s in sim.sims]))
    coordinator.drone_lost(1, sim.time, "test")
    sim.lost[1] = "test"
    folder = tmp_path_factory.mktemp("log")
    run = PositionRun(load_log(recorder.log("stopped").save(folder / "flight_motors.npz")))
    run.work()
    path = run.log().save(folder / "flight.npz")
    return truth, load_flight_log(path)


def record_flight(fleet: dict, seconds: float, cfg=CFG, disturb=None):
    """Stage 1 for a while. disturb(sim, coordinator) runs before take-off. Returns the sim and its motor log."""
    sim, coordinator = build_fleet(fleet_from_dict(fleet), cfg)
    recorder = MotorLogRecorder(sim, coordinator)
    if disturb is not None:
        disturb(sim, coordinator)
    run = FleetRun(sim, coordinator, [recorder], time_limit=seconds)
    run.run_to_end()
    return sim, recorder.log(run.result().outcome)


def test_motor_power_alone_reproduces_the_flight_exactly(tmp_path):
    """Nothing corrects errors in stage 2, so only an exact copy stays right. Gusts and battery included."""
    cfg = replace(CFG, battery=replace(CFG.battery, enabled=True))
    sim, motor_log = record_flight({**PAIR, "environment": {"wind": [4, 0, 0], "gusts": 1.0}}, 12.0, cfg)
    run = PositionRun(load_log(motor_log.save(tmp_path / "m.npz")))
    run.work()
    assert (run.sim.positions == sim.positions).all() and run.end_error == 0.0 and not run.warning
    for ours, flown in zip(run.sim.sims, sim.sims):
        assert (ours.world.drone.state.quat == flown.world.drone.state.quat).all()
        assert ours.world.drone.battery.voltage == flown.world.drone.battery.voltage
    assert sim.positions[:, 2].min() > 5.0  # it did fly


def test_collisions_happen_again_in_stage_two():
    """A collision stops rotors whatever the motors are told, so stage 2 has to find it by itself."""
    def steer_together(sim, coordinator):
        sim.collision_distance = 5.0  # the pads are 3 m apart: they "touch" as soon as both have taken off
    fleet = {"drones": [{"pad": [0, 0]}, {"pad": [3, 0]}]}
    sim, motor_log = record_flight(fleet, 6.0, disturb=steer_together)
    run = PositionRun(motor_log)
    run.sim.collision_distance = 5.0
    run.work()
    assert sim.lost and run.sim.lost == sim.lost == {i: reason for i, (_, reason) in motor_log.lost.items()}
    assert run.end_error == 0.0


def test_motor_log_from_other_physics_is_noticed():
    _, motor_log = record_flight(PAIR, 4.0)
    motor_log.cfg = replace(CFG, sim=motor_log.cfg.sim, frame=replace(CFG.frame, mass=1.1 * CFG.frame.mass))
    run = PositionRun(motor_log)
    run.work()
    assert run.end_error > 0.5 and "simulate the fleet again" in run.warning


def test_motor_power_is_logged_at_every_control_tick():
    sim, motor_log = record_flight(PAIR, 3.0)
    assert motor_log.power.shape == (sim.steps // sim.cfg.sim.firmware_divider, 2, 4)
    assert motor_log.power[-1] == pytest.approx(np.array([s.motor_command for s in sim.sims]))
    assert 0.5 < motor_log.power[-1].mean() < 1.0


def test_script_turns_a_motor_log_into_positions(tmp_path, capsys):
    sim, motor_log = record_flight(PAIR, 4.0)
    motor_path, table = motor_log.save(tmp_path / "pair_motors.npz"), tmp_path / "p.csv"
    assert main.main(["--mode", "replay", "--replay", str(motor_path)]) == 2  # has no positions yet
    assert "motors_to_positions.py" in capsys.readouterr().out
    assert motors_to_positions.main([str(motor_path), "--at", repr(sim.time), "99", "--csv", str(table)]) == 0
    out = capsys.readouterr().out
    assert f"{sim.positions[1, 2]:9.2f}" in out and "outside the flight" in out
    assert load_flight_log(tmp_path / "pair.npz").t[-1] == sim.time
    rows = table.read_text().splitlines()
    assert len(rows) == 1 + 5 * 2 and rows[-1].startswith("4,D2,")
    assert motors_to_positions.main([str(tmp_path / "pair.npz"), "--at", "2"]) == 0  # positions can be asked again
    assert motors_to_positions.main([str(tmp_path / "missing.npz")]) == 2


def test_the_two_logs_never_overwrite_each_other():
    assert motor_log_path("a/x.npz") == Path("a/x_motors.npz") and position_log_path("a/x_motors.npz") == Path("a/x.npz")
    for name in ("x.npz", "_motors.npz"):
        assert position_log_path(name) != Path(name)


def test_playback_matches_the_flight_at_every_moment(flight):
    truth, log = flight
    replay = FleetReplay(CFG, log)
    for t, positions, quats in truth[::7]:
        replay.seek(t)
        assert replay.positions == pytest.approx(positions, abs=0.005)
        for drone, quat in zip(replay.sims, quats):
            assert abs(drone.world.drone.state.quat @ quat) > 0.9999
    assert positions[:, 2].min() > 3.0  # it did fly


def test_playback_follows_the_clock_and_stops_at_the_end(flight):
    replay = FleetReplay(CFG, flight[1])
    replay.time_scale = 4.0
    replay.advance(0.25)
    assert replay.time == pytest.approx(1.0)
    replay.paused = True
    replay.advance(0.25)
    assert replay.time == pytest.approx(1.0)
    replay.paused = False
    for _ in range(100):
        replay.advance(0.25)
    assert replay.time == replay.duration and ReplayCoordinator(replay).finished
    replay.reset()
    assert replay.time == 0.0 and replay.positions[:, 2] == pytest.approx([0, 0], abs=1e-3)


def test_playback_knows_what_each_drone_was_doing(flight):
    replay = FleetReplay(CFG, flight[1])
    coordinator = ReplayCoordinator(replay)
    assert coordinator.phases == ["waiting"] * 2 and coordinator.lost == {}
    replay.seek(4.0)
    assert coordinator.phases == ["take-off"] * 2 and coordinator.step_text(0)
    replay.seek(99.0)
    assert coordinator.lost == {1: "test"}


def test_every_example_fleet_survives_being_stored_in_a_log(tmp_path):
    for path in sorted((Path(__file__).parents[1] / "fleets").glob("*.yaml")):
        fleet = load_fleet(path)
        sim, coordinator = build_fleet(fleet, CFG)
        recorder = MotorLogRecorder(sim, coordinator)
        sim.run_for(0.01)
        log = load_log(recorder.log().save(tmp_path / "x_motors.npz"))
        assert len(log.fleet.drones) == len(fleet.drones) and log.cfg == sim.cfg


def test_files_that_are_not_logs_are_rejected(tmp_path, capsys):
    bad = tmp_path / "bad.npz"
    bad.write_text("nonsense")
    with pytest.raises(FlightLogError):
        load_flight_log(bad)
    np.savez(bad, t=np.zeros(3))
    with pytest.raises(FlightLogError):
        load_flight_log(bad)
    assert main.main(["--mode", "replay", "--replay", str(bad)]) == 2
    assert main.main(["--mode", "replay", "--replay", str(tmp_path / "missing.npz")]) == 2
    assert "error loading flight log" in capsys.readouterr().out


def test_log_names_stay_in_the_folder():
    assert default_log_path("../my fleet") == Path("fleetlog____my_fleet.npz")


def test_a_run_can_be_stopped_early_and_says_so():
    sim, coordinator = build_fleet(fleet_from_dict(PAIR), CFG)
    run = FleetRun(sim, coordinator)
    messages = run.work(0.2)
    assert not run.done and run.result().outcome == "stopped" and "all 2" in messages[0]
    assert run.summary()[-1].startswith("STOPPED")


@pytest.mark.flight
def test_nine_drones_fly_from_the_command_line_and_can_be_replayed(tmp_path, capsys):
    """More than can be flown live. The time limit ends it in the climb, to keep the test short."""
    path, log_path = tmp_path / "nine.yaml", tmp_path / "nine.npz"
    path.write_text(yaml.safe_dump({"time_limit": 6, "drones": [{"pad": [3 * i, 0]} for i in range(9)]}))
    assert main.main(["--mode", "fleet", "--fleet", str(path), "--headless", "--log", str(log_path)]) == 1
    out = capsys.readouterr().out
    assert "TIMEOUT" in out and str(log_path) in out
    log = load_flight_log(log_path)
    assert log.states.shape[1] == 9 and load_log(tmp_path / "nine_motors.npz").commands.shape[1:] == (9, 4)
    assert log.outcome == "timeout" and log.t[-1] == pytest.approx(6.0, abs=0.05)


@pytest.mark.flight
def test_high_layers_come_down_fast_and_still_land_softly():
    """A tall stack must not take minutes to land at touchdown speed, nor hit its landing timeout."""
    fleet = fleet_from_dict({"formation": {"altitude": 60}, "drones": [{"pad": [0, 0]}, {"pad": [3, 0]}]})
    sim, coordinator = build_fleet(fleet, CFG)
    landing_began = None
    run = FleetRun(sim, coordinator)
    while not run.done:
        run.work(0.05)
        if landing_began is None and "land" in coordinator.phases:
            landing_began = sim.time
    assert run.result().outcome == "complete" and not any(r.notes for r in coordinator.runners)
    assert sim.time - landing_began < 75.0          # 60 m at the 0.7 m/s touchdown speed takes 86 s
    assert np.linalg.norm(sim.positions - np.c_[coordinator.pads, [0, 0]], axis=1).max() < 1.0
