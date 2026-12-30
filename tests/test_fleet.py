"""Fleet files, formations, roles, and whole fleets flown closed loop."""

from itertools import permutations
from pathlib import Path

import numpy as np
import pytest
import yaml

import main
from dronesim.config import load_config
from dronesim.fleet.config import (
    FleetConfigError,
    fleet_from_dict,
    fleet_to_dict,
    load_fleet,
    save_fleet,
)
from dronesim.fleet.coordinator import SpeedProfile, build_fleet
from dronesim.fleet.formations import FORMATIONS, assign_slots, slot_offsets
from dronesim.fleet.roles import ROLES, make_role
from dronesim.headless import fly_fleet_headless
from dronesim.physics.payload import Marker, footprint_radius, visible_markers

FLEETS = sorted((Path(__file__).parents[1] / "fleets").glob("*.yaml"))


# --- formations --------------------------------------------------------------------------------

@pytest.mark.parametrize("kind", FORMATIONS)
@pytest.mark.parametrize("count", range(1, 9))
def test_slots_are_centred_and_never_closer_than_spacing(kind, count):
    slots = slot_offsets(kind, count, 4.0, heading=0.7)
    assert slots.shape == (count, 2)
    assert slots.mean(axis=0) == pytest.approx([0, 0], abs=1e-9)
    gaps = [np.linalg.norm(slots[i] - slots[j]) for i in range(count) for j in range(i)]
    assert not gaps or min(gaps) == pytest.approx(4.0)


def test_heading_turns_the_formation():
    north = slot_offsets("wedge", 3, 4.0, heading=np.pi / 2)
    assert north[0, 1] > north[1:, 1].max()          # leader is furthest north
    assert north[1, 0] > 0 > north[2, 0]             # first wingman right (east), second left
    line = slot_offsets("line", 3, 4.0, heading=np.pi / 2)
    assert line[:, 1] == pytest.approx([0, 0, 0])    # abreast, facing north = spread east-west


def test_slot_assignment_minimises_travel():
    slots = np.array([[0, 0], [10, 0], [20, 0]])
    assert assign_slots([[19, 1], [1, 1], [9, 1]], slots).tolist() == [2, 0, 1]


def test_slot_assignment_matches_trying_every_option():
    rng = np.random.default_rng(0)
    for n in (1, 2, 4, 6, 6, 6, 7):
        starts, slots = rng.uniform(0, 50, (2, n, 2))
        cost = np.linalg.norm(starts[:, None] - slots[None], axis=2)
        best = min(cost[range(n), p].sum() for p in permutations(range(n)))
        found = assign_slots(starts, slots)
        assert sorted(found) == list(range(n)) and cost[range(n), found].sum() == pytest.approx(best)


def test_a_hundred_drones_make_a_valid_fleet_with_unique_slots():
    fleet = fleet_from_dict({"drones": [{"pad": [3 * (i % 10), 3 * (i // 10)]} for i in range(100)]})
    slots = slot_offsets("box", 100, 4.0) + 50.0
    assert sorted(assign_slots(fleet.pads, slots)) == list(range(100))
    assert np.diff(fleet.layers) == pytest.approx([2.0] * 99)
    assert fleet.max_time > 600 + 3 * fleet.layers[-1] - 1   # time to climb the tall stack


def test_speed_profile_is_smooth_and_covers_the_distance():
    for length in (1.0, 40.0):  # too short to reach cruise speed, and long enough
        p = SpeedProfile(length, 3.0)
        t = np.linspace(0, p.duration, 2000)
        s, v, _ = np.array([p.at(x) for x in t]).T
        assert s[-1] == pytest.approx(length) and v.max() <= 3.0 + 1e-9
        assert np.gradient(s, t) == pytest.approx(v, abs=0.02)


# --- config ------------------------------------------------------------------------------------

def base(**changes):
    return {"drones": [{"pad": [0, 0]}, {"pad": [3, 0]}], **changes}


@pytest.mark.parametrize("path", FLEETS, ids=lambda p: p.stem)
def test_example_fleets_load_and_round_trip(path, tmp_path):
    fleet = load_fleet(path)
    save_fleet(fleet, tmp_path / "copy.yaml")
    assert fleet_to_dict(load_fleet(tmp_path / "copy.yaml")) == fleet_to_dict(fleet)


@pytest.mark.parametrize("change, message", [
    ({"drones": []}, "at least one"),
    ({"drones": [{"pad": [0, 0]}, {"pad": [1, 0]}]}, "closer than"),
    ({"drones": [{"name": "A", "pad": [0, 0]}, {"name": "A", "pad": [5, 0]}]}, "unique"),
    ({"drones": [{"name": "../x", "pad": [0, 0]}]}, "letters"),
    ({"drones": [{"role": "survey"}]}, "missing 'pad'"),
    ({"drones": [{"pad": [0, 0], "role": "dance"}]}, "unknown role"),
    ({"drones": [{"pad": [0, 0], "role": {"survey": {"depth": 3}}}]}, "unknown"),
    ({"drones": [{"pad": [0, 0], "role": {"survey": {"speed": 40}}}]}, "speed"),
    ({"drones": [{"pad": [0, 0], "role": "relay"}]}, "needs a duration"),
    ({"formation": {"type": "blob"}}, "unknown formation"),
    ({"formation": {"spacing": 0.5}}, "spacing"),
    ({"formation": {"altitude": "high"}}, "number"),
    ({"environment": {"rain": 1}}, "environment"),
    ({"environment": {"wind": 3}}, "wind"),
    ({"markers": ["x"]}, "markers"),
    ({"firmware_hz": 300}, "divide"),
    ({"colour": "red"}, "unknown"),
])
def test_bad_fleets_are_rejected_with_a_reason(change, message):
    with pytest.raises(FleetConfigError, match=message):
        fleet_from_dict(base(**change))


def test_broken_fleet_file_exits_with_2(tmp_path, capsys):
    path = tmp_path / "bad.yaml"
    path.write_text("drones: [", encoding="utf-8")
    assert main.main(["--mode", "fleet", "--fleet", str(path), "--headless"]) == 2
    assert "error loading fleet" in capsys.readouterr().out


# --- roles -------------------------------------------------------------------------------------

def fly_path(role, height=10.0, fov=60.0, markers=()):
    """Feed a role perfect observations along its own path."""
    path = role.path()
    for a, b in zip(path, path[1:]):
        for f in np.linspace(0, 1, 60):
            p = np.array([*(a + f * (b - a)), height])
            role.observe(0.0, p, footprint_radius(height, fov), visible_markers(p, fov, markers), [])


@pytest.mark.parametrize("kind", ROLES)
def test_roles_have_working_defaults(kind):
    role = make_role(kind)
    assert role.kind == kind and role.path().shape[1] == 2 and role.outline().shape[1] == 2


def test_survey_lanes_cover_the_area_and_reset_clears_it():
    role = make_role({"survey": {"area": [[30, 60], [0, 45]], "lane": 8}})
    fly_path(role)
    assert role.coverage == 1.0
    role.reset()
    assert role.coverage == 0.0


def test_survey_with_lanes_too_wide_for_the_camera_misses_ground():
    role = make_role({"survey": {"area": [[0, 0], [60, 40]], "lane": 20}})
    fly_path(role)
    assert 0.4 < role.coverage < 0.75


def test_search_pattern_finds_markers_only_inside_its_square():
    role = make_role({"search": {"center": [0, 0], "radius": 16, "lane": 8}})
    fly_path(role, markers=[Marker("near", ((12.0, -9.0),)), Marker("far", ((60.0, 0.0),))])
    assert set(role.found) == {"near"}


# --- closed loop -------------------------------------------------------------------------------

def fly(data, **kwargs):
    sim, coordinator = build_fleet(fleet_from_dict(data), load_config())
    return sim, coordinator, fly_fleet_headless(sim, coordinator, **kwargs)


@pytest.mark.flight
def test_wedge_in_wind_holds_slots_and_every_role_completes():
    fleet = fleet_from_dict({
        "environment": {"wind": [4, 0, 0], "gusts": 0.5},
        "formation": {"type": "wedge", "spacing": 4, "altitude": 6},
        "deploy_at": [0, 20],
        "markers": {"tent": [9, 28]},
        "drones": [
            {"name": "A", "pad": [0, 0], "role": {"survey": {"area": [[-12, 20], [0, 30]], "lane": 6}}},
            {"name": "B", "pad": [3, 0], "role": {"search": {"center": [4, 24], "radius": 6, "lane": 6}}},
            {"name": "C", "pad": [0, 3], "role": {"patrol": {"perimeter": [[-8, 18], [8, 18], [0, 30]]}}},
            {"name": "D", "pad": [3, 3], "role": {"relay": {"position": [0, 12]}}},
        ],
    })
    sim, c = build_fleet(fleet, load_config())
    errors = []
    while not c.finished and sim.time < 200:
        sim.run_for(0.1)
        if c.phases == ["transit"] * 4:
            moves = [r.current for r in c.runners]
            if all(m.kind == "formation" and hasattr(m, "t0") for m in moves):
                for i, m in enumerate(moves):
                    s, _, _ = m.profile.at(sim.time - m.t0)
                    slot = c.pads[i] + m.origin + s * m.direction
                    errors.append(np.linalg.norm(sim.positions[i] - [*slot, 6.0]))
    assert c.finished and not c.lost
    assert len(errors) > 100 and max(errors) < 1.0
    assert sim.min_separation > 1.4  # the tightest planned gap is one 2 m altitude layer
    assert np.linalg.norm(sim.positions[:, :2] - c.pads, axis=1).max() < 0.7
    survey, search, patrol, relay = [d.role for d in fleet.drones]
    assert survey.coverage > 0.95
    assert set(search.found) == {"tent"}
    assert patrol.report() == "1/1 laps"
    assert relay.samples > 0 and relay.in_range == relay.samples
    assert not any(r.notes for r in c.runners)  # nothing timed out


@pytest.mark.flight
def test_losing_a_drone_does_not_stall_the_others():
    sim, c = build_fleet(fleet_from_dict({
        "formation": {"type": "line", "altitude": 4},
        "deploy_at": [0, 10],
        "drones": [{"name": "A", "pad": [0, 0], "role": {"patrol": {"perimeter": [[0, 8], [6, 8], [3, 14]]}}},
                   {"name": "B", "pad": [4, 0]},
                   {"name": "C", "pad": [8, 0], "role": "relay"}],
    }), load_config())
    while c.phases[0] != "transit":
        sim.run_for(0.1)
        assert sim.time < 30
    sim.disable(0, "test failure")
    result = fly_fleet_headless(sim, c)
    assert result.outcome == "crashed" and result.sim_time < 120
    assert [c.outcome(i) for i in range(3)] == ["test failure", "complete", "complete"]


@pytest.mark.flight
def test_headless_cli_writes_one_csv_per_drone(tmp_path, capsys):
    path = tmp_path / "pair.yaml"
    path.write_text(yaml.safe_dump(base(formation={"type": "column", "altitude": 3})), encoding="utf-8")
    assert main.main(["--mode", "fleet", "--fleet", str(path), "--headless",
                      "--telemetry", str(tmp_path / "out.csv")]) == 0
    assert "COMPLETE" in capsys.readouterr().out
    assert {p.name for p in tmp_path.glob("*.csv")} == {"out_D1.csv", "out_D2.csv"}
