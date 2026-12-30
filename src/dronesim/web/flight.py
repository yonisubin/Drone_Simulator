"""A recorded fleet flight in the shape the browser plays: a description (JSON) and the states (binary)."""

from __future__ import annotations

import numpy as np

from dronesim.config import DroneConfig
from dronesim.fleet.config import FleetConfig
from dronesim.fleet.coordinator import fleet_layout
from dronesim.fleet.flight_log import STATE_COLUMNS, FlightLog

MAX_VALUES = 40_000_000     # numbers sent for one flight (160 MB); bigger flights get fewer samples per second


def flight_area(fleet: FleetConfig) -> tuple[np.ndarray, float]:
    """Centre and radius (m) of a circle around everywhere the plan sends a drone."""
    layout = fleet_layout(fleet)
    places = [fleet.pads, layout.assembly + layout.offsets, layout.deploy + layout.offsets]
    places += [d.role.path() for d in fleet.drones if d.role is not None]
    places += [np.array([*m.path, *m.hides]) for m in fleet.markers]
    points = np.vstack(places)
    center = (points.min(axis=0) + points.max(axis=0)) / 2
    return center, float(np.linalg.norm(points - center, axis=1).max())


def _samples(log: FlightLog, max_values: int) -> np.ndarray:
    """Which samples are sent. Always the first and the last."""
    per_sample = log.states[0].size + log.targets[0].size
    stride = max(1, int(np.ceil(len(log.t) * per_sample / max_values)))
    return np.unique([*range(0, len(log.t), stride), len(log.t) - 1])


def describe_flight(log: FlightLog, cfg: DroneConfig, max_values: int = MAX_VALUES) -> dict:
    """Everything but the states. Lengths are metres, times seconds, positions world ENU."""
    fleet = log.fleet
    center, reach = flight_area(fleet)
    return {
        "name": fleet.name, "outcome": log.outcome, "ground_altitude": log.ground_altitude,
        "heading": fleet.formation.heading, "area": {"center": center.tolist(), "reach": reach},
        "t": np.round(log.t[_samples(log, max_values)], 4).tolist(), "columns": STATE_COLUMNS,
        "drones": [{"name": d.name, "pad": list(d.pad), "role": None if d.role is None else d.role.kind,
                    "outline": None if d.role is None else d.role.outline().tolist()} for d in fleet.drones],
        "markers": [{"name": m.name, "path": [list(p) for p in m.path], "hides": [list(p) for p in m.hides],
                     "speed": m.speed} for m in fleet.markers],
        "texts": log.texts, "lost": [[i, t, reason] for i, (t, reason) in log.lost.items()],
        "airframe": {"arm": cfg.frame.arm_length, "rotor_radius": cfg.aero.rotor_radius, "omega_max": cfg.motor.omega_max,
                     "motors": [{"angle_deg": s.angle_deg, "ccw": s.spin == "ccw", "label": s.position_label}
                                for s in cfg.motor.layout]},
    }


def flight_states(log: FlightLog, max_values: int = MAX_VALUES) -> bytes:
    """Little-endian float32: all states (samples, drones, columns), then all markers (samples, markers, 3)."""
    k = _samples(log, max_values)
    return log.states[k].astype("<f4").tobytes() + log.targets[k].astype("<f4").tobytes()
