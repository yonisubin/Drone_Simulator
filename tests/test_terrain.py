"""The scenery must not contradict the physics, whose ground is the flat plane z = 0."""

from pathlib import Path

import numpy as np
import pytest

from dronesim.fleet.config import load_fleet
from dronesim.viz.fleet_app import _flight_area
from dronesim.viz.terrain import EDGE, FLAT_MARGIN, ground_image, land_grid, land_height, tree_faces, tree_positions

CENTER, CLEAR = (30.0, -12.0), 80.0


def around(radius, count=400):
    a = np.linspace(0, 2 * np.pi, count)
    return CENTER[0] + radius * np.cos(a), CENTER[1] + radius * np.sin(a)


def test_land_is_exactly_flat_where_drones_fly_and_hilly_beyond():
    for radius in (0.0, 40.0, CLEAR, CLEAR + FLAT_MARGIN - 0.1):
        assert (land_height(*around(radius), CENTER, CLEAR) == 0.0).all()
    assert land_height(*around(1000.0), CENTER, CLEAR).max() > 10.0
    assert land_height(*around(EDGE), CENTER, CLEAR).max() > 100.0


def test_no_part_of_a_tree_reaches_into_the_clear_area():
    faces, colors = tree_faces(CENTER, CLEAR)
    assert len(tree_positions(CENTER, CLEAR)) > 500
    assert np.hypot(faces[..., 0] - CENTER[0], faces[..., 1] - CENTER[1]).min() > CLEAR
    assert colors.min() >= 0 and colors.max() <= 1


def test_land_mesh_reaches_the_edge_and_is_the_same_every_time():
    points, colors = land_grid(CENTER, CLEAR)
    again, _ = land_grid(CENTER, CLEAR)
    assert (points == again).all() and np.isfinite(points).all() and 0 <= colors.min() <= colors.max() <= 1
    assert np.hypot(*(points[-1, :, :2] - CENTER).T) == pytest.approx(EDGE)


def test_ground_texture_repeats_without_a_seam():
    image = np.asarray(ground_image(256), dtype=float).mean(axis=-1)
    inside = np.abs(np.diff(image, axis=0)).mean()
    assert np.abs(image[0] - image[-1]).mean() == pytest.approx(inside, rel=0.2)


@pytest.mark.parametrize("path", sorted((Path(__file__).parents[1] / "fleets").glob("*.yaml")), ids=lambda p: p.stem)
def test_fleet_flight_area_covers_pads_and_work_areas(path):
    fleet = load_fleet(path)
    center, reach = _flight_area(fleet)
    places = np.vstack([fleet.pads, [fleet.deploy_at or fleet.pads[0]], *(d.role.path() for d in fleet.drones if d.role is not None)])
    assert np.linalg.norm(places - center, axis=1).max() <= reach + 1e-9
