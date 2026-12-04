"""Check the driveable lane along the outside of the western planting bed."""

import json
from pathlib import Path
from xml.etree import ElementTree

import numpy as np


WORLDS = Path(__file__).resolve().parents[1] / "worlds"


def test_spawn_and_west_lane_clear_the_walls():
    with (WORLDS / "demo_arena.traffic.json").open() as layout_file:
        spawn_x, spawn_y = json.load(layout_file)["spawn"]
    world = ElementTree.parse(WORLDS / "demo_arena.sdf")
    # The west zebra crossing starts at x=0.37 m. Check the bend from the
    # spawn into the outside lane and the turn onto the back straight.
    assert 0 < spawn_x < 0.37
    assert 0.34 < spawn_y < 0.52
    points = [(spawn_x, spawn_y), (0.29, 0.67), (0.29, 3.36), (1.20, 3.39)]
    route = np.concatenate([np.linspace(a, b, 100) for a, b in zip(points, points[1:])])
    for wall in world.findall("./world/model"):
        if not wall.get("name", "").startswith("wall_"):
            continue
        x, y, _, _, _, angle = map(float, wall.findtext("pose").split())
        length, width, _ = map(float, wall.findtext("./link/collision/geometry/box/size").split())
        direction = np.array([np.cos(angle), np.sin(angle)])
        offsets = route - (x, y)
        along = np.clip(offsets @ direction, -length / 2, length / 2)
        distance = np.linalg.norm(offsets - along[:, None] * direction, axis=1)
        assert distance.min() - width / 2 > 0.145, wall.get("name")
