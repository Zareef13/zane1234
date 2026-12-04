"""Keep the photographed lanes open in the generated collision world."""

import json
from pathlib import Path
from xml.etree import ElementTree

import numpy as np


WORLDS = Path(__file__).resolve().parents[1] / "worlds"


def wall_clearance(points, wall):
    x, y, _, _, _, angle = map(float, wall.findtext("pose").split())
    length, width, _ = map(float, wall.findtext("./link/collision/geometry/box/size").split())
    direction = np.array([np.cos(angle), np.sin(angle)])
    offsets = points - (x, y)
    along = np.clip(offsets @ direction, -length / 2, length / 2)
    return np.linalg.norm(offsets - along[:, None] * direction, axis=1) - width / 2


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
        assert wall_clearance(route, wall).min() > 0.145, wall.get("name")


def test_rudolph_bend_has_room_and_connects_to_the_approach():
    world = ElementTree.parse(WORLDS / "demo_arena.sdf")
    walls = [w for w in world.findall("./world/model") if w.get("name", "").startswith("wall_")]
    # Photo-based design minimum, not a claim of surveyed arena dimensions.
    # Check the actual generated barriers, including their thickness.
    east = [w for w in walls if w.get("name").startswith("wall_east_planting_")]
    for wall in walls:
        if not wall.get("name").startswith("wall_northeast_planting_"):
            continue
        x, y, _, _, _, angle = map(float, wall.findtext("pose").split())
        length, width, _ = map(float, wall.findtext("./link/collision/geometry/box/size").split())
        direction = np.array([np.cos(angle), np.sin(angle)])
        samples = (x, y) + np.linspace(-length / 2, length / 2, 200)[:, None] * direction
        assert min(wall_clearance(samples, other).min() for other in east) - width / 2 > 0.70

    with (WORLDS / "demo_arena.traffic.json").open() as layout_file:
        rudolph = json.load(layout_file)["rudolph"]
    points = [(3.25, 2.62), (3.18, 2.35), (3.55, 2.20), (3.85, 1.94), rudolph]
    route = np.concatenate([np.linspace(a, b, 100) for a, b in zip(points, points[1:])])
    assert all(wall_clearance(route, wall).min() > 0.22 for wall in walls)


def test_two_robot_lanes_fit_along_every_marked_road():
    """Sweep both lane centers, including mitered bends, against real walls."""
    with (WORLDS / "demo_arena.lanes.json").open() as layout_file:
        lanes = json.load(layout_file)
    world = ElementTree.parse(WORLDS / "demo_arena.sdf")
    walls = [w for w in world.findall("./world/model") if w.get("name", "").startswith("wall_")]
    # A 12.5 cm radius contains the shifted 14 cm chassis and both wheels
    # in asl_tb3.sdf, including when turning. Lane centers are 27 cm apart.
    assert lanes["nominal_lane_width"] > 2 * .125
    for name, line in lanes["centerlines"].items():
        points = np.array(line)
        tangent = np.diff(points, axis=0)
        tangent /= np.linalg.norm(tangent, axis=1)[:, None]
        normals = np.column_stack((-tangent[:, 1], tangent[:, 0]))
        miters = (normals[:-1] + normals[1:]) / (
            1 + np.sum(normals[:-1] * normals[1:], axis=1)
        )[:, None]
        offsets = np.vstack((normals[0], miters, normals[-1])) * lanes["nominal_lane_width"] / 2
        for side in (-1, 1):
            lane = points + side * offsets
            route = np.concatenate([np.linspace(a, b, 200) for a, b in zip(lane, lane[1:])])
            for wall in walls:
                assert wall_clearance(route, wall).min() > .125, (name, side, wall.get("name"))
