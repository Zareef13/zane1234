"""Planner clearance must reject wall hugging without sealing usable lanes."""
from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from navigation_grid import NavigationGrid


def corridor(width_cells, window):
    cells = np.zeros((40, width_cells + 1), dtype=int)
    cells[:, 0] = cells[:, -1] = 100
    msg = SimpleNamespace(
        data=cells.ravel(),
        info=SimpleNamespace(resolution=.05, width=cells.shape[1], height=cells.shape[0],
                             origin=SimpleNamespace(position=SimpleNamespace(x=0., y=0.))))
    return NavigationGrid(msg, window)


def test_new_buffer_rejects_old_wall_hugging_route():
    assert corridor(12, 5).is_free(np.array([.15, .5]))
    grid = corridor(12, 7)
    assert not grid.is_free(np.array([.15, .5]))
    assert grid.is_free(np.array([.25, .5]))


def test_new_buffer_retains_connected_40cm_corridor():
    grid = corridor(8, 7)
    assert grid.segment_is_free(np.array([.20, .25]), np.array([.20, 1.7]))
    distances = grid.travel_distances(np.array([.20, .25]))
    assert distances[34, 4] > 0
