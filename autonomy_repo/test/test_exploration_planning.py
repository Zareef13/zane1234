"""Regression tests for information gain and wall-enclosed unknown areas."""

from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from exploration_planning import enclosed_unknown, shortlist, visible_unknown_count


def test_wall_blocks_gain_and_opening_exposes_unknown():
    grid = np.zeros((24, 24), dtype=int)
    grid[:, 10] = 100
    grid[:, 11:] = -1
    assert visible_unknown_count(grid, (5, 12), 18) == 0
    grid[10:15, 10] = 0
    assert visible_unknown_count(grid, (5, 12), 18) > 0


def test_enclosed_unknown_stays_separate_from_open_and_exterior_unknown():
    grid = np.zeros((12, 16), dtype=int)
    grid[2:8, 2:8] = 100
    grid[3:7, 3:7] = -1
    grid[4:7, 10:13] = -1
    grid[:, 15] = -1
    mask, count = enclosed_unknown(grid)
    assert count == 1
    assert np.count_nonzero(mask) == 16
    assert np.all(mask[3:7, 3:7])

    grid[4, 7] = 0
    assert enclosed_unknown(grid)[1] == 0


def test_exploration_overlay_requires_robot_clearance_through_a_wall_gap():
    grid = np.zeros((16, 18), dtype=int)
    grid[3:13, 3:13] = 100
    grid[4:12, 4:12] = -1
    grid[5:9, 12] = 0
    grid[5, 5] = 0
    reachable = np.zeros_like(grid, dtype=bool)
    reachable[1, 1] = True
    mask, count = enclosed_unknown(grid, reachable, clearance_cells=2.4, min_cells=8)
    assert count == 1
    assert np.count_nonzero(mask) >= 8

    grid[4:11, 12] = 0
    assert enclosed_unknown(grid, reachable, clearance_cells=2.4, min_cells=8)[1] == 0


def test_shortlist_keeps_a_different_frontier_group_when_nearby_cells_dominate():
    cells = np.array([[1, 1], [2, 1], [3, 1], [8, 1]])
    groups = np.zeros((5, 12), dtype=int)
    groups[1, 1:4] = 1
    groups[1, 8] = 2
    assert shortlist(cells, groups, spacing=3, limit=2) == [0, 3]
