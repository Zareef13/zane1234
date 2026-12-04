"""Map-based estimates of what a lidar viewpoint can reveal."""

from functools import lru_cache

import numpy as np
from scipy.ndimage import distance_transform_edt, label


@lru_cache(maxsize=8)
def ray_offsets(range_cells, ray_count=90):
    angles = np.linspace(0.0, 2.0 * np.pi, ray_count, endpoint=False)
    directions = np.column_stack((np.cos(angles), np.sin(angles)))
    steps = np.arange(0.0, range_cells + 0.25, 0.5)
    return np.rint(directions[:, None, :] * steps[None, :, None]).astype(int)


def visible_unknown_count(probs, viewpoint, range_cells):
    """Count distinct first unknown returns, stopping each ray at mapped walls."""
    height, width = probs.shape
    x, y = np.moveaxis(ray_offsets(range_cells) + viewpoint, -1, 0)
    x = np.clip(x, -1, width)
    y = np.clip(y, -1, height)
    padded = np.pad(probs, 1, constant_values=100)
    values = padded[y + 1, x + 1]
    previous_x = np.concatenate((x[:, :1], x[:, :-1]), axis=1)
    previous_y = np.concatenate((y[:, :1], y[:, :-1]), axis=1)
    # Prevent a beam from leaking between two occupied cells touching at a corner.
    blocked_corner = (
        (previous_x != x) & (previous_y != y)
        & (padded[previous_y + 1, x + 1] >= 50)
        & (padded[y + 1, previous_x + 1] >= 50)
    )
    hits = (values < 0) | (values >= 50) | blocked_corner
    first = hits.argmax(axis=1)
    row = np.arange(len(first))
    unseen = (values[row, first] < 0) & ~blocked_corner[row, first]
    return int(np.unique(y[row, first][unseen] * width + x[row, first][unseen]).size)


def shortlist(cells, frontier_groups, spacing, limit):
    """Pick one nearby viewpoint per group, then spread samples spatially."""
    selected = []
    groups_seen = set()
    blocks_seen = set()
    for index, (x, y) in enumerate(cells):
        group = frontier_groups[y, x]
        if group in groups_seen:
            continue
        groups_seen.add(group)
        blocks_seen.add((x // spacing, y // spacing))
        selected.append(index)
        if len(selected) == limit:
            return selected
    for index, (x, y) in enumerate(cells):
        block = (x // spacing, y // spacing)
        if block in blocks_seen:
            continue
        blocks_seen.add(block)
        selected.append(index)
        if len(selected) == limit:
            break
    return selected


def enclosed_unknown(probs, reachable=None, clearance_cells=0.0, min_cells=1):
    """Find unknown pockets cut off from the robot and the map boundary."""
    unknown = probs < 0
    walls = probs >= 50
    if clearance_cells > 0 and np.any(walls):
        # Ignore gaps without clearance for the robot when classifying the display.
        walls = distance_transform_edt(~walls) <= clearance_cells
    regions, count = label(~walls)
    if reachable is None or not np.any(reachable):
        reachable = (probs >= 0) & (probs < 50)
    exterior = np.concatenate((regions[0], regions[-1], regions[:, 0], regions[:, -1]))
    open_ids = np.unique(np.r_[exterior, regions[reachable]])
    enclosed_ids = np.bincount(regions[unknown], minlength=count + 1) >= min_cells
    enclosed_ids[open_ids] = False
    enclosed_ids[0] = False
    return unknown & enclosed_ids[regions], int(np.count_nonzero(enclosed_ids))
