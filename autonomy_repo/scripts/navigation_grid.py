"""Occupancy grid shared by frontier selection and A* in the final demo."""

from heapq import heappop, heappush

import numpy as np
from asl_tb3_lib.grids import StochOccupancyGrid2D
from scipy.ndimage import convolve, distance_transform_edt


GRID_STEPS = tuple(
    (dx, dy, float(np.hypot(dx, dy)))
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, 1), (1, -1), (-1, -1))
)


class NavigationGrid(StochOccupancyGrid2D):
    def __init__(self, msg, window_size):
        super().__init__(
            resolution=msg.info.resolution,
            size_xy=np.array([msg.info.width, msg.info.height]),
            origin_xy=np.array([msg.info.origin.position.x, msg.info.origin.position.y]),
            window_size=window_size,
            probs=msg.data,
        )
        radius = round((window_size - 1) / 2)
        y, x = np.ogrid[-radius:radius + 1, -radius:radius + 1]
        footprint = (x * x + y * y <= radius * radius).astype(float)
        # Compute the footprint's joint free probability for all cells once per map.
        log_free = np.log1p(-np.clip(self.probs / 100.0, 0.0, 0.999999))
        window_log_free = convolve(log_free, footprint, mode="constant")
        self.free = (
            (self.probs >= 0) & (self.probs < 50) & (window_log_free > np.log1p(-self.thresh))
        )
        self.wall_cost = np.ones(self.free.shape)
        walls = self.probs >= 50
        if np.any(walls):
            clearance = distance_transform_edt(~walls) * self.resolution
            # Prefer a 26 cm center-to-wall distance without closing narrow lanes.
            shortfall = np.clip((0.26 - clearance) / 0.11, 0.0, 1.0)
            self.wall_cost += 0.65 * shortfall ** 2

    def state2grid(self, state_xy):
        return np.rint((state_xy - self.origin_xy) / self.resolution).astype(int)

    def is_free(self, state_xy):
        x, y = self.state2grid(state_xy)
        return self.cell_is_free(x, y)

    def cell_is_free(self, x, y):
        return 0 <= x < self.size_xy[0] and 0 <= y < self.size_xy[1] and self.free[y, x]

    def route_multiplier(self, points):
        cells = self.state2grid(points)
        x, y = cells.T
        if cells.ndim == 1:
            if 0 <= x < self.size_xy[0] and 0 <= y < self.size_xy[1]:
                return self.wall_cost[y, x]
            return 1.0
        # SLAM can briefly place the start just outside the current grid.
        x, y = np.clip(cells, 0, self.size_xy - 1).T
        return self.wall_cost[y, x]

    def shortcut_cost(self, start, end):
        length = np.linalg.norm(end - start)
        count = max(1, int(np.ceil(4.0 * length / self.resolution)))
        fractions = (np.arange(count) + 0.5) / count
        points = start + fractions[:, None] * (end - start)
        return length * np.mean(self.route_multiplier(points))

    def segment_is_free(self, start, end):
        length = np.linalg.norm(end - start)
        count = max(1, int(np.ceil(4.0 * length / self.resolution)))
        cells = self.state2grid(np.linspace(start, end, count + 1))
        initial = tuple(cells[0])
        x, y = initial
        for i, j in cells[1:]:
            if (i, j) != initial and not self.cell_is_free(i, j):
                return False
            if i != x and j != y and not (self.cell_is_free(i, y) and self.cell_is_free(x, j)):
                return False
            x, y = i, j
        return True

    def travel_distances(self, position):
        """Return route lengths in cells using the same diagonal rules as A*."""
        x, y = self.state2grid(position)
        height, width = self.free.shape
        distance = np.full((height, width), -1.0)
        if not (0 <= x < width and 0 <= y < height):
            return distance
        queue = [(0.0, x, y)]
        distance[y, x] = 0.0
        while queue:
            cost, x, y = heappop(queue)
            if cost > distance[y, x]:
                continue
            for dx, dy, step in GRID_STEPS:
                i, j = x + dx, y + dy
                if not (0 <= i < width and 0 <= j < height and self.free[j, i]):
                    continue
                if dx and dy and not (self.free[y, i] and self.free[j, x]):
                    continue
                next_cost = cost + step
                if distance[j, i] < 0 or next_cost < distance[j, i]:
                    distance[j, i] = next_cost
                    heappush(queue, (next_cost, i, j))
        # A* may leave an inflated start cell via a free cardinal neighbor.
        distance[~self.free] = -1
        return distance
