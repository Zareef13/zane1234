"""Camera-pixel ground projection and bounded, repeated-evidence road map.

No arena layout or simulator truth is used. Points are anchored in the SLAM
map at the image timestamp; later odometry corrections do not move old paint. This is a flat-ground
visualization estimate, not a navigation costmap or a calibrated probability.
"""
import math

import cv2
import numpy as np
from scipy.spatial import cKDTree


class ProjectionUnavailable(ValueError):
    pass


def transform_matrix(translation, quaternion):
    q = np.asarray(quaternion, dtype=float)
    if q.shape != (4,) or not np.all(np.isfinite(q)) or np.linalg.norm(q) < 1e-8:
        raise ProjectionUnavailable('Invalid camera rotation')
    x, y, z, w = q/np.linalg.norm(q)
    matrix = np.eye(4)
    matrix[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                       [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                       [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    matrix[:3, 3] = translation
    if not np.all(np.isfinite(matrix)):
        raise ProjectionUnavailable('Invalid camera translation')
    return matrix


def transform_points(points, matrix):
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    return points @ matrix[:3, :3].T + matrix[:3, 3]


def project_pixels(pixels, calibration, camera_to_odom, ground_z=0., max_range=1.5):
    """Return valid XYZ ground intersections and their original input indices."""
    k = np.asarray(calibration['k'], dtype=float).reshape(3, 3)
    distortion = np.asarray(calibration.get('d', []), dtype=float)
    if (not np.all(np.isfinite(k)) or not np.all(np.isfinite(distortion))
            or k[0, 0] <= 0 or k[1, 1] <= 0):
        raise ProjectionUnavailable('Camera intrinsics are invalid')
    model = calibration.get('distortion_model', '')
    if model not in ('', 'plumb_bob', 'rational_polynomial', 'equidistant'):
        raise ProjectionUnavailable('Unsupported camera distortion model')
    uv = np.asarray(pixels, dtype=float).reshape(-1, 2)
    valid = np.all(np.isfinite(uv), axis=1)
    valid &= (uv[:, 0] >= 0) & (uv[:, 0] < calibration['width'])
    valid &= (uv[:, 1] >= 0) & (uv[:, 1] < calibration['height'])
    indices = np.flatnonzero(valid)
    if not len(indices):
        return np.empty((0, 3)), indices
    try:
        if model == 'equidistant':
            normalized = cv2.fisheye.undistortPoints(uv[indices].reshape(-1, 1, 2), k, distortion)
        else:
            normalized = cv2.undistortPoints(uv[indices].reshape(-1, 1, 2), k, distortion)
    except cv2.error as error:
        raise ProjectionUnavailable('Camera distortion coefficients are invalid') from error
    rays = np.column_stack((normalized.reshape(-1, 2), np.ones(len(indices))))
    rays = rays @ camera_to_odom[:3, :3].T
    rays /= np.linalg.norm(rays, axis=1)[:, None]
    camera = camera_to_odom[:3, 3]
    height = camera[2]-ground_z
    if not .04 < height < 1.5:
        raise ProjectionUnavailable('Camera height is inconsistent with the ground plane')
    safe_z = np.where(rays[:, 2] < -.12, rays[:, 2], -1.)
    points = camera + rays * (-height/safe_z)[:, None]
    distance = np.linalg.norm(points[:, :2]-camera[:2], axis=1)
    keep = (rays[:, 2] < -.12) & (distance >= .10) & (distance <= max_range)
    keep &= np.all(np.isfinite(points), axis=1)
    return points[keep], indices[keep]


def sample_regions(polygons, size, step=5, limit=2400):
    """Sample interiors of individual paint patches; never join separate dashes."""
    width, height = map(int, size)
    if not (1 <= width <= 4096 and 1 <= height <= 4096):
        raise ProjectionUnavailable('Unsupported image size')
    mask = np.zeros((height, width), np.uint8)
    boundaries = []
    for polygon in polygons[:100]:
        points = np.asarray(polygon, dtype=float)
        if points.ndim != 2 or points.shape[1] != 2 or len(points) < 3 or not np.all(np.isfinite(points)):
            continue
        points[:, 0] = np.clip(points[:, 0], 0, width-1)
        points[:, 1] = np.clip(points[:, 1], 0, height-1)
        boundary = np.rint(points).astype(np.int32)
        boundaries.extend(boundary.tolist())
        cv2.fillPoly(mask, [boundary], 255)
    rows, cols = np.where(mask[::step, ::step] > 0)
    pixels = np.column_stack((cols*step, rows*step))
    if boundaries:
        pixels = np.unique(np.vstack((pixels, boundaries)), axis=0)
    return pixels[::max(1, math.ceil(len(pixels)/limit))]


class FreeSpace:
    def __init__(self, grid, resolution, origin):
        self.grid = np.asarray(grid)
        self.resolution = float(resolution)
        self.origin = np.asarray(origin[:2])
        yaw = origin[2]
        self.rotation = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])

    def contains(self, xy):
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        cell = np.floor(((xy-self.origin) @ self.rotation)/self.resolution).astype(int)
        height, width = self.grid.shape
        inside = (cell[:, 0] >= 0) & (cell[:, 0] < width) & (cell[:, 1] >= 0) & (cell[:, 1] < height)
        result = np.zeros(len(xy), dtype=bool)
        values = self.grid[cell[inside, 1], cell[inside, 0]]
        result[inside] = (values >= 0) & (values <= 35)
        return result

    def visible(self, points, camera):
        """Require known free endpoints and no intervening occupied/unknown cells."""
        points = np.asarray(points).reshape(-1, 3)
        keep = self.contains(points[:, :2])
        candidates = np.flatnonzero(keep)
        if not len(candidates):
            return keep
        delta = points[candidates, :2]-np.asarray(camera)[:2]
        distance = np.linalg.norm(delta, axis=1)
        steps = max(2, math.ceil(float(distance.max())/(self.resolution*.5)))
        # Skip the immediate 12 cm around the camera to avoid robot self returns.
        fractions = np.linspace(0, 1, steps+1)
        samples = np.asarray(camera)[:2] + delta[:, None, :]*fractions[None, :, None]
        free = self.contains(samples.reshape(-1, 2)).reshape(len(candidates), -1)
        free |= fractions[None, :]*distance[:, None] < .12
        keep[candidates] &= np.all(free, axis=1)
        return keep


def align_return_view(groups, cells, view_angle):
    """Bounded translation registration for opposite-view yellow paint.

    Require distributed, same-color support and a large residual improvement.
    For a straight marking, only correct perpendicular to it: dash spacing
    must not slide observations along the road. Ambiguous nearby observations
    are deferred rather than creating another confirmed line.
    """
    delta = np.zeros(3)
    if view_angle is None:
        return groups, delta, 0
    reference = [v['point'] for v in cells.values() if v['kind'] == 'yellow'
                 and v['hits'] >= 3 and v['last']-v['first'] >= .25
                 and v.get('view_angle') is not None
                 and abs(math.atan2(math.sin(view_angle-v['view_angle']),
                                    math.cos(view_angle-v['view_angle']))) > math.pi/3]
    source = np.asarray(groups.get('yellow', []), dtype=float).reshape(-1, 3)
    if not reference or not len(source):
        return groups, delta, 0
    tree = cKDTree(np.asarray(reference)[:, :2])
    # Equal spatial weighting: a nearby dash with many pixels cannot dominate.
    _, indices = np.unique(np.floor(source[:, :2]/.03), axis=0, return_index=True)
    sample = source[indices, :2]
    before = tree.query(sample)[0]
    supported = before <= .12
    accepted = False
    if np.count_nonzero(supported) >= 12 and np.mean(supported) >= .65:
        points = sample[supported]
        eigvals, eigvecs = np.linalg.eigh(np.cov(points.T))
        if np.ptp(points, axis=0).max() >= .25:
            shift = np.zeros(2)
            for _ in range(6):
                distance, nearest = tree.query(points+shift)
                keep = distance <= min(.12, np.quantile(distance, .80)+.002)
                if np.count_nonzero(keep) < 8:
                    break
                step = np.median(tree.data[nearest[keep]]-(points[keep]+shift), axis=0)
                if eigvals[-1] > 10*max(eigvals[0], 1e-8):
                    normal = eigvecs[:, 0]
                    step = np.dot(step, normal)*normal
                shift += step
            after = tree.query(points+shift)[0]
            initial = np.median(before[supported])
            if (.01 <= np.linalg.norm(shift) <= .10 and initial > .025
                    and np.quantile(after, .80) <= .018
                    and np.median(after) < .5*initial):
                delta[:2] = shift
                accepted = True
    if accepted:
        return {k: np.asarray(v).reshape(-1, 3)+delta for k, v in groups.items()}, delta, 0
    distance = tree.query(source[:, :2])[0]
    ambiguous = (distance > .04) & (distance <= .12)
    return dict(groups, yellow=source[~ambiguous]), delta, int(np.count_nonzero(ambiguous))


class RoadEvidence:
    def __init__(self, cell_size=.03, max_cells=16000, confirmed_ttl=600., tentative_ttl=8.):
        self.cell_size = cell_size
        self.max_cells = max_cells
        self.confirmed_ttl = confirmed_ttl
        self.tentative_ttl = tentative_ttl
        self.clear()

    def clear(self):
        self.cells = {}
        self.frames = 0
        self.last_stamp = None
        self.footprint = []
        self.next_id = 0
        self.merged_observations = 0
        self.retired_cells = 0
        self.registered_views = 0
        self.deferred_points = 0

    def prune(self, now):
        self.cells = {key: value for key, value in self.cells.items()
                      if 0 <= now-value['last'] <= (self.confirmed_ttl
                          if value['hits'] >= 3 and value['last']-value['first'] >= .25
                          else self.tentative_ttl)}
        if len(self.cells) > self.max_cells:
            newest = sorted(self.cells, key=lambda key: self.cells[key]['last'], reverse=True)[:self.max_cells]
            self.cells = {key: self.cells[key] for key in newest}

    def observe(self, groups, stamp, footprint=(), clear_points=(), view_angle=None):
        """Fuse same-color observations within 4 cm, once per image.

        Clear points must be directly observed unpainted asphalt, not the whole
        camera frustum. Repeated contradictions can retire a displaced ghost;
        missing detections, occlusion and a blind revisit cannot erase a lane.
        """
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return False
        self.prune(stamp)
        groups, alignment, deferred = align_return_view(groups, self.cells, view_angle)
        self.registered_views += int(np.linalg.norm(alignment) > 0)
        self.deferred_points += deferred
        # Do not erase old evidence using a view whose registration is ambiguous.
        if deferred:
            clear_points = []
        else:
            clear_points = np.asarray(clear_points).reshape(-1, 3)+alignment
        self.last_stamp = stamp
        self.frames += 1
        self.footprint = np.asarray(footprint).reshape(-1, 3).tolist()
        observed = []
        for kind, points in groups.items():
            if kind not in ('yellow', 'white', 'crossing'):
                continue
            points = np.asarray(points, dtype=float).reshape(-1, 3)
            if not len(points):
                continue
            observed.extend(points)
            buckets = {}
            for point in points:
                cell = tuple(np.floor(point[:2]/self.cell_size).astype(int))
                buckets.setdefault(cell, []).append(point)
            centers = np.array([np.mean(samples, axis=0) for samples in buckets.values()])
            existing = [(key, value) for key, value in self.cells.items() if value['kind'] == kind]
            matches = {}
            if existing:
                tree = cKDTree([value['point'][:2] for _, value in existing])
                distances, indices = tree.query(centers[:, :2], distance_upper_bound=.04)
            else:
                distances, indices = np.full(len(centers), np.inf), np.zeros(len(centers), dtype=int)
            for point, distance, index in zip(centers, distances, indices):
                if math.isfinite(distance):
                    matches.setdefault(existing[index][0], []).append(point)
                else:
                    self.cells[self.next_id] = dict(kind=kind, point=point, hits=1,
                        first=stamp, last=stamp, misses=0, first_miss=None, last_miss=None, view_angle=view_angle)
                    self.next_id += 1
            for key, samples in matches.items():
                old = self.cells[key]
                if stamp-old['last'] >= .10:
                    weight = min(old['hits'], 10)
                    old['point'] = (old['point']*weight+np.mean(samples, axis=0))/(weight+1)
                    old['hits'] += 1
                    old['last'] = stamp
                    old['misses'] = 0
                    old['first_miss'] = old['last_miss'] = None
                    self.merged_observations += 1
        clear = np.asarray(clear_points, dtype=float).reshape(-1, 3)
        if len(clear) and self.cells:
            items = list(self.cells.items())
            positions = np.array([v['point'][:2] for _, v in items])
            distances = cKDTree(clear[:, :2]).query(positions)[0]
            paint_distance = (cKDTree(np.asarray(observed)[:, :2]).query(positions)[0]
                              if observed else np.full(len(items), np.inf))
            for (key, value), distance, to_paint in zip(items, distances, paint_distance):
                if distance > .035 or to_paint <= .055 or stamp-value['last'] < .5:
                    continue
                last = value['last_miss']
                if last is not None and stamp-last < .1:
                    continue
                if last is None or stamp-last > 1.:
                    value['misses'] = 0
                    value['first_miss'] = stamp
                value['last_miss'] = stamp
                value['misses'] += 1
                if value['misses'] >= 4 and stamp-value['first_miss'] >= .75:
                    del self.cells[key]
                    self.retired_cells += 1
        self.prune(stamp)
        return True

    def snapshot(self, now, free_space=None):
        self.prune(now)
        items = list(self.cells.items())
        output = []
        if items:
            mapped = np.array([value['point'] for _, value in items])
            valid = free_space.contains(mapped[:, :2]) if free_space else np.ones(len(items), dtype=bool)
            for (_, value), point, keep in zip(items, mapped, valid):
                if keep:
                    confirmed = value['hits'] >= 3 and value['last']-value['first'] >= .25
                    output.append([round(float(point[0]), 3), round(float(point[1]), 3), value['kind'],
                                   min(value['hits'], 999), round(now-value['last'], 2), confirmed])
        footprint = np.asarray(self.footprint)[:, :2].tolist() if self.footprint else []
        return {'cells': output, 'cell_size': self.cell_size, 'observations': self.frames,
                'confirmed_cells': sum(cell[5] for cell in output), 'footprint': footprint,
                'last_observation': self.last_stamp, 'ground_model': 'flat',
                'max_age': self.confirmed_ttl, 'anchoring': 'image_time_map',
                'merged_observations': self.merged_observations, 'retired_cells': self.retired_cells,
                'registered_views': self.registered_views, 'deferred_points': self.deferred_points}
