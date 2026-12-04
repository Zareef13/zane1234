"""Limit forward motion using the latest scan and the requested turn curvature."""

import math

import numpy as np


def footprint_distance(points):
    """Signed distance to the simulated chassis and the two wheel envelopes."""
    parts = (
        ((-0.032, 0.0), (0.071, 0.071)),
        ((0.0, 0.08), (0.034, 0.010)),
        ((0.0, -0.08), (0.034, 0.010)),
    )
    distances = []
    for center, half_extent in parts:
        delta = np.abs(points - center) - half_extent
        outside = np.linalg.norm(np.maximum(delta, 0.0), axis=1)
        inside = np.minimum(np.max(delta, axis=1), 0.0)
        distances.append(outside + inside)
    return np.min(distances, axis=0)


def limit_rotation(points, omega, radius, reaction_time):
    """If a scan return is inside the turning circle, check the actual footprint."""
    close = points[np.sum(points ** 2, axis=1) <= radius ** 2]
    if not omega or not len(close):
        return omega
    # Retain 1.5 cm around the chassis while turning. If already closer,
    # allow motion that preserves/increases clearance so escape stays possible.
    thresholds = np.minimum(footprint_distance(close), 0.015)
    angular_deceleration = 1.0
    stopping_angle = abs(omega) * reaction_time + omega ** 2 / (2 * angular_deceleration)
    count = max(1, math.ceil(stopping_angle / 0.02))
    step = stopping_angle / count
    for angle in np.linspace(step, stopping_angle, count):
        yaw = math.copysign(angle, omega)
        c, s = math.cos(yaw), math.sin(yaw)
        rotated = close @ np.array(((c, -s), (s, c)))
        if np.any(footprint_distance(rotated) < thresholds - 0.001):
            limit = math.sqrt(reaction_time ** 2 + 2 * angular_deceleration * (angle - step))
            limit -= reaction_time
            return math.copysign(limit, omega) if limit >= 0.04 else 0.0
    return omega


def lateral_passage_motion(points, velocity, omega, radius, reaction_time, deceleration):
    """Creep past a lateral circle constraint only if the swept body fits.

    A circular buffer can reject a fence beside the wheels even though the
    rectangular chassis has ample space. Preserve front-obstacle stopping and
    require 4 cm body clearance (or no worsening of an already smaller gap).
    """
    scale = min(1.0, .05 / abs(velocity))
    v, w = velocity * scale, omega * scale
    distance = reaction_time * abs(v) + v*v / (2*deceleration) + .015
    thresholds = np.minimum(footprint_distance(points), .04)
    curvature = w/v
    count = max(2, math.ceil(distance/.004)+1,
                math.ceil(abs(curvature)*distance/.02)+1)
    for d in np.linspace(0., distance, count):
        travel = math.copysign(d, v)
        yaw = curvature * travel
        center = ((travel, 0.) if abs(curvature)<1e-6 else
                  (math.sin(yaw)/curvature, (1-math.cos(yaw))/curvature))
        c, s = math.cos(yaw), math.sin(yaw)
        local = (points-center) @ np.array([[c, -s], [s, c]])
        inside_circle = np.sum(local*local, axis=1) < radius*radius
        # This exception is only for side fences, never an obstacle ahead.
        if np.any(inside_circle & (np.abs(local[:, 1]) < .13)):
            return None
        if np.any(footprint_distance(local) < thresholds-.001):
            return None
    return v, w


def limit_motion(points, velocity, omega, radius, reaction_time=0.28, deceleration=0.5):
    """Return a Twist-equivalent pair whose stopping arc clears the footprint."""
    if len(points) == 0:
        return velocity, omega
    # Near-zero translation is an in-place turn, not a high-curvature arc
    # whose distance reserve can imply many fictitious revolutions.
    if abs(velocity) < .015:
        return 0.0, limit_rotation(points, omega, radius, reaction_time)
    speed = abs(velocity)
    reserve = 0.015
    stopping_distance = reaction_time * speed + speed ** 2 / (2 * deceleration) + reserve
    curvature = omega / velocity
    current_clearance = math.sqrt(float(np.min(np.sum(points ** 2, axis=1))))
    # Permit a parallel or outward motion when starting close to a wall.
    clearance = radius if current_clearance >= radius else max(0.0, current_clearance - 0.002)
    count = max(1, math.ceil(stopping_distance / 0.008))
    for distance in np.linspace(stopping_distance / count, stopping_distance, count):
        travel = math.copysign(distance, velocity)
        if abs(curvature) < 1e-6:
            center = (travel, 0.0)
        else:
            angle = curvature * travel
            center = (math.sin(angle) / curvature, (1.0 - math.cos(angle)) / curvature)
        separation = np.sum((points - center) ** 2, axis=1)
        if np.any(separation < clearance ** 2):
            available = max(0.0, distance - stopping_distance / count - reserve)
            limit = math.sqrt((reaction_time * deceleration) ** 2 + 2 * deceleration * available)
            limit -= reaction_time * deceleration
            if limit < 0.015:
                passage = lateral_passage_motion(
                    points, velocity, omega, radius, reaction_time, deceleration)
                if passage is not None:
                    return passage
                return 0.0, limit_rotation(points, omega, radius, reaction_time)
            scale = min(1.0, limit / speed)
            return velocity * scale, omega * scale
    return velocity, omega
