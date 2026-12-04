"""Image-only road paint candidates. Outputs are pixels, not mapped landmarks."""

from collections import deque
import math

import cv2
import numpy as np


def road_support(hsv, top):
    """Estimate connected dark asphalt, then fill only narrow gaps in it.

    This is an appearance prior for this dark-road arena, not depth estimation.
    Closing fills paint between road pixels but does not expand into a wall.
    """
    height, width = hsv.shape[:2]
    saturation, value = hsv[:, :, 1], hsv[:, :, 2]
    near = value[int(height*.75):, int(width*.15):int(width*.85)]
    neutral = saturation[int(height*.75):, int(width*.15):int(width*.85)] < 85
    if np.count_nonzero(neutral) < near.size*.12:
        return np.zeros_like(value), 0.0
    level = float(np.percentile(near[neutral], 35))
    ceiling = min(155, level+28)
    dark = np.uint8((saturation < 85) & (value <= ceiling)) * 255
    dark[:top] = 0
    # Join small gaps caused by noise; keep disconnected dark backgrounds out.
    connected = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    _, labels, stats, _ = cv2.connectedComponentsWithStats(connected)
    seeds = np.unique(labels[int(height*.92):, int(width*.08):int(width*.92)])
    seeds = [label for label in seeds if label and stats[label, cv2.CC_STAT_AREA] > height*width*.015]
    road = np.uint8(np.isin(labels, seeds)) * 255
    if np.count_nonzero(road) < height*width*.06:
        return np.zeros_like(value), level
    supported = road.copy()
    # Perspective: nearby paint is thicker than distant paint. Closing, unlike
    # dilation, needs road on both sides and preserves the outer road boundary.
    for y0, y1 in zip(np.linspace(top, height, 5, dtype=int)[:-1],
                      np.linspace(top, height, 5, dtype=int)[1:]):
        diameter = int(13 + 44*(y1-top)/max(1, height-top)) | 1
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (diameter, diameter))
        closed = cv2.morphologyEx(road, cv2.MORPH_CLOSE, kernel,
                                 borderType=cv2.BORDER_REPLICATE)
        supported[y0:y1] = closed[y0:y1]
    return supported, level


def paint_regions(mask, support):
    """Keep thin connected paint patches with strong road support."""
    accepted = np.zeros_like(mask)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < 12:
            continue
        (_, _), (a, b), _ = cv2.minAreaRect(contour)
        if min(a, b) < 2 or max(a, b) < 10:
            continue
        perimeter = cv2.arcLength(contour, True)
        # Elongated paint includes curves; reject compact colored objects.
        if (max(a, b)/min(a, b) < 1.8
                and perimeter*perimeter/max(area, 1) < 25):
            continue
        patch = np.zeros_like(mask)
        cv2.drawContours(patch, [contour], -1, 255, -1)
        pixels = (patch > 0) & (mask > 0)
        if np.mean(support[pixels] > 0) < .78:
            continue
        accepted[pixels & (support > 0)] = 255
    return accepted


def regions(mask):
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return [cv2.approxPolyDP(c, 1.0, True)[:, 0].tolist()
            for c in contours if cv2.contourArea(c) >= 8]


def line_segments(mask):
    """Compatibility output: segments must lie on accepted paint, never gaps."""
    lines = cv2.HoughLinesP(mask, 1, np.pi/180, threshold=18,
                           minLineLength=18, maxLineGap=0)
    accepted = []
    if lines is not None:
        for x1, y1, x2, y2 in lines[:, 0]:
            n = max(abs(x2-x1), abs(y2-y1))+1
            x = np.rint(np.linspace(x1, x2, n)).astype(int)
            y = np.rint(np.linspace(y1, y2, n)).astype(int)
            if np.mean(mask[y, x] > 0) >= .97:
                accepted.append([int(x1), int(y1), int(x2), int(y2)])
    return accepted[:60]


class PaintHistory:
    """Require current evidence plus a nearby observation in a recent frame.

    Historical pixels are never drawn: lost detections disappear immediately.
    """
    def __init__(self):
        self.frames = deque(maxlen=2)

    def clear(self):
        self.frames.clear()

    @staticmethod
    def align(previous, current):
        """Estimate inter-frame image motion; require consistent feature tracks."""
        if previous is None or current is None:
            return None
        points = cv2.goodFeaturesToTrack(previous, 100, .02, 8)
        if points is None or len(points) < 8:
            return None
        moved, ok, _ = cv2.calcOpticalFlowPyrLK(previous, current, points, None)
        if moved is None:
            return None
        returned, back_ok, _ = cv2.calcOpticalFlowPyrLK(current, previous, moved, None)
        if returned is None:
            return None
        good = (ok.ravel() > 0) & (back_ok.ravel() > 0)
        good &= np.linalg.norm(returned-points, axis=2).ravel() < 1.5
        if np.count_nonzero(good) < 8:
            return None
        transform, inliers = cv2.estimateAffinePartial2D(points[good], moved[good],
            method=cv2.RANSAC, ransacReprojThreshold=3)
        if transform is None or np.mean(inliers) < .60:
            return None
        scale = np.linalg.norm(transform[:, 0])
        if not .8 < scale < 1.25:
            return None
        return transform

    def update(self, yellow, white, gray=None):
        current = (yellow, white)
        if self.frames and self.frames[-1][0].shape != yellow.shape:
            self.clear()
        output = []
        radius = max(3, int(yellow.shape[1]*.025))
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (2*radius+1, 2*radius+1))
        aligned = []
        for old in self.frames:
            transform = self.align(old[2], gray)
            aligned.append(old[:2] if transform is None else tuple(
                cv2.warpAffine(mask, transform, (mask.shape[1], mask.shape[0]),
                               flags=cv2.INTER_NEAREST) for mask in old[:2]))
        for color, mask in enumerate(current):
            evidence = np.zeros_like(mask)
            for old in aligned:
                evidence |= cv2.dilate(old[color], kernel)
            result = np.zeros_like(mask)
            _, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
            for label in range(1, len(stats)):
                pixels = labels == label
                if np.mean(evidence[pixels] > 0) >= .60:
                    result[pixels] = mask[pixels]
            output.append(result)
        self.frames.append((yellow.copy(), white.copy(), None if gray is None else gray.copy()))
        return output


def crossing_bars(mask):
    """Find repeated parallel bright rectangles; these remain candidates."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    bars = []
    height, width = mask.shape
    for contour in contours:
        rectangle = cv2.minAreaRect(contour)
        (cx, cy), (a, b), angle = rectangle
        short, long = min(a, b), max(a, b)
        if not (3 <= short and 18 <= long <= width * .65 and 2.2 <= long / short <= 30):
            continue
        if cv2.contourArea(contour) < .55 * a * b:
            continue
        angle = math.radians(angle + (90 if b > a else 0))
        # Zebra stripes can run along the road and appear vertical. Reject
        # very tall vertical shapes (often fence pickets), not all such bars.
        # This image heuristic cannot prove that a white shape lies on the floor.
        if abs(math.sin(angle)) > .65 and long > height * .25:
            continue
        bars.append((np.array([cx, cy]), long, angle, cv2.boxPoints(rectangle)))
    best = []
    for center, length, angle, _ in bars:
        direction = np.array([math.cos(angle), math.sin(angle)])
        normal = np.array([-direction[1], direction[0]])
        group = []
        for other, other_length, other_angle, box in bars:
            delta = other - center
            if (math.cos(2 * (other_angle-angle)) > .90
                    and .4 < other_length / length < 2.5
                    and abs(delta @ direction) < max(length, other_length) * .6
                    and abs(delta @ normal) < height * .35):
                group.append(box.astype(int).tolist())
        if len(group) > len(best):
            best = group
    return best if len(best) >= 3 else []


def yellow_curve(mask, roi_top):
    """Track one locally consistent paint trace; reject branching/poor fits."""
    height, width = mask.shape
    samples = []
    previous_x = width / 2
    for low in range(height-1, roi_top+7, -16):
        counts = np.count_nonzero(mask[max(roi_top, low-15):low+1], axis=0)
        active = np.flatnonzero(counts >= 2)
        if len(active) == 0:
            continue
        groups = np.split(active, np.flatnonzero(np.diff(active) > 12) + 1)
        centers = [float(np.mean(group)) for group in groups if len(group) >= 3]
        if not centers:
            continue
        centers.sort(key=lambda x: abs(x-previous_x))
        if len(centers) > 1 and abs(abs(centers[0]-previous_x)-abs(centers[1]-previous_x)) < 20:
            continue
        x = centers[0]
        if samples and abs(x-previous_x) > width*.12:
            continue
        samples.append((x, low-7))
        previous_x = x
    if len(samples) < 5:
        return []
    points = np.array(samples)
    if np.ptp(points[:, 1]) < height*.20:
        return []
    coefficients = np.polyfit(points[:, 1]/height, points[:, 0]/width, 2)
    residual = np.sqrt(np.mean((np.polyval(coefficients, points[:, 1]/height)-points[:, 0]/width)**2))
    if residual > .04:
        return []
    y = np.linspace(points[:, 1].min(), points[:, 1].max(), 32)
    x = np.polyval(coefficients, y/height)*width
    return np.column_stack((np.clip(x, 0, width-1), y)).astype(int).tolist()


def detect_markings(bgr, roi_fraction=.30, yellow_h_min=16, yellow_h_max=40,
                    white_v_min=145, white_s_max=65, history=None):
    """Return road-supported paint highlights and pixel observations."""
    height, width = bgr.shape[:2]
    top = int(height * np.clip(roi_fraction, 0, .90))
    hsv = cv2.cvtColor(cv2.GaussianBlur(bgr, (3, 3), 0), cv2.COLOR_BGR2HSV)
    support, road_level = road_support(hsv, top)
    yellow = cv2.inRange(hsv, (yellow_h_min, 75, max(55, int(road_level+20))),
                        (yellow_h_max, 255, 255))
    # Relative brightness recovers white paint in shadows on dark asphalt.
    white_floor = min(white_v_min, max(85, int(road_level+40)))
    white = cv2.inRange(hsv, (0, 0, white_floor), (179, white_s_max, 255))
    kernel = np.ones((3, 3), np.uint8)
    yellow = cv2.morphologyEx(yellow, cv2.MORPH_OPEN, kernel)
    white = cv2.morphologyEx(white, cv2.MORPH_OPEN, kernel)
    yellow[:top] = white[:top] = 0
    yellow, white = paint_regions(yellow, support), paint_regions(white, support)
    # Negative mapping evidence comes only from dark neutral road interiors.
    # Exclude raw paint before temporal filtering so a briefly lost highlight
    # cannot erase an existing map marking. Leave a margin around edges.
    clear = np.uint8((support > 0) & (hsv[:, :, 1] < 60)
                    & (hsv[:, :, 2] <= min(155, road_level+20))
                    & (yellow == 0) & (white == 0))*255
    clear = cv2.erode(clear, np.ones((9, 9), np.uint8), borderType=cv2.BORDER_CONSTANT, borderValue=0)
    rows, cols = np.where(clear[::8, ::8] > 0)
    clear_pixels = np.column_stack((cols*8, rows*8)).tolist()
    candidate_counts = [len(regions(yellow)), len(regions(white))]
    if history is not None:
        yellow, white = history.update(yellow, white, cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY))
    yellow_regions, white_regions = regions(yellow), regions(white)
    yellow_lines, white_lines = line_segments(yellow), line_segments(white)
    traces = []
    _, labels, stats, _ = cv2.connectedComponentsWithStats(yellow)
    for label in range(1, len(stats)):
        patch = np.uint8(labels == label)*255
        trace = yellow_curve(patch, top)
        if trace:
            points = np.array(trace)
            # Do not display a fitted curve that leaves the observed paint.
            valid = patch[points[:, 1], points[:, 0]] > 0
            indices = np.flatnonzero(valid)
            for run in np.split(indices, np.flatnonzero(np.diff(indices) > 1)+1):
                if len(run) >= 8:
                    candidate = points[run]
                    stroke = np.zeros_like(patch)
                    cv2.polylines(stroke, [candidate], False, 255, 1)
                    if np.all(patch[stroke > 0] > 0):
                        traces.append(candidate.tolist())
    curve = max(traces, key=len, default=[])
    bars = crossing_bars(white)
    overlay = bgr.copy()
    cv2.line(overlay, (0, top), (width-1, top), (180, 180, 180), 1)
    # Tint actual supported pixels. No Hough chords or doubled edge lines.
    for paint, color in ((yellow, (0, 220, 255)), (white, (255, 180, 0))):
        pixels = paint > 0
        overlay[pixels] = (.5*bgr[pixels] + .5*np.array(color)).astype(np.uint8)
        cv2.drawContours(overlay, [np.array(p) for p in regions(paint)], -1, color, 1)
    for trace in traces:
        cv2.polylines(overlay, [np.array(trace)], False, (0, 255, 0), 2)
    for box in bars:
        cv2.polylines(overlay, [np.array(box)], True, (255, 0, 255), 2)
    mask = np.zeros_like(bgr)
    mask[yellow > 0] = (0, 255, 255)
    mask[white > 0] = (255, 255, 255)
    observations = {
        "coordinate_system": "image_pixels", "image_size": [width, height],
        "yellow_segments": yellow_lines, "white_segments": white_lines,
        "yellow_regions": yellow_regions, "white_regions": white_regions,
        "yellow_curve": curve, "yellow_traces": traces,
        "crosswalk_candidate": bool(bars), "crosswalk_bars": bars,
        "road_support_fraction": float(np.count_nonzero(support)/(height*width)),
        "candidate_counts": candidate_counts,
        "clear_road_pixels": clear_pixels,
        "temporal_filter": history is not None,
    }
    return overlay, mask, observations


class CrossingHistory:
    def __init__(self):
        self.frames = deque(maxlen=5)

    def update(self, candidate):
        self.frames.append(bool(candidate))
        return bool(candidate and sum(self.frames) >= 3)

    def clear(self):
        self.frames.clear()
