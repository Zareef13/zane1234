"""Perception regressions use synthetic pixels, without arena coordinates."""

from pathlib import Path
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from road_markings import CrossingHistory, PaintHistory, detect_markings


def floor():
    return np.full((480, 640, 3), 65, np.uint8)


def test_blank_floor_and_paint_above_roi_do_not_create_markings():
    frame = floor()
    cv2.line(frame, (30, 100), (610, 100), (0, 220, 220), 12)
    _, mask, result = detect_markings(frame)
    assert not np.any(mask)
    assert not result["yellow_segments"]
    assert not result["white_segments"]
    assert not result["crosswalk_candidate"]


def test_curved_yellow_paint_is_tracked_in_image_coordinates():
    frame = floor()
    y = np.arange(240, 465)
    x = 285 + .0015*(y-330)**2
    cv2.polylines(frame, [np.column_stack((x, y)).astype(int)], False, (0, 210, 225), 9)
    _, _, result = detect_markings(frame)
    assert result["yellow_segments"]
    curve = np.array(result["yellow_curve"])
    assert len(curve) > 0
    expected = 285 + .0015*(curve[:, 1]-330)**2
    assert np.max(np.abs(expected-curve[:, 0])) < 12
    assert not result["crosswalk_candidate"]


def test_repeated_white_bars_are_candidates_but_one_line_is_not():
    frame = floor()
    cv2.rectangle(frame, (210, 260), (410, 272), (220, 220, 220), -1)
    assert not detect_markings(frame)[2]["crosswalk_candidate"]
    for y in (295, 330, 365, 400):
        cv2.rectangle(frame, (210, y), (410, y+12), (220, 220, 220), -1)
    result = detect_markings(frame)[2]
    assert result["white_segments"]
    assert result["crosswalk_candidate"]
    assert len(result["crosswalk_bars"]) >= 3


def test_vertical_fence_pickets_do_not_count_as_a_crosswalk():
    frame = floor()
    for x in range(220, 420, 35):
        cv2.rectangle(frame, (x, 280), (x+10, 440), (220, 220, 220), -1)
    assert not detect_markings(frame)[2]["crosswalk_candidate"]


def test_short_longitudinal_zebra_stripes_are_candidates():
    frame = floor()
    for x in range(220, 420, 35):
        cv2.rectangle(frame, (x, 320), (x+16, 390), (220, 220, 220), -1)
    assert detect_markings(frame)[2]["crosswalk_candidate"]


def test_crossing_history_requires_repetition_and_clears_on_loss():
    history = CrossingHistory()
    assert not history.update(True)
    assert not history.update(True)
    assert history.update(True)
    assert not history.update(False)
    history.clear()
    assert not history.update(True)


def test_shadowed_white_paint_is_kept_on_dark_road():
    frame = floor()
    cv2.rectangle(frame, (200, 300), (400, 310), (120, 120, 120), -1)
    _, mask, result = detect_markings(frame)
    assert result["white_regions"]
    assert np.all(mask[305, 250] == 255)


def test_wall_and_plant_colors_are_rejected_but_road_paint_survives():
    frame = floor()
    frame[:, 410:] = (175, 175, 175)
    cv2.rectangle(frame, (450, 230), (470, 450), (240, 240, 240), -1)
    cv2.rectangle(frame, (500, 230), (520, 450), (0, 210, 225), -1)
    cv2.rectangle(frame, (200, 260), (212, 450), (0, 210, 225), -1)
    _, mask, result = detect_markings(frame)
    assert not np.any(mask[:, 410:])
    assert result["yellow_regions"]


def test_dashes_have_no_highlight_or_curve_in_unpainted_gaps():
    frame = floor()
    for y in (210, 290, 370):
        cv2.rectangle(frame, (300, y), (312, y+40), (0, 210, 225), -1)
    _, mask, result = detect_markings(frame)
    assert len(result["yellow_regions"]) == 3
    assert not np.any(mask[255:285])
    assert not result["yellow_curve"]


def test_temporal_filter_rejects_flash_and_large_jump_without_ghosts():
    history = PaintHistory()
    frame = floor()
    cv2.rectangle(frame, (240, 260), (252, 440), (0, 210, 225), -1)
    assert not detect_markings(frame, history=history)[2]["yellow_regions"]
    assert detect_markings(frame, history=history)[2]["yellow_regions"]
    shifted = np.roll(frame, 5, axis=1)
    assert detect_markings(shifted, history=history)[2]["yellow_regions"]
    assert not detect_markings(np.roll(frame, 180, axis=1), history=history)[2]["yellow_regions"]
    assert not np.any(detect_markings(floor(), history=history)[1])
    history.clear()
    assert not detect_markings(frame, history=history)[2]["yellow_regions"]


def test_no_road_evidence_means_no_paint_highlight():
    frame = np.full((480, 640, 3), 190, np.uint8)
    cv2.line(frame, (200, 250), (250, 450), (0, 210, 225), 15)
    assert not np.any(detect_markings(frame)[1])


def test_gazebo_camera_retains_dashes_without_highlighting_fence():
    frame = cv2.imread(str(Path(__file__).resolve().parents[2] / "docs/road_camera.jpg"))
    assert frame is not None
    _, mask, result = detect_markings(frame)
    assert len(result["yellow_regions"]) >= 2
    # Interior of the visible fence, excluding its ambiguous ground boundary.
    assert not np.any(mask[200:270, 430:620])
    assert np.any(mask[255:280, 55:75])


def test_camera_motion_preserves_confirmed_paint_without_old_pixels():
    frame = cv2.imread(str(Path(__file__).resolve().parents[2] / "docs/road_camera.jpg"))
    history = PaintHistory()
    detect_markings(frame, history=history)
    transform = np.float32([[1, 0, 42], [0, 1, 0]])
    moved = cv2.warpAffine(frame, transform, (640, 480), borderMode=cv2.BORDER_REPLICATE)
    _, tracked, result = detect_markings(moved, history=history)
    _, current, _ = detect_markings(moved)
    assert result["yellow_regions"]
    assert np.any(tracked[255:280, 97:117])
    assert not np.any(np.any(tracked > 0, axis=2) & ~np.any(current > 0, axis=2))


def test_clear_road_evidence_excludes_paint_wall_and_temporarily_unconfirmed_paint():
    frame = floor()
    frame[:, 450:] = (190, 190, 190)
    cv2.rectangle(frame, (260, 250), (280, 450), (0, 210, 225), -1)
    cv2.rectangle(frame, (330, 250), (350, 450), (220, 220, 220), -1)
    history = PaintHistory()
    result = detect_markings(frame, history=history)[2]
    points = np.array(result['clear_road_pixels'])
    assert len(points) > 0
    assert np.all(points[:, 0] < 450)
    assert not np.any((points[:, 0] >= 255) & (points[:, 0] <= 285)
                     & (points[:, 1] >= 245) & (points[:, 1] <= 455))
    assert not np.any((points[:, 0] >= 325) & (points[:, 0] <= 355)
                     & (points[:, 1] >= 245) & (points[:, 1] <= 455))
    assert not result['yellow_regions']  # First frame is not confirmed yet.
