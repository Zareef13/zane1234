"""Known ground points and camera motion validate projection without ROS."""
from pathlib import Path
import sys
import math
import numpy as np
import pytest
import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from semantic_road_map import (FreeSpace, ProjectionUnavailable, RoadEvidence,
    project_pixels, sample_regions, transform_matrix, transform_points)


K = {'width': 640, 'height': 480, 'k': [457., 0, 320, 0, 457., 240, 0, 0, 1],
     'd': [], 'distortion_model': 'plumb_bob'}


def camera(x=0., y=0., yaw=0.):
    rotation = np.array([[math.cos(.35), 0, math.sin(.35)], [0, 1, 0],
                         [-math.sin(.35), 0, math.cos(.35)]])
    optical = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    mount = np.eye(4)
    mount[:3, :3] = rotation @ optical
    mount[:3, 3] = [.08, 0, .17]
    return transform_matrix([x, y, 0], [0, 0, math.sin(yaw/2), math.cos(yaw/2)]) @ mount


def pixels(points, transform):
    p = transform_points(points, np.linalg.inv(transform))
    return p[:, :2]/p[:, 2:3]*457 + [320, 240]


def test_ground_projection_recovers_known_coordinates_with_rotated_robot():
    pose = camera(1., 2., math.pi/2)
    expected = np.array([[1.06, 2.65, 0.], [.9, 2.8, 0.]])
    result, valid = project_pixels(pixels(expected, pose), K, pose)
    assert list(valid) == [0, 1]
    assert np.allclose(result, expected, atol=1e-7)


def test_two_image_time_camera_poses_map_the_same_paint_to_the_same_place():
    expected = np.array([[.615, .045, 0.]])
    evidence = RoadEvidence()
    for i, dx in enumerate((0., .05, .1)):
        at_image = camera(dx)
        mapped, _ = project_pixels(pixels(expected, at_image), K, at_image)
        evidence.observe({'yellow': mapped}, 10+i*.125)
    result = evidence.snapshot(10.25)
    assert len(result['cells']) == 1
    assert result['cells'][0][3] == 3 and result['cells'][0][5]
    assert np.allclose(result['cells'][0][:2], expected[0, :2])


def test_horizon_out_of_image_and_distant_pixels_are_not_projected():
    transform = camera()
    distant = pixels([[5., 0, 0]], transform)[0]
    points, valid = project_pixels([[320, 0], [-1, 300], [700, 300], distant], K, transform)
    assert points.shape == (0, 3) and len(valid) == 0


def test_invalid_calibration_or_mount_fails_closed():
    with pytest.raises(ProjectionUnavailable):
        project_pixels([[320, 300]], dict(K, k=[0]*9), camera())
    with pytest.raises(ProjectionUnavailable):
        project_pixels([[320, 300]], dict(K, distortion_model='unknown'), camera())
    with pytest.raises(ProjectionUnavailable):
        project_pixels([[320, 300]], K, camera(), ground_z=.18)


def test_known_free_space_and_occlusion_filter():
    grid = np.zeros((12, 20), dtype=int)
    grid[5, 8] = 100  # wall between camera and far endpoint
    grid[8, 8] = -1
    free = FreeSpace(grid, .1, [-.5, -.5, 0])
    points = np.array([[.8, .05, 0], [.2, .05, 0], [.35, .35, 0]])
    assert list(free.visible(points, [0, .05, .17])) == [False, True, False]


def test_rotated_map_origin_indexes_occupancy_correctly():
    grid = np.full((3, 3), 100)
    grid[1, 0] = 0
    free = FreeSpace(grid, .1, [1, 2, math.pi/2])
    assert list(free.contains([[.85, 2.05], [.95, 2.15]])) == [True, False]


def test_many_pixels_one_frame_and_duplicate_messages_are_not_confirmation():
    evidence = RoadEvidence()
    point = np.tile([.615, .045, 0], (100, 1))
    assert evidence.observe({'white': point}, 10)
    assert not evidence.observe({'white': point}, 10)
    result = evidence.snapshot(10)
    assert result['cells'][0][3] == 1
    assert not result['cells'][0][5]
    assert result['observations'] == 1


def test_revisit_with_odom_drift_and_slam_correction_keeps_one_map_marking():
    evidence = RoadEvidence()
    expected = np.array([[.615, .045, 0.]])
    for t in (10., 10.125, 10.25):
        evidence.observe({'yellow': expected}, t)
    correction = transform_matrix([.18, -.12, 0], [0, 0, math.sin(.08), math.cos(.08)])
    physical_camera = camera(.05)
    drifted_odom_camera = np.linalg.inv(correction) @ physical_camera
    # The same physical pixels, but a different odometry origin on this pass.
    uv = pixels(expected, physical_camera)
    for t in (20., 20.125, 20.25):
        in_odom, _ = project_pixels(uv, K, drifted_odom_camera)
        evidence.observe({'yellow': transform_points(in_odom, correction)}, t)
    result = evidence.snapshot(20.25)
    assert len(result['cells']) == 1
    assert result['cells'][0][3] == 6
    assert np.allclose(result['cells'][0][:2], expected[0, :2], atol=.001)


def test_evidence_expires_is_bounded_and_clears():
    evidence = RoadEvidence(max_cells=5)
    evidence.observe({'yellow': [[i*.1, 0, 0] for i in range(20)]}, 10)
    assert len(evidence.cells) == 5
    assert not evidence.snapshot(19)['cells']
    for t in (20, 20.125, 20.25):
        evidence.observe({'white': [[.615, .045, 0]]}, t)
    assert evidence.snapshot(30)['confirmed_cells'] == 1
    assert not evidence.snapshot(621)['cells']
    evidence.clear()
    assert evidence.frames == 0 and evidence.last_stamp is None


def test_region_sampling_never_bridges_dashes():
    samples = sample_regions([[[20, 20], [30, 20], [30, 50], [20, 50]],
                              [[60, 20], [70, 20], [70, 50], [60, 50]]], [100, 100])
    assert len(samples) > 0
    assert not np.any((samples[:, 0] > 30) & (samples[:, 0] < 60))


def test_thin_paint_between_sampling_grid_lines_is_not_lost():
    samples = sample_regions([[[22, 22], [24, 22], [24, 44], [22, 44]]], [100, 100])
    assert len(samples) >= 4
    assert np.all((samples[:, 0] >= 22) & (samples[:, 0] <= 24))


def test_lens_distortion_is_removed_before_ground_projection():
    transform = camera()
    expected = np.array([[.6, .12, 0.], [.7, -.15, 0.]])
    local = transform_points(expected, np.linalg.inv(transform))
    distortion = [.12, -.03, .001, -.002, 0.]
    uv, _ = cv2.projectPoints(local, np.zeros(3), np.zeros(3), np.array(K['k']).reshape(3, 3), np.array(distortion))
    recovered, valid = project_pixels(uv.reshape(-1, 2), dict(K, d=distortion), transform)
    assert len(valid) == 2
    assert np.allclose(recovered, expected, atol=1e-5)


def test_revisit_matches_small_jitter_across_cell_boundary_once_per_frame():
    evidence = RoadEvidence()
    for t in (10., 10.125, 10.25):
        evidence.observe({'yellow': [[.619, .029, 0]]}, t)
    for t in (20., 20.125, 20.25):
        evidence.observe({'yellow': np.tile([.625, .051, 0], (80, 1))}, t)
    cells = evidence.snapshot(20.25)['cells']
    assert len(cells) == 1 and cells[0][3] == 6


def test_nearby_separate_lines_dashes_and_colors_stay_separate_on_return():
    evidence = RoadEvidence()
    points = [[.60, .01, 0], [.60, .12, 0], [.78, .01, 0]]
    for t in (10., 10.125, 10.25, 20., 20.125, 20.25):
        jitter = .012 if t >= 20 else 0
        evidence.observe({'yellow': np.array(points)+[0,jitter,0],
                          'white': [[.60, .01+jitter, 0]]}, t)
    cells = evidence.snapshot(20.25)['cells']
    assert len(cells) == 4
    assert sum(c[2] == 'yellow' for c in cells) == 3
    assert all(c[3] == 6 for c in cells)


def test_only_repeated_clear_asphalt_retires_old_ghosts():
    evidence = RoadEvidence()
    old = [[.60, .10, 0]]
    for t in (10., 10.125, 10.25):
        evidence.observe({'yellow': old}, t)
    # Missing detections / an obscured view are not negative evidence.
    for t in (20., 20.25, 20.50, 20.75):
        evidence.observe({}, t)
    assert evidence.snapshot(20.75)['confirmed_cells'] == 1
    # One clear frame does not erase a marking either.
    evidence.observe({}, 21., clear_points=old)
    assert evidence.snapshot(21.)['confirmed_cells'] == 1
    for t in (21.25, 21.5, 21.75):
        evidence.observe({}, t, clear_points=old)
    assert evidence.snapshot(21.75)['cells'] == []
    assert evidence.snapshot(21.75)['retired_cells'] == 1


def test_visible_paint_protects_neighboring_cells_from_negative_evidence():
    evidence = RoadEvidence()
    point = [[.6,.1,0]]
    for t in (10.,10.25,10.5,11.,11.25,11.5,11.75):
        evidence.observe({'yellow': point}, t, clear_points=point)
    assert evidence.snapshot(11.75)['confirmed_cells'] == 1
    assert evidence.snapshot(11.75)['retired_cells'] == 0


def test_opposite_view_registers_shifted_dashes_without_mixing_lanes():
    evidence = RoadEvidence()
    paint = np.array([[x, .1, 0] for start in (.4,.65,.9)
                      for x in np.linspace(start, start+.10, 8)])
    for t in (10.,10.25,10.5):
        evidence.observe({'yellow':paint}, t, view_angle=0.)
    count = len(evidence.cells)
    for t in (20.,20.25,20.5):
        evidence.observe({'yellow':paint+[0,.08,0]}, t, view_angle=math.pi)
    result=evidence.snapshot(20.5)
    assert result['registered_views'] == 3
    assert len(result['cells']) == count
    assert max(abs(c[1]-.1) for c in result['cells']) < .01
    assert not any(.51 < c[0] < .64 for c in result['cells'])


def test_other_lane_is_not_registered_onto_existing_lane():
    evidence = RoadEvidence()
    paint = np.array([[x, .1, 0] for x in np.linspace(.4,1.,30)])
    for t in (10.,10.25,10.5):
        evidence.observe({'yellow':paint}, t, view_angle=0.)
    for t in (20.,20.25,20.5):
        evidence.observe({'yellow':paint+[0,.27,0]}, t, view_angle=math.pi)
    result=evidence.snapshot(20.5)
    assert result['registered_views']==0
    assert any(c[1]>.35 and c[5] for c in result['cells'])
    assert any(c[1]<.12 and c[5] for c in result['cells'])


def test_ambiguous_single_dash_from_opposite_view_waits_for_more_evidence():
    evidence=RoadEvidence()
    paint=np.array([[x,.1,0] for x in np.linspace(.4,.5,10)])
    for t in (10.,10.25,10.5):
        evidence.observe({'yellow':paint},t,view_angle=0.)
    count=len(evidence.cells)
    for t in (20.,20.25,20.5,20.75):
        evidence.observe({'yellow':paint+[0,.08,0]},t,clear_points=paint,view_angle=math.pi)
    result=evidence.snapshot(20.75)
    assert len(evidence.cells)==count
    assert result['deferred_points']>0 and result['retired_cells']==0
