"""Geometry checks for simulated visibility and stopping before crossings."""
from pathlib import Path
from types import SimpleNamespace, MethodType
from xml.etree import ElementTree
import math
import sys
import pytest
pytest.importorskip('rclpy')
pytest.importorskip('asl_tb3_msgs.msg')
from geometry_msgs.msg import Pose
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from sim_detector import SimDetector, stop_sign_sdf
from mission_rules import MissionRules, PERSON, PEDESTRIAN


def detector():
    pose=Pose();pose.orientation.w=1.
    params={'camera_horizontal_fov':1.22,'pedestrian_trigger_distance':1.05,
            'stop_detection_distance':.9,'rudolph_detection_distance':1.2}
    d=SimpleNamespace(pose=pose,traffic_course=True,walls=[],signs={},pending=set(),props={},
        original_sign=None,crossing=None,crossing_started=None,next_crossing_time=0.,
        crossings_seen=set(),crossings=[(1.,0.)],get_parameter=lambda k:SimpleNamespace(value=params[k]),
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=1000000000)))
    d.near=MethodType(SimDetector.near,d)
    d.can_see=MethodType(SimDetector.can_see,d)
    return d


def test_pedestrian_appears_with_braking_room_before_crosswalk():
    d=detector()
    assert PERSON in list(SimDetector.traffic_labels(d))
    rules=MissionRules();rules.add_detection(PERSON,1.);rules.update(1.)
    assert rules.state==PEDESTRIAN
    # Conservative 0.25 m/s, 0.25 s callback/actuation allowance and 0.5 m/s² braking.
    travel=.25*.25+.25**2/(2*.5)
    front_clearance=1.-travel-.125-.10  # footprint radius and crossing half-width
    assert front_clearance>.5


def test_rudolph_range_is_farther_but_still_requires_forward_view_and_clear_sight():
    d=detector()
    assert d.can_see((1.15,0),1.2)
    assert not d.can_see((1.25,0),1.2)
    assert not d.can_see((-1.,0),1.2)
    d.walls=[((.5,-1),(.5,1))]
    assert not d.can_see((1.15,0),1.2)


def test_stop_sign_red_face_fits_road_camera_at_detection_distance():
    visual=ElementTree.fromstring(stop_sign_sdf('test','file:///sign.obj',-math.pi/2)).find('./model/link/visual')
    pose=list(map(float,visual.findtext('pose').split()))
    scale=list(map(float,visual.findtext('./geometry/mesh/scale').split()))
    # Top and bottom of the source OBJ's octagonal red face (Y is up).
    heights=[y*scale[1]+pose[2] for y in (1.224504,1.817595)]
    vertical_half_fov=math.atan(math.tan(1.22/2)*480/640)
    angles=[math.atan2(z-.17,.9-.08)+.35 for z in heights]
    assert all(abs(angle)<vertical_half_fov for angle in angles)
    assert math.isclose(pose[5],-math.pi/2)
