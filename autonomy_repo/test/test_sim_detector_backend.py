"""Ensure scene-only operation cannot leak geometry-based detector labels."""
import sys
from pathlib import Path
from types import SimpleNamespace
from xml.etree import ElementTree
import pytest

pytest.importorskip('rclpy')
pytest.importorskip('asl_tb3_msgs.msg')
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from sim_detector import SimDetector, PERSON, STOP


def fake_scene(publish):
    values={'visible_classes':[STOP,PERSON],'visible_class':'','target_classes':[STOP,PERSON],
            'target_class':STOP,'confidence':.95,'threshold':.5}
    messages=[];scene_updates=[]
    fake=SimpleNamespace(
        get_parameter=lambda name:SimpleNamespace(value=values[name]),
        get_parameter_or=lambda name:SimpleNamespace(value=values[name]),
        traffic_course=False,auto_stop_sign=False,localized=False,gazebo_props=True,
        publish_detections=publish,
        update_props=lambda labels:scene_updates.append(set(labels)),
        visible_props=lambda:iter([PERSON]),
        bool_pub=SimpleNamespace(publish=lambda msg:messages.append(msg)),
        class_pub=SimpleNamespace(publish=lambda msg:messages.append(msg)))
    return fake,messages,scene_updates


def test_scene_only_keeps_prop_updates_but_publishes_no_fake_detections():
    fake,messages,updates=fake_scene(False)
    SimDetector.publish_frame(fake)
    assert updates==[{STOP,PERSON}]
    assert messages==[]


def test_geometric_rehearsal_still_emits_configured_labels():
    fake,messages,updates=fake_scene(True)
    SimDetector.publish_frame(fake)
    assert updates==[{STOP,PERSON}]
    assert messages[0].data is True
    assert {msg.data for msg in messages[1:]}=={STOP,PERSON}


def test_imported_prop_gets_the_entity_name_used_for_later_removal():
    requests=[]
    def submit(request):
        requests.append(request)
        return SimpleNamespace(add_done_callback=lambda callback:None)
    scene=SimpleNamespace(spawn=SimpleNamespace(is_ready=True,
        service_is_ready=lambda:True,call_async=submit),pending=set())
    SimDetector.place_prop(scene,PERSON,'demo_pedestrian',(.7,3.28),
        "<sdf version='1.8'><model name='photo_card'><static>true</static><link name='card'/></model></sdf>")
    factory=requests[0].entity_factory
    model=ElementTree.fromstring(factory.sdf).find('model')
    assert factory.name==model.attrib['name']=='demo_pedestrian'
    assert model.find('link').attrib['name']=='card'
    assert factory.pose.position.x==.7
    assert factory.pose.position.y==3.28
