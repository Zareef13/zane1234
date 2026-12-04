#!/usr/bin/env python3
"""Replay one image through the real driver detector and mission manager.

Uses isolated ROS domain 194 / localhost, wall time, and no navigator or base.
A held still image is a pipeline check, not validation of real-world recall.
"""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import sys
import time


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('image',type=Path)
    parser.add_argument('--driver',type=Path,default=Path(__file__).resolve().parents[3]/'asl-tb3-driver/scripts/detector.py')
    parser.add_argument('--hold',type=float,default=12.)
    parser.add_argument('--clear',type=float,default=7.)
    parser.add_argument('--fps',type=float,default=5.)
    parser.add_argument('--expect-state',choices=['stop_sign','pedestrian','done'])
    parser.add_argument('--output',type=Path,default=Path('/tmp/hardware-vision-replay.json'))
    args=parser.parse_args()
    if not args.driver.is_file():parser.error(f'Detector source not found: {args.driver}; specify --driver')
    if args.hold<=0 or args.clear<0 or not 0<args.fps<=30:parser.error('Invalid hold, clear, or fps')
    os.environ['ROS_DOMAIN_ID']='194'
    os.environ['ROS_LOCALHOST_ONLY']='1'
    import torch
    torch.set_num_threads(2)
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile,DurabilityPolicy
    from sensor_msgs.msg import Image
    from std_msgs.msg import String,Bool
    from PIL import Image as PILImage,ImageOps
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
    from mission_manager import MissionManager
    spec=importlib.util.spec_from_file_location('actual_robot_detector',args.driver)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    picture=ImageOps.exif_transpose(PILImage.open(args.image)).convert('RGB')
    picture.thumbnail((640,480))
    blank=PILImage.new('RGB',picture.size,(65,65,65))
    rclpy.init()
    detector=module.MobileNetDetector()
    detector.set_parameters([Parameter('target_classes',value=['stop sign','person','teddy bear']),
                             Parameter('threshold',value=.5),Parameter('republish_img',value=False)])
    mission=MissionManager()
    mission.set_parameters([Parameter('configure_detector',value=False),Parameter('celebration_duration',value=0.)])
    monitor=rclpy.create_node('hardware_vision_replay')
    pub=monitor.create_publisher(Image,'/image',1)
    records=[];start=time.monotonic();started=None
    def event(kind,value):
        records.append({'t':round(time.monotonic()-start,3),'kind':kind,'value':value})
    latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    monitor.create_subscription(String,'/detector_class',lambda m:event('detection',m.data),10)
    monitor.create_subscription(String,'/mission_state',lambda m:event('state',m.data),latched)
    monitor.create_subscription(Bool,'/pause_navigation',lambda m:event('paused',m.data),latched)
    def publish():
        nonlocal started
        if not pub.get_subscription_count():return
        if started is None:started=time.monotonic();event('camera_started',True)
        current=picture if time.monotonic()-started<args.hold else blank
        msg=Image();msg.header.stamp=monitor.get_clock().now().to_msg();msg.header.frame_id='replay_camera'
        msg.width,msg.height=current.size;msg.encoding='rgb8';msg.step=msg.width*3;msg.data=current.tobytes()
        pub.publish(msg)
    timer=monitor.create_timer(1/args.fps,publish)
    executor=MultiThreadedExecutor(num_threads=3)
    for node in (detector,mission,monitor):executor.add_node(node)
    try:
        deadline=time.monotonic()+args.hold+args.clear+15
        while time.monotonic()<deadline:
            executor.spin_once(timeout_sec=.1)
            if started is not None and time.monotonic()-started>=args.hold+args.clear:break
    finally:
        monitor.destroy_timer(timer)
        executor.shutdown()
        for node in (detector,mission,monitor):node.destroy_node()
        rclpy.try_shutdown()
    labels=[r for r in records if r['kind']=='detection']
    changes=[]
    for r in records:
        if r['kind']=='state' and (not changes or r['value']!=changes[-1]['value']):changes.append(r)
    summary={'image':str(args.image.resolve()),'driver':str(args.driver.resolve()),
             'domain':194,'threshold':.5,'hold_seconds':args.hold,'states':changes,
             'detections':len(labels),'stop_detected':any(r['value']=='stop sign' for r in labels),
             'stop_state_observed':any(r['value']=='stop_sign' for r in changes),
             'limits':'Still-image ROS replay on this CPU; no robot motion or real-prop/camera validation.',
             'events':records}
    if args.expect_state:
        summary['expected_state']=args.expect_state
        summary['passed']=any(r['value']==args.expect_state for r in changes)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps({k:v for k,v in summary.items() if k!='events'},indent=2),flush=True)
    print(f'Saved {args.output}',flush=True)
    if args.expect_state and not summary['passed']:
        raise SystemExit(2)


if __name__=='__main__':main()
