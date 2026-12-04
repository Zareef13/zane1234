#!/usr/bin/env python3
"""Render controlled props in Gazebo and observe actual detector + mission logic.

Run against mobilenet_sim_test.launch.py on isolated ROS domain 96. No velocity
commands are published. Classification failures are saved and return exit 2;
infrastructure errors return exit 1. This does not certify physical clearance.
"""
import argparse
from collections import OrderedDict
import json
import html
import math
import os
from pathlib import Path
import sys
import time
from xml.etree import ElementTree


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--pedestrian-sdf',type=Path,default=Path(__file__).resolve().parents[1]/'worlds/pedestrian/model.sdf',help='Defaults to the bundled 30 cm 3D humanoid toy')
    p.add_argument('--rudolph-sdf',type=Path,help='Optional photo/model of the actual reindeer plush; no synthetic teddy-bear labels')
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--frames',type=int,default=4)
    p.add_argument('--quick',action='store_true')
    p.add_argument('--cases',nargs='+',help='Run only the named scenarios, for a focused rerun')
    p.add_argument('--behavior-checks',action='store_true',help='Also wait for stop hold and pedestrian removal/resume in near cases')
    args=p.parse_args()
    if args.frames<2:p.error('frames must be at least 2')
    prop=args.pedestrian_sdf.resolve().read_text()
    rudolph_prop=args.rudolph_sdf.resolve().read_text() if args.rudolph_sdf else None
    os.environ['ROS_DOMAIN_ID']='96';os.environ['ROS_LOCALHOST_ONLY']='1'
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from sensor_msgs.msg import Image
    from std_msgs.msg import String,Bool
    from ros_gz_interfaces.msg import Entity
    from ros_gz_interfaces.srv import SpawnEntity,DeleteEntity
    from ament_index_python.packages import get_package_share_directory
    from cv_bridge import CvBridge
    import cv2
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
    from sim_detector import stop_sign_sdf
    from mission_manager import MissionManager

    rclpy.init(args=['--ros-args','-p','use_sim_time:=true'])
    node=rclpy.create_node('gazebo_mobilenet_check')
    node.set_parameters([Parameter('use_sim_time',value=True)])
    executor=SingleThreadedExecutor();executor.add_node(node)
    bridge=CvBridge();frames=OrderedDict();metrics=[];events=[];created=set();mission=None
    def stamp(msg):return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
    def on_image(msg):
        frames[stamp(msg)]=msg
        while len(frames)>48:frames.popitem(last=False)
    def on_metrics(msg):
        data=json.loads(msg.data);data['received_wall']=time.monotonic();metrics.append(data)
    def event(kind,value):events.append({'sim_ns':node.get_clock().now().nanoseconds,'wall':time.monotonic(),'kind':kind,'value':value})
    node.create_subscription(Image,'/image',on_image,qos_profile_sensor_data)
    node.create_subscription(String,'/detector_metrics',on_metrics,10)
    latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String,'/mission_state',lambda m:event('state',m.data),latched)
    node.create_subscription(Bool,'/pause_navigation',lambda m:event('paused',m.data),latched)
    node.create_subscription(String,'/detector_class',lambda m:event('label',m.data),10)
    spawn=node.create_client(SpawnEntity,'/world/default/create')
    remove=node.create_client(DeleteEntity,'/world/default/remove')
    def wait(predicate,timeout=40):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            executor.spin_once(timeout_sec=.05)
            if predicate():return True
        return False
    def call(client,request):
        f=client.call_async(request)
        if not wait(f.done,20) or f.exception() or not f.result().success:
            raise RuntimeError(f'Gazebo service failed: {client.srv_name}')
    def clear():
        for name in tuple(created):
            call(remove,DeleteEntity.Request(entity=Entity(name=name,type=Entity.MODEL)))
            created.remove(name)
    def add(name,sdf,x,y,yaw=0):
        tree=ElementTree.fromstring(sdf)
        tree.find('model').set('name',name)
        req=SpawnEntity.Request();req.entity_factory.name=name;req.entity_factory.sdf=ElementTree.tostring(tree,encoding='unicode')
        pose=req.entity_factory.pose;pose.position.x=float(x);pose.position.y=float(y)
        pose.orientation.z=math.sin(yaw/2);pose.orientation.w=math.cos(yaw/2)
        call(spawn,req);created.add(name)
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    # Dedicated stationary launch uses the clear straight lane, not the normal
    # demo start, whose forward sightline enters a curved planting bed.
    x0,y0=.70,3.28
    mesh=(Path(get_package_share_directory('asl_tb3_sim'))/'worlds/stop_sign/stopsign.obj').as_uri()
    cases=[('empty_before',None,0,0,None),
           ('stop_near','stop sign',.45,0,None),('stop_mid','stop sign',.9,0,None),
           ('stop_far','stop sign',1.4,0,None),('stop_slanted','stop sign',.9,45,None),
           ('person_near','person',.45,0,None),('person_mid','person',.9,0,None),
           ('person_far','person',1.4,0,None),('person_slanted','person',.9,45,None),
           ('person_oblique','person',.9,70,None),
           ('person_legs','person',.6,0,'upper'),('person_partial','person',.9,0,'side'),
           ('empty_after',None,0,0,None)]
    if args.quick:cases=[cases[0],cases[1],cases[5],cases[-1]]
    if rudolph_prop:
        cases[-1:-1]=[('rudolph_near','teddy bear',.6,0,None),
                      ('rudolph_far','teddy bear',1.2,0,None),
                      ('rudolph_slanted','teddy bear',.9,45,None)]
    if args.cases:
        unknown=set(args.cases)-{case[0] for case in cases}
        if unknown:p.error(f'Unknown or unavailable scenarios: {sorted(unknown)}')
        cases=[case for case in cases if case[0] in args.cases]
    report={'backend':'actual robot detector on live Gazebo images','domain':96,
            'robot_origin':[x0,y0],'camera_offset_x_m':.08,
            'pedestrian_sdf':str(args.pedestrian_sdf.resolve()),'cases':[],
            'limits':'Stationary simulated camera and supplied pedestrian asset; no navigator or motor-command test, no exact toy reconstruction, no real hardware distance validation.'}
    def save():
        (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
        cards=[]
        for case in report['cases']:
            images=sorted((out/case['name']).glob('*.jpg'))
            preview=''.join(f'<a href="{im.relative_to(out)}"><img src="{im.relative_to(out)}"></a>' for im in images[:1])
            cards.append(f'<article><h2>{html.escape(case["name"])}</h2>{preview}<p>'
                         f'{case["matching_frames"]}/{case["inference_frames"]} matching frames; '
                         f'mission reacted: {case["expected_state_seen"]}; passed: {case["passed"]}</p>'
                         f'<p>States: {html.escape(str([s["value"] for s in case["states"]]))}</p></article>')
        (out/'index.html').write_text('<!doctype html><meta charset="utf-8"><title>Gazebo MobileNet test</title>'
            '<style>body{font:16px sans-serif;margin:24px;background:#eee}main{display:grid;grid-template-columns:repeat(auto-fit,minmax(320px,1fr));gap:18px}article{background:white;padding:14px}img{width:100%}</style>'
            '<h1>Live Gazebo camera → real MobileNet → mission manager</h1><p>'+html.escape(report['limits'])+'</p>'
            '<p>'+html.escape(report.get('infrastructure_error',''))+'</p><main>'+''.join(cards)+'</main>')
    try:
        if not wait(lambda:spawn.service_is_ready() and remove.service_is_ready() and frames and metrics,90):
            raise RuntimeError('Missing Gazebo services, camera frames, or real detector metrics')
        nodes={name for name,_ in node.get_node_names_and_namespaces()}
        if 'vision_test_scene_bridge' not in nodes or 'mission_manager' in nodes:
            raise RuntimeError('Use the stationary mobilenet_sim_test launch without an existing mission manager')
        pubs=node.get_publishers_info_by_topic('/detector_class')
        if len(pubs)!=1 or pubs[0].node_name!='mobilenet_detector':
            raise RuntimeError(f'Expected exactly one real detector publisher, got {[p.node_name for p in pubs]}')
        if node.get_publishers_info_by_topic('/cmd_vel'):
            raise RuntimeError('A velocity publisher is active; this harness requires the stationary test launch')
        report['detector_publisher']=pubs[0].node_name
        for name,label,distance,yaw,occlusion in cases:
            print(f'Staging {name}',flush=True)
            if mission is not None:
                executor.remove_node(mission);mission.destroy_node();mission=None
            clear()
            if label:
                x=x0+.08+distance
                sdf=stop_sign_sdf('vision_test_prop',mesh,-math.pi/2) if label=='stop sign' else rudolph_prop if label=='teddy bear' else prop
                add('vision_test_'+name,sdf,x,y0,math.radians(yaw))
                if occlusion:
                    # Upper block leaves only the bottom 12 cm; side block covers
                    # a portion of the nominal 30 cm high photographic stand-in.
                    z,height,width,dy=(.245,.25,.20,0) if occlusion=='upper' else (.15,.30,.05,.045)
                    block=f"<sdf version='1.8'><model name='vision_test_occluder'><static>true</static><link name='block'><visual name='block'><pose>0 0 {z} 0 0 0</pose><geometry><box><size>.02 {width} {height}</size></box></geometry><material><ambient>.25 .25 .25 1</ambient><diffuse>.25 .25 .25 1</diffuse></material></visual></link></model></sdf>"
                    add('vision_occluder_'+name,block,x-.035,y0+dy)
            barrier=max(frames)+500_000_000
            if not wait(lambda:sum(m['image_stamp_ns']>=barrier for m in metrics[-10:])>=2,40):
                raise RuntimeError(f'No fresh rendered inference after staging {name}')
            mission=MissionManager()
            mission.set_parameters([Parameter('use_sim_time',value=True),Parameter('configure_detector',value=False),Parameter('celebration_duration',value=0.)])
            executor.add_node(mission)
            events.clear();start=len(metrics);started=time.monotonic();saved=set()
            case_dir=out/name;case_dir.mkdir(exist_ok=True)
            while time.monotonic()-started<40:
                executor.spin_once(timeout_sec=.05)
                for m in metrics[start:]:
                    key=m['image_stamp_ns']
                    if key in frames and key not in saved:
                        cv2.imwrite(str(case_dir/f'{key}.jpg'),bridge.imgmsg_to_cv2(frames[key],'bgr8'))
                        saved.add(key)
                if len(metrics)-start>=max(args.frames,8 if label=='teddy bear' else 0) and time.monotonic()-started>=6:break
            observed=metrics[start:]
            if len(observed)<args.frames:raise RuntimeError(f'Insufficient actual inference frames in {name}')
            states=[]
            for e in events:
                if e['kind']=='state' and (not states or states[-1]['value']!=e['value']):states.append(e.copy())
            expected_labels={label} if label else set()
            hits=sum(set(m['accepted_labels'])==expected_labels for m in observed)
            expected_state={'person':'pedestrian','stop sign':'stop_sign','teddy bear':'done',None:'exploring'}[label]
            reacted=any(e['value']==expected_state for e in states)
            row={'name':name,'expected_label':label,'camera_forward_distance_m':distance if label else None,
                 'yaw_deg':yaw,'occlusion':occlusion,'inference_frames':len(observed),'matching_frames':hits,
                 'unexpected_label_frames':sum(bool(set(m['accepted_labels'])-expected_labels) for m in observed),
                 'recognition_pass':hits/len(observed)>=.75,'expected_state_seen':reacted,
                 'states':states,'pause_observed':any(e['kind']=='paused' and e['value'] for e in events),
                 'frames':observed,'events':list(events),'saved_images':len(saved)}
            row['passed']=row['recognition_pass'] and reacted
            if args.behavior_checks and name=='stop_near' and reacted:
                stop_started=mission.rules._stop_started
                resumed=wait(lambda:mission.rules.state=='exploring',90)
                elapsed=(node.get_clock().now().nanoseconds/1e9-stop_started) if stop_started is not None else None
                row['hold_check']={'resumed_with_sign_still_present':resumed,'elapsed_sim_seconds':elapsed,
                                   'passed':resumed and elapsed is not None and elapsed>=5.5}
                row['passed'] &= row['hold_check']['passed']
            if args.behavior_checks and name=='person_near' and reacted:
                visible_start=node.get_clock().now().nanoseconds
                held=True
                def held_long_enough():
                    nonlocal held
                    held &= mission.rules.state=='pedestrian'
                    return node.get_clock().now().nanoseconds-visible_start>=3_500_000_000
                observed_hold=wait(held_long_enough,90)
                clear()
                resumed=wait(lambda:mission.rules.state=='exploring',90)
                last_seen=mission.rules._last_seen['person']
                clear_seconds=node.get_clock().now().nanoseconds/1e9-last_seen if last_seen is not None else None
                row['pedestrian_check']={'held_while_present':held and observed_hold,'resumed_after_removal':resumed,
                    'clear_sim_seconds':clear_seconds,'passed':held and observed_hold and resumed and clear_seconds is not None and clear_seconds>=3.0}
                row['passed'] &= row['pedestrian_check']['passed']
            report['cases'].append(row);save()
            print(f'{name}: {hits}/{len(observed)} matching frames; states={[e["value"] for e in states]}; passed={row["passed"]}',flush=True)
        report['passed']=all(c['passed'] for c in report['cases']);save()
    except Exception as exc:
        report['infrastructure_error']=str(exc)
        report['recent_metrics']=metrics[-5:]
        report['last_camera_stamp_ns']=max(frames,default=None)
        report['last_sim_ns']=node.get_clock().now().nanoseconds
        save()
        raise
    finally:
        if mission is not None:
            executor.remove_node(mission);mission.destroy_node()
        if rclpy.ok():
            try:
                clear()
            except RuntimeError as exc:
                print(f'Cleanup failed: {exc}; restart the stationary launch before rerunning',file=sys.stderr)
        executor.remove_node(node);executor.shutdown();node.destroy_node();rclpy.try_shutdown()
    print(f'Saved {out}/report.json',flush=True)
    if not report['passed']:raise SystemExit(2)


if __name__=='__main__':main()
