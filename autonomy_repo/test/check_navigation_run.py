#!/usr/bin/env python3
"""Read-only Gazebo navigation audit; requires an isolated ROS_DOMAIN_ID=197.

Records actual /sim/pose, map coverage, goals and sampled chassis-to-wall gaps.
Wall boundaries are sampled at <= 5 mm. Gaps are approximate 2D geometry checks,
not contact-sensor measurements. Never injects robot poses or velocity commands.
"""
import argparse
import json
import math
import os
from pathlib import Path
import sys
import time
from xml.etree import ElementTree as ET

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Bool
from asl_tb3_msgs.msg import TurtleBotState

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from scan_guard import footprint_distance


def boundary_samples(world):
    points = []
    for wall in ET.parse(world).findall('./world/model'):
        if not wall.get('name', '').startswith('wall_'):
            continue
        x,y,_,_,_,yaw = map(float, wall.findtext('pose').split())
        length,width,_ = map(float,wall.findtext('./link/collision/geometry/box/size').split())
        a=np.linspace(-length/2,length/2,max(2,math.ceil(length/.005)+1))
        b=np.linspace(-width/2,width/2,max(2,math.ceil(width/.005)+1))
        local=np.vstack((np.column_stack((a,np.full_like(a,width/2))),
                         np.column_stack((a,np.full_like(a,-width/2))),
                         np.column_stack((np.full_like(b,length/2),b)),
                         np.column_stack((np.full_like(b,-length/2),b))))
        c,s=math.cos(yaw),math.sin(yaw)
        points.append(local@np.array([[c,s],[-s,c]])+(x,y))
    return np.vstack(points)


class Audit(Node):
    def __init__(self, world):
        super().__init__('navigation_audit', parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.walls=boundary_samples(world)
        self.last=None; self.start=None; self.anchor=None; self.anchor_time=None
        self.distance=0.; self.min_gap=float('inf'); self.max_stall=0.
        self.goals=0; self.reached=0; self.failed=0; self.done=False; self.paused=False
        self.map_cells=0; self.samples=[]; self.last_record=-1.; self.command=(0.,0.)
        self.last_pose_wall=None; self.collision_samples=0
        latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseStamped,'/sim/pose',self.pose,qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid,'/map',self.map,latched)
        self.create_subscription(TurtleBotState,'/cmd_nav',self.goal,10)
        self.create_subscription(Bool,'/nav_success',self.result,10)
        self.create_subscription(Bool,'/exploration_complete',self.complete,latched)
        self.create_subscription(Bool,'/pause_navigation',self.pause,latched)
        self.create_subscription(Twist,'/cmd_vel',self.cmd,10)
    def now(self): return self.get_clock().now().nanoseconds*1e-9
    def goal(self,m): self.goals+=1
    def result(self,m):
        if m.data:self.reached+=1
        else:self.failed+=1
    def complete(self,m): self.done=m.data
    def pause(self,m): self.paused=m.data
    def cmd(self,m): self.command=(m.linear.x,m.angular.z)
    def map(self,m): self.map_cells=sum(v>=0 for v in m.data)
    def pose(self,m):
        now=self.now(); p=m.pose.position; q=m.pose.orientation
        xy=np.array([p.x,p.y]); yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        if self.start is None:
            self.start=now;self.anchor=xy;self.anchor_time=now
        if self.last is not None:self.distance+=float(np.linalg.norm(xy-self.last))
        self.last=xy;self.last_pose_wall=time.monotonic()
        if self.paused or self.done or np.linalg.norm(xy-self.anchor)>=.10:
            self.anchor=xy;self.anchor_time=now
        self.max_stall=max(self.max_stall,now-self.anchor_time)
        if now-self.last_record<.2:return
        self.last_record=now
        c,s=math.cos(yaw),math.sin(yaw)
        body=(self.walls-xy)@np.array([[c,-s],[s,c]])
        gap=float(footprint_distance(body).min())
        self.min_gap=min(self.min_gap,gap)
        if gap < -.002:self.collision_samples+=1
        self.samples.append(dict(t=now,x=p.x,y=p.y,yaw=yaw,gap=gap,
            v=self.command[0],omega=self.command[1],known_cells=self.map_cells,paused=self.paused))
    def summary(self):
        return dict(sim_seconds=round(self.now()-(self.start or self.now()),2),distance_m=round(self.distance,3),
            min_sampled_body_wall_gap_m=None if not math.isfinite(self.min_gap) else round(self.min_gap,4),
            penetration_samples=self.collision_samples,max_no_10cm_progress_seconds=round(self.max_stall,2),
            goals=self.goals,reached=self.reached,failed=self.failed,known_cells=self.map_cells,exploration_complete=self.done)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds',type=float,default=180)
    parser.add_argument('--wall-timeout',type=float,default=600)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='197':raise SystemExit('Use isolated ROS_DOMAIN_ID=197')
    rclpy.init(); node=Audit(Path(__file__).resolve().parents[1]/'worlds/demo_arena.sdf')
    began=time.monotonic();report_at=began;reason='duration'
    try:
        while True:
            rclpy.spin_once(node,timeout_sec=.1)
            now=time.monotonic()
            if now-report_at>20:
                print(json.dumps(node.summary()),flush=True);report_at=now
            if node.start is not None and node.now() < node.start:
                reason='clock_reset';break
            if node.start is not None and node.now()-node.start>=args.seconds:break
            if node.done and node.distance>1:reason='exploration_complete';break
            if node.max_stall>=45:reason='stalled';break
            if now-began>args.wall_timeout:reason='wall_timeout';break
        summary=node.summary()
        summary.update(end_reason=reason,wall_seconds=round(time.monotonic()-began,2))
        summary['passed']=(reason in ('duration','exploration_complete') and node.distance>=3 and node.reached>=3
                           and node.collision_samples==0 and node.max_stall<35)
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(json.dumps(dict(summary=summary,samples=node.samples),indent=2))
        print(json.dumps(summary),flush=True)
    finally:node.destroy_node();rclpy.try_shutdown()
    return 0 if summary['passed'] else 2
if __name__=='__main__':raise SystemExit(main())
