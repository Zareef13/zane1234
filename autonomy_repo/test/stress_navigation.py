#!/usr/bin/env python3
"""Deterministic idealized differential-drive rollouts of the actual planner/controller.

Uses complete synthetic maps and perfect wall-point observations. Complements,
not replaces, Gazebo/SLAM runs. No ROS publishers and no physical robot access.
"""
import argparse
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS
import sys

import numpy as np
from scipy.ndimage import binary_dilation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from navigation_grid import NavigationGrid
from navigator import AStar, Navigator
from scan_guard import limit_motion, footprint_distance


class Rollout:
    def __init__(self, grid, path, pose, walls):
        self.occupancy=grid;self.plan=NS(path=path);self.state=NS(x=pose[0],y=pose[1],theta=pose[2])
        self.walls=walls;self.track_index=0;self.recovering_path=False;self.om_max=.4;self.kp=2.
        self.blocked=False;self.replans=0;self.goal_position=path[-1].copy()
    def get_parameter(self,name): return NS(value={'lookahead_distance':.23}[name])
    def get_logger(self): return NS(info=lambda *_:None,warn=lambda *_:None)
    def replan(self,*args,**kwargs):
        self.replans+=1
        g=self.occupancy
        a=AStar(g.origin_xy,g.origin_xy+g.size_xy*g.resolution,
                (self.state.x,self.state.y),self.goal_position,g,g.resolution)
        if not a.solve() or len(a.path)<2:
            self.blocked=True
            return
        self.plan=NS(path=Navigator.shorten_path(np.array(a.path),g))
        self.track_index=0
        self.recovering_path=True
    def switch_mode(self,*args): self.blocked=True
    @property
    def nav_success_pub(self): return NS(publish=lambda *_:None)
    @property
    def goal(self):return None
    def guard_motion(self,v,w):
        s=self.state;c=math.cos(s.theta);q=math.sin(s.theta)
        points=(self.walls-(s.x,s.y))@np.array([[c,-q],[q,c]])
        v,w=limit_motion(points,v,w,.17)
        return NS(v=v,omega=w)


def case(width,bend,heading,offset):
    resolution=.05
    x,y=np.meshgrid(np.arange(-.2,2.65,resolution),np.arange(-.2,2.65,resolution))
    free=(x>0)&(x<2.4)&(y>0)&(y<width)
    if bend:free|=(x>2.4-width)&(x<2.4)&(y>0)&(y<2.4)
    cells=np.where(free,0,100)
    wall=(~free)&binary_dilation(free)
    walls=np.column_stack((x[wall],y[wall]))
    msg=NS(data=cells.ravel(),info=NS(resolution=resolution,width=x.shape[1],height=x.shape[0],
                                   origin=NS(position=NS(x=-.2,y=-.2))))
    grid=NavigationGrid(msg,7)
    start=np.array([.35,width/2+offset]);goal=np.array([2.4-width/2,2.] if bend else [2.,width/2])
    a=AStar(grid.origin_xy,grid.origin_xy+grid.size_xy*resolution,start,goal,grid,resolution)
    data=dict(width=width,bend=bend,heading=heading,offset=offset)
    if not a.solve():return dict(data,passed=False,reason='no_path')
    path=Navigator.shorten_path(np.array(a.path),grid)
    r=Rollout(grid,path,[*start,heading],walls)
    minimum=float('inf');stationary=0.;max_stationary=0.
    anchor=start.copy()
    for i in range(1500):
        s=r.state;pos=np.array([s.x,s.y])
        if np.linalg.norm(pos-goal)<.1:return dict(data,passed=True,reason='reached',seconds=i*.1,min_gap=minimum,max_stall=max_stationary,replans=r.replans)
        command=Navigator.follow_path(r)
        if r.blocked:return dict(data,passed=False,reason='unreachable_waypoint',seconds=i*.1)
        v,w=command.v,command.omega;dt=.1
        if abs(w)>1e-8:
            s.x+=v/w*(math.sin(s.theta+w*dt)-math.sin(s.theta))
            s.y+=v/w*(-math.cos(s.theta+w*dt)+math.cos(s.theta))
        else:s.x+=v*math.cos(s.theta)*dt;s.y+=v*math.sin(s.theta)*dt
        s.theta+=w*dt
        c,q=math.cos(s.theta),math.sin(s.theta)
        gap=float(footprint_distance((walls-(s.x,s.y))@np.array([[c,-q],[q,c]])).min())
        minimum=min(minimum,gap)
        if gap<-.002:return dict(data,passed=False,reason='body_overlap',seconds=i*.1,min_gap=gap)
        stationary+=dt
        if np.linalg.norm(np.array([s.x,s.y])-anchor)>.05:anchor=np.array([s.x,s.y]);stationary=0.
        max_stationary=max(max_stationary,stationary)
        if stationary>15:return dict(data,passed=False,reason='stalled',seconds=i*.1,min_gap=minimum,pose=[s.x,s.y,s.theta])
    return dict(data,passed=False,reason='timeout',min_gap=minimum)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    results=[]
    for width in (.40,.45,.50,.55,.60,.70):
        for bend in (False,True):
            for heading in (-.6,0.,.6):
                for offset in (-.025,0.,.025):
                    result=case(width,bend,heading,offset);results.append(result)
                    if not result['passed']:print(json.dumps(result),flush=True)
    report=dict(cases=len(results),passed=sum(r['passed'] for r in results),results=results)
    args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(report,indent=2))
    print(json.dumps({k:v for k,v in report.items() if k!='results'}),flush=True)
    return 0 if all(r['passed'] for r in results) else 2
if __name__=='__main__':raise SystemExit(main())
