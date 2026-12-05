"""r008のA区間で実装済みのプランナ・follower・障害物判定を呼ぶ決定論的2D試験。"""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import json
import math
import sys

import numpy as np
import rclpy
from tc_route_msgs.srv import GetRoute, UpdateRoute
from route_planner.route_planner import RoutePlannerNode
from route_follower.follower_core import FollowerCore, Pose, Route, Waypoint, HintSample
from route_follower.recovery_core import RecoveryScan, GroundGrid
from obstacle_monitor.obstacle_monitor_node import ObstacleMonitorNode as Monitor

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'output/task_a_simulation'
RDIR = ROOT / 'src/route_planner/routes/tsukuba2026_r008'
DT = .1
ANGLES = np.linspace(-2., 2., 401)
COS, SIN = np.cos(ANGLES), np.sin(ANGLES)
def convert(r):
    result = []
    for w in r.waypoints:
        p,q=w.pose.position,w.pose.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        result.append(Waypoint(w.label,Pose(p.x,p.y,yaw),w.line_stop,w.signal_stop,w.left_open,w.right_open,w.task_a_edge))
    return Route(r.version,result)

class World:
    def __init__(self,nodes,edge,half_width,offset=0.):
        a,b=(np.array(nodes[k]) for k in edge.split('/'))
        self.u=(b-a)/np.linalg.norm(b-a)
        self.v=np.array([-self.u[1],self.u[0]])
        self.center=(a+b)/2+offset*self.v
        self.half=np.array([.17,half_width])
        resolution=.15
        org=self.center-14.
        yy,xx=np.indices((187,187))
        dx=org[0]+(xx+.5)*resolution-self.center[0]
        dy=org[1]+(yy+.5)*resolution-self.center[1]
        inside=(abs(dx*self.u[0]+dy*self.u[1])<self.half[0]+resolution)&(abs(dx*self.v[0]+dy*self.v[1])<half_width+resolution)
        self.clear_grid=GroundGrid((*org,0.),resolution,187,187,(0,)*(187*187)).inflated(.45)
        self.grid=GroundGrid((*org,0.),resolution,187,187,tuple(np.where(inside,100,0).ravel())).inflated(.45)

    def ranges(self,p):
        ct,st=math.cos(p.yaw),math.sin(p.yaw)
        origin=np.array([p.x+.075*ct,p.y+.075*st])-self.center
        rays=np.array([ct*COS-st*SIN,st*COS+ct*SIN])
        near=np.zeros(len(ANGLES))
        far=np.full(len(ANGLES),100.)
        for axis,h in zip((self.u,self.v),self.half):
            denom=axis@rays
            denom=np.where(abs(denom)<1e-10,1e-10,denom)
            lo=(-h-origin@axis)/denom
            hi=(h-origin@axis)/denom
            near=np.maximum(near,np.minimum(lo,hi))
            far=np.minimum(far,np.maximum(lo,hi))
        return np.where(near<=far,np.minimum(near,12.),12.)

    def clearance(self,p):
        rel=np.array([p.x,p.y])-self.center
        return np.linalg.norm(np.maximum(np.abs([rel@self.u,rel@self.v])-self.half,0.))-.45

def run(node,case):
    initial=node.handle_get_route(GetRoute.Request(start_label='WP0738',goal_label='WP0739'),GetRoute.Response())
    assert initial.success,initial.message
    r=initial.route
    path=convert(r)
    nodes={w.label:[w.pose.x,w.pose.y] for w in path.waypoints if w.label=='G' or (w.label.startswith('O') and w.label[1:].isdigit())}
    if 'O13' not in nodes: raise RuntimeError('missing task A span')
    OUT.mkdir(parents=True, exist_ok=True)
    layout, _, percentage = case.partition('@')
    cutoff = float(percentage) / 100 if percentage else 0.
    closed = {frozenset(pair.split('-')) for pair in layout.split('+')} if '-' in layout else set()
    edge={'cp':'O13/O11','after':'O11/O10'}.get(case,'O10/O12')
    world=World(nodes,edge,.15 if case in ('local','offset') else 2.5,.30 if case=='offset' else 0.)
    c=FollowerCore(SimpleNamespace(info=lambda *_:None))
    c.use_ai_advice=False
    c.start_immediately=True
    c.update_route(path)
    p=Pose(*nodes['G'],math.atan2(nodes['O2'][1]-nodes['G'][1],nodes['O2'][0]-nodes['G'][0]))
    v=w=distance=0.
    attempts=0
    stop_at=None
    attempted=[]
    assessments = {}
    path_status = c._task_a_path_status
    def record_candidates(poses):
        verdict = path_status(poses)
        if len(poses)==3:
            assessments[verdict] = assessments.get(verdict,0) + 1
        return verdict
    c._task_a_path_status = record_candidates
    reports=[]
    probes=[]
    phases=[]
    crossed=[]
    trace=[]
    minimum=math.inf
    passed_gate=False
    last_event=None
    tried=False
    post_stop=None
    ended='time_limit'
    with patch('route_follower.follower_core.time.time',side_effect=lambda:10000.+t):
        for step in range(7500 + 3000 * len(closed)):
            t=step*DT
            present=not closed and case not in ('clear','limit') and not (case=='removed' and reports)
            ranges=world.ranges(p) if present else np.full(401,12.)
            front=(ranges*COS>=.15)&(ranges*COS<=1.5)&(abs(ANGLES)<=math.pi/2)
            points=np.column_stack((ranges[front]*COS[front],ranges[front]*SIN[front]))
            blocked,clearance=Monitor._is_front_blocked(None,points,.8,1.,5.,5)
            left,right=(Monitor._calc_avoidance_offset(points,.4,side) for side in (1.,-1.))
            if case=='limit' and not reports and math.dist((p.x,p.y), world.center)<1.5:
                blocked,clearance,left,right=True,1.,.8,.9
            target_wp=c.get_current_waypoint()
            on_closed=bool(target_wp and frozenset(target_wp.task_a_edge.split('/')) in closed)
            if on_closed and cutoff:
                start, end = (np.array(nodes[n]) for n in target_wp.task_a_edge.split('/'))
                direction = end - start
                along = (np.array([p.x, p.y]) - start) @ direction / (direction @ direction)
                on_closed = along >= cutoff
            if on_closed:
                blocked,clearance,left,right=True,1.,.8,.9
            if blocked and stop_at is None: stop_at=t
            c.update_pose(p)
            c.update_hint(HintSample(10000.+t,blocked,left,right,clearance))
            c.update_wheel_odometry(v,w)
            c.update_recovery_scan(RecoveryScan((p.x,p.y,p.yaw),ranges,-2.,.01,.05,12.1))
            if case=='limit' or closed:
                # 分岐試験では、見通しのよい全周観測と滞留を独立して与える。
                c.update_recovery_scan(RecoveryScan((p.x,p.y,p.yaw),np.full(361,12.),-math.pi,math.pi/180,.05,12.1))
            if case!='blind' or not reports: c.update_ground_support(world.grid if present else world.clear_grid)
            else: c.update_ground_support(None)
            out=c.tick()
            wp=c.get_current_waypoint()
            if wp:
                state=(c.route_version,wp.label,c.status.name)
                if last_event!=state:
                    phases.append([round(t,1),*state]);last_event=state
            if c.avoid_plan_sequence>attempts:
                attempts=c.avoid_plan_sequence
                attempted.append(round(t,1))
            if present: minimum=min(minimum,world.clearance(p))
            if step%5==0: trace.append([round(t,1),round(p.x,3),round(p.y,3)])
            old=p
            if c.reroute_request_context and (not tried or (closed and reports[-1]['success'])):
                tried=True
                i=c.index
                req=UpdateRoute.Request(route_version=r.version, prev_index=i-1,current_index=i,
                                        prev_wp_label=r.waypoints[i-1].label,current_wp_label=r.waypoints[i].label)
                req.current_pose.pose.position.x=p.x; req.current_pose.pose.position.y=p.y
                req.current_pose.pose.orientation.z=math.sin(p.yaw/2);req.current_pose.pose.orientation.w=math.cos(p.yaw/2)
                resp=node.handle_update_route(req,UpdateRoute.Response())
                reports.append(dict(t=round(t,1),edge=wp.task_a_edge,reason=c.last_stagnation_reason,success=resp.success,
                                    message=resp.message,x=p.x,y=p.y,route=[wp.label for wp in resp.route.waypoints if wp.label=='G' or (wp.label.startswith('O') and wp.label[1:].isdigit())]))
                if resp.success:
                    r=resp.route
                    c.update_route(convert(r))
                else:
                    c.notify_reroute_failed(resp.message)
                v=w=0.
                continue
            if reports and not reports[-1]['success'] and t-reports[-1]['t']>=30:
                ended='held_no_route';break
            if reports and round(t-reports[-1]['t'],1) in (.2,.3,1.,10.,30.) and wp:
                probes.append(dict(t=round(t,1),state=c.status.name,label=wp.label,reason=c.last_stagnation_reason,
                                   observed_path=c._task_a_path_status((p,wp.pose)),front=bool(blocked),
                                   target=out.target_pose is not None))
            if c.status.name=='FINISHED':
                ended='finished';break
            v=w=0.
            target=out.target_pose
            if target is not None and c.status.name in ('RUNNING','AVOIDING'):
                dx,dy=target.x-p.x,target.y-p.y
                err=math.remainder(math.atan2(dy,dx)-p.yaw,2*math.pi)
                w=max(-1.,min(1.,2.5*err))
                if abs(err)<.32 and not blocked:v=min(.7,math.hypot(dx,dy)/DT)
            if on_closed or (case=='limit' and attempts and not reports):v=w=0.
            p=Pose(old.x+v*DT*math.cos(old.yaw+w*DT/2),old.y+v*DT*math.sin(old.yaw+w*DT/2),old.yaw+w*DT)
            distance+=abs(v)*DT
            # 参照地図上のCP断面（両端の中間）。中央から横1.5m以内での通過を数える。
            a,b=np.array(nodes['O11']),np.array(nodes['O13'])
            u=(b-a)/np.linalg.norm(b-a);mid=(a+b)/2
            before=(np.array([old.x,old.y])-mid)@u
            rel=np.array([p.x,p.y])-mid
            if before*(rel@u)<0 and abs(rel@np.array([-u[1],u[0]]))<=1.5:
                crossed.append(round(t,1))
            if crossed and math.dist((p.x,p.y),nodes['O2'])<=.7:passed_gate=True
            if abs(v)+abs(w)>0.001:post_stop=t
            if stop_at is not None and post_stop is not None and t-post_stop>=100:
                ended='held_100s';break
    trace.append([round(t,1),round(p.x,3),round(p.y,3)])
    result=dict(case=case,end=ended,t=round(t,1),distance=round(distance,2),attempts=attempted,reports=reports,
                first_blocked=stop_at,cp=crossed,gate=passed_gate,final_reason=c.last_stagnation_reason,
                min_clearance=None if not math.isfinite(minimum) else round(minimum,3),probes=probes,nodes=nodes,trace=trace,events=phases,candidate_checks=assessments)
    (OUT/(case+'.json')).write_text(json.dumps(result,ensure_ascii=False))
    print(json.dumps({k:v for k,v in result.items() if k not in ('nodes','trace','events')},ensure_ascii=False))

if __name__=='__main__':
    rclpy.init(args=['--ros-args','-p',f'config_yaml_path:={RDIR}/route_config_task_a.yaml','-p',f'csv_base_dir:={RDIR}','-p',f'projection_config_path:={RDIR}/projection.yaml'])
    for case in sys.argv[1:]:
        node=RoutePlannerNode()
        try:run(node,case)
        finally:node.destroy_node()
    rclpy.shutdown()
