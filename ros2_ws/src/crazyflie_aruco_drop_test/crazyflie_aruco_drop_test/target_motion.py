"""Receive-time world-XY target velocity; no assumed rover speed is injected."""
from collections import deque
import math
import numpy as np

class TargetMotion:
    def __init__(self,c):
        self.c=c; self.samples=deque(maxlen=40); self.velocity=np.zeros(2); self.valid=False
        self.velocity_source='unavailable'
        self.updated=None; self.frame=None; self.reason='insufficient_observations'

    def reset(self,reason):
        self.samples.clear(); self.velocity[:]=0.; self.valid=False; self.updated=None; self.reason=reason

    def observe(self,d,s,world_position):
        if not self.c.get('target_ff_enabled') or self.c['mode']!='MARKER_STOP_TEST':return
        if d['frame_id']==self.frame:return
        self.frame=d['frame_id']; now=s.get('control_time',d['received'])
        if not 0<=now-s.get('stamp',-math.inf)<=self.c['telemetry_timeout_s']:
            self.reset('ego_velocity_unavailable');return
        t=d['received']; p=np.asarray(world_position[:2],dtype=float)
        if not math.isfinite(t) or not np.isfinite(p).all():self.reset('invalid_pose');return
        if self.samples and (t<=self.samples[-1][0] or t-self.samples[-1][0]>self.c['target_ff_timeout_s']):
            self.reset('observation_gap')
        self.samples.append((t,p.copy(),s.get('target_motion_source','integrated_flow_velocity' if s.get('flow_valid') else 'command_model_not_measured')))
        while self.samples and t-self.samples[0][0]>self.c['target_ff_window_s']:self.samples.popleft()
        if len(self.samples)<3 or t-self.samples[0][0]<self.c['target_ff_min_span_s']:return
        times=np.array([a for a,_,_ in self.samples]); times-=times.mean()
        positions=np.array([a for _,a,_ in self.samples]); mean=positions.mean(axis=0)
        velocity=(times[:,None]*(positions-mean)).sum(axis=0)/(times@times)
        residual=float(np.max(np.linalg.norm(positions-mean-times[:,None]*velocity,axis=1)))
        if np.linalg.norm(velocity)>self.c['target_ff_max_target_mps'] or residual>self.c['target_ff_max_residual_m']:
            self.reset('inconsistent_target_motion');return
        self.velocity=velocity; self.updated=t; self.valid=True; self.reason='estimated_from_integrated_ego_and_marker'
        self.velocity_source='command_model_not_measured' if any(source=='command_model_not_measured' for _,_,source in self.samples) else 'integrated_flow_velocity'

    def at(self,now):
        if not self.valid or self.updated is None or not 0<=now-self.updated<=self.c['target_ff_timeout_s']:return np.zeros(2)
        return self.velocity.copy()

    def displacement(self,start,end):
        if not self.valid or self.updated is None:return np.zeros(2)
        duration=max(0.,min(end,self.updated+self.c['target_ff_timeout_s'])-max(start,self.updated))
        return self.velocity*duration

    def apply(self,out,now,s):
        if not self.c.get('target_ff_enabled') or self.c['mode']!='MARKER_STOP_TEST':return {}
        usable=bool(0<=now-s.get('stamp',-math.inf)<=self.c['telemetry_timeout_s'])
        v=self.at(now) if usable else np.zeros(2)
        yaw=s.get('yaw',0.); co=math.cos(yaw); si=math.sin(yaw)
        ff=np.array([co*v[0]+si*v[1],-si*v[0]+co*v[1]])
        requested=np.array([out['vx'],out['vy']])+ff
        # This mission approaches forwards; a receding/sideways target cannot demand reverse flight.
        requested[0]=max(0.,requested[0]); requested[1]=np.clip(requested[1],-self.c['target_ff_max_lateral_mps'],self.c['target_ff_max_lateral_mps'])
        limit=self.c['target_ff_max_command_mps']; speed=float(np.linalg.norm(requested))
        bounded=requested*min(1.,limit/max(speed,1e-9))
        out.update(vx=float(bounded[0]),vy=float(bounded[1]))
        return dict(target_velocity_world_mps=v.tolist(),feed_forward_body_mps=ff.tolist(),
            target_velocity_valid=usable and self.valid and self.updated is not None and 0<=now-self.updated<=self.c['target_ff_timeout_s'],
            target_velocity_age_s=None if self.updated is None else now-self.updated,
            target_velocity_reason=self.reason,target_velocity_source=self.velocity_source,feed_forward_saturated=speed>limit,
            target_speed_exceeds_command_limit=float(np.linalg.norm(v))>=limit)
