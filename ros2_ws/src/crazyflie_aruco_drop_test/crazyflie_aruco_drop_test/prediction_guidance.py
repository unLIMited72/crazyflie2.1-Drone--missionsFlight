"""Persistent relative dead-reckoning from a received marker pose, never completion evidence.

Uses host-receive-time onboard position/yaw; exposure latency and EKF error remain unknown.
"""
import math
import numpy as np
from .approach_controller import command
from .pad_observation import body_rotation
from .target_motion import TargetMotion

def rotation(yaw):
    return np.array([[math.cos(yaw),-math.sin(yaw),0],[math.sin(yaw),math.cos(yaw),0],[0,0,1.]])

class PredictionGuidance:
    def __init__(self,c):
        self.target_motion=TargetMotion(c)
        self.motion_ego_world=None; self.ego_model_used=False
        self.c=c; self.anchor=None; self.observed_at=None; self.frame_id=None; self.initial_position=None; self.relative_world=None; self.last_advance=None; self.last_z=None; self.travel=0.; self.motion_source=None
    def observe(self,d,s):
        if not d.get('valid') or d.get('predicted') or 'position_body_m' not in d or self.frame_id==d['frame_id'] or not self.state_valid(s): return
        if not np.isfinite(np.asarray(d['position_body_m'])).all():return
        position=np.array([s['x'],s['y'],s['z']]); yaw=s.get('yaw',0.)
        R=body_rotation(dict(s,yaw=yaw))
        self.relative_world=R@np.array(d['position_body_m'])
        self.anchor=position+self.relative_world
        if self.motion_ego_world is None:self.motion_ego_world=position.copy()
        # A continuous integrated ego frame avoids XY estimator jumps on Flow loss.
        self.target_motion.observe(d,dict(s,target_motion_source=(
            'command_model_not_measured' if self.ego_model_used else 'integrated_flow_velocity')),
            self.motion_ego_world+self.relative_world)
        self.ego_model_used=False
        self.last_advance=s.get('control_time',d['received']); self.last_z=s['z']; self.travel=0.
        n=np.asarray(self.c['R_body_camera'])@np.asarray(d.get('normal_camera',[0.,0.,1.]))
        h=math.hypot(n[0],n[1]);a=d['yaw_error_rad']
        self.normal_world=R@np.array([h*math.cos(a),h*math.sin(a),n[2]])
        self.normal_yaw=math.atan2(self.normal_world[1],self.normal_world[0]); self.observed_at=d['received']; self.frame_id=d['frame_id']; self.initial_position=position
    def advance(self,now,s,last_command):
        if self.relative_world is None or not self.state_valid(s): return
        target_delta=self.target_motion.displacement(self.last_advance,now)
        elapsed=max(0.,now-self.last_advance); self.last_advance=now
        age=now-s.get('stamp',now)
        if s.get('flow_valid') and 0<=age<=self.c['telemetry_timeout_s']:
            velocity=np.array([s['vx'],s['vy'],0.]); self.motion_source='flow_velocity'
        else:
            last_command=last_command or {}
            velocity=rotation(s.get('yaw',0.))@np.array([last_command.get('vx',0.),last_command.get('vy',0.),0.])
            self.motion_source='command_model_not_measured'
            self.ego_model_used=True
        delta=velocity*elapsed; self.motion_ego_world[:2]+=delta[:2]
        self.relative_world[:2]+=target_delta-delta[:2]
        self.relative_world[2]-=s['z']-self.last_z; self.last_z=s['z']
        self.travel+=float(np.linalg.norm(delta[:2]))

    @staticmethod
    def state_valid(s):
        return bool(s and s.get('connected') and s.get('estimator_valid') and
            all(math.isfinite(s.get(k,float('nan'))) for k in ('x','y','z','vx','vy','roll','pitch')) and math.isfinite(s.get('yaw',0.)))

    def geometry(self,now,s):
        c=self.c
        if self.anchor is None:return None,dict(reason='no_observed_anchor',completion_evidence=False)
        age=now-self.observed_at
        uncertainty=c['prediction_initial_uncertainty_m']+c['prediction_uncertainty_growth_mps']*age
        status=dict(age_s=age,observed_at=self.observed_at,observed_frame=self.frame_id,computed_at=now,
            travel_m=self.travel,uncertainty_bound_heuristic_m=uncertainty,completion_evidence=False,
            motion_source=self.motion_source,position_is_estimate=True)
        if not self.state_valid(s):return None,dict(status,reason='invalid_prediction_state')
        if age<0 or (c.get('prediction_expiry_enabled',False) and
            (age>c['prediction_max_s'] or self.travel>c['prediction_max_travel_m'] or uncertainty>c['prediction_max_uncertainty_m'])):
            return None,dict(status,reason='prediction_budget_exhausted')
        R=body_rotation(dict(s,yaw=s.get('yaw',0.)))
        relative=R.T@self.relative_world
        camera=np.asarray(c['R_body_camera']).T@(relative-np.asarray(c['t_body_camera_m']))
        status.update(relative_body_m=relative.tolist(),marker_slant_distance_m=float(np.linalg.norm(relative)),
            marker_horizontal_distance_m=float(np.linalg.norm(self.relative_world[:2])),
            marker_vertical_difference_m=float(self.relative_world[2]),camera_depth_m=float(camera[2]))
        if not np.isfinite(camera).all() or camera[2]<=0:return None,dict(status,reason='marker_plane_reached')
        K=np.asarray(c['camera_K']);pixel=K@camera;pixel=pixel[:2]/pixel[2]
        normal_body=R.T@self.normal_world
        yaw_error=math.atan2(normal_body[1],normal_body[0])
        d=dict(valid=False,predicted=True,frame_id=self.frame_id,received=self.observed_at,
            computed_at=now,error=((pixel-80)/80).tolist(),yaw_error_rad=yaw_error,
            position_body_m=relative.tolist(),depth_m=float(camera[2]),
            width_fraction=float(K[0,0]*c['code_width_m']/camera[2]/160),
            height_fraction=float(K[1,1]*c['code_height_m']/camera[2]/160))
        return d,dict(status,reason='predicted_approach')

    def predict(self,now,s,height,dt):
        d,status=self.geometry(now,s)
        if d is None:return None,status
        cmd=command(self.c,d,height,dt);cmd['vx']=min(cmd['vx'],self.c['prediction_speed_mps'])
        if d['depth_m']<=self.c['prediction_min_distance_m']:
            cmd['vx']=0.
            status['reason']='predicted_target_reached_continue_alignment'
        return cmd,status
