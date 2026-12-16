"""Plan-first ring traversal with receive-time visual updates and persistent odometry anchors."""
import math
import numpy as np
from cf_mission1.geometry import rz,wrap
from .rings import axes,load_rings,ring_center_from_marker

DEFAULTS=dict(approach_speed_mps=.4,cross_speed_mps=.7,acceleration_mps2=.4,
             lateral_gain=1.5,yaw_gain=1.5,yaw_rate_rps=.8,vertical_speed_mps=.3,
             body_half_width_m=.06,body_half_height_m=.04,alignment_m=.10,
             yaw_alignment_rad=.25,exit_clearance_m=.08,observation_gain=.5,
             marker_association_m=1.,waypoint_tolerance_m=.12,
             visual_height_correction_m=.15,
             route_alignment_step_m=.02,route_alignment_observations=2,
             marker_consistency_m=.3,marker_observation_gap_s=.75,retry_perception=False)

class RingGuidance:
    def __init__(self,route,policy=None):
        self.rings=load_rings(route);self.cfg=dict(DEFAULTS,**(policy or {}))
        if set(self.cfg)!=set(DEFAULTS):raise ValueError('unknown M2 policy')
        if type(self.cfg['retry_perception']) is not bool:raise ValueError('retry_perception must be boolean')
        if any(not isinstance(v,(float,int)) or not math.isfinite(v) or v<=0 for k,v in self.cfg.items() if k!='retry_perception'):raise ValueError('positive finite M2 policy required')
        if self.cfg['observation_gain']>1:raise ValueError('observation gain')
        for r in self.rings:
            if r['width']/2<=self.cfg['body_half_width_m'] or r['height']/2<=self.cfg['body_half_height_m']:raise ValueError('ring aperture smaller than configured body')
        self.paths={};pending=[]
        for point in route['path']['points']:
            if point.get('mission_id')!='M2':continue
            if point['event_type'] in ('TRANSIT','WAYPOINT','APPROACH'):pending.append(np.asarray(point['position'],float))
            if point['event_type']=='CROSS_GATE':
                self.paths[point['object_id']]=pending;pending=[]
        if set(self.paths)!={r['id'] for r in self.rings}:raise ValueError('route must contain five M2 CROSS_GATE events')
        self.cache={};self.index=0;self.epoch=None;self.active=False;self.done=False;self.phase='PREFETCH'
        self.frozen=None;self.previous=None;self.crossed=False;self.completed=[];self.last_time=None
        self.velocity=np.zeros(3);self.height=None;self.path_index=0;self.map_shift=np.zeros(3);self.diagnostic={}
        self.recovery_reason=None;self.recovery_target=None

    def observe(self,marker_id,relative_body,state,frame,received,normal_body=None):
        if self.epoch is not None and state.epoch!=self.epoch:self.cache.clear();return False
        ring=next((r for r in self.rings if r['marker_id']==marker_id),None)
        if ring is None or ring['id'] in {r['object_id'] for r in self.completed}:return False
        if normal_body is not None:
            face=state.R_arena_body@np.asarray(normal_body,float)
            if face.shape!=(3,) or not np.isfinite(face).all() or np.dot(face,-axes(ring)[:,0])<.75:return False
        if self.frozen is not None and ring['id']==self.rings[self.index]['id']:return False
        old=self.cache.get(ring['id'])
        if old and frame<=old['frame']:return False
        relative=np.asarray(relative_body,float)
        if relative.shape!=(3,) or not np.isfinite(relative).all() or relative[0]<=0:return False
        center=ring_center_from_marker(ring,relative,state)
        predicted=np.asarray(ring['position'])+self.map_shift
        if np.linalg.norm(center+state.position-state.odom-predicted)>self.cfg['marker_association_m']:return False
        consistent=bool(old and old['epoch']==state.epoch and 0<received-old['received']<=self.cfg['marker_observation_gap_s'] and np.linalg.norm(center-old['center'])<=self.cfg['marker_consistency_m'])
        count=old.get('count',1)+1 if consistent else 1
        alpha=self.cfg['observation_gain']
        if consistent:center=old['center']*(1-alpha)+center*alpha
        self.cache[ring['id']]=dict(center=center,frame=frame,received=received,epoch=state.epoch,count=count)
        if self.active and self.frozen is None and ring['id']==self.rings[self.index]['id'] and count>=self.cfg['route_alignment_observations']:
            # Source align_route uses the opposite offset convention (map from odom).
            desired=center+state.position-state.odom-np.asarray(ring['position'])
            delta=desired-self.map_shift;delta[2]=0.
            step=delta*min(1.,self.cfg['route_alignment_step_m']/max(np.linalg.norm(delta),1e-12))
            self.map_shift+=step
        return True

    def activate(self,state,now,velocity=None,height=None):
        if self.active:return
        self.epoch=state.epoch;self.active=True;self.phase='APPROACH';self.last_time=now
        self.cache={k:v for k,v in self.cache.items() if v['epoch']==state.epoch}
        self.velocity=np.zeros(3) if velocity is None else np.asarray(velocity,float).copy()
        self.height=state.ekf_z if height is None else height

    def command(self,state,now):
        if not self.active:return None
        if state.epoch!=self.epoch:raise ValueError('M2 navigation epoch changed')
        if self.done:return None
        dt=max(0.,min(.15,now-self.last_time));self.last_time=now
        ring=self.rings[self.index];basis=axes(ring);n,side=basis[:,0],basis[:,1]
        observed=self.cache.get(ring['id']);offset=state.position-state.odom
        planned_center=np.asarray(ring['position'])+self.map_shift-offset
        center=(observed['center'].copy() if observed else planned_center.copy())
        # Surveyed route height is authoritative; vision only supplies a small correction.
        raw_visual_height=None if observed is None else float(observed['center'][2]+offset[2])
        center[2]=planned_center[2]+np.clip(center[2]-planned_center[2],
            -self.cfg['visual_height_correction_m'],self.cfg['visual_height_correction_m'])
        if self.frozen is not None:center=self.frozen
        q=basis.T@(state.odom-center)
        if self.recovery_reason:
            if self.recovery_target is not None and np.linalg.norm((self.recovery_target-state.odom)[:2])>.06:
                return self.reacquire(state,now,ring,observed)
            if observed and observed.get('count',1)>=self.cfg['route_alignment_observations'] and q[0]<-ring['thickness']/2-self.cfg['body_half_width_m']:
                self.recovery_reason=None;self.recovery_target=None
            else:return self.reacquire(state,now,ring,observed)
        yaw=math.atan2(n[1],n[0]);heading=math.atan2(state.R_arena_body[1,0],state.R_arena_body[0,0]);yaw_error=wrap(yaw-heading)
        lateral=min(self.cfg['alignment_m'],ring['width']/2-self.cfg['body_half_width_m'])
        vertical=min(self.cfg['alignment_m'],ring['height']/2-self.cfg['body_half_height_m'])
        # Include residual alignment motion when deciding to commit to the plane.
        # This is a constant-velocity diagnostic, not a claim of exact prediction.
        local_velocity=basis.T@state.velocity
        arrival_s=max(0.,-q[0])/max(self.cfg['cross_speed_mps'],local_velocity[0])
        predicted_cross=q[1:]+local_velocity[1:]*arrival_s
        track_confirmed=bool(observed and observed.get('count',1)>=self.cfg['route_alignment_observations'])
        intercept_aligned=bool(abs(predicted_cross[0])<lateral and abs(predicted_cross[1])<vertical)
        if self.frozen is None:
            path=self.paths[ring['id']]
            while self.path_index<len(path)-1 and np.linalg.norm(path[self.path_index]+self.map_shift-state.position)<self.cfg['waypoint_tolerance_m']:self.path_index+=1
            aim=center-n*ring['approach']
            if self.path_index<len(path)-1:aim=path[self.path_index]+self.map_shift-offset
            error=aim-state.odom
            if track_confirmed and intercept_aligned and q[0]<0 and q[0]>=-ring['approach']-self.cfg['waypoint_tolerance_m'] and abs(q[1])<lateral and abs(q[2])<vertical and abs(yaw_error)<self.cfg['yaw_alignment_rad'] and self.path_index>=len(path)-1:
                self.frozen=center.copy();self.previous=state.odom.copy();self.phase='CROSS'
            else:self.phase='ALIGN' if np.linalg.norm(error)<.3 else 'APPROACH'
        if self.frozen is not None:
            if self.previous is not None:
                before=float((self.previous-center)@n)
                if before<0<=q[0]:
                    hit=self.previous+(state.odom-self.previous)*(-before)/(q[0]-before)
                    cross=basis.T@(hit-center)
                    if abs(cross[1])>=ring['width']/2-self.cfg['body_half_width_m'] or abs(cross[2])>=ring['height']/2-self.cfg['body_half_height_m']:
                        if not self.cfg['retry_perception']:raise ValueError('M2 ring plane crossed outside aperture')
                        self.recovery_target=state.odom-n*.35
                        self.recovery_reason='plane_crossing_not_confirmed';self.frozen=None;self.previous=None;self.crossed=False
                        self.cache.pop(ring['id'],None)
                        return self.reacquire(state,now,ring,None)
                    self.crossed=True
            self.previous=state.odom.copy()
            clearance=ring['thickness']/2+self.cfg['body_half_width_m']+self.cfg['exit_clearance_m']
            if self.crossed and q[0]>=clearance:
                self.completed.append(dict(object_id=ring['id'],marker_id=ring['marker_id'],time=now,epoch=state.epoch,plane_crossed=True,source='observed_plane_host_odometry'))
                self.cache.pop(ring['id'],None)
                self.index+=1;self.path_index=0;self.frozen=None;self.previous=None;self.crossed=False
                if self.index==len(self.rings):self.done=True;self.phase='COMPLETE';return None
                self.phase='APPROACH';return self.command(state,now)
            goal=center+n*clearance
            desired=n*self.cfg['cross_speed_mps']-side*q[1]*self.cfg['lateral_gain'];desired[2]=0.
            desired*=min(1.,self.cfg['cross_speed_mps']/max(np.linalg.norm(desired),1e-9))
        else:
            goal=aim;desired=np.array([error[0],error[1],0.])*self.cfg['lateral_gain']
            length=np.linalg.norm(desired);desired*=min(1.,self.cfg['approach_speed_mps']/max(length,1e-9))
        delta=desired-self.velocity;length=np.linalg.norm(delta);delta*=min(1.,self.cfg['acceleration_mps2']*dt/max(length,1e-9));self.velocity+=delta
        target_height=state.ekf_z+goal[2]-state.odom[2]
        self.height+=float(np.clip(target_height-self.height,-self.cfg['vertical_speed_mps']*dt,self.cfg['vertical_speed_mps']*dt))
        body=rz(heading).T@self.velocity
        self.diagnostic=dict(ring_index=self.index,object_id=ring['id'],marker_id=ring['marker_id'],phase=self.phase,
            planned_height_m=float(ring['position'][2]),visual_height_m=raw_visual_height,
            guidance_height_m=float(center[2]+offset[2]),height_source='route_with_bounded_visual_correction',
            center_odom=center.tolist(),relative_ring_axes=(-q).tolist(),observed=observed is not None,
            observation_count=0 if observed is None else observed.get('count',1),
            track_confirmed=track_confirmed,predicted_cross_offset_m=predicted_cross.tolist(),intercept_aligned=intercept_aligned,
            correction_scope='remaining_rings_xy',observation_age_s=None if observed is None else now-observed['received'],marker_above=ring['marker_offset_local'][2]>0,
            plane_crossed=self.crossed,completed=list(self.completed),map_shift=self.map_shift.tolist())
        return dict(vx=float(body[0]),vy=float(body[1]),vz=0.,yaw_rate=float(np.clip(yaw_error*self.cfg['yaw_gain'],-self.cfg['yaw_rate_rps'],self.cfg['yaw_rate_rps'])),height=float(self.height))

    def reacquire(self,state,now,ring,observed):
        self.phase='REACQUIRE_SCAN';self.velocity[:]=0.
        basis=axes(ring);heading=math.atan2(state.R_arena_body[1,0],state.R_arena_body[0,0])
        desired=math.atan2(basis[1,0],basis[0,0])+.25*math.sin(2*math.pi*now/6.)
        body=np.zeros(3)
        if self.recovery_target is not None:
            error=self.recovery_target-state.odom;error[2]=0.
            if np.linalg.norm(error)>.06:
                self.phase='RETREAT_RETRY'
                self.velocity=error*min(1.,min(.15,self.cfg['approach_speed_mps'])/max(np.linalg.norm(error),1e-9))
                body=rz(heading).T@self.velocity
        self.diagnostic=dict(phase=self.phase,object_id=ring['id'],marker_id=ring['marker_id'],
            recovery_reason=self.recovery_reason,observation_count=0 if observed is None else observed.get('count',1),
            plane_crossed=False,completed=list(self.completed))
        return dict(vx=float(body[0]),vy=float(body[1]),vz=0.,height=float(self.height),yaw_rate=float(np.clip(wrap(desired-heading),-.4,.4)))
