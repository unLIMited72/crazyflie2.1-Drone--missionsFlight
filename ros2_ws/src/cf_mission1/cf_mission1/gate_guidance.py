"""Visual gate alignment, frozen crossing geometry and measured exit stop.

A rectangle is a geometric hypothesis, not proof that an opening is empty.
Crossing evidence is host odometry relative to a consistently observed plane.
"""
import math
import numpy as np
from .geometry import wrap

DEFAULTS=dict(speed_mps=.35,align_tolerance_m=.04,yaw_tolerance_rad=.12,
              min_observations=5,observation_gap_s=.4,consistency_m=.08,
              normal_tolerance_rad=.35,map_association_m=1.5,search_timeout_s=30.,cross_timeout_s=20.,
              brake_acceleration=.5,exit_clearance_m=.05,stop_tolerance_m=.06,
              stop_speed_mps=.05,stop_hold_s=2.,aim_up_m=0.,depth_tolerance_m=.15,
              vertical_tolerance_m=.02,align_speed_mps=.15,vertical_speed_mps=.05,retry_search=False,
              search_lateral_m=.25,search_back_m=.25,search_vertical_m=.1,
              search_leg_timeout_s=6.,search_yaw_rad=.4,search_period_s=6.,
              ring_style_alignment=False,confirmed_update_step_m=.02)


def settings(cfg):
    result=dict(DEFAULTS,**cfg.get('gate_guidance',{}))
    if set(result)!=set(DEFAULTS):raise ValueError('unknown gate_guidance setting')
    for flag in ('retry_search','ring_style_alignment'):
        if type(result[flag]) is not bool:raise ValueError(flag+' must be boolean')
    for key,value in result.items():
        if key in ('retry_search','ring_style_alignment'):continue
        if key=='aim_up_m':
            if type(value) not in (float,int) or not math.isfinite(value) or value<0:raise ValueError('invalid aim_up_m')
            continue
        if type(value) not in (float,int) or not math.isfinite(value) or value<=0:raise ValueError('invalid gate_guidance '+key)
    minimum=2 if result['ring_style_alignment'] else 5
    if type(result['min_observations']) is not int or result['min_observations']<minimum:raise ValueError('gate observation count too small')
    if result['speed_mps']>.5 or result['brake_acceleration']>1.:raise ValueError('gate speed/braking outside supported range')
    return result


def entry_velocity_aligned(velocity,normal,cfg,continuous=False):
    """Chained passage need not brake aligned forward motion to a near hover."""
    velocity=np.asarray(velocity,float);normal=np.asarray(normal,float)
    if not continuous:return np.linalg.norm(velocity)<cfg['align_speed_mps']
    forward=float(velocity@normal)
    transverse=velocity-normal*forward
    return (0<=forward<=cfg['speed_mps'] and
            np.linalg.norm(transverse)<cfg['align_speed_mps'])


class GateGuidance:
    def __init__(self,cfg):
        self.cfg=settings(cfg)
        self.phase='GATE_PATH';self.center=None;self.normal=None
        self.received=None;self.last_frame=-1;self.count=0
        self.observed_error=None;self.observed_odom=None
        self.started=None;self.cross_started=None;self.previous=None
        self.crossed=False;self.done=False;self.stop_since=None;self.braking_started=False
        self.frozen_height=None;self.stop_goal=None;self.risk_active=False;self.risk_clear_since=None;self.risk_reason=None
        self.local_center=None;self.local_normal=None;self.local_epoch=None
        self.local_rejection=None
        self.confirmed_center=None;self.confirmed_epoch=None;self.confirmed_count=0
        self.search_origin=None;self.search_goal=None;self.search_leg_since=None
        self.search_index=0;self.search_cycles=0;self.search_skipped=0
        self.diagnostic=dict(accepted=False,reason='no_gate_observation')

    def association_reason(self,m,obs,state):
        relative=np.asarray(obs.relative_body,float);normal=-state.R_arena_body@np.asarray(obs.normal_body,float)
        if relative.shape!=(3,) or normal.shape!=(3,) or not np.isfinite(relative).all() or not np.isfinite(normal).all() or relative[0]<=0 or np.linalg.norm(normal)<.5:
            return 'invalid_gate_pose'
        normal/=np.linalg.norm(normal);nominal=np.asarray(m.target['normal'],float)
        nominal/=np.linalg.norm(nominal)
        if abs(normal[2])>.15 or np.dot(normal,nominal)<math.cos(self.cfg['normal_tolerance_rad']):return 'gate_normal_mismatch'
        if np.linalg.norm(state.position+state.R_arena_body@relative-np.asarray(m.target['position']))>self.cfg['map_association_m']:return 'gate_map_association'
        return None

    def observe(self,m,obs,state,now):
        d=dict(accepted=False,reason='gate_observation_rejected',frame=obs.frame,object_id=obs.object_id)
        self.diagnostic=d
        if self.cross_started is not None or m.failed:return False
        if obs.kind!='gate' or obs.object_id!=m.target['id'] or obs.epoch!=state.epoch or obs.frame<=self.last_frame:return False
        relative=np.asarray(obs.relative_body,float);normal=-state.R_arena_body@np.asarray(obs.normal_body,float)
        if (relative.shape!=(3,) or normal.shape!=(3,) or not np.isfinite(relative).all() or relative[0]<=0
                or not np.isfinite(normal).all() or np.linalg.norm(normal)<.5):return False
        if not math.isfinite(obs.error_px) or obs.error_px>m.cfg['max_reprojection_px']:return False
        nominal=np.asarray(m.target['normal'],float);nominal/=np.linalg.norm(nominal)
        normal/=np.linalg.norm(normal)
        if abs(normal[2])>.15 or np.dot(normal,nominal)<math.cos(self.cfg['normal_tolerance_rad']):
            d['reason']='gate_normal_mismatch';return False
        normal[2]=0.;normal/=np.linalg.norm(normal)
        center=state.odom+state.R_arena_body@relative
        innovation=float(np.linalg.norm(state.position+state.R_arena_body@relative-np.asarray(m.target['position'])))
        d['map_innovation_m']=innovation
        if innovation>self.cfg['map_association_m']:
            d['reason']='gate_map_association';return False
        if self.received is None or now-self.received>self.cfg['observation_gap_s'] or np.linalg.norm(center-self.center)>self.cfg['consistency_m']:
            self.count=0;self.center=None
        self.center=center if self.center is None else .7*self.center+.3*center
        self.normal=normal if self.count==0 else .7*self.normal+.3*normal
        self.normal/=np.linalg.norm(self.normal)
        self.received=now;self.last_frame=obs.frame;self.count+=1
        self.observed_odom=state.odom.copy()
        self.observed_error=state.R_arena_body@relative-self.normal*m.target['approach']+np.array([0.,0.,self.cfg['aim_up_m']])
        if self.cfg['ring_style_alignment'] and self.count>=self.cfg['min_observations']:
            if self.confirmed_center is None or self.confirmed_epoch!=state.epoch:
                self.confirmed_center=self.center.copy()
            else:
                delta=self.center-self.confirmed_center
                self.confirmed_center+=delta*min(1.,self.cfg['confirmed_update_step_m']/max(np.linalg.norm(delta),1e-12))
            self.confirmed_epoch=state.epoch;self.confirmed_count=self.count
        d.update(accepted=True,reason='gate_consistent_track',observation_count=self.count,
                 observed_approach_error_m=float(np.linalg.norm(self.observed_error)))
        return True

    def resume_after_gap(self,gap):
        # Do not infer a plane crossing across a telemetry outage.
        if self.cross_started is not None:
            self.previous=None
            self.cross_started+=gap
        else:
            self.count=0;self.received=None;self.center=None
            self.confirmed_center=None;self.confirmed_count=0
            if self.started is not None:self.started+=gap
        self.stop_since=None
        if self.search_leg_since is not None:self.search_leg_since+=gap

    def collision_reference(self,reference,state):
        if self.local_center is None or state.epoch!=self.local_epoch:return reference
        from .safety import visual_gate_reference
        return visual_gate_reference(reference,reference.gate,self.local_center,self.local_normal,state)

    def search(self,m,state,now):
        from .safety import segment_reason
        n=np.asarray(m.target['normal'],float);side=np.cross([0.,0.,1.],n);up=np.array([0.,0.,1.])
        origin=np.asarray(m.point['position'],float) if self.search_origin is None else self.search_origin
        offsets=[-n*self.cfg['search_back_m'],side*self.cfg['search_lateral_m'],
                 -side*self.cfg['search_lateral_m'],up*self.cfg['search_vertical_m'],
                 -up*self.cfg['search_vertical_m'],np.zeros(3)]
        if self.search_goal is None or np.linalg.norm(self.search_goal-state.position)<.06 or now-self.search_leg_since>=self.cfg['search_leg_timeout_s']:
            for _ in offsets:
                offset=offsets[self.search_index%len(offsets)];self.search_index+=1
                goal=origin+offset
                height=state.ekf_z+goal[2]-state.position[2]
                if (m.cfg['trial']['ground_body_z']+m.cfg['body_radius']<height<=m.cfg['trial']['max_local_height_m']
                        and segment_reason(self.collision_reference(m.ref,state),m.cfg,state.position,goal) is None):
                    self.search_goal=goal;self.search_leg_since=now;break
                self.search_skipped+=1
            else:self.search_goal=state.position.copy();self.search_leg_since=now
        self.phase='GATE_REACQUIRE'
        return self.search_goal-state.position

    def guide(self,m,state,now):
        target=m.target;nominal=np.asarray(target['normal'],float)
        yaw=math.atan2(nominal[1],nominal[0]);heading=math.atan2(state.R_arena_body[1,0],state.R_arena_body[0,0])
        up_offset=np.array([0.,0.,self.cfg['aim_up_m']])
        if self.cross_started is None:
            error=np.asarray(m.point['position'])-state.position
            usable=(self.count>=self.cfg['min_observations'] and self.received is not None and
                    0<=now-self.received<=self.cfg['observation_gap_s'] and
                    np.linalg.norm(state.odom-self.observed_odom)<=.12)
            ring_style=self.cfg['ring_style_alignment']
            if ring_style:
                usable=self.confirmed_center is not None and self.confirmed_epoch==state.epoch
                if usable:
                    self.center=self.confirmed_center.copy()
                    self.normal=nominal/np.linalg.norm(nominal)  # Keep the planned passage direction.
            self.phase='GATE_PATH'
            if usable:
                # Validated visual pose drives both guidance and gate geometry.
                self.local_center=self.center.copy();self.local_normal=self.normal.copy();self.local_epoch=state.epoch
                error=self.center-self.normal*target['approach']+up_offset-state.odom
                self.search_origin=state.position+error
                self.search_goal=None
                yaw=math.atan2(self.normal[1],self.normal[0]);self.phase='GATE_ALIGN'
                side=np.cross([0.,0.,1.],self.normal)
                def inside(e):
                    return (abs(float(e@self.normal))<=self.cfg['depth_tolerance_m'] and
                            abs(float(e@side))<=self.cfg['align_tolerance_m'] and
                            abs(float(e[2]))<=self.cfg['vertical_tolerance_m'])
                entry_ok=(inside(error) and inside(self.observed_error) and
                    abs(wrap(yaw-heading))<=self.cfg['yaw_tolerance_rad'] and
                    entry_velocity_aligned(state.velocity,self.normal,self.cfg,m.cfg.get('mission_chain',{}).get('enabled',False)) and
                    abs(state.velocity[2])<=self.cfg['vertical_speed_mps'])
                if ring_style:
                    relative=state.odom-self.center
                    along=float(relative@self.normal)
                    lateral=min(self.cfg['align_tolerance_m'],target['width']/2-m.cfg['body_radius'])
                    vertical=min(self.cfg['vertical_tolerance_m'],target['height']/2-m.cfg['body_radius'])
                    arrival=max(0.,-along)/max(self.cfg['speed_mps'],float(state.velocity@self.normal))
                    intercept=relative+state.velocity*arrival-up_offset
                    entry_ok=(along<0 and along>=-target['approach']-self.cfg['depth_tolerance_m'] and
                        abs(float(relative@side))<lateral and abs(relative[2]-up_offset[2])<vertical and
                        abs(float(intercept@side))<lateral and abs(intercept[2])<vertical and
                        abs(wrap(yaw-heading))<=self.cfg['yaw_tolerance_rad'])
                if entry_ok:
                    from .safety import segment_reason,column_obstacle
                    speed=min(self.cfg['speed_mps'],m.cfg.get('gate_speed_limit',m.cfg['speed']))
                    distance=target['thickness']/2+m.cfg['body_radius']+self.cfg['exit_clearance_m']+speed**2/(2*self.cfg['brake_acceleration'])+.05
                    if m.cfg.get('mission_chain',{}).get('enabled'):distance=target['thickness']/2+m.cfg['body_radius']+self.cfg['exit_clearance_m']
                    exit_position=self.center+self.normal*distance+up_offset+state.position-state.odom
                    scene=self.collision_reference(m.ref,state)
                    self.local_rejection=segment_reason(scene,m.cfg,state.position,exit_position) or (None if m.cfg.get('mission_chain',{}).get('enabled') else column_obstacle(scene,m.cfg,exit_position,m.cfg['trial']['ground_body_z']))
                    if self.local_rejection is None:
                        self.cross_started=now;self.previous=state.odom.copy();self.phase='GATE_CROSS'
                        self.frozen_height=float(state.ekf_z+self.center[2]+up_offset[2]-state.odom[2])
            if self.started is None and np.linalg.norm(error)<.2:self.started=now
            if self.cross_started is None and not (ring_style and usable) and self.started is not None and now-self.started>self.cfg['search_timeout_s']:
                if not self.cfg['retry_search']:
                    m.fail('gate_not_visually_aligned');return np.zeros(3),yaw
                self.search_cycles+=1;self.started=now;self.count=0
                usable=False;self.search_goal=None
            if not usable and (np.linalg.norm(error)<.1 or self.search_origin is not None or self.search_goal is not None):
                error=self.search(m,state,now)
                yaw+=self.cfg['search_yaw_rad']*math.sin(now*2*math.pi/self.cfg['search_period_s'])
            if self.cross_started is None:return error,yaw
        n=self.normal;c=self.center;side=np.cross([0.,0.,1.],n)
        delta=state.odom-c;along=float(delta@n)
        half_w=target['width']/2-m.cfg['body_radius'];half_h=target['height']/2-m.cfg['body_radius']
        if half_w<=0 or half_h<=0 or abs(delta@side)>=half_w or abs(delta[2])>=half_h or now-self.cross_started>self.cfg['cross_timeout_s']:
            m.fail('gate_corridor_or_timeout');return np.zeros(3),yaw
        before=along if self.previous is None else float((self.previous-c)@n)
        if before<0<=along:
            hit=self.previous+(state.odom-self.previous)*(-before)/(along-before)
            if abs((hit-c)@side)<half_w and abs(hit[2]-c[2])<half_h:self.crossed=True
        self.previous=state.odom.copy()
        clearance=target['thickness']/2+m.cfg['body_radius']+self.cfg['exit_clearance_m']
        speed=min(self.cfg['speed_mps'],m.cfg.get('gate_speed_limit',m.cfg['speed']))
        if m.cfg.get('mission_chain',{}).get('enabled') and self.crossed and along>=clearance:
            self.done=True;self.phase='GATE_CROSS'
            return n*speed/.8,yaw
        stop_distance=clearance+speed**2/(2*self.cfg['brake_acceleration'])+.05
        goal=c+n*stop_distance+up_offset
        yaw=math.atan2(n[1],n[0])
        if along>=clearance and not self.braking_started:
            self.braking_started=True
            entry_speed=max(0.,float(state.velocity@n),float(m.last_velocity@n))
            self.stop_goal=state.odom+n*entry_speed**2/(2*self.cfg['brake_acceleration'])
        if not self.braking_started:
            self.phase='GATE_CROSS'
            error=n*speed/.8-side*float(delta@side)
            error[2]=up_offset[2]-delta[2]
        else:
            self.phase='GATE_BRAKE'
            # Stop velocity, never chase a distant exit point after body clearance.
            error=np.zeros(3)
            if along>=clearance and not self.risk_active and np.linalg.norm(state.velocity)<=self.cfg['stop_speed_mps'] and np.linalg.norm(m.last_velocity[:2])<=self.cfg['stop_speed_mps']:
                self.phase='GATE_STOP'
                self.stop_since=now if self.stop_since is None else self.stop_since
                if now-self.stop_since>=self.cfg['stop_hold_s']:
                    if self.crossed:self.done=True
                    else:m.fail('gate_crossing_unconfirmed_after_gap')
            else:self.stop_since=None
        return error,yaw

    def evidence(self,m,state,now):
        alignment=None
        if self.center is not None:
            error=self.center-self.normal*m.target['approach']+np.array([0.,0.,self.cfg['aim_up_m']])-state.odom
            alignment=dict(depth_m=float(error@self.normal),lateral_m=float(error@np.cross([0.,0.,1.],self.normal)),vertical_m=float(error[2]))
        return dict(frozen_height_m=self.frozen_height,
                    stop_goal_odom=None if self.stop_goal is None else self.stop_goal.tolist(),
                    prediction_recovery=self.risk_active,prediction_risk=self.risk_reason,
                    collision_frame='visual_gate_local' if self.local_center is not None else 'planned_arena',
                    local_gate_center_odom=None if self.local_center is None else self.local_center.tolist(),
                    gate_pose_frozen=self.cross_started is not None,local_path_rejection=self.local_rejection,
                    alignment_error=alignment,guidance_phase=self.phase,observation_count=max(self.count,self.confirmed_count) if self.cfg['ring_style_alignment'] else self.count,
                    live_observation_count=self.count,confirmed_center_retained=self.confirmed_center is not None,plane_crossed=self.crossed,
                    aim_up_m=self.cfg['aim_up_m'],search_cycles=self.search_cycles,search_skipped=self.search_skipped,
                    search_goal=None if self.search_goal is None else self.search_goal.tolist(),
                    gate_complete=self.done,completion=('visual_gate_plane_crossing_and_body_clearance' if m.cfg.get('mission_chain',{}).get('enabled') else 'visual_gate_plane_crossing_and_stop'),
                    crossing_evidence='host_odometry_relative_to_visual_plane',
                    stop_elapsed_s=0. if self.stop_since is None else now-self.stop_since,
                    gate_center_odom=None if self.center is None else self.center.tolist())
