"""Relative visual guidance and evidence-based completion for marker sequences.

Reception liveness is distinct from camera latency: old capture timestamps are
allowed by policy, but a frozen accepted observation cannot authorize completion.
"""
import math
import numpy as np
from .geometry import wrap

DEFAULTS = dict(min_observations=3, observation_gap_s=.75, blind_travel_m=.12,
                consistency_m=.3, acquire_radius_m=.35, search_timeout_s=60.,
                search_yaw_amplitude_rad=.65, search_period_s=6.,
                alignment_step_m=.02, degraded_speed_mps=.12,
                completion_yaw_rad=.35, bearing_min_side_px=5., bearing_speed_mps=.06,
                bearing_max_travel_m=.3, bearing_max_time_s=5., bearing_yaw_tolerance_rad=.2, endpoint_tolerance_m=.05,
                moving_search_yaw_rad=.25, search_lateral_m=.4, search_forward_m=.2,
                search_backward_m=.25, search_vertical_m=.15, search_leg_timeout_s=8.)


def settings(cfg):
    values=dict(DEFAULTS, **cfg.get('sequence_guidance', {}))
    if set(values)!=set(DEFAULTS):
        raise ValueError('unknown sequence_guidance setting')
    for key,value in values.items():
        if type(value) not in (int,float) or not math.isfinite(value) or value<=0:
            raise ValueError('invalid sequence_guidance '+key)
    if type(values['min_observations']) is not int or values['min_observations']<3:
        raise ValueError('min_observations must be an integer >=3')
    if values['search_yaw_amplitude_rad']>math.pi/2 or values['completion_yaw_rad']>math.pi/2:
        raise ValueError('sequence yaw bounds must be <= pi/2')
    if values['moving_search_yaw_rad']>.4:
        raise ValueError('moving search yaw must be <=0.4 rad')
    return values


class SequenceGuidance:
    def __init__(self,cfg):
        self.cfg=settings(cfg)
        self.reset()

    def reset(self):
        self.received=None
        self.observed_odom=None
        self.measured_error=None
        self.search_since=None
        self.search_goal=None
        self.search_index=0
        self.search_leg_since=None
        self.search_skipped=0
        self.diagnostic={'accepted':False,'reason':'no_observation'}
        self.bearing=None
        self.bearing_received=None
        self.bearing_frame=-1
        self.bearing_count=0
        self.bearing_active_s=0.
        self.bearing_previous_odom=None
        self.bearing_travel=0.
        self.bearing_command_travel=0.
        self.bearing_last_tick=None

    def resume_after_gap(self,gap):
        # A radio pause is not a new acquisition attempt: retain creep limits.
        saved=(self.search_since,self.bearing_active_s,self.bearing_travel,self.bearing_command_travel)
        goal,index,leg=self.search_goal,self.search_index,self.search_leg_since
        self.reset()
        search,active,travel,commanded=saved
        self.search_since=None if search is None else search+gap
        self.bearing_active_s=active
        self.bearing_travel=travel
        self.bearing_command_travel=commanded
        self.search_goal=goal;self.search_index=index
        self.search_leg_since=None if leg is None else leg+gap

    def observe_bearing(self,m,obs,state,now):
        if (m.failed or obs.object_id!=m.target['id'] or obs.epoch!=state.epoch
                or obs.frame<=self.bearing_frame or obs.min_side_px<self.cfg['bearing_min_side_px']):
            return False
        ray=np.asarray(obs.direction_body,float)
        if ray.shape!=(3,) or not np.isfinite(ray).all() or ray[0]<=0 or np.linalg.norm(ray)<.9:
            return False
        world=state.R_arena_body@(ray/np.linalg.norm(ray))
        if (self.bearing_received is None or now-self.bearing_received>.35 or
                (self.bearing is not None and np.dot(world,self.bearing)<math.cos(.3))):
            self.bearing_count=0
        self.bearing=world;self.bearing_received=now;self.bearing_frame=obs.frame
        self.bearing_count+=1
        return True

    def observe(self,m,obs,state,now):
        d=dict(accepted=False,reason='',frame=obs.frame,marker_id=m.target['marker_id'],
               object_id=obs.object_id)
        self.diagnostic=d
        def reject(reason):
            d['reason']=reason
            return False
        if m.failed or obs.kind!='marker' or obs.object_id!=m.target['id']:
            return reject('wrong_target_or_inactive')
        if obs.epoch!=state.epoch:return reject('epoch_mismatch')
        if obs.frame<=m.last_frame:return reject('duplicate_or_reordered_frame')
        relative=np.asarray(obs.relative_body,float)
        if relative.shape!=(3,) or not np.isfinite(relative).all() or relative[0]<=0:
            return reject('invalid_relative_position')
        if not math.isfinite(obs.error_px) or obs.error_px>m.cfg['max_reprojection_px']:
            return reject('reprojection_error')
        world=state.R_arena_body@relative
        innovation=np.asarray(m.target['position'])-(state.position+world)
        d['map_innovation_m']=float(np.linalg.norm(innovation))
        d['map_measured']=bool(m.target.get('measured'))
        # An approximate map is a route hint, not a veto against relative vision.
        if m.target.get('measured') and np.linalg.norm(innovation)>m.cfg['map_innovation_limit']:
            return reject('surveyed_map_innovation')
        landmark=state.odom+world
        expired=self.received is None or now-self.received>self.cfg['observation_gap_s']
        inconsistent=m.landmark_odom is not None and np.linalg.norm(landmark-m.landmark_odom)>self.cfg['consistency_m']
        if expired or inconsistent:
            m.count=0
            m.landmark_odom=None
        m.last_frame=obs.frame
        m.observation=obs
        m.landmark_odom=landmark if m.landmark_odom is None else .7*m.landmark_odom+.3*landmark
        normal=np.asarray(m.target['normal'],float).copy();normal/=np.linalg.norm(normal)
        m.normal=normal
        m.count+=1
        self.received=now
        self.observed_odom=state.odom.copy()
        self.measured_error=world+normal*m.target['standoff']
        d.update(accepted=True,reason='consistent_track' if m.count>=self.cfg['min_observations'] else 'building_track',
                 observation_count=m.count,track_restarted=bool(inconsistent),relative_body_m=relative.tolist(),
                 observed_target_error_m=float(np.linalg.norm(self.measured_error)))
        return True

    def usable(self,m,state,now):
        return (m.count>=self.cfg['min_observations'] and self.received is not None
                and 0<=now-self.received<=self.cfg['observation_gap_s']
                and np.linalg.norm(state.odom-self.observed_odom)<=self.cfg['blind_travel_m'])

    def error(self,m,state,now):
        if m.point['event_type']=='OBSERVE_MARKER' and self.usable(m,state,now):
            return m.landmark_odom+m.normal*m.target['standoff']-state.odom,'vision_corrected'
        return np.asarray(m.point['position'])-state.position,'planned_path'

    def search_leg(self,m,state,now):
        from .safety import segment_reason
        center=np.asarray(m.point['position'],float)
        n=np.asarray(m.target['normal'],float);n=n/np.linalg.norm(n)
        side=np.cross([0.,0.,1.],n);side/=np.linalg.norm(side)
        up=np.array([0.,0.,1.])
        lateral=self.cfg['search_lateral_m'];z=self.cfg['search_vertical_m']
        # Do not deliberately search through the nominal marker plane.
        forward=min(self.cfg['search_forward_m'],max(0.,m.target['standoff']-m.cfg['body_radius']))
        offsets=[side*lateral/2,-side*lateral/2,-n*forward,n*self.cfg['search_backward_m'],
                 side*lateral,-side*lateral,up*z,-up*z,side*lateral/2+up*z,
                 -side*lateral/2-up*z,np.zeros(3)]
        reached=self.search_goal is not None and np.linalg.norm(self.search_goal-state.position)<=.06
        expired=self.search_leg_since is not None and now-self.search_leg_since>=self.cfg['search_leg_timeout_s']
        if self.search_goal is None or reached or expired:
            # Bounded work; blocked candidates are skipped rather than commanded.
            for _ in offsets:
                candidate=center+offsets[self.search_index%len(offsets)]
                self.search_index+=1
                reason=('height_limit' if (candidate[2]>m.cfg['trial']['max_local_height_m'] or
                        candidate[2]<m.cfg['trial']['ground_body_z']+m.cfg['body_radius'] or
                        state.ekf_z+candidate[2]-state.position[2]>m.cfg['trial']['max_local_height_m']) else
                        segment_reason(m.ref,m.cfg,state.position,candidate))
                if reason is None and np.linalg.norm(candidate-state.position)>.06:
                    self.search_goal=candidate;self.search_leg_since=now
                    break
                self.search_skipped+=1
            else:
                self.search_goal=state.position.copy();self.search_leg_since=now
        return self.search_goal-state.position

    def guide(self,m,state,now):
        # Count measured travel only following a bearing-approach command.
        # Route travel, turns and grid search must not consume its small budget.
        if self.bearing_previous_odom is not None:
            self.bearing_travel+=float(np.linalg.norm((state.odom-self.bearing_previous_odom)[:2]))
        self.bearing_previous_odom=None
        dt=.05 if self.bearing_last_tick is None else max(0.,min(.2,now-self.bearing_last_tick))
        self.bearing_last_tick=now
        error,source=self.error(m,state,now)
        nominal_yaw=m.point['yaw']
        recent=(self.bearing_received is not None and 0<=now-self.bearing_received<=.35)
        if source=='vision_corrected':
            self.search_since=None
            self.search_goal=None
            m.phase='SERVO'
            return error,nominal_yaw
        # Observations being absent, incomplete or lost do NOT stop route travel.
        # Only reaching the actual planned endpoint starts the local search budget.
        if self.search_since is None and np.linalg.norm(error)>self.cfg['endpoint_tolerance_m']:
            m.phase='PATH_SEARCH'
            yaw=nominal_yaw+self.cfg['moving_search_yaw_rad']*math.sin(2*math.pi*now/self.cfg['search_period_s'])
            if recent:
                correction=wrap(math.atan2(self.bearing[1],self.bearing[0])-nominal_yaw)
                yaw=nominal_yaw+float(np.clip(correction,-self.cfg['moving_search_yaw_rad'],self.cfg['moving_search_yaw_rad']))
            return error,yaw
        self.search_since=now if self.search_since is None else self.search_since
        if now-self.search_since>=self.cfg['search_timeout_s']:
            if m.cfg.get('mission_chain',{}).get('retry_perception'):
                self.search_since=now;self.search_goal=None
                self.diagnostic.update(reason='marker_search_restarted',accepted=False)
            else:
                m.fail('marker_not_visually_confirmed:'+str(m.target['marker_id']))
                return np.zeros(3),nominal_yaw
        m.phase='LOCAL_SEARCH'
        delta=np.asarray(m.target['position'])-state.position
        yaw=math.atan2(delta[1],delta[0])
        yaw+=self.cfg['moving_search_yaw_rad']*math.sin(2*math.pi*(now-self.search_since)/self.cfg['search_period_s'])
        if recent and self.bearing_count>=3:
            yaw=math.atan2(self.bearing[1],self.bearing[0])
            heading=math.atan2(state.R_arena_body[1,0],state.R_arena_body[0,0])
            within=(self.bearing_active_s+dt<=self.cfg['bearing_max_time_s']+1e-9 and
                    max(self.bearing_travel,self.bearing_command_travel)<self.cfg['bearing_max_travel_m'])
            if within and abs(wrap(yaw-heading))<=self.cfg['bearing_yaw_tolerance_rad']:
                speed=self.cfg['bearing_speed_mps']
                direction=np.array([math.cos(yaw),math.sin(yaw),0.])
                from .safety import segment_reason
                if segment_reason(m.ref,m.cfg,state.position,state.position+direction*.1) is None:
                    error=direction*speed/.8
                    self.bearing_command_travel+=speed*dt
                    self.bearing_active_s+=dt
                    self.bearing_previous_odom=state.odom.copy()
                    if self.search_leg_since is not None:self.search_leg_since+=dt
                    m.phase='BEARING_APPROACH'
                    return error,yaw
        # Choose/check a grid leg only when it will actually be used.
        error=self.search_leg(m,state,now)
        return error,yaw

    def evidence(self,m,state,now):
        error,source=self.error(m,state,now)
        radius=m.target.get('trigger_radius_m',.1)
        yaw=math.atan2(state.R_arena_body[1,0],state.R_arena_body[0,0])
        yaw_error=abs(wrap(m.point['yaw']-yaw))
        observed=None if self.measured_error is None else float(np.linalg.norm(self.measured_error))
        qualified=(m.point['event_type']=='OBSERVE_MARKER' and source=='vision_corrected'
                   and observed is not None and observed<=radius and np.linalg.norm(error)<=radius
                   and yaw_error<=self.cfg['completion_yaw_rad'])
        return dict(target_error_m=float(np.linalg.norm(error)),target_error_odom=error.tolist(),
                    observed_target_error_m=observed,goal_source=source,trigger_radius_m=radius,
                    qualified=bool(qualified),completion='visual_proximity_trigger',
                    planned_endpoint_error_m=float(np.linalg.norm(np.asarray(m.point['position'])-state.position)),
                    search_elapsed_s=0. if self.search_since is None else now-self.search_since,
                    search_goal=None if self.search_goal is None else self.search_goal.tolist(),
                    search_skipped=self.search_skipped,
                    bearing_count=self.bearing_count,bearing_travel_m=max(self.bearing_travel,self.bearing_command_travel),
                    bearing_active_s=self.bearing_active_s,
                    observation_count=m.count,observation_frame=None if m.observation is None else m.observation.frame,
                    reception_gap_s=None if self.received is None else now-self.received,
                    yaw_error_rad=yaw_error,speed_mps=float(np.linalg.norm(state.velocity)),guidance_phase=m.phase)
