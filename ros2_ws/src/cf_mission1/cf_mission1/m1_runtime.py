"""Ground-start marker missions with shared takeoff, landing and disarm handling."""
import math
import uuid
import numpy as np
from .runtime import Runtime
from .telemetry import HostEstimator
from .perception import Perception
from .reference import assumption_accepted, vision_age_ok
from .geometry import rz, limit, wrap
from .safety import corridor_reason


from .m1_guidance import M1Guidance
from .landing_evidence import LandingEvidence
from .m1_sequence import M1Sequence


class M1Runtime(Runtime):
    def __init__(self, reference, cfg):
        issues = reference.readiness(cfg)
        if reference.mode not in ('marker_trial','marker_sequence'):
            issues.append('marker_trial reference required')
        trial = cfg['trial']
        if trial.get('landing_velocity_mode','xyz') not in ('xyz','vertical'):
            issues.append('invalid landing_velocity_mode')
        if not math.isfinite(trial.get('landing_vertical_speed_max_mps',.08)) or trial.get('landing_vertical_speed_max_mps',.08)<=0:
            issues.append('invalid landing_vertical_speed_max_mps')
        if not trial.get('marker_facing_verified') and not assumption_accepted(cfg,'trial.marker_facing_verified'):
            issues.append('marker facing direction must be surveyed for this trial')
        if not trial.get('landing_area_verified') and not assumption_accepted(cfg,'trial.landing_area_verified'):
            issues.append('flat landing area and ground height must be verified')
        if reference.mode=='marker_trial' and (not math.isfinite(trial['hold_s']) or trial['hold_s']<=0):
            issues.append('hold_s must be positive and finite')
        if reference.mode == 'marker_trial' and not np.isclose(reference.markers[0]['standoff'],1.):
            issues.append('this trial requires 1 metre standoff')
        for marker in reference.markers:
            normal=np.asarray(marker['normal'],float)
            if normal.shape!=(3,) or not np.isfinite(normal).all() or np.linalg.norm(normal)<1e-6 or abs(normal[2])>.01:
                issues.append('upright nonzero finite marker normal required')
            for key, value in [('standoff',marker.get('standoff')),('trigger_radius_m',marker.get('trigger_radius_m',trial.get('arrival_tolerance_m',.1)))]:
                if type(value) not in (int,float) or not math.isfinite(value) or value<=0:
                    issues.append('invalid marker '+key)
        if trial.get('vertical_takeoff',False):
            if not np.isclose(trial.get('takeoff_height_m',1.),reference.points[0]['position'][2]):
                issues.append('vertical takeoff height must match reference start height')
            for key,default in (('airborne_speed_limit',.35),('airborne_check_timeout_s',3.)):
                value=trial.get(key,default)
                if not isinstance(value,(int,float)) or not math.isfinite(value) or value<=0:
                    issues.append('invalid '+key)
        if issues:
            raise ValueError('; '.join(issues))
        positive = ('takeoff_speed','landing_speed','landing_tof_max_m','landing_height_tolerance_m',
                    'landing_settle_s','phase_timeout_s','ready_s')
        if any(not math.isfinite(trial[k]) or trial[k] <= 0 for k in positive):
            raise ValueError('invalid trial limits')
        if not np.isfinite(trial['ground_body_z']) or not 0 <= trial['ground_body_z'] < .15:
            raise ValueError('ground_body_z must be surveyed body origin height [0,.15)')
        if not np.isclose(cfg['registration']['arena_start'][2],trial['ground_body_z']):
            raise ValueError('ground-start registration required, not airborne registration')
        self.reference, self.cfg = reference, cfg
        self.handoff_ready=False;self.handoff_velocity=np.zeros(3);self.chain_landing_reason=''
        self.progress=M1Sequence(reference) if reference.mode=='marker_sequence' else None
        self.estimator = HostEstimator(dict(cfg,require_motor_permission=False))
        self.mission = M1Guidance(reference,cfg)
        self.perception = Perception(cfg)
        self.last_image_stamp = -math.inf
        self.frame = 0
        self.state = None
        self.error = None
        self.phase = 'WAIT_READY'
        self.phase_since = None
        self.ready_since = self.hold_since = None
        self.floor_local = self.height = None
        self.last_tick = None
        self.landing_xy = None
        self.landing_timeout=None
        self.landing = LandingEvidence()
        from .landing_guidance import LandingDescent
        self.descent=LandingDescent(cfg)
        self.run_id = str(uuid.uuid4())
        self.events = []
        self.abort_reason = ''
        self.arm_requested = False
        self.held_s = 0.
        self.last_world_xy=np.zeros(3)
        self.landing_requested=False
        self.horizontal_ready=not cfg["trial"].get("vertical_takeoff",False)
        self.horizontal_since=None
        self.level_landing=False
        self.navigation_origin=None
        self.first_fault_reason=None
        self.tracking=None
        self.last_marker_completion=None
        self.link_pause_since=None
        self.link_status={'state':'normal'}

    def image(self, image, received_at):
        from .link_recovery import critical_age
        if self.estimator.link_policy['enabled'] and critical_age(self.estimator,received_at)>self.estimator.link_policy['soft_age_s']:
            self.last_image_stamp=max(self.last_image_stamp,received_at-self.cfg['camera_latency_s'])
            return 0
        if self.phase in ('LAND','STOPPING','DONE','FAULT') or self.link_pause_since is not None:
            # Landing uses its established state/column, never a moving visual route alignment.
            self.last_image_stamp=max(self.last_image_stamp,received_at-self.cfg['camera_latency_s'])
            return 0
        if (self.cfg['trial'].get('rebase_after_takeoff',False) and
                self.navigation_origin is None):
            # Camera liveness still matters, but no floor/takeoff detections
            # enter the path follower or change its arena registration.
            stamp=received_at-self.cfg['camera_latency_s']
            if stamp>self.last_image_stamp:
                self.last_image_stamp=stamp
                self.frame+=1
            return 0
        try:return super().image(image,received_at)
        except Exception as exc:
            if not self.cfg.get('mission_chain',{}).get('retry_perception'):raise
            self.last_image_stamp=max(self.last_image_stamp,received_at-self.cfg['camera_latency_s'])
            self.perception.diagnostics=dict(reason='perception_error_retry',error=type(exc).__name__)
            return 0

    def begin_navigation(self, now):
        origin=np.array(self.reference.points[0]['position'],float)
        # Preserve actual host height at handoff, including the takeoff climb.
        origin[2]=self.state.position[2]
        self.state,self.error=self.estimator.rebase_navigation(origin,now)
        if self.state is None:
            self.transition('FAULT',now)
            return
        self.mission=M1Guidance(self.reference,self.cfg)
        self.mission.height=self.height
        self.last_world_xy[:]=0.
        self.hold_since=None
        self.held_s=0.
        self.navigation_origin=dict(stamp=now,arena_position=origin.tolist(),
                                    onboard_z=self.state.ekf_z,
                                    ground_onboard_z=self.floor_local)
        self.events.append(dict(time=now,phase='NAVIGATION_ORIGIN',**self.navigation_origin))

    def record_task_completion(self, object_id, now):
        if self.progress is None:return
        result=self.progress.record(object_id,self.tracking or {},now,self.state)
        if result is not None:
            if self.cfg.get('mission_chain',{}).get('enabled'):
                result.update(disposition='handoff',handoff_ready=True)
            self.events.append(dict(time=now,phase='M1_COMPLETE',result=result))

    def start_map_retreat(self, state, now, reason, scene):
        # A map intersection is a model prediction, not evidence of physical contact.
        yaw=math.atan2(state.R_arena_body[1,0],state.R_arena_body[0,0])
        self.map_retreat=dict(origin=state.position.copy(),direction=rz(yaw)@np.array([-1.,0.,0.]),
                              height=float(state.ekf_z),yaw=yaw,reason=reason,scene=scene)
        self.hold_since=None;self.held_s=0.
        self.events.append(dict(time=now,phase='MAP_RETREAT',reason=reason))

    def map_retreat_command(self, state, now):
        from .safety import segment_reason
        r=self.map_retreat
        goal=r['origin']+r['direction']*.35
        error=goal-state.position;error[2]=0.
        clear=segment_reason(r['scene'],self.cfg,state.position,state.position) is None
        arrived=np.linalg.norm(error)<.06
        self.tracking=dict(guidance_phase='MAP_RETREAT' if not arrived else 'MAP_REACQUIRE',
                           reason=r['reason'],retreat_goal=goal.tolist(),gate_complete=False)
        # Check the retreat destination. If it is also blocked in the map, keep
        # publishing hover and scan; never convert the map disagreement to LAND.
        endpoint_clear=segment_reason(r['scene'],self.cfg,goal,goal) is None
        retreat_clear=endpoint_clear and (not clear or segment_reason(r['scene'],self.cfg,state.position,goal) is None)
        v=limit(error,min(.15,self.cfg['speed'])) if retreat_clear and not arrived else np.zeros(3)
        body=rz(math.atan2(state.R_arena_body[1,0],state.R_arena_body[0,0])).T@v
        yaw_error=wrap(r['yaw']-math.atan2(state.R_arena_body[1,0],state.R_arena_body[0,0]))
        rate=float(np.clip(yaw_error+(0. if np.linalg.norm(v)>0 else .2*math.sin(now)),-.4,.4))
        self.mission.last_tick=now;self.mission.last_velocity=v.copy();self.last_world_xy=v.copy()
        self.height=r['height'];self.mission.height=self.height
        if arrived and clear:
            if self.mission.gate_guidance is not None:
                from .gate_guidance import GateGuidance
                self.mission.gate_guidance=GateGuidance(self.cfg)
            else:self.mission.sequence.reset()
            self.mission.failed=False;self.mission.reason='';self.mission.phase='TRANSIT'
            self.map_retreat=None;self.phase_since=now
            self.events.append(dict(time=now,phase='MAP_RETRY'))
        return dict(valid=True,action='hover',mode='hover',height=self.height,
                    vx=float(body[0]),vy=float(body[1]),vz=0.,yaw_rate=rate)

    def marker_dwell_ready(self, qualified, now):
        dwell=float(self.mission.target.get('alignment_hold_s',0.))
        if not dwell:return qualified
        obs=self.mission.observation
        gap=self.tracking.get('reception_gap_s')
        qualified=qualified and gap is not None and gap<=self.mission.sequence.cfg['observation_gap_s']
        if qualified:
            self.hold_since=now if self.hold_since is None else self.hold_since
            self.held_s=now-self.hold_since
            ready=self.held_s>=dwell and obs is not None and obs.stamp>=self.hold_since+dwell
        else:
            self.hold_since=None;self.held_s=0.;ready=False
        self.tracking.update(required_hold_s=dwell,hold_elapsed_s=self.held_s)
        return ready

    def complete_marker(self, now):
        marker=self.mission.target
        self.mission.completed.append(marker['id'])
        if self.reference.mode == 'marker_sequence':
            self.last_marker_completion=dict(time=now,phase='MARKER_COMPLETE',object_id=marker['id'],
                                    marker_id=marker['marker_id'],held_s=self.held_s,
                                    completion='visual_proximity_trigger',tracking=self.tracking)
            self.events.append(self.last_marker_completion)
        self.record_task_completion(marker['id'],now)
        if self.reference.mode == 'marker_sequence' and self.mission.index < len(self.reference.points)-1:
            self.mission.advance()
            self.hold_since=None
            self.held_s=0.
            self.tracking=None
            self.transition('APPROACH',now)
        else:
            self.start_landing(now)

    def request_landing(self):
        self.landing_requested=True

    def transition(self, phase, now):
        if phase=='FAULT' and self.first_fault_reason is None:
            self.first_fault_reason=self.error or self.abort_reason or 'unspecified_fault'
        self.phase, self.phase_since = phase, now
        self.events.append(dict(time=now,phase=phase))

    def start_landing(self, now, reason=''):
        self.abort_reason = reason
        from .landing_guidance import LandingDescent
        self.descent=LandingDescent(self.cfg)
        trial=self.cfg['trial'];landing=self.descent.cfg
        span=max(0.,float(self.height)-(self.floor_local or 0.))
        if 'E' in self.estimator.blocks:
            span=max(span,self.estimator.blocks['E'][2]['range.zrange']/1000.)
        near=min(span,landing['near_ground_m'])
        duration=(span-near)/trial['landing_speed']+near/min(trial['landing_speed'],landing['near_ground_speed_mps'])
        self.landing_timeout=max(trial['phase_timeout_s'],duration+trial['landing_settle_s']+3.)
        self.level_landing=not self.horizontal_ready
        self.landing_xy = self.state.position[:2].copy()
        self.transition('LAND',now)

    def update_state(self, now):
        vertical=self.cfg['trial'].get('vertical_takeoff',False)
        self.estimator.vertical_only=vertical and (self.phase in ('WAIT_READY','ARMING','TAKEOFF','AIRBORNE_CHECK') or self.level_landing)
        self.estimator.allow_ground_tof_invalid=(self.phase in ('WAIT_READY','ARMING') or
            (self.phase=='TAKEOFF' and self.floor_local is not None and
             'A' in self.estimator.blocks and
             self.estimator.blocks['A'][2]['stateEstimate.z']-self.floor_local<=.10))
        self.state,self.error=self.estimator.update(now)
        return self.state,self.error

    def tick(self, now):
        self.update_state(now)
        state = self.state
        dt = .05 if self.last_tick is None else now-self.last_tick
        self.last_tick = now
        command = dict(stamp=now,valid_until=now+.15,valid=False,action='none',
                       vx=0.,vy=0.,vz=0.,yaw_rate=0.,height=None,mode='hover',
                       frame_id='body_heading_flu',height_frame='onboard_local_z',
                       source_epoch=self.estimator.epoch,run_id=self.run_id)
        def finish():
            command.update(task=self.mission.point['object_id'],completed=list(self.mission.completed),
                           m1_status=None if self.progress is None else self.progress.status(self.phase,self.abort_reason,self.first_fault_reason),
                           marker_count=len(self.reference.markers),phase=self.phase,reason=self.first_fault_reason or self.error or self.abort_reason,
                           current_state_error=self.error,tracking=self.tracking,link_recovery=self.link_status,
                           mission_success=(self.phase=='DONE' and all(o['id'] in self.mission.completed for o in self.reference.markers)
                                            and (self.reference.gate is None or self.reference.gate['id'] in self.mission.completed)
                                            and not self.abort_reason and self.first_fault_reason is None),
                           markers_complete=all(o['id'] in self.mission.completed for o in self.reference.markers),
                           gate_complete=self.reference.gate is not None and self.reference.gate['id'] in self.mission.completed,
                           vision_diagnostics=getattr(self,'vision_diagnostics',{}),
                           observation_diagnostics=(self.mission.gate_guidance.diagnostic if self.mission.target['kind']=='gate' and self.mission.gate_guidance else self.mission.sequence.diagnostic if self.mission.sequence else {}),
                           route_alignment=getattr(self.estimator,'route_alignment',None),
                           last_marker_completion=self.last_marker_completion,
                           landing_checks=self.landing.checks,
                           landing_control=self.descent.diagnostics,
                           landing_diagnostics=getattr(self.landing,'diagnostics',{}),
                           landing_velocity_mode=self.cfg['trial'].get('landing_velocity_mode','xyz'),
                           landing_settle_elapsed_s=0. if self.landing.since is None else now-self.landing.since,
                           hold_elapsed_s=self.held_s,
                           navigation_origin=self.navigation_origin,
                           estimator_diagnostics=self.estimator.diagnostics(now),
                           experimental_assumptions=self.cfg.get('experimental',{}),
                           calibration_id=self.perception.calibration.metadata.get('calibration_id'),
                           calibration_sha256=self.perception.calibration.sha256,
                           navigation=None if state is None else dict(arena_position=state.position.tolist(),
                               host_odom=state.odom.tolist(),sigma_heuristic_m=state.sigma))
            if command.get('m1_status') is not None and self.handoff_ready:
                command['m1_status'].update(disposition='handoff',handoff_ready=True)
            return command
        if self.handoff_ready:
            if self.landing_requested:
                self.handoff_ready=False
                self.start_landing(now,self.chain_landing_reason)
            else:
                if state is not None:
                    yaw=math.atan2(state.R_arena_body[1,0],state.R_arena_body[0,0])
                    body=rz(yaw).T@self.handoff_velocity
                    command.update(valid=True,action='hover',mode='gate_cross',height=self.height,vx=float(body[0]),vy=float(body[1]))
                return finish()
        if self.phase in ('FAULT','DONE'):
            return finish()
        from .link_recovery import critical_age,hold_allowed,recoverable,gate_tof_continuation_allowed
        link=self.estimator.link_policy
        if (link['enabled'] and self.phase in ('TAKEOFF','AIRBORNE_CHECK','APPROACH','HOLD','LAND')
                and 0<dt<=.2 and self.height is not None):
            age=critical_age(self.estimator,now)
            gate=self.mission.gate_guidance
            crossing_tof_grace=(self.phase=='APPROACH' and state is not None and self.link_pause_since is None
                and gate is not None and gate.cross_started is not None and gate.phase in ('GATE_CROSS','GATE_BRAKE','GATE_STOP')
                and not gate.risk_active and gate_tof_continuation_allowed(self.estimator,now,gate.frozen_height))
            if crossing_tof_grace:
                self.link_status=dict(state='gate_tof_grace_continue',remaining_s=max(0.,self.estimator.tof_grace-(now-self.estimator.last_valid_tof)))
            elif self.link_status.get('state')=='gate_tof_grace_continue':self.link_status={'state':'normal'}
            degraded=(self.estimator.tof_degraded and not crossing_tof_grace) or age>link['soft_age_s'] or (state is None and recoverable(self.error))
            if degraded or self.link_pause_since is not None:
                if not degraded and state is not None:
                    gap=now-self.link_pause_since
                    self.link_status=dict(state='recovered_resumed',gap_s=gap,task=self.mission.target['id'])
                    self.link_pause_since=None
                    self.estimator.link_pause_active=False
                    self.phase_since+=gap
                    # Keep route alignment/index, discard pre-gap image evidence,
                    # and restart the velocity ramp from zero.
                    self.mission.last_tick=now-.05
                    self.mission.last_velocity[:]=0.
                    self.mission.last_yaw_rate=0.
                    self.mission.height=self.height
                    if self.mission.gate_guidance is not None:
                        self.mission.gate_guidance.resume_after_gap(gap)
                    if self.mission.sequence is not None:
                        self.mission.sequence.resume_after_gap(gap)
                        self.mission.observation=None
                        self.mission.landmark_odom=None
                        self.mission.count=0
                        self.mission.phase='TRANSIT'
                else:
                    self.link_pause_since=now if self.link_pause_since is None else self.link_pause_since
                    self.estimator.link_pause_active=True
                    self.landing.since=None
                    self.landing.current_valid=False
                    self.link_status=dict(state='holding',critical_age_s=age,gap_s=now-self.link_pause_since)
                    if hold_allowed(self.estimator,now,self.link_pause_since):
                        command.update(valid=True,action='hover',mode='link_hold',height=self.height)
                        return finish()
                    self.link_status['state']='expired_or_unrecoverable'
                    self.error=self.error or 'telemetry_gap_expired'
                    self.transition('FAULT',now)
                    return finish()

        if self.phase == 'STOPPING':
            gblock=self.estimator.blocks.get('G')
            if gblock and 0 <= now-gblock[0] < .6*self.estimator.delay_multiplier:
                g=gblock[2]
                if self.estimator.fault or int(g['supervisor.info'])&((1<<5)|(1<<6)|(1<<7)|(1<<11)):
                    self.error='fault_during_disarm';self.transition('FAULT',now);return finish()
                if not int(g['ddSafety.flags'])&1 and not int(g['supervisor.info'])&(1<<4):
                    self.error=None;self.transition('DONE',now);return finish()
            if now-self.phase_since>3.:
                self.error='disarm_confirmation_timeout';self.transition('FAULT',now);return finish()
            command.update(valid=state is not None,action='stop',height=self.height)
            return finish()
        if state is None or not 0 < dt <= .2:
            self.ready_since = None
            if self.phase != 'WAIT_READY':
                self.error = self.error or 'timer_gap'
                self.transition('FAULT',now)
            return finish()
        image_ok = vision_age_ok(self.cfg,now-self.last_image_stamp,.5)
        trial = self.cfg['trial']
        g = self.estimator.blocks['G'][2]
        flags,info = int(g['ddSafety.flags']),int(g['supervisor.info'])
        airborne = bool(info & (1<<4))
        motor_ok = bool(flags & 1 and info & (1<<3))
        if self.landing_requested and self.phase == 'WAIT_READY':
            self.abort_reason='operator_cancelled_before_arm';self.transition('DONE',now)
            return finish()
        if self.landing_requested and self.phase not in ('WAIT_READY','ARMING','LAND'):
            self.start_landing(now,'operator_requested_landing')
        if self.phase == 'WAIT_READY':
            if airborne:
                self.error='trial_requires_ground_start'; self.transition('FAULT',now)
                return finish()
            tof = self.estimator.blocks['E'][2]['range.zrange']/1000
            grounded = ((trial.get('vertical_takeoff',False) or 0 <= tof <= trial['landing_tof_max_m']) and
                        np.linalg.norm(state.velocity)<.05 and
                        abs(state.ekf_z-trial['ground_body_z']) < trial['landing_height_tolerance_m'])
            command['readiness'] = dict(
                camera_fresh=bool(0 <= now-self.last_image_stamp <= .5),
                camera_accepted=bool(image_ok),
                vision_age_checks=self.cfg.get('vision_age_checks',True),
                camera_age_s=None if not math.isfinite(self.last_image_stamp) else now-self.last_image_stamp,
                ground_state_ok=bool(grounded), ekf_z=float(state.ekf_z),
                vertical_speed=float(state.velocity[2]), can_arm=bool(info & 1 or motor_ok),
                supervisor_info=info)
            waiting=[]
            if not image_ok:waiting.append('camera_missing_or_stale')
            if not grounded:waiting.append('ground_state_not_ready')
            if not (info & 1 or motor_ok):waiting.append('firmware_arm_not_allowed')
            if waiting:
                self.error=';'.join(waiting)
                self.ready_since = None
                return finish()
            self.ready_since = now if self.ready_since is None else self.ready_since
            if now-self.ready_since >= trial['ready_s']:
                self.floor_local = self.height = state.ekf_z
                self.transition('ARMING',now)
                self.arm_requested = True
                command.update(valid=True,action='arm',
                    ground_reference=dict(stamp=self.estimator.blocks['A'][0],z=self.floor_local))
            return finish()
        if self.phase == 'ARMING':
            if motor_ok:
                if trial.get('motion_commander_takeoff',False) and now-self.phase_since<1.:
                    return finish()
                if self.landing_requested:
                    self.start_landing(now,'operator_requested_landing')
                else:
                    self.transition('TAKEOFF',now)
            elif now-self.phase_since>3.:
                self.error='arming_timeout';self.transition('FAULT',now)
            return finish()
        if not motor_ok:
            self.error='motor_permission_lost';self.transition('FAULT',now)
            return finish()
        gate=self.mission.gate_guidance
        retrying_gate=(self.phase=='APPROACH' and self.mission.target['kind']=='gate' and gate is not None
                       and gate.cfg['retry_search'])
        phase_timeout=(self.landing_timeout or trial['phase_timeout_s']) if self.phase=='LAND' else trial['phase_timeout_s']
        retrying_perception=(self.cfg.get('mission_chain',{}).get('retry_perception') and self.phase in ('APPROACH','HOLD'))
        if retrying_perception and now-self.phase_since>phase_timeout:
            self.phase_since=now
            self.events.append(dict(time=now,phase='PERCEPTION_SEARCH_CONTINUED'))
        if now-self.phase_since > phase_timeout and not retrying_gate:
            if self.phase == 'LAND':
                self.error='landing_timeout';self.transition('FAULT',now)
                return finish()
            self.start_landing(now,'phase_timeout')
        if not image_ok and self.phase != 'LAND':
            self.start_landing(now,'camera_stream_lost')
        if self.phase == 'TAKEOFF':
            target = self.reference.points[0]['position'][2]
            local_target = state.ekf_z+target-state.position[2]
            self.height += float(np.clip(local_target-self.height,-trial['takeoff_speed']*dt,trial['takeoff_speed']*dt))
            command.update(valid=True,action='hover',height=self.height,
                           mode=('takeoff_hover' if trial.get('motion_commander_takeoff',False) else
                                 'level_height' if trial.get('vertical_takeoff',False) else 'hover'))
            immediate=trial.get('immediate_approach_after_takeoff',False)
            raw_speed=np.linalg.norm([self.estimator.blocks['A'][2]['stateEstimate.v'+a] for a in 'xyz'])
            reached=(abs(state.position[2]-target)<.10 and abs(self.height-local_target)<.01 and
                     raw_speed<=trial.get('airborne_speed_limit',.35)) if immediate else (
                     abs(state.position[2]-target)<.01 and np.linalg.norm(state.velocity)<.03)
            if reached and airborne:
                self.mission.height=self.height
                if immediate:
                    self.horizontal_ready=True
                    if trial.get('rebase_after_takeoff',False):
                        self.begin_navigation(now);state=self.state
                        if state is None:
                            command.update(valid=False,action='none')
                            return finish()
                    self.transition('APPROACH',now)
                else:
                    self.transition('AIRBORNE_CHECK' if trial.get('vertical_takeoff',False) else 'APPROACH',now)
        elif self.phase == 'AIRBORNE_CHECK':
            command.update(valid=True,action='hover',height=self.height,
                           mode='takeoff_hover' if trial.get('motion_commander_takeoff',False) else 'level_height')
            raw=np.array([self.estimator.blocks['A'][2]['stateEstimate.v'+a] for a in 'xyz'])
            ready=np.linalg.norm(raw)<=trial.get('airborne_speed_limit',.35)
            if ready:
                self.horizontal_since=now if self.horizontal_since is None else self.horizontal_since
                if now-self.horizontal_since>=.5:
                    self.horizontal_ready=True
                    if trial.get('rebase_after_takeoff',False):
                        self.begin_navigation(now)
                        state=self.state
                        if state is None:
                            command.update(valid=False,action='none')
                            return finish()
                    self.transition('APPROACH',now)
            else:
                self.horizontal_since=None
            if not self.horizontal_ready and now-self.phase_since>=trial.get('airborne_check_timeout_s',3.):
                self.start_landing(now,'airborne_velocity_not_recovered')
        elif self.phase in ('APPROACH','HOLD'):
            if getattr(self,'map_retreat',None):
                command.update(self.map_retreat_command(state,now))
                return finish()
            if getattr(self,'perception_recovery',None):
                gate=self.mission.gate_guidance
                recovered=(gate is not None and gate.count>=gate.cfg['min_observations'] and gate.center is not None
                    and float((state.odom-gate.center)@gate.normal)<-self.reference.gate['thickness']/2-self.cfg['body_radius'])
                if recovered:self.perception_recovery=None
                else:
                    desired=math.atan2(self.mission.target['normal'][1],self.mission.target['normal'][0])
                    heading=math.atan2(state.R_arena_body[1,0],state.R_arena_body[0,0])
                    rate=float(np.clip(wrap(desired-heading)+.2*math.sin(2*math.pi*now/6.),-.4,.4))
                    self.tracking=dict(guidance_phase='REACQUIRE_SCAN',reason=self.perception_recovery,gate_complete=False)
                    command.update(valid=True,action='hover',height=self.height,yaw_rate=rate)
                    return finish()
            inner = self.mission.command(now,state)
            if not inner['valid']:
                visual_failure=inner['reason'] in ('gate_corridor_or_timeout','gate_timeout_or_not_fully_visible','gate_clearance_insufficient')
                if self.cfg.get('mission_chain',{}).get('retry_perception') and visual_failure and self.mission.gate_guidance is not None:
                    from .gate_guidance import GateGuidance
                    self.perception_recovery=inner['reason'];self.mission.failed=False;self.mission.reason=''
                    self.mission.phase='TRANSIT';self.mission.gate_guidance=GateGuidance(self.cfg)
                    self.mission.last_velocity[:]=0.
                    command.update(valid=True,action='hover',height=self.height)
                    self.events.append(dict(time=now,phase='PERCEPTION_REACQUIRE',reason=self.perception_recovery))
                else:self.start_landing(now,'approach:'+inner['reason'])
            else:
                command.update(inner,action='hover')
                self.height=inner['height']
                if self.reference.mode=='marker_sequence':
                    if self.mission.target['kind']=='gate':
                        gate=self.mission.gate_guidance
                        self.tracking=gate.evidence(self.mission,state,now)
                        if gate.done and not self.estimator.tof_degraded:
                            self.mission.completed.append(self.mission.target['id'])
                            self.events.append(dict(time=now,phase='GATE_COMPLETE',tracking=self.tracking))
                            self.record_task_completion(self.mission.target['id'],now)
                            if self.cfg.get('mission_chain',{}).get('enabled'):
                                self.handoff_ready=True
                                self.handoff_velocity=self.mission.last_velocity.copy()
                            else:self.start_landing(now)
                    else:
                        self.tracking=self.mission.sequence.evidence(self.mission,state,now)
                        triggered=self.tracking['qualified']
                        triggered=self.marker_dwell_ready(triggered,now)
                        if triggered:self.complete_marker(now)
                else:
                    obs=self.mission.observation
                    fresh = obs is not None and vision_age_ok(self.cfg,now-obs.stamp,self.cfg['vision_timeout'])
                    error = None if self.mission.landmark_odom is None else (
                        self.mission.landmark_odom+self.mission.normal*self.mission.target['standoff']-state.odom)
                    yaw=math.atan2(state.R_arena_body[1,0],state.R_arena_body[0,0])
                    yaw_ok = self.mission.normal is not None and abs(wrap(math.atan2(-self.mission.normal[1],-self.mission.normal[0])-yaw))<.12
                    yaw_ok=yaw_ok or not trial.get('require_arrival_yaw_alignment',True)
                    position_limit=trial.get('arrival_tolerance_m',self.cfg['position_tolerance'])
                    speed_limit=trial.get('arrival_speed_limit_mps',self.cfg['settle_speed'])
                    hold_s=self.mission.target.get('hold_s',trial['hold_s'])
                    at_marker=(self.mission.point['event_type']=='OBSERVE_MARKER' and fresh and self.mission.count>=3 and error is not None and
                               np.linalg.norm(error)<position_limit and yaw_ok and
                               np.linalg.norm(state.velocity)<speed_limit)
                    self.tracking=dict(target_error_m=None if error is None else float(np.linalg.norm(error)),
                                       target_error_odom=None if error is None else error.tolist(),
                                       speed_mps=float(np.linalg.norm(state.velocity)),
                                       observation_count=self.mission.count,
                                       observation_stamp=None if obs is None else obs.stamp,
                                       relative_body_m=None if obs is None else obs.relative_body.tolist(),
                                       qualified=bool(at_marker),required_hold_s=hold_s)
                    if at_marker:
                        if self.phase=='APPROACH':
                            self.transition('HOLD',now)
                        self.hold_since=now if self.hold_since is None else self.hold_since
                        self.held_s=now-self.hold_since
                        if self.held_s>=hold_s and (self.cfg.get('vision_age_checks',True) or
                                obs.stamp>=self.hold_since+hold_s):
                            self.complete_marker(now)
                    else:
                        self.hold_since=None
                        self.held_s=0.
                        # Lost observations cannot satisfy dwell. Reacquire at zero XY;
                        # bounded by the overall approach/hold phase timeout.
        if self.phase == 'LAND':
            from .landing_guidance import LandingControlError
            try:
                self.height=self.descent.target(now,state,self.estimator,self.height,self.floor_local,trial,dt)
            except LandingControlError as exc:
                self.error=str(exc);self.transition('FAULT',now)
                command.update(valid=False,action='none',height=None,vx=0.,vy=0.,vz=0.,yaw_rate=0.)
                return finish()
            yaw=math.atan2(state.R_arena_body[1,0],state.R_arena_body[0,0])
            horizontal=np.r_[np.clip(.6*(self.landing_xy-state.position[:2]),-.08,.08),0.]
            horizontal=self.last_world_xy+limit(horizontal-self.last_world_xy,self.cfg['acceleration']*dt)
            body=rz(yaw).T@horizontal
            if self.level_landing or trial.get('landing_mode')=='hover_zero_xy':
                body[:]=0.
            command.update(valid=True,action='hover',height=self.height,vx=float(body[0]),vy=float(body[1]),
                           vz=0.,yaw_rate=0.,
                           mode='level_height' if self.level_landing else 'hover')
            if self.landing.update(now,self.estimator,state,self.height,self.floor_local,trial):
                command.update(action='stop',vx=0.,vy=0.,vz=0.,yaw_rate=0.)
                self.transition('STOPPING',now)
        if command['valid'] and command['action']=='hover':
            gate=self.mission.gate_guidance
            collision_ref=gate.collision_reference(self.reference,state) if gate is not None else self.reference
            if self.phase in ('APPROACH','HOLD') and command['mode'] not in ('level_height','takeoff_hover'):
                yaw=math.atan2(state.R_arena_body[1,0],state.R_arena_body[0,0])
                v=rz(yaw)@np.array([command[k] for k in ('vx','vy','vz')])
                if gate is not None and gate.cross_started is not None:
                    from .safety import segment_reason,hover_prediction_reason
                    # Current physical intrusion remains a fault. Predicted risk
                    # requests a live zero-XY hover, not a command starvation.
                    collision=segment_reason(collision_ref,self.cfg,state.position,state.position)
                    acceleration=(gate.cfg['brake_acceleration'] if gate.braking_started else self.cfg['acceleration'])
                    predicted=(hover_prediction_reason(collision_ref,self.cfg,state,v,command['height'],acceleration) or
                               hover_prediction_reason(collision_ref,self.cfg,state,state.velocity,command['height'],acceleration))
                    command['collision_diagnostics']=dict(current=collision,predicted=predicted,
                        horizontal_braking_acceleration=acceleration,vertical_braking_acceleration=.5,
                        model='xy_hover_absolute_height')
                    if predicted and self.cfg.get('mission_chain',{}).get('retry_perception'):
                        collision=collision or predicted
                    if not collision:
                        if predicted:
                            gate.risk_active=True;gate.risk_clear_since=None;gate.risk_reason=predicted
                        elif gate.risk_active:
                            gate.risk_clear_since=now if gate.risk_clear_since is None else gate.risk_clear_since
                            if now-gate.risk_clear_since>=.3:
                                gate.risk_active=False;gate.risk_reason=None
                        if gate.risk_active:
                            gate.cross_started+=max(0.,dt)
                            gate.stop_since=None
                            command.update(vx=0.,vy=0.,vz=0.,yaw_rate=0.,mode='gate_recover',height=gate.frozen_height)
                            self.height=gate.frozen_height;self.mission.height=gate.frozen_height
                            self.mission.last_velocity[:]=0.;self.mission.last_yaw_rate=0.
                            self.tracking=gate.evidence(self.mission,state,now)
                            self.tracking['guidance_phase']='GATE_RECOVER'
                        else:self.tracking=gate.evidence(self.mission,state,now)
                else:
                    collision=(corridor_reason(collision_ref,self.cfg,state,v) or
                               corridor_reason(collision_ref,self.cfg,state,state.velocity))
                if collision and self.cfg.get('mission_chain',{}).get('retry_perception') and collision.startswith(('map_obstacle:','map_boundary_exceeded')):
                    self.start_map_retreat(state,now,collision,collision_ref)
                    command.update(self.map_retreat_command(state,now))
                    command['collision_diagnostics']=dict(current=collision,classification='map_prediction_retry')
                    return finish()
                if collision:
                    command.update(valid=False,action='none');self.error=collision
                    command['collision_diagnostics']=dict(current=collision,classification='physical_intrusion_or_non_gate_risk')
                    self.transition('FAULT',now)
            else:
                # Floor is deliberately reachable only inside the surveyed column.
                low,high=np.asarray(self.reference.config['bounds'])
                if (np.any(state.position[:2]<low[:2]) or np.any(state.position[:2]>high[:2])
                        or state.position[2]>high[2]):
                    command.update(valid=False,action='none');self.error='vertical_column_boundary'
                    self.transition('FAULT',now)
                from .safety import column_obstacle
                if column_obstacle(collision_ref,self.cfg,state.position,trial['ground_body_z']):
                    command.update(valid=False,action='none');self.error='landing_or_takeoff_column_obstacle'
                    self.transition('FAULT',now)
        if command['valid'] and command['action']=='hover':
            yaw=math.atan2(state.R_arena_body[1,0],state.R_arena_body[0,0])
            self.last_world_xy=rz(yaw)@np.array([command['vx'],command['vy'],0.])
        return finish()
