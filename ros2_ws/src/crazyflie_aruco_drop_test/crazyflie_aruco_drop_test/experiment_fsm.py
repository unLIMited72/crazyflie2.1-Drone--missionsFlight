"""Pure, injectable-clock experiment FSM; hardware side effects belong to bridge."""
import math
from .m1_startup import ground_ready
from .tof_pad_stop import TofPadStop
from .visual_alignment import VisualAlignment
from .marker_stop_guard import marker_stop_reason
from .initial_search import InitialSearch
from .m1_takeoff import takeoff_step
from .prediction_guidance import PredictionGuidance
from .approach_controller import command,aligned,near

class ExperimentFSM:
    def __init__(self,c,event):
        self.c=c; self.initial_search=InitialSearch(c); self.predictor=PredictionGuidance(c); self.prediction_status=None; self.search_yaw=None; self.event=event; self.state='INIT'; self.entered=None; self.started=None
        self.height=None; self.takeoff_local_target=None; self.ground=None; self.start_z=None; self.target=None
        self.arm_requested_at=None; self.airborne=False; self.finished=False; self.since=None; self.approved_at=None; self.abort_reason=None
        self.stop_ground=False; self.stop_sent_at=None; self.disarm_confirmed=False; self.vision_wait_s=0.
        self.alignment=VisualAlignment(c); self.tof_stop=TofPadStop(c); self.tof_triggered_at=None
        self.prediction_update_key=None; self.predicted_detection=None; self.prediction_geometry={}
        self.last_sent_command=None; self.last_frame=None; self.last_detection_control=None
    def transition(self,state,now,reason=''):
        old=self.state; self.state=state; self.entered=now; self.since=None
        if state=='ARMING': self.arm_requested_at=now
        self.event('STATE_TRANSITION',dict(old=old,new=state,reason=reason,time=now))
    def stable_for(self,condition,now,duration):
        if not condition: self.since=None; return False
        if self.since is None: self.since=now
        return now-self.since>=duration
    def abort(self,now,reason,can_land=True):
        if self.state in ('MOTOR_STOP','COMPLETE','EMERGENCY','CONNECTION_LOST','TELEMETRY_INVALID'): return
        if self.state=='APPROACH_HOLD' and reason in ('TRAVEL_LIMIT','state_timeout','experiment_timeout','stop_motion_unsettled'): return
        self.abort_reason=reason; self.event('ABORT_TRIGGERED',dict(reason=reason,time=now))
        if self.airborne and self.c.get('fixed_approach_height') and self.c['mode']=='MARKER_STOP_TEST' and reason in ('TRAVEL_LIMIT','state_timeout','experiment_timeout','stop_motion_unsettled','stop_telemetry_stale_A','stop_telemetry_stale_B','stop_telemetry_stale_E','stop_telemetry_stale_F','stop_telemetry_stale_G'):
            self.transition('APPROACH_HOLD',now,reason)
        else: self.transition('NORMAL_LANDING' if self.airborne and can_land else 'ABORT',now,reason)
    def approve(self,now):
        if self.state!='PRE_STOP_CHECK' or self.c['mode']=='DRY_RUN': return False
        self.approved_at=now; return True
    def tof_stop_due(self,now):
        return self.tof_triggered_at is not None

    def arm_tof_trigger(self,now,tracker,prediction=None):
        c=self.c
        if self.tof_triggered_at is not None: return
        if c.get('tof_trigger_inhibited',False):return False
        if c['mode']!='MARKER_STOP_TEST' or not c.get('tof_jump_stop_enabled'): return False
        if self.state not in ('MARKER_APPROACH','MARKER_ALIGNMENT','NEAR_MARKER_CHECK','MARKER_LOST','APPROACH_HOLD'): return False
        was_armed=self.tof_stop.armed_at is not None
        self.tof_stop.update(now,None,tracker,None,prediction=prediction)
        if not was_armed and self.tof_stop.armed_at is not None:
            self.event('MARKER_RANGE_TRIGGER_ARMED',dict(time=now,**self.tof_stop.status))

    def update_prediction(self,now,s,tracker):
        if self.c['mode']!='MARKER_STOP_TEST' or self.state not in ('MARKER_APPROACH','MARKER_ALIGNMENT','NEAR_MARKER_CHECK','MARKER_LOST','APPROACH_HOLD'):return
        key=(now,None if tracker.last is None else tracker.last['frame_id'])
        if self.prediction_update_key==key:return
        self.prediction_update_key=key
        self.predictor.advance(now,s,self.last_sent_command)
        if tracker.fresh(now) and tracker.last['frame_id']!=self.predictor.frame_id and self.predictor.state_valid(s):
            first=self.predictor.anchor is None
            d=self.alignment.update(now,tracker.last,s.get('yaw',0.))
            self.predictor.observe(d,dict(s,control_time=now))
            if first and self.predictor.anchor is not None:self.event('MARKER_DETECTED',dict(time=now,initial=d,state=s))
        self.predicted_detection,self.prediction_geometry=self.predictor.geometry(now,s)

    def check_tof_trigger(self,now,s,tracker):
        c=self.c
        if self.tof_triggered_at is not None: return True
        if c.get('tof_trigger_inhibited',False):return False
        if c['mode']!='MARKER_STOP_TEST' or not c.get('tof_jump_stop_enabled'): return False
        if self.state not in ('MARKER_APPROACH','MARKER_ALIGNMENT','NEAR_MARKER_CHECK','MARKER_LOST','APPROACH_HOLD'): return False
        self.update_prediction(now,s,tracker)
        self.arm_tof_trigger(now,tracker,prediction=self.prediction_geometry if self.predicted_detection is not None else None)
        evidence=self.tof_stop.detect(now,s)
        if evidence is None or not c.get('air_stop_launch_approved'): return False
        self.tof_triggered_at=now; self.approved_at=now
        self.event('TOF_STOP_TRIGGERED',dict(time=now,**evidence))
        return True

    def step(self,now,s,tracker,dt):
        c=self.c
        if self.state not in ('MOTOR_STOP','COMPLETE') and (self.tof_stop_due(now) or self.check_tof_trigger(now,s,tracker)):
            return {'action':'tof_stop'}
        self.update_prediction(now,s,tracker)
        self.predictor.advance(now,s,self.last_sent_command)
        if self.started is None: self.started=now; self.transition('PREFLIGHT_CHECK',now)
        if self.finished or self.state in ('EMERGENCY','CONNECTION_LOST','TELEMETRY_INVALID'): return None
        if self.state=='ABORT': self.finished=True; return None
        if self.state=='MOTOR_STOP':
            if not self.disarm_confirmed and self.stop_sent_at is not None and s.get('connected') and s.get('block_times',{}).get('G',-1)>self.stop_sent_at and now-s['block_times']['G']<=c['slow_telemetry_timeout_s'] and not s.get('armed',True):
                self.disarm_confirmed=True; self.event('DISARM_CONFIRMED',dict(time=now,motor_output_confirmed=False))
            if now-self.entered>=max(c['post_stop_record_s'],c['disarm_confirmation_timeout_s']):
                if not self.disarm_confirmed:
                    self.abort_reason='disarm_confirmation_missing'; self.transition('ABORT',now,self.abort_reason)
                else: self.transition('COMPLETE',now)
                self.finished=True
            return None
        if self.state=='COMPLETE': self.finished=True; return None
        waiting_for_video=self.state in ('INIT','PREFLIGHT_CHECK','WAIT_FOR_MARKER','ARMING','TAKEOFF','MARKER_LOST','APPROACH_HOLD')
        if waiting_for_video:
            self.started+=dt; self.vision_wait_s+=dt
        continuing_navigation=(c['mode']=='MARKER_STOP_TEST' and c.get('continue_navigation_on_timeout',False) and self.state in ('MARKER_APPROACH','MARKER_ALIGNMENT','NEAR_MARKER_CHECK','MARKER_LOST','APPROACH_HOLD'))
        if not waiting_for_video and not continuing_navigation and now-self.started>c['experiment_timeout_s'] and self.state!='NORMAL_LANDING': self.abort(now,'experiment_timeout')
        if not waiting_for_video and not continuing_navigation and now-self.entered>c['state_timeout_s']:
            if self.state=='NORMAL_LANDING':
                self.transition('EMERGENCY',now,'landing_timeout_no_ground_confirmation'); return None
            self.abort(now,'state_timeout')
        if self.state=='TAKEOFF' and now-(self.arm_requested_at if self.arm_requested_at is not None else self.entered)>c['m1_takeoff_timeout_s']: self.abort(now,'m1_takeoff_timeout')
        state=self.state
        alignment_control=(c['mode']=='MARKER_STOP_TEST' and c.get('stop_planar_alignment') and
            self.state in ('MARKER_APPROACH','MARKER_ALIGNMENT','NEAR_MARKER_CHECK','MARKER_LOST'))
        guided_detection=tracker.last
        if alignment_control:
            guided_detection=self.alignment.update(now,tracker.last if tracker.fresh(now) else None,s.get('yaw',0.))
        speed=math.hypot(s['vx'],s['vy'])
        still=speed<=c['stop_speed_mps'] and abs(s['vz'])<=c['stop_speed_mps']
        if state=='PREFLIGHT_CHECK':
            grounded=ground_ready(c,s)
            if self.stable_for(grounded,now,c['preflight_stable_s']):
                self.ground=s['z']; self.height=s['z']; self.takeoff_local_target=self.ground+c['takeoff_height_m']-c['ground_body_z_m']; self.event('PREFLIGHT_PASS',{'time':now})
                if c['mode']=='BENCH_TEST': self.transition('PRE_STOP_CHECK',now)
                elif c['require_ground_marker']: self.transition('WAIT_FOR_MARKER',now)
                else:
                    self.transition('ARMING',now); return {'action':'arm'}
            return None
        if state=='WAIT_FOR_MARKER':
            if tracker.stable(now):
                self.event('MARKER_DETECTED',dict(time=now,initial=tracker.last,state=s))
                self.transition('ARMING',now)
                return {'action':'arm'}
            return None
        if self.height is None: return None
        out=dict(action='hover',vx=0.,vy=0.,yaw_rate=0.,height=self.height)
        if state=='ARMING':
            if s.get('motor_allowed',False) and now-self.entered>=c['arming_settle_s']:
                self.transition('TAKEOFF',now); self.event('TAKEOFF_STARTED',dict(time=now))
            elif now-self.entered>c['arming_timeout_s']: self.abort(now,'arming_ack_timeout',False)
            return None
        if state=='TAKEOFF':
            self.airborne=True
            target=self.takeoff_local_target if self.takeoff_local_target is not None else c['takeoff_height_m']
            out,reached=takeoff_step(self.height,target,dt,s,c)
            self.height=out['height']
            if reached:
                self.event('TAKEOFF_COMPLETED',dict(time=now,local_target=target)); self.transition('POST_TAKEOFF_STABILIZE' if c.get('m3_enabled') else 'MARKER_APPROACH',now); self.event('APPROACH_STARTED',dict(time=now))
        elif state=='POST_TAKEOFF_STABILIZE':
            target=self.takeoff_local_target
            stable=(abs(s['z']-target)<=c['m3_stabilize_height_tolerance_m'] and speed<=c['m3_stabilize_speed_mps'] and abs(s['vz'])<=c['m3_stabilize_speed_mps'])
            if self.stable_for(stable,now,c['m3_stabilize_s']):
                self.event('POST_TAKEOFF_STABILIZED',dict(time=now))
                self.transition('MARKER_APPROACH',now)
        elif state in ('MARKER_APPROACH','MARKER_ALIGNMENT','NEAR_MARKER_CHECK'):
            if not tracker.fresh(now):
                self.search_yaw=s.get('yaw',0.); self.transition('MARKER_LOST',now,'predict_until_reobserved')
                predicted,self.prediction_status=(self.initial_search.command(now,s,self.height,dt) if self.predictor.anchor is None else self.predictor.predict(now,s,self.height,dt))
                if predicted is not None: out.update(predicted); self.height=out['height']
            else:
                d=guided_detection
                if self.predictor.anchor is None: self.event('MARKER_DETECTED',dict(time=now,initial=d,state=s))
                self.predictor.observe(d,dict(s,control_time=now))
                # Process height correction once per received frame, not repeatedly on a delayed frame.
                if self.last_frame!=d['frame_id']:
                    elapsed=dt if self.last_detection_control is None else min(.1,max(0.,d['received']-self.last_detection_control))
                    out.update(command(c,d,self.height,elapsed)); self.height=out['height']
                    self.last_frame=d['frame_id']; self.last_detection_control=d['received']
                else: out.update(command(c,d,self.height,0.))
                if state=='MARKER_APPROACH' and aligned(c,d): self.transition('MARKER_ALIGNMENT',now)
                elif state=='MARKER_ALIGNMENT':
                    if not aligned(c,d): self.transition('MARKER_APPROACH',now)
                    elif not (c['mode']=='MARKER_STOP_TEST' and c.get('tof_jump_stop_enabled',False)) and tracker.stable(now) and near(c,d):
                        self.event('ALIGNMENT_COMPLETED',dict(time=now)); self.transition('NEAR_MARKER_CHECK',now)
                elif state=='NEAR_MARKER_CHECK':
                    out.update(vx=0.,vy=0.,yaw_rate=0.)
                    if not near(c,d): self.transition('MARKER_ALIGNMENT',now)
                    elif self.stable_for(tracker.stable(now),now,c['stable_s']):
                        self.event('NEAR_MARKER_DETECTED',dict(time=now,detection=d,actual_stop_estimate=s))
                        self.transition('PRE_STOP_CHECK' if c['mode']=='MARKER_STOP_TEST' else 'STOP_HORIZONTAL_MOTION',now)
        elif state=='MARKER_LOST':
            if tracker.fresh(now):
                d=guided_detection
                if self.predictor.anchor is None: self.event('MARKER_DETECTED',dict(time=now,initial=d,state=s))
                self.predictor.observe(d,dict(s,control_time=now))
                self.event('VISUAL_ACQUIRED',dict(time=now,frame_id=d['frame_id']))
                self.transition('MARKER_APPROACH',now)
                out.update(command(c,d,self.height,0.)); self.prediction_status=dict(reason='visual_guidance',completion_evidence=False)
            else:
                if self.predictor.anchor is None:
                    predicted,self.prediction_status=self.initial_search.command(now,s,self.height,dt)
                else:
                    predicted,self.prediction_status=self.predictor.predict(now,s,self.height,dt)
                if predicted is not None:
                    out.update(predicted); self.height=out['height']
                else:
                    if self.search_yaw is None: self.search_yaw=s.get('yaw',0.)
                    target=self.search_yaw+c['search_yaw_amplitude_rad']*math.sin(2*math.pi*(now-self.entered)/c['search_period_s'])
                    error=math.atan2(math.sin(target-s.get('yaw',0.)),math.cos(target-s.get('yaw',0.)))
                    out['yaw_rate']=max(-c['max_yaw_rate_rps'],min(c['max_yaw_rate_rps'],c['yaw_gain']*error))
        elif state=='STOP_HORIZONTAL_MOTION':
            if self.stable_for(still,now,c['stable_s']):
                if c.get('experiment_stage')=='APPROACH_ONLY':
                    self.event('APPROACH_STOPPED',dict(time=now,state=s)); self.transition('NORMAL_LANDING',now); return out
                self.start_z=s['z']; self.target=self.start_z+c['ascent_m']
                if self.target>c['max_height_m']: self.abort(now,'ascent_height_limit')
                else:
                    self.height=self.start_z; self.event('APPROACH_STOPPED',dict(time=now,state=s))
                    self.transition('ASCEND_10CM',now); self.event('ASCENT_STARTED',dict(time=now,base=self.start_z,target=self.target))
        elif state=='ASCEND_10CM':
            self.height=min(self.target,self.height+c['vertical_speed_mps']*dt,s['z']+c['height_lead_m'])
            if abs(s['z']-self.target)<c['height_tolerance_m'] and abs(self.height-self.target)<.001:
                self.event('ASCENT_COMPLETED',dict(time=now,state=s)); self.transition('STABILIZE',now)
        elif state=='STABILIZE':
            if self.stable_for(still and abs(s['z']-self.target)<c['height_tolerance_m'],now,c['stabilize_s']):
                self.event('STABILIZATION_COMPLETED',dict(time=now)); self.transition('PRE_STOP_CHECK',now)
        elif state=='APPROACH_HOLD':
            if not c.get('tof_jump_stop_enabled',False) and tracker.stable(now) and near(c,tracker.last):
                self.transition('PRE_STOP_CHECK',now,'visual_near_confirmed_while_holding')
        elif state=='PRE_STOP_CHECK':
            if c['mode']=='MARKER_STOP_TEST':
                reason=marker_stop_reason(c,s,tracker.last,now,tracker.stable(now))
                if getattr(self,'last_stop_reason',None)!=reason:
                    self.event('MARKER_STOP_INTERLOCK',dict(time=now,reason=reason))
                    self.last_stop_reason=reason
                if reason is None:
                    self.approved_at=now
                    return {'action':'approved_stop'}
                if reason in ('visual_evidence_missing','near_alignment_missing'):
                    self.transition('MARKER_APPROACH',now,reason)
                elif now-self.entered>c['approval_timeout_s']: self.abort(now,reason)
                return out
            if self.target is not None and (not still or abs(s['z']-self.target)>c['height_tolerance_m']):
                self.approved_at=None; self.abort(now,'pre_stop_unstable'); return out
            if c['mode']=='DRY_RUN':
                self.event('MOTOR_STOP_PLANNED_DRY_RUN',dict(time=now,state=s)); self.transition('NORMAL_LANDING',now)
            elif self.approved_at is not None and 0<=now-self.approved_at<c['approval_timeout_s']:
                return {'action':'approved_stop'}
            elif now-self.entered>c['approval_timeout_s']:
                self.abort(now,'approval_timeout')
            if c['mode']=='BENCH_TEST': return None
        elif state=='NORMAL_LANDING':
            if now-self.entered<dt*1.5: self.event('NORMAL_LANDING_STARTED',dict(time=now))
            # Never raise a landing target to follow a rising/jumping estimator.
            self.height=min(self.height,max(self.ground-.015,s['z']-c['height_lead_m'],self.height-c['landing_speed_mps']*dt))
            grounded=s['tof']<=c['ground_tof_max_m'] and abs(s['z']-self.ground)<c['ground_height_max_m'] and still and self.height<=self.ground
            if self.stable_for(grounded,now,c['ground_stable_s']): return {'action':'ground_stop'}
        if self.state=='ABORT': return None
        if c.get('fixed_approach_height') and self.takeoff_local_target is not None and self.state in ('POST_TAKEOFF_STABILIZE','MARKER_APPROACH','MARKER_ALIGNMENT','NEAR_MARKER_CHECK','MARKER_LOST','PRE_STOP_CHECK','APPROACH_HOLD'):
            self.height=self.takeoff_local_target

        if alignment_control and self.predictor.anchor is not None and self.state in ('MARKER_APPROACH','MARKER_ALIGNMENT','MARKER_LOST'):
            if not self.alignment.ready and c.get('continue_predicted_approach',False):
                predicted,self.prediction_status=self.predictor.predict(now,s,self.height,dt)
                self.predicted_detection,self.prediction_geometry=self.predictor.geometry(now,s)
                self.alignment.use_prediction(self.predicted_detection,self.prediction_geometry)
                if predicted is not None:out.update(predicted)
            if self.alignment.ready:
                ff_status=self.predictor.target_motion.apply(out,now,s)
                self.prediction_status=dict(self.prediction_status or {},**ff_status)
            self.alignment.constrain(out,dt)
            if self.alignment.status.get('reason')=='visual_lost_hold':
                self.prediction_status=dict(reason='visual_lost_hold',completion_evidence=False)
        out['height']=self.height
        return out
