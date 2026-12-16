"""Bounded landing descent; range is corroboration, never sole disarm evidence."""
import math
import numpy as np

DEFAULTS=dict(max_height_lead_m=.06,near_ground_m=.30,near_ground_speed_mps=.05,
              height_disagreement_m=.15,absolute_agreement_m=.08,range_speed_limit_mps=.35,
              vertical_speed_limit_mps=.30,recovery_s=.5,range_window_s=.25,
              max_up_height_error_m=.02,recovery_timeout_s=2.,
              negative_error_recovery_m=.02,negative_recovery_rate_mps=.2)


def settings(cfg):
    result=dict(DEFAULTS,**cfg.get('landing_guidance',{}))
    if set(result)!=set(DEFAULTS):raise ValueError('unknown landing_guidance setting')
    for key,value in result.items():
        if type(value) not in (int,float) or not math.isfinite(value) or value<=0:
            raise ValueError('invalid landing_guidance '+key)
    return result


class LandingControlError(ValueError):
    """No valid absolute-height landing command can be constructed."""


def height_command_reason(height,ekf_z,floor,trial,cfg,negative_tolerance=0.):
    if not all(math.isfinite(x) for x in (height,ekf_z,floor)):
        return 'landing_nonfinite_height'
    if ekf_z<floor-.03 or ekf_z>trial['max_local_height_m']:
        return 'landing_ekf_height_out_of_bounds'
    if height<floor-.03-1e-8 or height>trial['max_local_height_m']:
        return 'landing_target_out_of_bounds'
    error=height-ekf_z
    if error>cfg['max_up_height_error_m']+1e-8:
        return 'landing_positive_height_error'
    if error < -cfg['max_height_lead_m']-negative_tolerance-1e-8:
        return 'landing_negative_height_error'
    return None


class LandingDescent:
    def __init__(self,cfg):
        self.cfg=settings(cfg);self.baseline=None;self.samples=[]
        self.paused=False;self.clear_since=None;self.diagnostics={}
        self.hold_target=None;self.pause_started=None;self.fault=None
        self.negative_correction_used=0.;self.last_negative_correction=None

    def target(self,now,state,estimator,previous,floor,trial,dt):
        cfg=self.cfg
        if self.fault:raise LandingControlError(self.fault)
        e=estimator.blocks['E'];distance=e[2]['range.zrange']/1000.
        if self.baseline is None:self.baseline=distance-state.ekf_z
        if not self.samples or e[0]>self.samples[-1][0]:
            self.samples.append((e[0],distance))
            self.samples=[x for x in self.samples if e[0]-x[0]<=cfg['range_window_s']+.15]
        slope=None
        if len(self.samples)>1:
            span=self.samples[-1][0]-self.samples[0][0]
            if span>=cfg['range_window_s']*.6:
                slope=(self.samples[-1][1]-self.samples[0][1])/span
        absolute_difference=distance-state.ekf_z
        disagreement=absolute_difference-self.baseline
        reason=None
        if distance<=0 or not math.isfinite(distance):reason='invalid_range'
        elif abs(disagreement)>cfg['height_disagreement_m'] and abs(absolute_difference)>cfg['absolute_agreement_m']:reason='range_ekf_divergence'
        elif abs(state.velocity[2])>cfg['vertical_speed_limit_mps']:reason='vertical_speed_excessive'
        elif slope is not None and abs(slope)>cfg['range_speed_limit_mps']:reason='range_rate_excessive'
        if reason:
            if not self.paused:
                self.hold_target=float(previous);self.pause_started=now
            self.paused=True;self.clear_since=None
        elif self.paused:
            self.clear_since=now if self.clear_since is None else self.clear_since
            if now-self.clear_since>=cfg['recovery_s']:
                self.paused=False;self.hold_target=None;self.pause_started=None
                if abs(absolute_difference)<=cfg['absolute_agreement_m']:self.baseline=absolute_difference
        speed=min(trial['landing_speed'],cfg['near_ground_speed_mps']) if distance<cfg['near_ground_m'] else trial['landing_speed']
        # A fixed downward ramp must not accumulate large negative height error
        # when the EKF stops following the descent or jumps upwards.
        target=self.hold_target if self.paused else min(previous,max(previous-speed*dt,state.ekf_z-cfg['max_height_lead_m']))
        # Downward-only correction may reduce a frozen target; never raise it
        # to chase a rising EKF. Recheck after the floor clamp below.
        if self.last_negative_correction is None or now-self.last_negative_correction>=1.:
            self.negative_correction_used=0.
        needed=state.ekf_z-cfg['max_height_lead_m']-target
        correction=0.
        # Small negative error is not an ascent request: the corrected target
        # stays 6cm BELOW EKF. Bound rate and cumulative correction per episode.
        budget=min(max(0.,cfg['negative_error_recovery_m']-self.negative_correction_used),
                   cfg['negative_recovery_rate_mps']*dt)
        if not self.paused and reason is None and 0<needed<=budget+1e-9:
            correction=needed;target+=needed
            self.negative_correction_used+=needed;self.last_negative_correction=now
        target=min(target,state.ekf_z+cfg['max_up_height_error_m'])
        target=float(np.clip(target,floor-.03,trial['max_local_height_m']))
        if self.paused:self.hold_target=min(self.hold_target,target)
        fault=height_command_reason(target,state.ekf_z,floor,trial,cfg)
        if self.paused and now-self.pause_started>cfg['recovery_timeout_s']:
            fault=fault or 'landing_height_recovery_timeout'
        self.diagnostics=dict(state='BRAKE_HEIGHT' if self.paused else 'DESCEND',reason=reason,
            range_m=distance,range_rate_mps=slope,absolute_range_minus_ekf_m=absolute_difference,range_ekf_delta_change_m=disagreement,
            baseline_range_minus_ekf_m=self.baseline,target_height_m=target,
            height_error_m=target-state.ekf_z,descent_speed_limit_mps=speed,
            recovery_elapsed_s=0. if self.clear_since is None else now-self.clear_since,
            negative_error_correction_m=correction,negative_correction_used_m=self.negative_correction_used,
            cutoff_authorized=False,hold_target_m=self.hold_target,control_fault=fault)
        if fault:
            self.fault=fault;self.diagnostics['state']='CONTROL_INVALID'
            raise LandingControlError(fault)
        return target
