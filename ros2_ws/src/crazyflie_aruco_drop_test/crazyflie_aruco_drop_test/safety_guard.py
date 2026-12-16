import math
import numpy as np
from .m1_startup import STARTUP_PHASES,startup_reason
from .camera_profile import m1_assumption_allowed

def validate_config(c,flight=False):
    hold=c.get('battery_low_hold_s',0.)
    if type(hold) not in (int,float) or not math.isfinite(hold) or hold<0:raise ValueError('invalid battery_low_hold_s')
    if c.get('landing_backend','legacy') not in ('legacy','firmware_a','host_pwm'):raise ValueError('unknown landing backend')
    if c.get('landing_backend')=='host_pwm' and not c.get('motor_power_ramp_enabled'):raise ValueError('host PWM landing requires motor ramp')
    if c.get('landing_backend')=='firmware_a' and c.get('motor_power_ramp_enabled'):raise ValueError('firmware landing and raw motor override cannot run together')
    if c.get('experiment_stage') not in ('APPROACH_ONLY','ASCENT'): raise ValueError('invalid experiment_stage')
    if c['mode'] not in ('DRY_RUN','BENCH_TEST','CONTROLLED_DROP_TEST','MARKER_STOP_TEST'): raise ValueError('invalid mode')
    if not 0<=c['ascent_m']<=c['max_ascent_m']<=.15: raise ValueError('invalid ascent bound')
    if not 0<c['near_fraction']<1-2*c['edge_margin_px']/160: raise ValueError('near threshold clips corners')
    for key in ('control_hz','max_forward_mps','max_lateral_mps','max_yaw_rate_rps','telemetry_timeout_s','marker_timeout_s','max_height_m','landing_speed_mps','state_timeout_s','vehicle_mass_kg','braking_acceleration_mps2','prediction_max_s','prediction_max_travel_m','prediction_speed_mps','search_period_s'):
        if not math.isfinite(c[key]) or c[key]<=0: raise ValueError('invalid '+key)
    if not 0<c['initial_search_speed_mps']<=min(c['max_forward_mps'],c['flow_invalid_max_horizontal_mps']): raise ValueError('initial search speed')
    if not 0<c['initial_search_forward_m']<=c['max_travel_m'] or c['initial_search_max_s']<=0: raise ValueError('initial search bounds')
    if not 0<c['arming_settle_s']<c['arming_timeout_s']: raise ValueError('arming timings')
    if not 0<c['flow_invalid_max_horizontal_mps']<=c['max_speed_mps']: raise ValueError('flow speed limit')
    if not 0<c['takeoff_height_m']<c['max_height_m']: raise ValueError('takeoff height')
    if not 0<=c['min_forward_mps']<=c['max_forward_mps']<=c['max_speed_mps']: raise ValueError('speed ordering')
    if not 0<=c['prediction_initial_uncertainty_m']<c['prediction_max_uncertainty_m'] or c['prediction_uncertainty_growth_mps']<0: raise ValueError('prediction uncertainty')
    for key in ('alignment_lateral_tolerance_m','alignment_lateral_gain_s','alignment_frame_max_age_s','alignment_yaw_filter_s','alignment_forward_accel_mps2'):
        if not math.isfinite(c[key]) or c[key]<=0: raise ValueError('invalid '+key)
    if not 0<c['alignment_frame_max_age_s']<=c['marker_timeout_s']: raise ValueError('alignment frame age')
    if not 0<c['alignment_correction_forward_fraction']<=1.: raise ValueError('correction forward fraction')
    if type(c['tof_stop_pulse_count']) is not int or not 1<=c['tof_stop_pulse_count']<=4: raise ValueError('ToF pulse count')
    if not 1.<=c['alignment_speed_scale']<=2.5: raise ValueError('alignment speed scale')
    if c.get('target_ff_enabled'):
        for key in ('target_ff_window_s','target_ff_min_span_s','target_ff_timeout_s','target_ff_max_target_mps','target_ff_max_residual_m','target_ff_max_command_mps','target_ff_max_lateral_mps'):
            if not math.isfinite(c[key]) or c[key]<=0:raise ValueError('invalid '+key)
        if not c['target_ff_min_span_s']<=c['target_ff_window_s'] or not c['target_ff_max_command_mps']<=c['max_speed_mps']:raise ValueError('target FF bounds')
        if not 0<=c['target_ff_nominal_rover_mps']<c['target_ff_max_command_mps']:raise ValueError('target nominal speed')
    if c.get('motor_power_ramp_enabled') and not c.get('tof_stop_pulse_enabled'):raise ValueError('motor ramp requires checked ToF pulse sequence')
    if c.get('tof_stop_level_enabled',False):
        if not c.get('tof_stop_pulse_enabled') or not 0<c['tof_stop_level_duration_s']<=.05: raise ValueError('ToF level command bounds')
    if c.get('tof_stop_pulse_enabled',False):
        if not 0<c['tof_stop_pulse_speed_mps']<=1. or not 0<c['tof_stop_pulse_duration_s']<=.1: raise ValueError('ToF stop pulse bounds')
    if type(c['tof_log_period_ms']) is not int or c['tof_log_period_ms'] not in (20,30,40,50): raise ValueError('ToF log period')
    if c.get('tof_jump_stop_enabled'):

        for key in ('tof_jump_threshold_m','tof_jump_window_s','tof_marker_arm_distance_m','tof_trigger_max_age_s'):
            if not math.isfinite(c[key]) or c[key]<=0: raise ValueError('invalid '+key)
        if c['tof_jump_window_s']>1. or c['tof_marker_arm_distance_m']>.57: raise ValueError('ToF proximity bounds')
        if not c.get('fixed_approach_height') or not c.get('continue_fixed_height_on_tof_invalid'): raise ValueError('ToF stop requires fixed height sensor policy')
    if flight and c['mode']!='BENCH_TEST':
        if not c['extrinsics_verified'] or not c['code_dimensions_verified']: raise ValueError('camera mount / black-code dimensions must be accepted')
        if not c['metric_verified'] and not m1_assumption_allowed(c): raise ValueError('metric validation or exact operator-accepted M1 DRY_RUN profile required')
        R=np.array(c['R_body_camera'],dtype=float); t=np.array(c['t_body_camera_m'],dtype=float)
        if R.shape!=(3,3) or t.shape!=(3,) or not np.isfinite(t).all() or not np.allclose(R.T@R,np.eye(3),atol=.001) or not np.isclose(np.linalg.det(R),1,atol=.001): raise ValueError('invalid extrinsics')
        if (R@np.array([0.,0.,1.]))[0]<.9: raise ValueError('this approach controller requires a forward-facing camera')
    if c['mode']=='BENCH_TEST' and flight and not(c['bench_props_removed'] and c['bench_fixed']): raise ValueError('bench fixture / props confirmation required')
    if c['mode']=='CONTROLLED_DROP_TEST' and flight:
        if not(c['enable_drop'] and c['drop_cushion_confirmed'] and c['pad_registration_verified'] and c['pad_offset_body_m'] is not None and c.get('pad_center_estimator_m') is not None): raise ValueError('drop setup incomplete')

def telemetry_age_checks(c):
    # Airborne motor-stop experiments retain the original fresh-state interlock.
    return c.get('telemetry_age_checks',True) or c['mode'] not in ('DRY_RUN','MARKER_STOP_TEST')

class SafetyGuard:
    def __init__(self,c): self.c=c; self.previous=None; self.tof_offset=None; self.origin=None; self.reset_count=None; self.command_displacement=np.zeros(2); self.last_valid_tof=None; self.tof_grace_active=False
    def begin_navigation(self,s):
        # M1 begin_navigation: discard ground XY drift from the host navigation origin.
        # No airborne firmware reset; raw onboard telemetry remains unchanged.
        self.command_displacement[:]=0.; self.origin=(s['x'],s['y']); self.previous=dict(s); self.tof_offset=s['tof']-s['z']

    def record_command(self,cmd,s,dt):
        if cmd.get('action')!='hover': return
        yaw=s.get('yaw',0.); vx=cmd['vx']; vy=cmd['vy']
        self.command_displacement+=np.array([math.cos(yaw)*vx-math.sin(yaw)*vy,math.sin(yaw)*vx+math.cos(yaw)*vy])*dt

    def check(self,s,now,airborne,phase=None,allow_operational_limits=False,ground_height=None):
        c=self.c
        if not s.get('connected'): return 'CONNECTION_LOST'
        for b in 'ABDEFG':
            limit=c.get('telemetry_max_age_s',{}).get(b,c['telemetry_timeout_s'] if b in 'AB' else c['slow_telemetry_timeout_s'])
            if b not in s.get('block_times',{}): return 'TELEMETRY_MISSING_'+b
            if telemetry_age_checks(c) and not 0<=now-s['block_times'][b]<=limit: return 'TELEMETRY_TIMEOUT_'+b
        vals=[s.get(k,float('nan')) for k in ('x','y','z','vx','vy','vz','roll','pitch','battery','tof')]
        if not all(math.isfinite(v) for v in vals): return 'TELEMETRY_INVALID'
        stamp=s['block_times']['G'];previous=getattr(self,'battery_stamp',None)
        if previous is None or stamp>previous:
            if s['battery']>c['min_battery_v']:self.battery_since=None
            elif getattr(self,'battery_since',None) is None or previous is None or stamp-previous>1.:self.battery_since=stamp
            self.battery_stamp=stamp
        since=getattr(self,'battery_since',None)
        duration=s.get('battery_low_duration_s',0. if since is None else stamp-since)
        hold=c.get('battery_low_hold_s',0.)
        low=(s['battery']<c['min_battery_v'] if hold==0 else s['battery']<=c['min_battery_v'] and duration>=hold-1e-9)
        s=dict(s,battery_voltage_low_confirmed=low)
        if low or s.get('battery_state')==4:return 'BATTERY_LOW'
        if phase in STARTUP_PHASES:
            # Do not layer experiment XY speed/travel/ToF-floor/altitude-jump gates on M1 takeoff.
            if self.reset_count is not None and s.get('reset_count')!=self.reset_count: return 'ESTIMATOR_RESET'
            self.reset_count=s.get('reset_count')
            return startup_reason(c,s,phase,ground_height)
        if abs(s['roll'])>c['max_tilt_deg'] or abs(s['pitch'])>c['max_tilt_deg']: return 'ATTITUDE_LIMIT'
        fixed_sensor_policy=(c['mode']=='MARKER_STOP_TEST' and c.get('fixed_approach_height') and c.get('continue_fixed_height_on_tof_invalid',False))
        self.tof_grace_active=False
        if s.get('tof_valid'):
            self.last_valid_tof=s.get('block_times',{}).get('E',now)
        elif fixed_sensor_policy:
            self.tof_grace_active=True
        elif self.last_valid_tof is not None and 0<=now-self.last_valid_tof<=c.get('tof_dropout_grace_s',0.):
            self.tof_grace_active=True
        else: return 'TOF_INVALID'
        if not s.get('estimator_valid'): return 'ESTIMATOR_INVALID'
        vertical_phase=phase in ('INIT','PREFLIGHT_CHECK','WAIT_FOR_MARKER','ARMING','TAKEOFF','NORMAL_LANDING')
        flow_optional=vertical_phase or (c.get('continue_without_valid_flow',False) and c['mode'] in ('DRY_RUN','MARKER_STOP_TEST'))
        if not s.get('flow_valid') and not flow_optional: return 'FLOW_INVALID'
        if not -.03<=s['z']<=c['max_height_m']: return 'HEIGHT_LIMIT'
        if self.previous and s['stamp']!=self.previous['stamp'] and abs(s['z']-self.previous['z'])>c['max_altitude_step_m']: return 'ALTITUDE_DISCONTINUITY'
        if self.reset_count is not None and s.get('reset_count')!=self.reset_count: return 'ESTIMATOR_RESET'
        self.reset_count=s.get('reset_count')
        if self.origin is None: self.origin=(s['x'],s['y'])
        if airborne and not self.tof_grace_active and not fixed_sensor_policy:
            offset=s['tof']-s['z']
            if self.tof_offset is None: self.tof_offset=offset
            if abs(offset-self.tof_offset)>c['tof_disagreement_change_m']: return 'TOF_SURFACE_CHANGE'
        self.previous=dict(s)
        if not allow_operational_limits:
            distance=float(np.linalg.norm(self.command_displacement)) if c.get('travel_limit_basis')=='command_integral' else math.hypot(s['x']-self.origin[0],s['y']-self.origin[1])
            if distance>c['max_travel_m']: return 'TRAVEL_LIMIT'
            if math.sqrt(sum(s[k]**2 for k in ('vx','vy','vz')))>2.: return 'IMPLAUSIBLE_VELOCITY'
        return None


def constrain_flow_command(c,s,command):
    """Keep vertical commands alive; cap XY vector only when Flow is invalid."""
    if command['action']!='hover' or s.get('flow_valid'): return command
    if c['mode']=='MARKER_STOP_TEST' and c.get('continue_without_valid_flow',False):return command
    out=dict(command); speed=math.hypot(out['vx'],out['vy']); limit=c['flow_invalid_max_horizontal_mps']
    if speed>limit:
        out['vx']*=limit/speed; out['vy']*=limit/speed
    return out


def height_command_valid(c,command,state,phase,ground_height=None,locked_height=None):
    height=command['height']; z=state['z']
    if not math.isfinite(height) or not math.isfinite(z): return False
    if phase=='TAKEOFF' or (phase=='MARKER_APPROACH' and command.get('mode')=='takeoff_hover'):
        floor=ground_height if ground_height is not None else c['ground_body_z_m']
        return (floor-.031<=height<=min(c['m1_max_local_height_m'],floor+c['takeoff_height_m']+.05)
                and command['vx']==0 and command['vy']==0 and command['yaw_rate']==0)
    if not -.03<=z<=c['max_height_m'] or not -.03<=height<=c['max_height_m']: return False
    if c.get('fixed_approach_height') and locked_height is not None and phase in ('POST_TAKEOFF_STABILIZE','MARKER_APPROACH','MARKER_ALIGNMENT','NEAR_MARKER_CHECK','MARKER_LOST','PRE_STOP_CHECK','APPROACH_HOLD'):
        return math.isfinite(locked_height) and abs(height-locked_height)<1e-6
    return -.10<=height-z<=(.08 if phase=='NORMAL_LANDING' else c['airborne_height_error_m'])
