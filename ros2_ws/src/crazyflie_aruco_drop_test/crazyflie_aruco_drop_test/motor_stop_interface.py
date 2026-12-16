"""No API return is called motor-output confirmation. Latches before transmission."""
import math
import time
from .marker_stop_guard import marker_stop_reason
class MotorStopInterface:
    def __init__(self,c,event,sleep=time.sleep): self.c=c; self.event=event; self.sleep=sleep; self.latched=False
    def execute(self,radio,s,now,approved_at,ground=False,detection=None,visual_stable=False,tof_triggered_at=None,stop_height=None):
        if self.latched: raise RuntimeError('motor stop already latched; restart prohibited')
        c=self.c
        if not ground:
            if approved_at is None or (tof_triggered_at is None and not 0<=now-approved_at<c['approval_timeout_s']): raise ValueError('fresh operator approval required')
            if c['mode']=='DRY_RUN': raise ValueError('airborne stop disabled in DRY_RUN')
            if c['mode']=='BENCH_TEST':
                if not(c['bench_props_removed'] and c['bench_fixed'] and s['z']<c['ground_height_max_m']): raise ValueError('bench interlock')
            elif c['mode']=='MARKER_STOP_TEST':
                if tof_triggered_at is not None:

                    if not (c.get('tof_jump_stop_enabled') and c.get('air_stop_launch_approved')
                            and math.isfinite(tof_triggered_at) and approved_at==tof_triggered_at
                            and 0<=now-tof_triggered_at):
                        raise ValueError('ToF stop trigger not authorized')
                else:
                    if c.get('tof_jump_stop_enabled'): raise ValueError('ToF trigger required')
                    reason=marker_stop_reason(c,s,detection,now,visual_stable)
                    if reason: raise ValueError(reason)
            elif c['mode']=='CONTROLLED_DROP_TEST':
                center=c.get('pad_center_estimator_m')
                if center is None or len(center)!=3 or not all(math.isfinite(v) for v in center): raise ValueError('measured pad center in estimator frame required')
                if math.hypot(s['x']-center[0],s['y']-center[1])>c['pad_xy_tolerance_m']: raise ValueError('not over registered pad')
                if max(abs(s['roll']),abs(s['pitch']))>c['max_drop_tilt_deg']: raise ValueError('drop attitude interlock')
                drop=s['z']-center[2]
                if not(c['enable_drop'] and c['drop_cushion_confirmed'] and c['pad_registration_verified'] and c['pad_offset_body_m'] is not None and 0<drop<=c['max_drop_height_m']): raise ValueError('drop geometry / protection interlock')
                if math.hypot(s['vx'],s['vy'])>c['stop_speed_mps'] or abs(s['vz'])>c['stop_speed_mps']: raise ValueError('drop not stable')
            else: raise ValueError('unknown mode')
        elif not (s['tof']<=c['ground_tof_max_m'] and abs(s['z'])<=c['ground_height_max_m'] and math.hypot(s['vx'],s['vy'])<=c['stop_speed_mps'] and abs(s['vz'])<=c['stop_speed_mps']): raise ValueError('ground evidence missing')
        self.latched=True
        try:
            self.event('MOTOR_STOP_REQUESTED',dict(time=now,ground=ground,state=s))
            pulse_ok=False
            if not ground and tof_triggered_at is not None and c.get('tof_stop_pulse_enabled',False):
                pulse_ok=self.forward_pulse(radio,s,now,stop_height)
            if not ground and tof_triggered_at is not None and c.get('landing_backend')=='firmware_a' and pulse_ok:
                radio.firmware_landing.execute(radio,stop_height)
            elif not ground and tof_triggered_at is not None and c.get('motor_power_ramp_enabled',False) and pulse_ok:
                radio.motor_power_ramp()
        finally:
            # A failed pulse or interrupted wait must still attempt STOP/disarm.
            radio.stop()
        self.event('MOTOR_STOP_COMMAND_SENT',dict(delivery_confirmed=False,motor_output_confirmed=False))

    def forward_pulse(self,radio,s,now,height):
        c=self.c
        valid=(height is not None and math.isfinite(height) and 0<=height<=c['max_height_m'] and
            s.get('connected') and s.get('motor_allowed') and s.get('estimator_valid') and
            0<=now-s.get('stamp',-math.inf)<=c['telemetry_timeout_s'] and
            math.isfinite(s.get('z',math.nan)) and -.03<=s['z']<=c['max_height_m'] and
            abs(s.get('roll',math.inf))<=c['max_tilt_deg'] and abs(s.get('pitch',math.inf))<=c['max_tilt_deg'])
        if not valid:
            self.event('TOF_STOP_PULSE_SKIPPED',dict(reason='motion_state_or_locked_height_unavailable'))
            return False
        stage='forward'
        try:
            for index in range(c['tof_stop_pulse_count']):
                stage='forward_'+str(index+1)
                radio.send(dict(action='hover',mode='tof_stop_pulse',vx=c['tof_stop_pulse_speed_mps'],
                    vy=0.,yaw_rate=0.,height=height),'TOF_STOP_PULSE')
                self.event('TOF_STOP_PULSE_SENT',dict(speed_command_mps=c['tof_stop_pulse_speed_mps'],
                    duration_s=c['tof_stop_pulse_duration_s'],command_index=index+1,
                    command_count=c['tof_stop_pulse_count'],delivery_confirmed=False))
                self.sleep(c['tof_stop_pulse_duration_s'])
            if c.get('tof_stop_level_enabled',False):
                stage='level'
                radio.send(dict(action='hover',mode='level_height',vx=0.,vy=0.,yaw_rate=0.,height=height),'TOF_STOP_LEVEL')
                self.event('TOF_STOP_LEVEL_SENT',dict(roll_command_deg=0.,pitch_command_deg=0.,
                    duration_s=c['tof_stop_level_duration_s'],command_count=1,delivery_confirmed=False,attitude_reached_confirmed=False))
                self.sleep(c['tof_stop_level_duration_s'])
            return True
        except Exception as exc:
            self.event('TOF_STOP_PULSE_FAILED',dict(stage=stage,error=repr(exc),stop_still_required=True))
