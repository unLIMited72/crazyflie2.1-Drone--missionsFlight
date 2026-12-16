"""Vertical-only M1 startup rules, separate from experiment/navigation guards.

Reference: cf_mission1 HostEstimator.reason/update and M1Runtime WAIT_READY.
Raw XY telemetry is retained but is deliberately not used as a ground-motion
measurement. Camera and receive-age checks follow the user's explicit overrides.
"""
import math
STARTUP_PHASES=('INIT','PREFLIGHT_CHECK','WAIT_FOR_MARKER','ARMING','TAKEOFF')

def ground_ready(c,s):
    return (abs(s['z']-c['ground_body_z_m'])<c['ground_height_tolerance_m']
            and abs(s['vz'])<c['ground_speed_mps']
            and (s.get('can_arm',False) or s.get('motor_allowed',False)))

def startup_reason(c,s,phase,ground_height):
    if not s.get('estimator_valid') or s.get('safety_flags',0)&2: return 'ESTIMATOR_INVALID'
    variance=s.get('position_variances')
    if variance is None or any(not math.isfinite(v) or v<0 for v in variance) or variance[2]>c['m1_max_ekf_variance']:
        return 'EKF_VARIANCE_EXCESSIVE'
    if not s.get('motor_allowed',False): return 'MOTOR_PERMISSION_MISSING'
    if s.get('battery_voltage_low_confirmed',s['battery']<c['min_battery_v']) or s.get('battery_state')==4: return 'BATTERY_LOW'
    # M1 vertical_only checks vz, not raw XY drift, for implausible motion.
    if abs(s['vz'])>2.: return 'IMPLAUSIBLE_VERTICAL_VELOCITY'
    up=math.cos(math.radians(s['roll']))*math.cos(math.radians(s['pitch']))
    if up<math.cos(math.radians(20.)): return 'VERTICAL_MODE_EXCESSIVE_TILT'
    ground_exception=(phase in ('INIT','PREFLIGHT_CHECK','WAIT_FOR_MARKER','ARMING') or
        (phase=='TAKEOFF' and ground_height is not None and s['z']-ground_height<=.10))
    if not ground_exception and not s.get('tof_valid'): return 'TOF_INVALID'
    return None
