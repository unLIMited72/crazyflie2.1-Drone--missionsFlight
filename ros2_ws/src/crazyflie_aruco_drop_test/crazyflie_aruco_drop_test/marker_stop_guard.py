"""Evidence required immediately before an explicitly authorized airborne stop."""
import math
from .approach_controller import near

def marker_stop_reason(c,s,d,now,stable):
    if not c.get('air_stop_launch_approved'): return 'operator_approval_missing'
    if not d or not d.get('valid') or d.get('predicted',False) or not stable: return 'visual_evidence_missing'
    if not 0 <= now-d['received'] <= c['marker_timeout_s'] or not near(c,d): return 'near_alignment_missing'
    if not s.get('connected') or not s.get('estimator_valid') or not s.get('tof_valid'): return 'state_invalid'
    for b in 'ABEFG':
        age=now-s.get('block_times',{}).get(b,float('-inf'))
        if not 0<=age<=c['telemetry_max_age_s'].get(b,c['telemetry_timeout_s']): return 'stop_telemetry_stale_'+b
    vals=[s.get(k,float('nan')) for k in ('z','roll','pitch','vx','vy','vz')]
    if not all(math.isfinite(v) for v in vals): return 'state_nonfinite'
    if not 0<s['z']<=c['air_stop_max_height_m']: return 'stop_height_limit'
    if max(abs(s['roll']),abs(s['pitch']))>c['air_stop_max_tilt_deg']: return 'stop_attitude_limit'
    if math.hypot(s['vx'],s['vy'])>c.get('air_stop_speed_mps',c['stop_speed_mps']) or abs(s['vz'])>c.get('air_stop_speed_mps',c['stop_speed_mps']): return 'stop_motion_unsettled'
    return None
