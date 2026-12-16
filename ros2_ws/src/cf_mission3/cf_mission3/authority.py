"""Bridge-side M3 ownership and independent raw ToF confirmation."""
import math
from crazyflie_aruco_drop_test.safety_guard import SafetyGuard
from crazyflie_aruco_drop_test.tof_pad_stop import TofPadStop

class Authority:
    def __init__(self,plan):
        self.plan=plan;self.c=plan['landing'];self.safety=SafetyGuard(self.c)
        self.tof=TofPadStop(self.c);self.evidence=None;self.last_stamp=-math.inf
    def accept(self,c,s,now,owner,epoch):
        try:
            if (c['mission_id']!='M3' or c['task']!=self.plan['rover']['id'] or not c['valid'] or
                c['run_id']!=owner or c['source_epoch']!=epoch or owner is None or
                not c['stamp']<=now<c['valid_until'] or c['valid_until']-c['stamp']>.151 or c['stamp']<=self.last_stamp):return False
            if c['action'] not in ('hover','m3_cutoff'):return False
            values=[c[k] for k in ('vx','vy','vz','yaw_rate','height')]
            if not all(math.isfinite(v) for v in values):return False
            if math.hypot(c['vx'],c['vy'])>self.c['target_ff_max_command_mps']+1e-6 or abs(c['yaw_rate'])>.8+1e-6 or not 0<=c['height']<=self.c['max_height_m']:return False
            arm=c.get('tracking',{}).get('tof',{})
            if self.tof.armed_at is None and arm.get('armed') and arm.get('armed_marker_frame') is not None:
                distance=arm.get('armed_marker_distance_m');stamp=arm.get('armed_at')
                if distance is not None and math.isfinite(distance) and 0<=distance<=self.c['tof_marker_arm_distance_m'] and stamp is not None and stamp<=now:
                    self.tof.armed_at=stamp
            evidence=self.tof.detect(now,s)
            if evidence:self.evidence=evidence
            if c['action']=='m3_cutoff':
                if self.evidence is None or c.get('tof_triggered_at') is None:return False
            elif self.safety.check(s,now,True,phase='MARKER_APPROACH') is not None:return False
            self.last_stamp=c['stamp'];return True
        except (KeyError,TypeError,ValueError):return False
