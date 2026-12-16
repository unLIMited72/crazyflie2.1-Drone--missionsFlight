"""Continuous metric alignment while advancing; never an airborne-stop interlock."""
from collections import deque
import math
import statistics
from .approach_controller import lateral_error_m,forward_alignment_scale


def wrap(angle):
    return math.atan2(math.sin(angle),math.cos(angle))


class VisualAlignment:
    def __init__(self,c):
        self.c=c; self.frame=None; self.received=None; self.world_yaw=None
        self.samples=deque(maxlen=5)
        self.ready=False; self.previous_vx=0.; self.status={}

    def update(self,now,d,body_yaw):
        c=self.c
        if d is None:
            self.ready=False
            self.status=dict(reason='visual_lost_hold',forward_allowed=False)
            return None
        new=d['frame_id']!=self.frame
        gap=math.inf if self.received is None else d['received']-self.received
        if new:
            measured=wrap(body_yaw+d['yaw_error_rad'])
            if self.world_yaw is None or gap>c['alignment_frame_max_age_s']:
                self.samples.clear(); self.world_yaw=measured
            self.samples.append((d['received'],measured))
            while self.samples and d['received']-self.samples[0][0]>c['alignment_yaw_filter_s']:
                self.samples.popleft()
            # Median innovation on a circle, filtered in world coordinates so
            # actual body rotation is not mistaken for a changing marker normal.
            innovation=statistics.median(wrap(y-self.world_yaw) for _,y in self.samples)
            alpha=1.-math.exp(-max(0.,gap)/c['alignment_yaw_filter_s'])
            self.world_yaw=wrap(self.world_yaw+alpha*innovation)
            self.frame=d['frame_id']; self.received=d['received']
        filtered=wrap(self.world_yaw-body_yaw)
        age=now-d['received']
        lateral=lateral_error_m(c,d)
        self.ready=bool(0<=age<=c['alignment_frame_max_age_s'] and lateral is not None and math.isfinite(filtered))
        in_band=lateral is not None and abs(lateral)<=c['alignment_lateral_tolerance_m']
        self.status=dict(reason=('centered_advance' if in_band else 'correcting_advance') if self.ready else 'visual_stale_or_pose_missing_hold',
            forward_allowed=self.ready,frame_id=self.frame,frame_age_s=age,
            center_error_px=d['error'][0]*80,lateral_error_m=lateral,lateral_in_band=in_band,
            lateral_tolerance_m=c['alignment_lateral_tolerance_m'],forward_scale=forward_alignment_scale(c,d),
            raw_yaw_error_rad=d['yaw_error_rad'],filtered_yaw_error_rad=filtered,
            yaw_completion_required=False,alignment_dwell_required=False)
        return dict(d,yaw_error_rad=filtered)

    def use_prediction(self,d,report):
        # Never feed predicted observations back into the measured yaw filter.
        self.ready=bool(d is not None and d.get('predicted') and lateral_error_m(self.c,d) is not None)
        if not self.ready:
            self.status=dict(report,reason='prediction_unavailable_hold',forward_allowed=False)
            return
        lateral=lateral_error_m(self.c,d)
        self.status=dict(report,reason='predicted_alignment_advance',forward_allowed=True,
            lateral_error_m=lateral,lateral_in_band=abs(lateral)<=self.c['alignment_lateral_tolerance_m'],
            forward_scale=forward_alignment_scale(self.c,d),filtered_yaw_error_rad=d['yaw_error_rad'],
            visual_current=False,alignment_dwell_required=False)

    def constrain(self,out,dt):
        if self.status.get('reason')=='visual_lost_hold':
            out.update(vx=0.,vy=0.,yaw_rate=0.)
        elif not self.ready:
            out.update(vx=0.,vy=0.,yaw_rate=0.)
        else:
            out['vx']=min(out['vx'],self.previous_vx+self.c['alignment_forward_accel_mps2']*max(0.,dt))
        self.previous_vx=out['vx']
        return out
