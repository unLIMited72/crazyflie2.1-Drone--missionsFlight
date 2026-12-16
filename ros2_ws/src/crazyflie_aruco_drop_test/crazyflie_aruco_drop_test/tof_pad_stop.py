"""Latch a measured or real-observation-anchored predicted marker range, then stop on a fresh raw ToF decrease."""
from collections import deque
import math
import numpy as np

class TofPadStop:
    def __init__(self,c):
        self.c=c; self.armed_at=None; self.armed_frame=None; self.armed_distance=None; self.armed_source=None; self.armed_observed_at=None; self.armed_prediction_age=None; self.armed_motion_source=None
        self.latest_sample_stamp=None; self.latest_adjacent_delta=None
        self.history=deque(); self.previous=None; self.status={}

    def update(self,now,s,tracker,last_command,prediction=None):
        d=tracker.last
        distance=None
        if tracker.fresh(now) and d and not d.get('predicted',False):
            position=np.asarray(d.get('position_body_m',[]),dtype=float)
            if position.shape==(3,) and np.isfinite(position).all():
                distance=float(np.linalg.norm(position))
                if self.armed_at is None and distance<=self.c['tof_marker_arm_distance_m']:
                    self.armed_at=now; self.armed_frame=d['frame_id']; self.armed_distance=distance; self.armed_source='measured_marker'; self.armed_observed_at=d['received']; self.armed_prediction_age=0.; self.armed_motion_source='visual_pose'
        if self.armed_at is None and self.c.get('tof_allow_predicted_marker_arm',False) and prediction:
            estimate=prediction.get('marker_slant_distance_m')
            if (prediction.get('observed_frame') is not None and prediction.get('computed_at')==now and
                estimate is not None and math.isfinite(estimate) and 0<=estimate<=self.c['tof_marker_arm_distance_m'] and
                prediction.get('age_s',-1)>=0 and prediction.get('camera_depth_m',0)>0):
                self.armed_at=now;self.armed_frame=prediction['observed_frame'];self.armed_distance=estimate
                self.armed_source='predicted_marker'; self.armed_observed_at=prediction.get('observed_at')
                self.armed_prediction_age=prediction['age_s']; self.armed_motion_source=prediction.get('motion_source')
        self.status=dict(armed=self.armed_at is not None,armed_at=self.armed_at,
            armed_marker_frame=self.armed_frame,armed_source=self.armed_source,
            armed_observed_at=self.armed_observed_at,armed_prediction_age_s=self.armed_prediction_age,armed_motion_source=self.armed_motion_source,armed_marker_distance_m=self.armed_distance,
            current_marker_distance_m=distance,predicted_marker_distance_m=None if not prediction else prediction.get('marker_slant_distance_m'),
            predicted_marker_horizontal_m=None if not prediction else prediction.get('marker_horizontal_distance_m'),
            predicted_marker_vertical_m=None if not prediction else prediction.get('marker_vertical_difference_m'),marker_distance_definition='body_origin_to_marker_center_3d',
            current_marker_visibility_required=False,current_marker_alignment_required=False)

    def detect(self,now,s):
        c=self.c
        # Every received E sample is consumed, even when several arrive in one control tick.
        samples=s.get('tof_samples')
        if samples is None: samples=[dict(stamp=s.get('block_times',{}).get('E'),range_m=s.get('tof'))]
        for sample in samples:
            stamp,value=sample['stamp'],sample['range_m']
            if stamp is None or value is None or not math.isfinite(value) or not 0<=value<=65.535: continue
            if not 0<=now-stamp<=c['tof_trigger_max_age_s']: continue
            old=self.previous
            if old is not None and stamp<=old[0]: continue
            self.previous=(stamp,value)
            self.latest_sample_stamp=stamp
            self.latest_adjacent_delta=None if old is None else value-old[1]
            if old is not None and stamp-old[0]>c['tof_trigger_max_age_s']:
                self.history.clear()
                self.latest_adjacent_delta=None
            window=c['tof_jump_window_s']
            while self.history and stamp-self.history[0][0]>window:
                self.history.popleft()
            reference=max(self.history,key=lambda item:item[1]) if self.history else None
            self.history.append((stamp,value))
            if reference is None or old is None or value>=old[1]: continue
            delta=value-reference[1]
            if -delta+1e-12<c['tof_jump_threshold_m']: continue
            evidence=dict(self.status,raw_sample_time=stamp,reference_sample_time=reference[0],
                comparison_interval_s=stamp-reference[0],previous_tof_m=reference[1],tof_m=value,delta_m=delta,
                trigger_direction='decreasing_only',adjacent_delta_m=value-old[1],health_used_for_trigger=False)
            if self.armed_at is not None and stamp>=self.armed_at: return evidence
        return None
