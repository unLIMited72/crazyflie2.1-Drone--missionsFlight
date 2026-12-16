"""Convert a new rectangular-marker observation to stationary-pad cf_world data."""
import math
from collections import deque
import numpy as np

def body_rotation(s):
    r,p,y=math.radians(s['roll']),math.radians(s['pitch']),s['yaw']
    cr,sr,cp,sp,cy,sy=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
    return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],
                     [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])

class PadObservationBuilder:
    def __init__(self,c):self.c=c;self.history=deque(maxlen=200);self.last_frame=None
    def add_state(self,s):
        if s and all(math.isfinite(s.get(k,float('nan'))) for k in ('roll','pitch','yaw')):
            self.history.append(dict(s))
    def build(self,d,now):
        c=self.c
        if not d.get('valid') or d.get('marker_id')!=c['marker_id']:raise ValueError('no_valid_target_marker')
        if not d.get('observation_time_valid'):raise ValueError('observation_time_missing')
        captured=d['observation_monotonic_s'];unc=d['time_uncertainty_s']
        if not math.isfinite(unc) or not 0<=unc<=.025:raise ValueError('camera_time_uncertainty_exceeds_25ms')
        if not 0<=now-captured<=.1:raise ValueError('camera_capture_stale')
        if not self.history:raise ValueError('attitude_history_empty')
        s=min(self.history,key=lambda x:abs(x['block_times'].get('B',-1e9)-captured))
        if not s.get('connected') or not s.get('estimator_valid'):raise ValueError('observation_state_invalid')
        attitude_gap=abs(s['block_times']['B']-captured)
        if attitude_gap>c['m3_attitude_max_gap_s']:raise ValueError('capture_attitude_unavailable')
        R=body_rotation(s);normal=R@np.asarray(c['R_body_camera'])@np.asarray(d['normal_camera'])
        norm=np.linalg.norm(normal[:2])
        if norm<.5:raise ValueError('marker_normal_not_horizontal')
        direction=normal[:2]/norm
        marker=R@np.asarray(d['position_body_m'])
        pad=marker.copy();pad[:2]-=c['pad_offset_toward_camera_m']*direction
        pad[2]+=c['m3_session']['pad_height_m']-c['marker_center_height_m']
        side=min(d['bbox'][2:]);pixel=max(c['m3_pixel_sigma_px'],d['reprojection_error_px'])
        range_sigma=d['depth_m']*pixel/max(side,1.)
        attitude_sigma=(np.linalg.norm(marker)+c['pad_offset_toward_camera_m'])*c['m3_attitude_sigma_rad']
        speed=math.sqrt(sum(s.get(k,0.)**2 for k in ('vx','vy','vz'))) if s.get('flow_valid') else c['m3_unknown_speed_mps']
        motion_sigma=speed*(unc+attitude_gap+c['m3_state_latency_allowance_s']+c['m3_image_delay_allowance_s'])
        sigma=math.sqrt(range_sigma**2+attitude_sigma**2+motion_sigma**2+c['m3_layout_sigma_m']**2+c['m3_extrinsic_sigma_m']**2)
        if not math.isfinite(sigma) or sigma>.1:raise ValueError('position_uncertainty_exceeds_protocol_range')
        payload=dict(frame_id='cf_world',observation_time_valid=True,capture_uncertainty_s=unc,time_reference='host_receive',exposure_time_known=False,
          pad=dict(captured_monotonic_s=captured,relative_world_m=pad.tolist(),position_sigma_m=sigma,
                   yaw_world_rad=math.atan2(direction[1],direction[0]),tilt_rad=0.,target_id=c['marker_id'],valid=True),
          rover=dict(captured_monotonic_s=captured,velocity_world_mps=[0.,0.,0.],velocity_sigma_mps=c['m3_stationary_velocity_sigma_mps'],yaw_rate_radps=0.,target_id=c['marker_id'],valid=True))
        diagnostics=dict(frame_id=d['frame_id'],marker_relative_world_m=marker.tolist(),pad_relative_world_m=pad.tolist(),
                         time_reference='host_receive',exposure_time_known=False,image_transport_delay_s=None,
                         image_delay_allowance_s=c['m3_image_delay_allowance_s'],capture_uncertainty_s=unc,attitude_gap_s=attitude_gap,
                         position_sigma_m=sigma,motion_uncertainty_speed_mps=speed,firmware_geometry_sigma_eligible=sigma<=.03,
                         motion_source='operator_confirmed_stationary_scene_model',pad_horizontal_assumed=True)
        return payload,diagnostics
