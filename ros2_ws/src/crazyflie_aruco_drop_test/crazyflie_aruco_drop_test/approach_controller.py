import math
import numpy as np

def lateral_error_m(c,d):
    """Marker center Y in body FLU meters, not a pad-footprint estimate."""
    if 'position_body_m' in d:
        position=np.asarray(d['position_body_m'],dtype=float)
        return float(position[1]) if position.shape==(3,) and np.isfinite(position).all() else None
    # Compatibility for synthetic observations; real detector supplies PnP body pose.
    if 'camera_K' not in c or 'depth_m' not in d:return None
    pixel=np.array([80+80*d['error'][0],80+80*d['error'][1],1.])
    camera=np.linalg.solve(np.asarray(c['camera_K']),pixel)*d['depth_m']
    body=np.asarray(c['R_body_camera'])@camera+np.asarray(c['t_body_camera_m'])
    return float(body[1]) if np.isfinite(body).all() else None


def forward_alignment_scale(c,d):
    lateral=lateral_error_m(c,d)
    if lateral is None:return 0.
    tolerance=c['alignment_lateral_tolerance_m']
    return max(c['alignment_correction_forward_fraction'],tolerance/max(tolerance,abs(lateral)))


def aligned(c,d):
    if c['mode']=='MARKER_STOP_TEST' and c.get('stop_planar_alignment'):
        lateral=lateral_error_m(c,d)
        return lateral is not None and abs(lateral)<=c['alignment_lateral_tolerance_m']
    return max(abs(v) for v in d['error'])<=c['center_tolerance'] and abs(d.get('yaw_error_rad',float('inf')))<=c['yaw_tolerance_rad']

def pad_projection_close(c,d):
    """Horizontal drone-origin projection inside the configured pad region.
    Not a touchdown/footprint or measured world-position confirmation.
    """
    if not c.get('require_pad_projection',False): return True
    if 'position_body_m' not in d or 'normal_camera' not in d: return False
    normal=np.array(c['R_body_camera'])@np.array(d['normal_camera'])
    pad=np.array(d['position_body_m'])-c['pad_offset_toward_camera_m']*normal
    return bool(np.isfinite(pad).all() and math.hypot(pad[0],pad[1])<=c['pad_projection_tolerance_m'])

def near(c,d):
    if c['mode']=='MARKER_STOP_TEST' and c.get('stop_planar_alignment'):
        return (aligned(c,d) and pad_projection_close(c,d) and c['stop_camera_distance_m']-c['stop_distance_tolerance_m']<=d['depth_m']<=c['stop_camera_distance_m']+c['stop_distance_tolerance_m'] and min(d['width_fraction'],d['height_fraction'])>=c['stop_min_fraction'] and d['edge_margin']>=c['edge_margin_px'])
    return aligned(c,d) and min(d['width_fraction'],d['height_fraction'])>=c['near_fraction'] and d['depth_m']<=c['near_max_distance_m'] and d['edge_margin']>=c['edge_margin_px']

def command(c,d,height,dt):
    scale=c.get('alignment_speed_scale',1.) if c['mode']=='MARKER_STOP_TEST' and c.get('stop_planar_alignment') else 1.
    # Rotate camera image error into body axes; yaw uses marker plane normal separately.
    error_body=np.array(c['R_body_camera'])@np.array([d['error'][0],d['error'][1],0.])
    vy=float(np.clip(scale*c['center_gain']*error_body[1],-scale*c['max_lateral_mps'],scale*c['max_lateral_mps']))
    dz=float(np.clip(c['vertical_gain']*error_body[2],-c['vertical_speed_mps'],c['vertical_speed_mps']))*dt
    if c.get('fixed_approach_height',False): dz=0.
    yaw=float(np.clip(scale*c['yaw_gain']*d['yaw_error_rad'],-scale*c['max_yaw_rate_rps'],scale*c['max_yaw_rate_rps']))
    fraction=min(d['width_fraction'],d['height_fraction'])
    vx=0.
    can_advance=max(abs(v) for v in d['error'])<=c['forward_alignment_error'] and abs(d['yaw_error_rad'])<=c['forward_yaw_tolerance_rad']
    horizontal_stop=c['mode']=='MARKER_STOP_TEST' and c.get('stop_planar_alignment')
    if horizontal_stop:
        lateral=lateral_error_m(c,d)
        can_advance=lateral is not None
        residual=0. if lateral is None else math.copysign(max(0.,abs(lateral)-c['alignment_lateral_tolerance_m']),lateral)
        vy=float(np.clip(scale*c['alignment_lateral_gain_s']*residual,-scale*c['max_lateral_mps'],scale*c['max_lateral_mps']))
    if can_advance and fraction<c['near_fraction'] and d['depth_m']>c['min_pose_distance_m']:
        if d['depth_m']>=c['slowdown_distance_m']: vx=c['max_forward_mps']
        else:
            scale=max(0.,(d['depth_m']-c['min_pose_distance_m'])/(c['slowdown_distance_m']-c['min_pose_distance_m']))
            vx=float(np.clip(c['max_forward_mps']*scale,c['near_forward_min_mps'],c['max_forward_mps']))
    stop_depth=c['stop_camera_distance_m'] if horizontal_stop else c['min_pose_distance_m']
    if horizontal_stop and d['depth_m']<=stop_depth: vx=0.
    available=max(0.,d['depth_m']-stop_depth-c['stopping_margin_m'])
    stopping_limit=max(0.,math.sqrt(2*c['braking_acceleration_mps2']*available)-c['braking_acceleration_mps2']*c['control_latency_allowance_s'])
    vx=min(vx,stopping_limit)
    if horizontal_stop:vx*=forward_alignment_scale(c,d)
    return dict(vx=vx,vy=vy,yaw_rate=yaw,height=height+dz)
