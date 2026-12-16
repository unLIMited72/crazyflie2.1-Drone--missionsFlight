"""Unknown-start rover route: offline patrol plus observation-based segment association."""
import copy
import math
import numpy as np

DEFAULTS=dict(scan_lookahead_s=2.,search_speed_mps=.2,search_rise_m=.15,vertical_speed_mps=.15,
              approach_height_ratio=.65,straight_min_speed_mps=.05,
              straight_observation_s=.4,straight_heading_tolerance_rad=.25,
              scan_yaw_rad=.35,scan_period_s=6.,waypoint_tolerance_m=.12,entry_left_m=0.,entry_forward_m=0.,entry_fixed_yaw=False,straight_corridor_m=.3,road_yaw_correction=False,wait_for_rover_straight=False)


def prepare(route, profile, policy=None, m2_policy=None):
    from arena_planner.planner import route as connect
    from arena_planner.geometry import CollisionWorld
    c=route['configuration'];objects={o['id']:o for o in c['objects']}
    selected=[objects[s['object']] for s in c['sequence'] if s['mission']=='M3' and objects[s['object']]['kind']=='rover']
    if len(selected)!=1:raise ValueError('M3 requires one final rover target with route, speeds and marker_id in the planner JSON')
    rover=copy.deepcopy(selected[0])
    if c['sequence'][-1]['object']!=rover['id']:raise ValueError('M3 rover must be the final mission target')
    if type(rover.get('marker_id')) is not int or not 0<=rover['marker_id']<50:raise ValueError('Set rover marker ID (0..49) in the planner')
    if rover['marker_id'] in [o.get('marker_id') for o in objects.values() if o['kind']=='gate' and o['id'] in [s['object'] for s in c['sequence'] if s['mission']=='M2']]:raise ValueError('M3 rover marker ID must differ from visible M2 ring IDs')
    cfg=dict(DEFAULTS,**(policy or {}))
    boolean_keys=('road_yaw_correction','wait_for_rover_straight','entry_fixed_yaw')
    if any(type(cfg[k]) is not bool for k in boolean_keys):raise ValueError('M3 boolean policy required')
    if set(cfg)!=set(DEFAULTS) or any(type(v) not in (int,float) or not math.isfinite(v) or (v<0 if k in ('entry_left_m','entry_forward_m') else v<=0) for k,v in cfg.items() if k not in boolean_keys):raise ValueError('invalid M3 policy')
    if cfg['approach_height_ratio']>1:raise ValueError('M3 approach height ratio must not exceed one')
    points=[p for p in route['path']['points'] if p.get('mission_id')=='M2' and p['event_type']=='EXIT']
    if not points:raise ValueError('M2 final exit is missing')
    last=points[-1];ring=objects[last['object_id']];n=np.asarray(ring['normal'],float);n/=np.linalg.norm(n)
    # Match actual M2 body-clearance handoff, not the planner's longer EXIT waypoint.
    m2_policy=m2_policy or {}
    start=np.asarray(ring['position'],float)+n*(ring['thickness']/2+m2_policy.get('body_half_width_m',.06)+m2_policy.get('exit_clearance_m',.08))
    height=float(ring['position'][2]+cfg['search_rise_m'])
    world=CollisionWorld(c);patrol=[start.tolist()];stations=[]
    entry=None
    if cfg['entry_left_m'] or cfg['entry_forward_m']:
        forward=start+n*cfg['entry_forward_m'];forward[2]=height
        if cfg['entry_forward_m']:
            leg=connect(world,start,forward);patrol.extend(np.asarray(leg[1:]).tolist())
        forward_end_index=len(patrol)-1
        left=forward+np.cross([0.,0.,1.],n)*cfg['entry_left_m'];left[2]=height
        if cfg['entry_left_m']:
            leg=connect(world,patrol[-1],left);patrol.extend(np.asarray(leg[1:]).tolist())
        # Select the forward-going straight nearest the entry observation position.
        candidates=[]
        for i,(a,b) in enumerate(zip(rover['route'],rover['route'][1:])):
            a,b=np.asarray(a,float),np.asarray(b,float);v=b-a;length=np.linalg.norm(v)
            if length<=0 or np.dot(v/length,n[:2])<math.cos(cfg['straight_heading_tolerance_rad']):continue
            u=np.clip((left[:2]-a)@v/(length*length),0.,1.)
            candidates.append((np.linalg.norm(left[:2]-(a+u*v)),i,a,b,v/length))
        if not candidates:raise ValueError('No forward rover straight after entry')
        _,segment,a,b,direction=min(candidates,key=lambda x:x[0])
        yaw=math.atan2(n[1],n[0])
        entry=dict(forward_end_index=forward_end_index,forward_target=forward.tolist(),fixed_yaw=cfg['entry_fixed_yaw'],left_end_index=len(patrol)-1,left_target=left.tolist(),yaw=yaw,
                   target_segment=segment,hold_at_end=True)
        # Scan forward along this same straight; do not tour unrelated rover legs.
        heading=math.atan2(direction[1],direction[0]);angle=heading+rover.get('marker_yaw',0.)
        rotation=np.array([[math.cos(heading),-math.sin(heading)],[math.sin(heading),math.cos(heading)]])
        viewing_offset=rotation@np.asarray(rover['marker_offset'][:2])+rover['standoff']*np.array([math.cos(angle),math.sin(angle)])
        first=a+direction*min(np.linalg.norm(b-a)*.5,rover['speeds'][segment]*cfg['scan_lookahead_s'])+viewing_offset
        last=b+viewing_offset
        for xy in (first,last):
            target=np.array([*xy,height])
            leg=connect(world,patrol[-1],target);patrol.extend(np.asarray(leg[1:]).tolist())
            stations.append(dict(position=target.tolist(),yaw=yaw,segment=segment,
                                 speed_mps=rover['speeds'][segment],length_m=float(np.linalg.norm(b-a))))
        loop_index=len(patrol)-1
    legs=[(i,a,b,speed) for i,(a,b,speed) in enumerate(zip(rover['route'],rover['route'][1:],rover['speeds']))]
    if rover['pattern']=='pingpong':legs += [(i,b,a,speed) for i,a,b,speed in reversed(legs)]
    for i,a,b,speed in ([] if entry else legs):
        a,b=np.asarray(a,float),np.asarray(b,float)
        if np.linalg.norm(b-a)<1e-8:continue
        heading=math.atan2(*(b-a)[::-1]);angle=heading+rover.get('marker_yaw',0.)
        # Face the marker from its printed side, near the beginning of each straight.
        rotation=np.array([[math.cos(heading),-math.sin(heading)],[math.sin(heading),math.cos(heading)]])
        lookahead=min(np.linalg.norm(b-a)*.5,speed*cfg['scan_lookahead_s'])
        point=a+(b-a)*lookahead/np.linalg.norm(b-a)+rotation@np.asarray(rover['marker_offset'][:2])+rover['standoff']*np.array([math.cos(angle),math.sin(angle)])
        target=np.array([*point,height])
        try:leg=connect(world,patrol[-1],target)
        except ValueError:continue
        patrol.extend(np.asarray(leg[1:]).tolist())
        stations.append(dict(position=target.tolist(),yaw=angle+math.pi,segment=i,speed_mps=speed,length_m=float(np.linalg.norm(b-a))))
    if not stations:raise ValueError('No reachable M3 scan station; revise rover route/standoff or search rise')
    # Close the patrol with planned connections, not a direct line through buildings.
    if entry is None:
        loop_start=stations[0]['position'];closure=connect(world,patrol[-1],loop_start)
        loop_index=next(i for i,p in enumerate(patrol) if np.allclose(p,loop_start))
        patrol.extend(np.asarray(closure[1:]).tolist())
    landing=copy.deepcopy(profile)
    marker_height=rover['position'][2]+rover['marker_offset'][2]
    landing.update(mode='MARKER_STOP_TEST',marker_id=rover['marker_id'],
        marker_center_height_m=marker_height,pad_height_m=rover['position'][2]+rover['pad_offset'][2],
        code_width_m=rover.get('marker_code_width_m',profile['code_width_m']),
        code_height_m=rover.get('marker_code_height_m',profile['code_height_m']),
        takeoff_height_m=marker_height*cfg['approach_height_ratio'],m3_enabled=False,
        target_ff_nominal_rover_mps=rover['speeds'][entry['target_segment'] if entry else 0],
        air_stop_launch_approved=True,max_height_m=max(profile['max_height_m'],height+.1))
    from crazyflie_aruco_drop_test.safety_guard import validate_config
    validate_config(landing)
    return dict(rover=rover,policy=cfg,landing=landing,patrol=patrol,loop_index=loop_index,
                stations=stations,entry=entry,search_height_m=height,rover_start_known=False,time_basis='visual_route_association')


def associate(rover, marker_world, marker_normal_yaw, velocity):
    """Match a real observation to a route segment, with no invented departure time."""
    heading=marker_normal_yaw-rover.get('marker_yaw',0.)
    R=np.array([[math.cos(heading),-math.sin(heading)],[math.sin(heading),math.cos(heading)]])
    base=np.asarray(marker_world[:2])-R@np.asarray(rover['marker_offset'][:2])
    candidates=[]
    for i,(a,b) in enumerate(zip(rover['route'],rover['route'][1:])):
        a,b=np.asarray(a,float),np.asarray(b,float);v=b-a;length=np.linalg.norm(v)
        if length<1e-8:continue
        u=float(np.clip((base-a)@v/(length*length),0,1));direction=v/length
        if rover['pattern']=='pingpong' and np.dot(velocity,direction)<0:direction=-direction
        error=float(np.linalg.norm(base-(a+u*v)));heading_error=abs(math.atan2(math.sin(math.atan2(direction[1],direction[0])-heading),math.cos(math.atan2(direction[1],direction[0])-heading)))
        candidates.append((error+.2*heading_error,dict(segment=i,fraction=u,cross_track_m=error,
            heading_error_rad=heading_error,direction=direction.tolist(),nominal_speed_mps=rover['speeds'][i],
            remaining_m=length*((1-u) if np.dot(direction,v)>0 else u),
            nominal_remaining_s=length*((1-u) if np.dot(direction,v)>0 else u)/rover['speeds'][i])))
    return min(candidates,key=lambda x:x[0])[1] if candidates else None
