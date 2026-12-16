"""Conservative static-map corridor check; no claim of unknown obstacle sensing."""
import math
import numpy as np
from .geometry import vec, rz


def box_sdf(p, half):
    d = np.abs(p)-half
    return np.linalg.norm(np.maximum(d, 0))+min(0., float(max(d)))


def clearance(p, o):
    c = vec(o['position'])
    if o['kind'] == 'wall':
        delta = np.array(o['end'])-c[:2]
        length = np.linalg.norm(delta)
        if length <= 0:
            return -math.inf
        along = delta/length
        side = np.array([-along[1], along[0]])
        xy = p[:2]-c[:2]-delta/2
        return box_sdf(np.array([xy@along, xy@side, p[2]-c[2]-o['height']/2]),
                       np.array([length/2, o['thickness']/2, o['height']/2]))
    if o['kind'] == 'pillar':
        return max(np.linalg.norm(p[:2]-c[:2])-o['radius'],
                   abs(p[2]-c[2]-o['height']/2)-o['height']/2)
    if o['kind'] == 'no_fly':
        return box_sdf(rz(o.get('yaw',0)).T@(p-c), vec(o['size'])/2)
    if o['kind'] in ('gate', 'ring'):
        n = vec(o['normal']); n /= np.linalg.norm(n)
        side = np.cross([0.,0.,1.], n)
        if np.linalg.norm(side) < .1:
            return -math.inf
        side /= np.linalg.norm(side)
        up = np.cross(n, side)
        q = np.array([(p-c)@n, (p-c)@side, (p-c)@up])
        slab = abs(q[0])-o['thickness']/2
        if o['kind'] == 'ring':
            radial = np.linalg.norm(q[1:])
            return max(slab, o['inner_diameter']/2-radial, radial-o['outer_diameter']/2)
        w, h, f = o['width']/2, o['height']/2, o['frame']
        return min(box_sdf(q-np.array(center), np.array(half)) for center, half in [
            ([0,w+f/2,0], [o['thickness']/2,f/2,h+f]),
            ([0,-w-f/2,0], [o['thickness']/2,f/2,h+f]),
            ([0,0,h+f/2], [o['thickness']/2,w,f/2]),
            ([0,0,-h-f/2], [o['thickness']/2,w,f/2])])
    return math.inf


def _box_distances(points, half):
    d = np.abs(points)-half
    return np.linalg.norm(np.maximum(d, 0), axis=1)+np.minimum(0., np.max(d, axis=1))


def clearances(points, o):
    """Evaluate one shape for all samples, transforming its geometry only once."""
    c = vec(o['position'])
    q = points-c
    kind = o['kind']
    if kind == 'wall':
        delta = np.asarray(o['end'])-c[:2]
        length = np.linalg.norm(delta)
        if length <= 0:
            return np.full(len(points), -math.inf)
        along = delta/length
        side = np.array([-along[1], along[0]])
        xy = q[:, :2]-delta/2
        local = np.column_stack((xy@along, xy@side, q[:, 2]-o['height']/2))
        return _box_distances(local, np.array([length/2, o['thickness']/2, o['height']/2]))
    if kind == 'no_fly':
        return _box_distances(q@rz(o.get('yaw', 0)), vec(o['size'])/2)
    if kind == 'pillar':
        return np.maximum(np.linalg.norm(q[:, :2], axis=1)-o['radius'],
                          np.abs(q[:, 2]-o['height']/2)-o['height']/2)
    if kind in ('gate', 'ring'):
        n = vec(o['normal']); n /= np.linalg.norm(n)
        side = np.cross([0., 0., 1.], n)
        if np.linalg.norm(side) < .1:
            return np.full(len(points), -math.inf)
        side /= np.linalg.norm(side)
        up = np.cross(n, side)
        local = q@np.column_stack((n, side, up))
        if kind == 'ring':
            radial = np.linalg.norm(local[:, 1:], axis=1)
            return np.maximum.reduce([np.abs(local[:, 0])-o['thickness']/2,
                o['inner_diameter']/2-radial, radial-o['outer_diameter']/2])
        w, h, f = o['width']/2, o['height']/2, o['frame']
        return np.minimum.reduce([
            _box_distances(local-np.array(center), np.array(half)) for center, half in [
                ([0,w+f/2,0], [o['thickness']/2,f/2,h+f]),
                ([0,-w-f/2,0], [o['thickness']/2,f/2,h+f]),
                ([0,0,h+f/2], [o['thickness']/2,w,f/2]),
                ([0,0,-h-f/2], [o['thickness']/2,w,f/2])]])
    return np.full(len(points), math.inf)


def _first_obstacle(reference, points, radius):
    # Preserve sample order and map order when multiple objects intersect.
    # Re-read geometry so an edited map never leaves a stale collision cache.
    first = len(points)
    obstacle = None
    for obj in reference.config['objects']:
        hits = np.flatnonzero(clearances(points[:first], obj) <= radius) if first else []
        if len(hits):
            first = int(hits[0]); obstacle = obj['id']
    return first, obstacle


def corridor_reason(reference, cfg, state, velocity):
    speed = np.linalg.norm(velocity)
    end = state.position+velocity*(.2+speed/(2*cfg['acceleration']))
    distance = np.linalg.norm(end-state.position)
    count = max(1, int(math.ceil(distance/.04)))
    reserve = cfg['body_radius']+distance/(2*count)
    points = state.position+np.linspace(0,1,count+1)[:,None]*(end-state.position)
    low, high = np.array(reference.config['bounds'])
    outside = np.flatnonzero(np.any((points < low) | (points > high), axis=1))
    boundary = int(outside[0]) if len(outside) else len(points)
    if boundary:
        _, obstacle = _first_obstacle(reference, points[:boundary], reserve)
        if obstacle is not None:
            return 'map_obstacle:'+obstacle
    return 'map_boundary_exceeded' if len(outside) else None


def column_obstacle(reference, cfg, position, floor):
    """Check the physical swept body without a Python sample-by-object loop."""
    top=max(floor,float(position[2]))
    count=max(1,int(math.ceil((top-floor)/.02)))
    radius=cfg['body_radius']+(top-floor)/(2*count)
    points=np.empty((count+1,3))
    points[:,:2]=position[:2]
    points[:,2]=np.linspace(floor,top,count+1)
    return _first_obstacle(reference, points, radius)[1]


def segment_reason(reference,cfg,start,end):
    """Validate a complete search leg using the same physical swept-body check."""
    start=np.asarray(start,float);end=np.asarray(end,float)
    distance=float(np.linalg.norm(end-start))
    count=max(1,int(math.ceil(distance/.04)))
    points=start+np.linspace(0,1,count+1)[:,None]*(end-start)
    low,high=np.asarray(reference.config['bounds'])
    if np.any(points<low) or np.any(points>high):return 'map_boundary_exceeded'
    _,obstacle=_first_obstacle(reference,points,cfg['body_radius']+distance/(2*count))
    return None if obstacle is None else 'map_obstacle:'+obstacle


def visual_gate_reference(reference,gate,center_odom,normal,state):
    """Place only the observed gate assembly at its visual pose.

    Guidance stays in host odometry. This view expresses that same pose in the
    arena frame for the shared obstacle checker. Unrelated obstacles and arena
    bounds are unchanged; the source reference is never mutated.
    """
    from types import SimpleNamespace
    from .geometry import rz
    old=vec(gate['position']);nominal=vec(gate['normal'])
    angle=math.atan2(normal[1],normal[0])-math.atan2(nominal[1],nominal[0])
    rotation=rz(angle)
    center=vec(center_odom)+state.position-state.odom
    objects=[]
    for obj in reference.config['objects']:
        if obj['id']!=gate['id'] and obj.get('parent_id')!=gate['id']:
            objects.append(obj);continue
        updated=dict(obj)
        updated['position']=(center+rotation@(vec(obj['position'])-old)).tolist()
        if 'yaw' in obj:updated['yaw']=obj['yaw']+angle
        if 'normal' in obj:updated['normal']=(rotation@vec(obj['normal'])).tolist()
        objects.append(updated)
    return SimpleNamespace(config=dict(reference.config,objects=objects))


def hover_prediction_reason(reference, cfg, state, horizontal_velocity, height,
                            braking_acceleration, vertical_braking_acceleration=.5):
    """Swept-body check for XY hover + absolute Z, with bounded stopping motion.

    A model, not proof of physical tracking: retain current vertical momentum
    and a 0.2 s reaction interval, then brake it instead of extrapolating vz
    forever. Commanded height and measured motion are checked independently.
    """
    velocity=np.asarray(horizontal_velocity,float)[:2]
    speed=float(np.linalg.norm(velocity));vz=float(state.velocity[2])
    reaction=.2
    duration=max(reaction+speed/braking_acceleration,
                 reaction+abs(vz)/vertical_braking_acceleration,.2)
    times=np.linspace(0,duration,max(2,int(math.ceil(duration/.02))+1))
    moving=np.minimum(times,reaction)
    braking=np.minimum(np.maximum(times-reaction,0),speed/braking_acceleration)
    distance=speed*moving+speed*braking-.5*braking_acceleration*braking**2
    xy=state.position[:2]+distance[:,None]*(velocity/max(speed,1e-12))
    vertical_t=np.minimum(np.maximum(times-reaction,0),abs(vz)/vertical_braking_acceleration)
    drift=vz*moving+np.sign(vz)*(abs(vz)*vertical_t-.5*vertical_braking_acceleration*vertical_t**2)
    target_delta=float(height-state.ekf_z)
    commanded=np.clip(target_delta,-cfg['speed']*times,cfg['speed']*times)
    # Include all intermediate heights between the target and momentum envelope.
    for alpha in np.linspace(0,1,max(2,int(math.ceil((abs(target_delta)+max(abs(drift)))/.02))+1)):
        points=np.column_stack((xy,state.position[2]+alpha*commanded+(1-alpha)*drift))
        step=float(np.max(np.linalg.norm(np.diff(points,axis=0),axis=1)))
        low,high=np.asarray(reference.config['bounds'])
        if np.any(points<low) or np.any(points>high):return 'map_boundary_exceeded'
        _,obstacle=_first_obstacle(reference,points,cfg['body_radius']+step/2+.01)
        if obstacle:return 'map_obstacle:'+obstacle
    return None
