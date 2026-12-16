"""Piecewise linear rover predictions, dwell, variable speeds and repetition."""
import math
import numpy as np
from .model import PlanningError

def schedule(o):
    pts=np.asarray(o['route'],float); legs=[]
    indices=list(range(len(pts)))
    if o['pattern']=='pingpong': indices+=list(range(len(pts)-2,-1,-1))
    if o['pattern']=='loop' and np.linalg.norm(pts[0]-pts[-1])>1e-8: raise PlanningError(f"{o['id']}: loop must explicitly close route")
    t=0.; last_yaw=o.get('yaw',0.)
    for a,b in zip(indices,indices[1:]):
        v=pts[b]-pts[a]; length=np.linalg.norm(v)
        yaw=math.atan2(v[1],v[0]) if length>1e-8 else last_yaw
        dwell=o['dwell'][a]
        if dwell: legs.append((t,t+dwell,pts[a],pts[a],yaw));t+=dwell
        if length:
            duration=length/o['speeds'][min(a,b)]
            legs.append((t,t+duration,pts[a],pts[b],yaw));t+=duration
        last_yaw=yaw
    if o['dwell'][indices[-1]]:
        dt=o['dwell'][indices[-1]];legs.append((t,t+dt,pts[indices[-1]],pts[indices[-1]],last_yaw));t+=dt
    if t<=0: raise PlanningError(f"{o['id']}: zero-duration route")
    return legs,t

def predict(o,t):
    legs,duration=schedule(o)
    if t<o['start_time']: return np.asarray(o['position'],float),o.get('yaw',0.)
    elapsed=max(0,t-o['start_time'])
    if o['pattern']!='once': elapsed%=duration
    for a,b,p,q,yaw in legs:
        if elapsed<=b:
            u=np.clip((elapsed-a)/(b-a),0,1);xy=p+(q-p)*u
            return np.array([*xy,o['position'][2]]),yaw
    return np.array([*legs[-1][3],o['position'][2]]),legs[-1][4]

def offset_position(o,t,key):
    p,yaw=predict(o,t);c,s=math.cos(yaw),math.sin(yaw)
    return p+np.array([[c,-s,0],[s,c,0],[0,0,1]])@np.asarray(o[key])

def validate_routes(d):
    """Nominal ground-body sweep; independent of drone uncertainty envelope.

    Roads are axis-aligned rectangular painted surfaces, not drone obstacles.
    Conservative circumscribed spheres and Lipschitz padding cover each segment.
    A single road rectangle must contain the footprint at each sample; this can
    reject tight junctions conservatively. No car steering/traction certification.
    """
    from .geometry import distance
    roads=[o for o in d['objects'] if o['kind']=='road']
    from .facility import boxes
    obstacles=[b for o in d['objects'] if o['kind'] in ('no_fly','wall','pillar','gate','ring','structure') for b in boxes(o)]
    network=d.get('road_network')
    if not roads and not network:return []  # Backwards compatible maps.
    warnings=['Rover roads checked against nominal geometry only; map uncertainty, steering and traction unverified']
    for rover in (o for o in d['objects'] if o['kind']=='rover'):
        size=np.asarray(rover['size'],float)
        radius=float(np.linalg.norm(size)/2)+.05
        ground_radius=float(np.linalg.norm(size[:2])/2)+.05
        for index,(a,b) in enumerate(zip(rover['route'],rover['route'][1:])):
            a,b=np.asarray(a,float),np.asarray(b,float)
            length=float(np.linalg.norm(b-a));count=max(1,int(math.ceil(length/.05)))
            extra=length/(2*count)
            for u in np.linspace(0,1,count+1):
                xy=a+(b-a)*u
                from .road_network import clearance
                in_polygon=network is not None and clearance(network,xy)>=ground_radius+extra
                if not in_polygon and not any(np.all(np.abs(xy-np.asarray(road['position'][:2]))+ground_radius+extra <= np.asarray(road['size'][:2])/2+1e-9) for road in roads):
                    raise PlanningError(f"{rover['id']}: rover route outside roads at segment {index+1}, {xy.tolist()}")
                p=np.array([*xy,rover['position'][2]+size[2]/2])
                for obstacle in obstacles:
                    if distance(p,obstacle)<=radius+extra:
                        raise PlanningError(f"{rover['id']}: rover route blocked by {obstacle['id']} at segment {index+1}")
    return warnings
