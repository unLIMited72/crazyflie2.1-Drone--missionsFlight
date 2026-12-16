"""Deterministic six-neighbor 3-D A*, shortcutting, mandatory passage constraints."""
import heapq
import itertools
import math
import numpy as np
from .model import validate, PlanningError, basis
from .geometry import CollisionWorld, envelope, passage_envelope
from .rover import predict, offset_position, validate_routes
from .mission_rules import mission_sequence

def route(world,start,goal):
    start=np.asarray(start,float);goal=np.asarray(goal,float)
    for label,p in [('start',start),('target',goal)]:
        reason=world.reason(p,p)
        if reason: raise PlanningError(f'{label} {p.tolist()}: blocked by {reason}')
    if world.clear(start,goal): return [start,goal]
    step=world.d['limits']['grid']; lo=world.lo; shape=np.floor((world.hi-lo)/step).astype(int)+1
    def point(k): return lo+np.array(k)*step
    def candidates(p):
        index=(p-lo)/step
        opts=[sorted(set([int(math.floor(v)),int(math.ceil(v))])) for v in index]
        return [tuple(k) for k in itertools.product(*opts) if np.all(np.array(k)>=0) and np.all(np.array(k)<shape) and world.clear(p,point(k))]
    first=candidates(start); last=set(candidates(goal))
    if not first or not last: raise PlanningError('No grid connection; reduce grid spacing or revise clearance')
    queue=[]; costs={};parent={};edges={}
    for k in first:
        costs[k]=float(np.linalg.norm(point(k)-start)); parent[k]=None
        heapq.heappush(queue,(costs[k]+np.linalg.norm(point(k)-goal),costs[k],k))
    expanded=0
    while queue:
        _,cost,k=heapq.heappop(queue)
        if cost>costs[k]+1e-9: continue
        expanded+=1
        if expanded>100000: raise PlanningError('A* search budget exhausted; no fallback path')
        if k in last:
            path=[goal,point(k)]
            while parent[k] is not None: k=parent[k];path.append(point(k))
            path.append(start);path.reverse()
            result=[path[0]];i=0
            while i<len(path)-1:
                j=len(path)-1
                while j>i+1 and not world.clear(path[i],path[j]): j-=1
                result.append(path[j]);i=j
            return result
        for axis in range(3):
            for sign in (-1,1):
                nk=list(k);nk[axis]+=sign;nk=tuple(nk)
                if nk[axis]<0 or nk[axis]>=shape[axis]:continue
                nc=cost+step
                if nc>=costs.get(nk,math.inf)-1e-9:continue
                edge=tuple(sorted((k,nk)))
                if edge not in edges: edges[edge]=world.clear(point(k),point(nk))
                if not edges[edge]:continue
                costs[nk]=nc;parent[nk]=k;heapq.heappush(queue,(nc+np.linalg.norm(point(nk)-goal),nc,nk))
    ids=', '.join(o['id'] for o in world.objects)
    raise PlanningError(f'No collision-free route at configured grid resolution; obstacles: {ids}')

def plan(d):
    warnings=validate(d); warnings.extend(validate_routes(d)); world=CollisionWorld(d); objects={o['id']:o for o in d['objects']}
    start=next(o for o in d['objects'] if o['kind']=='start')
    sequence=mission_sequence(d)
    points=[dict(position=start['position'],yaw=start.get('yaw',0.),mission_id=sequence[0]['mission'],event_type='START',object_id=start['id'])]
    def append(target,yaw,mission,event,obj,mandatory=False,deadline=None):
        a=points[-1]['position']
        if mandatory:
            reason=world.reason(a,target)
            if reason:raise PlanningError(f'{obj}: mandatory passage blocked by {reason}')
            leg=[np.asarray(a),np.asarray(target)]
        else:leg=route(world,a,target)
        for p in leg[1:-1]: points.append(dict(position=p.tolist(),yaw=points[-1]['yaw'],mission_id=mission,event_type='TRANSIT',object_id=obj))
        item=dict(position=np.asarray(target).tolist(),yaw=float(yaw),mission_id=mission,event_type=event,object_id=obj)
        if deadline is not None:item['arrival_time']=deadline
        points.append(item)
    if 'takeoff_altitude' in start:
        target=list(start['position']);target[2]=start['takeoff_altitude']
        append(target,start.get('yaw',0),sequence[0]['mission'],'TAKEOFF',start['id'],True)
    for item in sequence:
        o=objects[item['object']]; k=o['kind'];p=np.asarray(o['position'],float);m=item['mission'];name=o['id']
        if k=='marker':
            n=basis(o)[0];target=p+n*o['standoff'];yaw=math.atan2(-n[1],-n[0])
            if abs(n[2])>.01: raise PlanningError(f'{name}: tilted marker requires camera pitch model')
            c=d['camera']
            if c.get('verified'):
                angular=2*math.atan(o['print_size']/2/o['standoff'])
                if not c['min_range']<=o['standoff']<=c['max_range'] or angular>min(c['horizontal_fov'],c['vertical_fov']): raise PlanningError(f'{name}: outside camera range/FOV')
            # Optical line of sight is checked separately from drone swept volume.
            from .geometry import distance
            if any(distance(target+(p-target)*u,ob)<=.01 for ob in world.objects for u in np.linspace(0,1,101)): raise PlanningError(f'{name}: marker line of sight obstructed')
            append(target,yaw,m,'OBSERVE_MARKER',name)
        elif k in ('ring','gate') or (k=='structure' and o.get('opening')):
            r=passage_envelope(d,o)+o.get('clearance',0)
            opening=o['inner_diameter'] if k=='ring' else min(o['opening']['width'],o['opening']['height']) if k=='structure' else min(o['width'],o['height'])
            if opening<=2*r:raise PlanningError(f'{name}: aperture {opening:.3f}m <= required {2*r:.3f}m')
            if k=='structure':
                from .facility import opening_pose
                p,n=opening_pose(o);thickness=o['size'][0]
            else:n=basis(o)[0];thickness=o['thickness']
            yaw=math.atan2(n[1],n[0]);a=max(o.get('approach',1),thickness/2+r+.1)
            append(p-n*a,yaw,m,'APPROACH',name)
            append(p,yaw,m,'CROSS_'+('GATE' if k=='structure' else k.upper()),name,True)
            append(p+n*o.get('exit_m',a),yaw,m,'EXIT',name,True)
        elif k=='rover':
            t=o['handoff_time'] if o.get('start_time_known',True) else o['start_time'];_,heading=predict(o,t);normal_yaw=heading+o.get('marker_yaw',0)
            n=np.array([math.cos(normal_yaw),math.sin(normal_yaw),0.])
            target=offset_position(o,t,'marker_offset')+n*o['standoff']
            append(target,normal_yaw+math.pi,m,'HANDOFF_ONLINE_TRACKING',name,deadline=t if o.get('start_time_known',True) else None)
            warnings.append(f'{name}: predicted rendezvous only; online tracking/landing required')
        else:append(p,o.get('yaw',0),m,'WAYPOINT',name)
    return {'version':1,'frame_id':'arena','sequence':sequence,'points':points,'warnings':warnings,'status':'REFERENCE_ONLY','flight_authorized':False}
