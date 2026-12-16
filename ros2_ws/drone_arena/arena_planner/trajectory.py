"""Stop-to-stop quintic timing preserves every certified geometric segment."""
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import numpy as np
import yaml
from .model import validate, PlanningError
from .geometry import CollisionWorld, envelope, box_distance, distance
from .rover import predict, offset_position
from .planner import plan

def config_hash(d):return hashlib.sha256(json.dumps(d,sort_keys=True,allow_nan=False).encode()).hexdigest()

def generate(d, path=None):
    validate(d)
    # A caller-supplied path is accepted only if identical to a fresh certified plan.
    certified=plan(d)
    if path is not None and path!=certified: raise PlanningError('Stale or modified path; regenerate from current map')
    path=certified; objects={o['id']:o for o in d['objects']}; limits=d['limits'];dt=limits['dt'];points=path['points'];rows=[];t0=0.;yaw0=points[0]['yaw'];digest=config_hash(d)
    for index,(a,b) in enumerate(zip(points,points[1:])):
        p0=np.array(a['position']);delta=np.array(b['position'])-p0;length=float(np.linalg.norm(delta))
        dyaw=(b['yaw']-yaw0+math.pi)%(2*math.pi)-math.pi
        duration=max(dt,1.875*length/limits['speed'],math.sqrt(5.773503*length/limits['acceleration']),1.875*abs(dyaw)/limits['yaw_rate'],math.sqrt(5.773503*abs(dyaw)/limits['yaw_acceleration']))
        duration=math.ceil(duration/dt)*dt
        if 'arrival_time' in b:
            if b['arrival_time']<t0+duration-1e-8:raise PlanningError(f"{b['object_id']}: handoff deadline too early; earliest {t0+duration:.2f}s")
            duration=b['arrival_time']-t0
        steps=max(1,math.ceil(duration/dt))
        for j in range(0 if index==0 else 1,steps+1):
            u=j/steps;s=10*u**3-15*u**4+6*u**5
            sd=(30*u*u-60*u**3+30*u**4)/duration
            sdd=(60*u-180*u*u+120*u**3)/duration**2
            p=p0+delta*s;v=delta*sd;acc=delta*sdd
            target=objects[a['object_id'] if index==j==0 else b['object_id']]
            marker_attached=target['kind'] in ('marker','rover') or 'marker_id' in target
            marker_state='not_attached' if not marker_attached else 'unassigned' if target.get('marker_id') is None else 'assigned'
            row=dict(timestamp=t0+u*duration,x=float(p[0]),y=float(p[1]),z=float(p[2]),yaw=yaw0+dyaw*s,
                     vx=float(v[0]),vy=float(v[1]),vz=float(v[2]),yaw_rate=dyaw*sd,
                     ax=float(acc[0]),ay=float(acc[1]),az=float(acc[2]),mission_id=b['mission_id'],segment_id=index,
                     event_type=b['event_type'] if j==steps else ('START' if index==j==0 else 'TRANSIT'),object_id=a['object_id'] if index==j==0 else b['object_id'],
                     target_marker_id=target.get('marker_id',''),
                     target_marker_state=marker_state,
                     frame_id='arena',status='REFERENCE_ONLY',flight_authorized=False,map_error_m=limits['map_error'],config_sha256=digest,
                     clearance_mode=limits.get('clearance_mode','uncertainty'),planning_clearance_m=envelope(d),
                     passage_clearance_m=target.get('passage_radius',''),
                     map_uncertainty_covered=limits.get('clearance_mode','uncertainty')=='uncertainty' and not any('passage_radius' in o or 'takeoff_altitude' in o for o in d['objects']))
            rows.append(row)
        t0+=duration;yaw0+=dyaw
    verify(d,rows)
    return {'version':1,'frame_id':'arena','time_basis':'relative_mission_start_seconds','status':'REFERENCE_ONLY','flight_authorized':False,
            'config_sha256':digest,'configuration':d,'warnings':path['warnings'],'interpolation':'quintic_stop_to_stop; CSV is sampled reference, not radio commands','samples':rows,'path':path}

def verify(d,rows):
    if not rows:raise PlanningError('Empty trajectory')
    world=CollisionWorld(d); lim=d['limits'];rovers=[o for o in d['objects'] if o['kind']=='rover']
    previous=None
    for row in rows:
        nums=[row[k] for k in ('timestamp','x','y','z','yaw','vx','vy','vz','yaw_rate','ax','ay','az')]
        if not np.isfinite(nums).all():raise PlanningError('Nonfinite trajectory')
        p=np.array([row[k] for k in ('x','y','z')]);v=np.array([row[k] for k in ('vx','vy','vz')]);a=np.array([row[k] for k in ('ax','ay','az')])
        if np.linalg.norm(v)>lim['speed']+1e-7 or np.linalg.norm(a)>lim['acceleration']+1e-7 or abs(row['yaw_rate'])>lim['yaw_rate']+1e-7:raise PlanningError('Trajectory motion limit exceeded')
        if previous:
            delta_t=row['timestamp']-previous['timestamp']
            if not 0<delta_t<=lim['dt']+1e-7:raise PlanningError('Discontinuous timestamps')
            prev=np.array([previous[k] for k in ('x','y','z')])
            if np.linalg.norm(p-prev)>lim['speed']*delta_t+1e-7:raise PlanningError('Position discontinuity')
            if abs(row['yaw']-previous['yaw'])>lim['yaw_rate']*delta_t+1e-7:raise PlanningError('Yaw discontinuity')
            reason=world.reason(prev,p)
        else:reason=world.reason(p,p)
        if reason:raise PlanningError(f"Trajectory collision at {row['timestamp']:.2f}s: {reason}")
        for o in rovers:
            center,heading=predict(o,row['timestamp']);size=np.array(o['size'])
            # Bounding sphere also covers instantaneous heading changes at polyline corners.
            body_center=center+np.array([0,0,size[2]/2])
            temporal=(lim['speed']+max(o['speeds']))*lim['dt']/2
            radius=envelope(d)+temporal+o.get('clearance',0)
            if np.linalg.norm(p-body_center)<=np.linalg.norm(size)/2+radius: raise PlanningError(f"{o['id']}: predicted dynamic collision at {row['timestamp']:.2f}s")
            # Sweep all orientations of the marker mast offset; conservative cylinder.
            mast={'kind':'pillar','position':center.tolist(),'radius':float(np.linalg.norm(o['marker_offset'][:2]))+.02,'height':o['marker_offset'][2]}
            if distance(p,mast)<=radius:raise PlanningError(f"{o['id']}: marker mast clearance at {row['timestamp']:.2f}s")
        previous=row
    return True

def export(d,filename):
    result=generate(d)  # Never export cached/stale GUI state.
    path=Path(filename);suffix=path.suffix.lower()
    if suffix=='.csv':
        stream=io.StringIO();writer=csv.DictWriter(stream,fieldnames=result['samples'][0].keys());writer.writeheader();writer.writerows(result['samples']);text=stream.getvalue()
    elif suffix=='.json':text=json.dumps(result,indent=2,ensure_ascii=False,allow_nan=False)
    elif suffix in ('.yaml','.yml'):text=yaml.safe_dump(result,sort_keys=False,allow_unicode=True)
    else:raise PlanningError('Export extension must be .csv, .json or .yaml')
    path.parent.mkdir(parents=True,exist_ok=True);temporary=path.with_suffix(path.suffix+'.tmp');temporary.write_text(text,encoding='utf-8');temporary.replace(path)
    return result
