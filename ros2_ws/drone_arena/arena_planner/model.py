"""SI configuration validation, persistence and coordinate registration."""
import json
import math
from pathlib import Path
import numpy as np
import yaml

KINDS = ('start', 'marker', 'ring', 'pillar', 'wall', 'gate', 'rover', 'no_fly', 'waypoint', 'road', 'structure')
class PlanningError(ValueError):
    pass

def vec(value, n=3):
    a = np.asarray(value, dtype=float)
    if a.shape != (n,) or not np.isfinite(a).all():
        raise PlanningError(f'Expected finite {n}-vector: {value}')
    return a

def basis(o):
    n = vec(o.get('normal', [math.cos(o.get('yaw', 0)), math.sin(o.get('yaw', 0)), 0]))
    if np.linalg.norm(n) < 1e-8:
        raise PlanningError(f"{o['id']}: zero normal")
    n = n / np.linalg.norm(n)
    ref = np.array([0., 0., 1.]) if abs(n[2]) < .95 else np.array([0., 1., 0.])
    u = np.cross(ref, n); u /= np.linalg.norm(u)
    return np.array([n, u, np.cross(n, u)])

def load(path, require_mission=True):
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    # An exported route can be reopened as its editable configuration; path is regenerated.
    if isinstance(data,dict) and 'configuration' in data and 'path' in data:data=data['configuration']
    if isinstance(data,dict) and data.get('schema') in ('mission2_arena_editor_v2','real_arena_scene_v1'):
        from .r3_import import convert
        data=convert(data)
    from .mission_rules import upgrade_r3
    upgrade_r3(data)
    validate(data, require_mission=require_mission)
    return data

def save(data, path, require_mission=True):
    validate(data, require_mission=require_mission)
    from .mission_rules import mission_sequence
    data=dict(data,sequence=mission_sequence(data))
    p = Path(path); p.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) if p.suffix == '.json' else yaml.safe_dump(data, allow_unicode=True, sort_keys=False)
    p.write_text(text, encoding='utf-8')

def validate(d, require_mission=True):
    warnings = []
    try:
        if d['version'] != 1 or d['frame_id'] != 'arena' or d['units'] != 'm_rad_s':
            raise PlanningError('version=1, frame_id=arena, units=m_rad_s required')
        lo, hi = vec(d['bounds'][0]), vec(d['bounds'][1])
        if np.any(lo >= hi): raise PlanningError('Invalid arena bounds')
        limits = d['limits']
        for k in ('body_radius', 'speed', 'acceleration', 'yaw_rate', 'yaw_acceleration', 'dt', 'grid'):
            if not math.isfinite(limits[k]) or limits[k] <= 0: raise PlanningError(f'Invalid limit: {k}')
        if limits['dt'] > .1 or limits['grid'] < .05: raise PlanningError('dt <= 0.1 and grid >= 0.05 required')
        if not math.isfinite(limits['map_error']) or limits['map_error'] < 0: raise PlanningError('Invalid map uncertainty')
        if not math.isfinite(limits['margin']) or limits['margin'] < 0: raise PlanningError('Invalid margin')
        if 'boundary_margin_xy_m' in limits and (not math.isfinite(limits['boundary_margin_xy_m']) or limits['boundary_margin_xy_m']<0):raise PlanningError('Invalid XY boundary margin')
        mode=limits.get('clearance_mode','uncertainty')
        if mode not in ('fixed','uncertainty'):raise PlanningError('Invalid clearance mode')
        if mode=='fixed':
            radius=limits.get('clearance_radius')
            if radius is None or not math.isfinite(radius) or radius<limits['body_radius']+limits['margin']:raise PlanningError('Fixed clearance must include body radius and margin')
            warnings.append(f'Fixed planning clearance {radius:.3f}m: full map uncertainty is NOT covered')
        if np.any(hi-lo <= 2*(limits['body_radius']+limits['margin'])): raise PlanningError('Arena smaller than vehicle clearance')
        ids = set(); starts = 0
        for o in d['objects']:
            name = o['id']; kind = o['kind']
            if not isinstance(name, str) or not name or name in ids: raise PlanningError(f'Duplicate/empty ID: {name}')
            ids.add(name)
            if kind not in KINDS: raise PlanningError(f'{name}: unknown kind')
            from .mission_rules import is_m1_exit
            if is_m1_exit(o):
                aperture=o.get('opening',o)
                if kind not in ('gate','structure') or aperture.get('width')!=.5:
                    raise PlanningError(f'{name}: partition opening width fixed at 0.50 m')
            if 'passage_radius' in o:
                from .geometry import envelope
                r=o['passage_radius']
                if not (kind in ('gate','ring') or kind=='structure' and o.get('opening')) or not math.isfinite(r) or not limits['body_radius']+limits['margin']<=r<=envelope(d):raise PlanningError(f'{name}: invalid passage clearance')
                warnings.append(f'{name}: local passage clearance {r:.3f}m; full map uncertainty NOT covered')
            p = vec(o['position'])
            if np.any(p < lo) or np.any(p > hi): raise PlanningError(f'{name}: outside bounds')
            if not math.isfinite(o.get('yaw', 0)): raise PlanningError(f'{name}: invalid yaw')
            if o.get('measured') is not True: warnings.append(f'{name}: assumed geometry')
            if not math.isfinite(o.get('clearance', 0)) or o.get('clearance', 0) < 0: raise PlanningError(f'{name}: clearance')
            required = {'ring':['inner_diameter','outer_diameter','thickness','approach'], 'gate':['width','height','thickness','frame','approach'], 'pillar':['radius','height'], 'wall':['height','thickness'], 'marker':['code_size','print_size','standoff']}.get(kind, [])
            for k in required:
                if not math.isfinite(o[k]) or o[k] <= 0: raise PlanningError(f'{name}: {k} must be positive')
            if kind in ('ring', 'gate', 'marker'): basis(o)
            if kind == 'ring' and o['outer_diameter'] <= o['inner_diameter']: raise PlanningError(f'{name}: ring outer <= inner')
            if kind == 'marker':
                if o['code_size'] > o['print_size']: raise PlanningError(f'{name}: code > print')
            if kind in ('marker','rover') or (kind in ('gate','ring','pillar','wall','structure') and 'marker_id' in o):
                marker_id=o.get('marker_id')
                if marker_id is None: warnings.append(f'{name}: marker ID unassigned')
                elif type(marker_id) is not int or not 0 <= marker_id <= 49: raise PlanningError(f'{name}: attached marker ID must be 0..49')
            if kind == 'wall':
                if np.linalg.norm(vec(o['end'], 2)-p[:2]) < 1e-6: raise PlanningError(f'{name}: zero wall length')
            if kind in ('no_fly', 'road') and np.any(vec(o['size']) <= 0): raise PlanningError(f'{name}: invalid size')
            if kind == 'structure':
                size=vec(o['size'])
                if np.any(size<=0):raise PlanningError(f'{name}: invalid structure size')
                sag=o.get('sag',0)
                if not math.isfinite(sag) or not 0<=sag<=p[2]:raise PlanningError(f'{name}: invalid sag')
                if o.get('opening'):
                    a=o['opening'];off=a['offset'];bottom=a['bottom'];w=a['width'];h=a['height']
                    if not all(math.isfinite(v) for v in (off,bottom,w,h)) or min(w,h)<=0 or abs(off)+w/2>=size[1]/2 or bottom<-size[2]/2 or bottom+h>=size[2]/2:raise PlanningError(f'{name}: invalid partition opening')
                if o.get('surround'):
                    n=o['surround']
                    if not all(math.isfinite(n[k]) for k in ('width','height','thickness')) or n['width']<size[1] or n['height']<p[2]+size[2]/2 or n['thickness']<=0:raise PlanningError(f'{name}: invalid surrounding net')
            if kind == 'road':
                half=vec(o['size'])[:2]/2
                if np.any(p[:2]-half < lo[:2]) or np.any(p[:2]+half > hi[:2]): raise PlanningError(f'{name}: road outside bounds')
            if 'appearance' in o and o['appearance'] not in ('building','house','tree','curb','generic'):
                raise PlanningError(f'{name}: invalid appearance')
            if kind == 'start': starts += 1
            if 'takeoff_altitude' in o:
                from .geometry import envelope
                altitude=o['takeoff_altitude']
                if kind!='start' or not math.isfinite(altitude) or p[2]<lo[2]+limits['body_radius']-1e-9 or not max(p[2],lo[2]+envelope(d))<altitude<=hi[2]-envelope(d):raise PlanningError(f'{name}: invalid takeoff altitude / body-floor clearance')
            if kind == 'rover':
                if 'start_time_known' in o and type(o['start_time_known']) is not bool:raise PlanningError('rover start_time_known must be boolean')
                for key in ('marker_code_width_m','marker_code_height_m'):
                    if key in o and (not math.isfinite(o[key]) or o[key]<=0):raise PlanningError('invalid rover '+key)
                if o['pattern'] not in ('once','loop','pingpong'): raise PlanningError(f'{name}: invalid pattern')
                if len(o['route']) < 2: raise PlanningError(f'{name}: route needs 2 points')
                if len(o['speeds']) != len(o['route'])-1: raise PlanningError(f'{name}: one speed per segment required')
                if any(not math.isfinite(s) or s <= 0 for s in o['speeds']): raise PlanningError(f'{name}: positive speeds; use dwell for stops')
                for p in o['route']:
                    v=vec(p,2)
                    if np.any(v < lo[:2]) or np.any(v > hi[:2]): raise PlanningError(f'{name}: route outside bounds')
                if len(o['dwell']) != len(o['route']) or any(not math.isfinite(x) or x<0 for x in o['dwell']): raise PlanningError(f'{name}: dwell invalid')
                if np.any(vec(o['size']) <= 0): raise PlanningError(f'{name}: size invalid')
                vec(o['marker_offset']); vec(o['pad_offset'])
                if not math.isfinite(o.get('marker_yaw',0)): raise PlanningError(f'{name}: marker yaw invalid')
                if not np.allclose(o['position'][:2],o['route'][0]): raise PlanningError(f'{name}: position must match first route point')
                from .rover import schedule
                schedule(o)
                if not .70 <= o['marker_offset'][2] <= 1.: warnings.append(f'{name}: marker height outside 0.70–1.00m')
                for k in ('start_time','handoff_time','standoff'):
                    if not math.isfinite(o[k]) or o[k] < 0: raise PlanningError(f'{name}: {k} invalid')
        if starts != 1: raise PlanningError('Exactly one Drone Start required')
        sequence = d['sequence']
        if not sequence and require_mission: raise PlanningError('Empty mission sequence')
        for item in sequence:
            if item['object'] not in ids or item['mission'] not in ('M1','M2','M3'): raise PlanningError(f'Invalid sequence: {item}')
            obj=next(o for o in d['objects'] if o['id']==item['object'])
            expected={'marker':'M1','ring':'M2','rover':'M3'}.get(obj['kind'])
            if expected and item['mission']!=expected: raise PlanningError(f"{obj['id']}: must belong to {expected}")
            if obj['kind'] not in ('marker','ring','gate','waypoint','rover') and not (obj['kind']=='structure' and obj.get('opening')): raise PlanningError(f"{obj['id']}: not a mission target")
        for item in sequence:
            if item['mission']=='M2':
                obj=next(o for o in d['objects'] if o['id']==item['object'])
                if obj['kind']=='gate' and 'marker_offset_local' in obj:
                    offset=vec(obj['marker_offset_local'])
                    if offset[2]==0:raise PlanningError('M2 ring marker must be above/below opening')
        missions=[int(x['mission'][1]) for x in sequence]
        if missions != sorted(missions): raise PlanningError('Mission order must be M1 → M2 → M3')
        rover_items=[i for i,x in enumerate(sequence) if next(o for o in d['objects'] if o['id']==x['object'])['kind']=='rover']
        if rover_items and rover_items != [len(sequence)-1]: raise PlanningError('Rover handoff must be final target')
        if d.get('road_network'):
            from .road_network import validate_network
            validate_network(d['road_network'],d['bounds'])
        if not d.get('survey_confirmed', False): warnings.append('Arena boundaries/connections are assumptions')
        if not d.get('camera', {}).get('verified', False): warnings.append('Camera FOV/detection range unverified')
        else:
            c=d['camera']
            if not 0<c['horizontal_fov']<math.pi or not 0<c['vertical_fov']<math.pi or not 0<c['min_range']<c['max_range']: raise PlanningError('Invalid camera calibration limits')
        reg=d['registration']; vec(reg['local_origin']); vec(reg['arena_origin'])
        if not math.isfinite(reg['yaw']) or type(reg['epoch']) is not int or reg['epoch'] < 0: raise PlanningError('Invalid registration')
        if not reg.get('verified',False): warnings.append('Local ↔ arena registration unverified')
        if d.get('calibration'):
            if not d['calibration'].get('verified',False): warnings.append('Image calibration is approximate, not independently measured')
            h=np.asarray(d['calibration']['matrix'],float)
            if h.shape!=(3,3) or not np.isfinite(h).all() or abs(np.linalg.det(h))<1e-12: raise PlanningError('Invalid homography')
    except (KeyError, TypeError, IndexError) as e:
        raise PlanningError(f'Missing/invalid configuration: {e}') from e
    return warnings

def local_to_arena(p, registration, epoch, inverse=False):
    if epoch != registration['epoch']: raise PlanningError('Estimator epoch changed')
    a=registration['yaw']; c,s=math.cos(a),math.sin(a)
    r=np.array([[c,-s,0],[s,c,0],[0,0,1]])
    if inverse: return r.T@(vec(p)-vec(registration['arena_origin']))+vec(registration['local_origin'])
    return r@(vec(p)-vec(registration['local_origin']))+vec(registration['arena_origin'])

def project(h, points):
    p=np.asarray(points,float); q=np.c_[p,np.ones(len(p))]@np.asarray(h).T
    if np.any(abs(q[:,2])<1e-10): raise PlanningError('Homography horizon intersects points')
    return q[:,:2]/q[:,2,None]

def calibrate(pixels, meters):
    p=np.asarray(pixels,float); q=np.asarray(meters,float)
    if p.shape != q.shape or p.ndim!=2 or p.shape[1]!=2 or len(p)<4 or not np.isfinite(np.r_[p,q]).all(): raise PlanningError('At least four finite point pairs required')
    rows=[]; rhs=[]
    for (x,y),(u,v) in zip(p,q):
        rows.extend([[x,y,1,0,0,0,-u*x,-u*y],[0,0,0,x,y,1,-v*x,-v*y]]);rhs.extend([u,v])
    a=np.array(rows)
    if np.linalg.matrix_rank(a)<8: raise PlanningError('Degenerate calibration points')
    h=np.r_[np.linalg.lstsq(a,rhs,rcond=None)[0],1].reshape(3,3)
    if abs(np.linalg.det(h))<1e-12: raise PlanningError('Singular homography')
    residual=np.linalg.norm(project(h,p)-q,axis=1)
    return {'matrix':h.tolist(),'pixels':p.tolist(),'meters':q.tolist(),'rms_m':float(np.sqrt(np.mean(residual**2))), 'max_error_m':float(residual.max()), 'verified':False}
