"""M2 marker-to-opening geometry, derived from supplied M2 local-offset convention."""
import copy
import math
import numpy as np


def axes(ring):
    n=np.asarray(ring['normal'],float);n=n/np.linalg.norm(n)
    return np.column_stack((n,np.cross([0.,0.,1.],n),[0.,0.,1.]))


def load_rings(route):
    c=route['configuration'];objects={o['id']:o for o in c['objects']}
    tasks=[objects[s['object']] for s in c['sequence'] if s['mission']=='M2']
    if any(o['kind'] not in ('gate','waypoint') for o in tasks):raise ValueError('M2 supports rectangular rings and transit waypoints')
    order=[o['id'] for o in tasks if o['kind']=='gate']
    rings=[copy.deepcopy(objects[i]) for i in order]
    if len(rings)!=5 or len(set(order))!=5:raise ValueError('M2 requires five distinct ordered rectangular rings')
    ids=[]
    for r in rings:
        r['width']=.5
        if r['kind']!='gate':raise ValueError('M2 ring must use rectangular gate geometry')
        for k in ('width','height','thickness','approach'):
            if not math.isfinite(r[k]) or r[k]<=0:raise ValueError('invalid ring '+k)
        for k in ('position','normal','marker_offset_local'):
            v=np.asarray(r[k],float)
            if v.shape!=(3,) or not np.isfinite(v).all():raise ValueError('invalid ring '+k)
        if abs(r['normal'][2])>1e-6 or np.linalg.norm(r['normal'])<1e-6:raise ValueError('upright ring normal required')
        if r['marker_offset_local'][2]==0:raise ValueError('marker must be above or below ring center')
        mid=r['marker_id']
        if type(mid) is not int or not 0<=mid<50:raise ValueError('DICT_4X4_50 marker ID required')
        ids.append(mid)
        r.setdefault('marker_code_width_m',.21);r.setdefault('marker_code_height_m',.20)
        if any(not math.isfinite(r[k]) or r[k]<=0 for k in ('marker_code_width_m','marker_code_height_m')):raise ValueError('marker dimensions')
    if len(set(ids))!=5:raise ValueError('duplicate marker IDs inside M2')
    return rings


def ring_center_from_marker(ring,relative_body,state):
    # Marker above: subtract positive up offset => pass BELOW the marker.
    return state.odom+state.R_arena_body@np.asarray(relative_body)-axes(ring)@np.asarray(ring['marker_offset_local'])
