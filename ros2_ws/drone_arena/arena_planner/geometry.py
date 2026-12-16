"""3-D swept sphere checks using the selected fixed or uncertainty-aware clearance."""
import math
import numpy as np
from .model import basis, vec, PlanningError

def envelope(d):
    if d['limits'].get('clearance_mode','uncertainty')=='fixed':
        return d['limits']['clearance_radius']
    # ±e in each Cartesian coordinate, enclosed in a sphere of radius sqrt(3)*e.
    return d['limits']['body_radius'] + d['limits']['margin'] + math.sqrt(3)*d['limits']['map_error']

def passage_envelope(d,o):
    return o.get('passage_radius',envelope(d))

def box_distance(p, half):
    q=np.abs(p)-half
    return float(np.linalg.norm(np.maximum(q,0))+min(float(q.max()),0))

def distance(p, o):
    p=np.asarray(p); c=vec(o['position']); k=o['kind']
    if k=='pillar':
        q=np.array([np.linalg.norm(p[:2]-c[:2])-o['radius'], abs(p[2]-(c[2]+o['height']/2))-o['height']/2])
        return float(np.linalg.norm(np.maximum(q,0))+min(float(q.max()),0))
    if k=='wall':
        end=vec(o['end'],2); delta=end-c[:2]; length=np.linalg.norm(delta); u=delta/length
        v=p[:2]-(c[:2]+end)/2
        return box_distance(np.array([v@u,v@np.array([-u[1],u[0]]),p[2]-c[2]-o['height']/2]), np.array([length/2,o['thickness']/2,o['height']/2]))
    if k=='no_fly':
        from .facility import rotation
        return box_distance(rotation(o.get('yaw',0)).T@(p-c),vec(o['size'])/2)
    if k=='structure':
        from .facility import boxes
        return min(distance(p,b) for b in boxes(o))
    if k in ('ring','gate'):
        q=basis(o)@(p-c)
        if k=='ring':
            rho=np.linalg.norm(q[1:]); ri=o['inner_diameter']/2; ro=o['outer_diameter']/2
            # Distance to annular prism (positive in opening and outside).
            radial=max(ri-rho,rho-ro)
            axial=abs(q[0])-o['thickness']/2
            return float(np.linalg.norm(np.maximum([radial,axial],0))+min(max(radial,axial),0))
        w,h,f=o['width']/2,o['height']/2,o['frame']; t=o['thickness']/2
        bars=[([0,-w-f/2,0],[t,f/2,h+f]),([0,w+f/2,0],[t,f/2,h+f]),([0,0,-h-f/2],[t,w,f/2]),([0,0,h+f/2],[t,w,f/2])]
        return min(box_distance(q-np.array(cen),np.array(half)) for cen,half in bars)
    return math.inf

class CollisionWorld:
    def __init__(self,d):
        self.d=d; self.r=envelope(d); self.lo=vec(d['bounds'][0])+self.r; self.hi=vec(d['bounds'][1])-self.r
        boundary=d['limits'].get('boundary_margin_xy_m',self.r)
        self.lo[:2]=vec(d['bounds'][0])[:2]+boundary;self.hi[:2]=vec(d['bounds'][1])[:2]-boundary
        self.start=next(o for o in d['objects'] if o['kind']=='start')
        self.passages={o['id']:o for o in d['objects'] if 'passage_radius' in o}
        from .facility import boxes,corners
        self.objects=[b for o in d['objects'] if o['kind'] in ('pillar','wall','ring','gate','no_fly','structure') for b in boxes(o)]
        self.aabbs=[]
        for o in self.objects:
            if o['kind']=='no_fly':
                pts=corners(o);self.aabbs.append((pts.min(axis=0),pts.max(axis=0)))
            else:self.aabbs.append((np.full(3,-np.inf),np.full(3,np.inf)))
        self.aabbs=np.asarray(self.aabbs).reshape((-1,2,3))
        self.clearances=np.array([o.get('clearance',0) for o in self.objects])[:,None]
    def reason(self,a,b):
        a=vec(a);b=vec(b)
        lo=self.lo.copy();s=self.start
        if 'takeoff_altitude' in s and np.allclose(a[:2],s['position'][:2],atol=1e-9,rtol=0) and np.allclose(b[:2],s['position'][:2],atol=1e-9,rtol=0) and s['position'][2]-1e-9<=a[2]<=b[2]+1e-9 and b[2]<=s['takeoff_altitude']+1e-9:
            lo[2]=s['position'][2]  # Only the specified vertical launch segment.
        if np.any(np.minimum(a,b)<lo-1e-9) or np.any(np.maximum(a,b)>self.hi+1e-9): return 'arena boundary / altitude / uncertainty margin'
        spacing=.02 if self.d['limits'].get('clearance_mode')=='fixed' else .08
        length=np.linalg.norm(b-a); count=max(1,int(math.ceil(length/spacing)))
        # A 1-Lipschitz distance field plus half sample spacing certifies the entire segment.
        extra=length/(2*count)
        # Broad phase avoids testing every remote frame/net against every sample.
        pad=self.r+extra+self.clearances
        indices=np.where(np.all(np.minimum(a,b)<=self.aabbs[:,1]+pad,axis=1)&np.all(np.maximum(a,b)>=self.aabbs[:,0]-pad,axis=1))[0]
        for index in indices:
            o=self.objects[index]
            r=self.r+o.get('clearance',0)+extra
            for u in np.linspace(0,1,count+1):
                p=a+(b-a)*u;effective=r
                gate=self.passages.get(o.get('parent_id',o['id']))
                if gate:
                    from .facility import opening_pose
                    center,n=opening_pose(gate) if gate.get('opening') else (vec(gate['position']),basis(gate)[0])
                    axes=basis({'normal':n,'id':gate['id']});q=axes@(p-center)
                    radius=gate['passage_radius']+gate.get('clearance',0)+extra
                    if gate['kind']=='ring':inside=np.linalg.norm(q[1:])+radius<gate['inner_diameter']/2
                    else:
                        dims=gate.get('opening',gate);inside=abs(q[1])+radius<dims['width']/2 and abs(q[2])+radius<dims['height']/2
                    thickness=gate['size'][0] if gate['kind']=='structure' else gate['thickness']
                    if inside and abs(q[0])<=max(gate.get('approach',1),thickness/2+self.r+.1)+1e-9:effective=radius
                if distance(p,o)<=effective:return o['id']
        return None
    def clear(self,a,b): return self.reason(a,b) is None
