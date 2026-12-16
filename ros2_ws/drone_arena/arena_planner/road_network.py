"""Concave road polygons with holes; no GUI dependency, SI coordinates.

Floor-only imported markings never become flying obstacles. Point-to-edge
clearance, plus half sample spacing, conservatively validates a swept disk.
"""
import math
import numpy as np
from .model import PlanningError

def world(n,ring):return np.asarray(ring,float)+np.asarray(n['frame']['local_origin_world_m'][:2])

def area(r):
    r=np.asarray(r);q=np.roll(r,-1,axis=0)
    return float(np.sum(r[:,0]*q[:,1]-q[:,0]*r[:,1])/2)

def edge_distance(p,r):
    a=np.asarray(r,float);b=np.roll(a,-1,axis=0);v=b-a;den=np.sum(v*v,axis=1)
    t=np.clip(np.sum((p-a)*v,axis=1)/np.maximum(den,1e-20),0,1)
    return float(np.min(np.linalg.norm(p-(a+t[:,None]*v),axis=1)))

def inside(p,r):
    p=np.asarray(p);r=np.asarray(r);a=r;b=np.roll(r,-1,axis=0)
    mask=(a[:,1]>p[1])!=(b[:,1]>p[1])
    a,b=a[mask],b[mask]
    return bool(np.count_nonzero(p[0]<(b[:,0]-a[:,0])*(p[1]-a[:,1])/(b[:,1]-a[:,1])+a[:,0])%2)

def clearance(n,p):
    p=np.asarray(p)-n['frame']['local_origin_world_m'][:2];best=-math.inf
    for s in n['road_surfaces']:
        rings=[s['outer_xy_m'],*s.get('holes_xy_m',[])]
        free=inside(p,rings[0]) and not any(inside(p,h) for h in rings[1:])
        dist=min(edge_distance(p,r) for r in rings)
        best=max(best,dist if free else -dist)
    return best

def entries(n):
    for kind in ('road_surfaces','islands','grass_insets','curb_markings','crosswalks'):
        for i,v in enumerate(n.get(kind,[])):yield kind,i,v

def rings(kind,v):
    if kind=='road_surfaces':return [v['outer_xy_m'],*v.get('holes_xy_m',[])]
    if kind=='curb_markings':return [v['polyline_xy_m']]
    return [v['polygon_xy_m']]

def segments_intersect(a,b,c,d):
    def cross(a,b,c):return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    if any(max(a[k],b[k])+1e-10<min(c[k],d[k]) or max(c[k],d[k])+1e-10<min(a[k],b[k]) for k in (0,1)):return False
    return cross(a,b,c)*cross(a,b,d)<=1e-12 and cross(c,d,a)*cross(c,d,b)<=1e-12

def validate_network(n,bounds):
    if n.get('schema')!='m3_photo_road_geometry_v2':raise PlanningError('Unsupported road network schema')
    origin=np.asarray(n['frame']['local_origin_world_m'],float)
    if origin.shape!=(3,) or not np.isfinite(origin).all() or origin[2]!=0:raise PlanningError('Invalid road origin')
    lo,hi=np.asarray(bounds)[:,:2]
    def ring(r,closed=True):
        a=np.asarray(r,float)
        if a.ndim!=2 or a.shape[1]!=2 or not (3 if closed else 2)<=len(a)<=500 or not np.isfinite(a).all():raise PlanningError('Invalid road vertices')
        q=world(n,a)
        if np.any(q<lo-1e-8) or np.any(q>hi+1e-8):raise PlanningError('Road vertex outside bounds')
        if closed:
            if abs(area(a))<1e-8:raise PlanningError('Road polygon has zero area')
            for i in range(len(a)):
                if np.linalg.norm(a[i]-a[(i+1)%len(a)])<1e-9:raise PlanningError('Duplicate road vertex')
                for j in range(i+2,len(a)):
                    if i==0 and j==len(a)-1:continue
                    if segments_intersect(a[i],a[(i+1)%len(a)],a[j],a[(j+1)%len(a)]):raise PlanningError('Road polygon self intersection')
    if not n.get('road_surfaces'):raise PlanningError('Empty road network')
    for kind,_,v in entries(n):
        for r in rings(kind,v):ring(r,kind!='curb_markings')
        if kind=='crosswalks':
            for r in v['stripe_polygons_xy_m']:ring(r)
        if kind=='curb_markings' and (not math.isfinite(v['stroke_width_m']) or not 0<v['stroke_width_m']<=.3):raise PlanningError('Invalid road marking width')
        if kind=='road_surfaces':
            outer=v['outer_xy_m'];holes=v.get('holes_xy_m',[])
            for h in holes:
                if not all(inside(p,outer) for p in h):raise PlanningError('Road hole outside outer polygon')
            rr=[outer,*holes]
            for i,a in enumerate(rr):
                for b in rr[i+1:]:
                    if any(segments_intersect(a[j],a[(j+1)%len(a)],b[k],b[(k+1)%len(b)]) for j in range(len(a)) for k in range(len(b))):raise PlanningError('Road rings intersect')
            for i,a in enumerate(holes):
                if any(inside(a[0],b) or inside(b[0],a) for b in holes[i+1:]):raise PlanningError('Road holes overlap')

def triangles(outer,holes=()):
    """Horizontal slab decomposition; preserves concavities and holes in 3D."""
    rs=[outer,*holes];ys=sorted(set(p[1] for r in rs for p in r));result=[]
    for y0,y1 in zip(ys,ys[1:]):
        if y1-y0<1e-10:continue
        mid=(y0+y1)/2;cross=[]
        for r in rs:
            for a,b in zip(r,r[1:]+r[:1]):
                if (a[1]>mid)==(b[1]>mid):continue
                def x(y):return a[0]+(b[0]-a[0])*(y-a[1])/(b[1]-a[1])
                cross.append((x(mid),x(y0),x(y1)))
        cross.sort()
        for a,b in zip(cross[::2],cross[1::2]):
            q=[[a[1],y0],[b[1],y0],[b[2],y1],[a[2],y1]]
            for tri in ([q[0],q[1],q[2]],[q[0],q[2],q[3]]):
                if abs(area(tri))>1e-10:result.append(tri)
    return result

def surfaces(n):
    style=n['render_style']
    for s in n['road_surfaces']:yield s['outer_xy_m'],s.get('holes_xy_m',[]),style['asphalt']
    for s in n.get('islands',[]):yield s['polygon_xy_m'],[],style['paving']
    for s in n.get('grass_insets',[]):yield s['polygon_xy_m'],[],style['grass']
    for s in n.get('crosswalks',[]):
        for r in s['stripe_polygons_xy_m']:yield r,[],style['crosswalk']
