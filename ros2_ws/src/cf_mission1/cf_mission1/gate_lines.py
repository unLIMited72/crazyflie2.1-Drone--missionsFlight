"""Opening hypotheses from four measured line segments, independent of closed contours.

The map only limits image search and ranks hypotheses. Every corner is an
intersection of observed image lines; no invisible edge is filled from the map.
"""
import itertools
import cv2
import numpy as np


def opening_quads(image, expected=None, min_score=36., edge_image=None, aspect_ratio=1., known_geometry=False):
    lines=cv2.createLineSegmentDetector(cv2.LSD_REFINE_STD,1.,.6,.5).detect(image if edge_image is None else edge_image)[0]
    if lines is None:return []
    segments=lines[:,0].reshape(-1,2,2).astype(float)
    delta=segments[:,1]-segments[:,0];length=np.linalg.norm(delta,axis=1)
    if expected is not None:
        center=np.mean(expected,axis=0);span=np.ptp(expected,axis=0)
    else:center=np.array([80.,80.]);span=np.array([100.,100.])
    groups=[]
    for horizontal in (True,False):
        main,other=(0,1) if horizontal else (1,0)
        keep=(length>=6)&(abs(delta[:,other])<abs(delta[:,main])*.4)
        mid=segments.mean(1)
        keep &= np.all(abs(mid-center)<np.maximum(span*1.2,25.),axis=1)
        selected=np.where(keep)[0]
        # Prefer long local segments; retain edges on all sides of the search window.
        selected=sorted(selected,key=lambda i:-length[i])
        unique=[]
        for i in selected:
            seg=segments[i];line=np.cross([*seg[0],1.],[*seg[1],1.]);line/=np.linalg.norm(line[:2])
            if any(abs(np.dot(line[:2],old[1][:2]))>.999 and abs(np.dot(line,[*old[0].mean(0),1.]))<1.2 for old in unique):continue
            unique.append((seg,line))
            if len(unique)==24:break
        groups.append(unique)
    h,v=groups
    if min(len(h),len(v))<2:return []
    hs=np.array([a for a,b in h]);vs=np.array([a for a,b in v]);hl=np.array([b for a,b in h]);vl=np.array([b for a,b in v])
    intersects=np.cross(hl[:,None,:],vl[None,:,:]);intersects=intersects[:,:,:2]/intersects[:,:,2,None]
    hp=np.array(list(itertools.combinations(range(len(h)),2)));vp=np.array(list(itertools.combinations(range(len(v)),2)))
    hp=np.take_along_axis(hp,np.argsort(hs[hp].mean(2)[:,:,1],axis=1),axis=1)
    vp=np.take_along_axis(vp,np.argsort(vs[vp].mean(2)[:,:,0],axis=1),axis=1)
    hi,vi=np.meshgrid(np.arange(len(hp)),np.arange(len(vp)),indexing='ij');hi=hi.ravel();vi=vi.ravel()
    top,bottom=hp[hi].T;left,right=vp[vi].T
    q=np.stack([intersects[top,left],intersects[top,right],intersects[bottom,right],intersects[bottom,left]],axis=1)
    sides=np.roll(q,-1,axis=1)-q;lengths=np.linalg.norm(sides,axis=2)
    width=(lengths[:,0]+lengths[:,2])/2;height=(lengths[:,1]+lengths[:,3])/2
    keep=np.isfinite(q).all((1,2))&(q.min((1,2))>=3)&(q.max((1,2))<=156)&(lengths.min(1)>=12)
    keep &= (q[:,0,1]<q[:,3,1])&(q[:,0,0]<q[:,1,0])&(width/height>.55*aspect_ratio)&(width/height<1.8*aspect_ratio)
    if expected is not None:
        keep &= np.all(abs(q.mean(1)-center)<np.maximum(span*.7,12.),axis=1)
        keep &= (width>span[0]*.6)&(width<span[0]*2.1)&(height>span[1]*.6)&(height<span[1]*2.1)
    ids=np.where(keep)[0]
    if not len(ids):return []
    q=q[ids];sides=sides[ids];lengths=lengths[ids]
    evidence=np.stack([hs[top[ids]],vs[right[ids]],hs[bottom[ids]],vs[left[ids]]],axis=1)
    unit=sides/lengths[:,:,None]
    along=np.sum((evidence-q[:,:,None,:])*unit[:,:,None,:],axis=3)
    overlap=np.maximum(0,np.minimum(along.max(2),lengths)-np.maximum(along.min(2),0))/lengths
    keep=overlap.min(1)>=.28
    q=q[keep];sides=sides[keep];lengths=lengths[keep];overlap=overlap[keep]
    if not len(q):return []
    # Sample bands on BOTH sides: an opening has textured interior and a solid frame.
    points=q[:,:,None,:]+sides[:,:,None,:]*np.linspace(.18,.82,16)[None,None,:,None]
    inward=np.stack([-sides[:,:,1],sides[:,:,0]],axis=2)/lengths[:,:,None]
    bands=[]
    for sign in (-1,1):
        pixels=np.rint(points[:,:,:,None,:]+sign*inward[:,:,None,None,:]*np.array([2.,3.,4.])[None,None,None,:,None]).astype(int)
        pixels=np.clip(pixels,0,159)
        bands.append(image[pixels[...,1],pixels[...,0]].astype(float))
    outer,inner=bands
    contrast=np.median(outer-inner,axis=(2,3))
    texture=np.std(inner,axis=(2,3))-np.std(outer,axis=(2,3))
    # Edge strength is polarity independent: lighting can differ across the opening.
    strength=np.sort(abs(contrast),axis=1)[:,1:].mean(1)
    score=overlap.mean(1)*10+strength+texture.mean(1)*1.5-np.std(np.median(outer,axis=(2,3)),axis=1)*2-np.std(outer,axis=(2,3)).mean(1)
    original_score=score.copy()
    if known_geometry:
        # Different sides can have different illumination; retain local texture checks.
        score+=np.std(np.median(outer,axis=(2,3)),axis=1)*2
    solid_frame=(np.std(outer,axis=(2,3)).mean(1)<8)&(strength>20)&(overlap.min(1)>.6)
    keep=(score>=min_score)&(strength>=3)&((texture.mean(1)>0)|solid_frame)
    if known_geometry:keep &= ((texture>0).sum(1)>=3)|solid_frame
    out=[]
    for i in np.argsort(-score):
        if not keep[i]:continue
        if any(np.max(np.linalg.norm(q[i]-a['corners'],axis=1))<3 for a in out):continue
        out.append(dict(corners=q[i],score=float(score[i]),original_score=float(original_score[i]),coverage=overlap[i].tolist(),contrast=contrast[i].tolist(),texture=float(texture[i].mean())))
        if len(out)==80:break
    return out
