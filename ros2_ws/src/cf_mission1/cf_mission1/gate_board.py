"""Coplanar, upright printed marker layout around an opening; IDs alone are not identity."""
import cv2
import numpy as np


def detect(per,image,target,state,prior,rules):
    board=rules['marker_board'];corners,ids,_=(per.detector.detectMarkers(image) if per.detector else cv2.aruco.detectMarkers(image,per.dictionary,parameters=per.params))
    report=dict(ids=[],reason='board_not_visible',layout_assumed=True)
    if ids is None:return None,report
    ids=ids.ravel().tolist();obj=[];pixels=[]
    w,h=board['code_width_m'],board['code_height_m']
    for entry in board['markers']:
        mid=entry['id']
        if ids.count(mid)!=1:continue
        p=np.asarray(corners[ids.index(mid)],float).reshape(4,2)
        if np.any(p<2) or np.any(p>157) or min(np.linalg.norm(p[(i+1)%4]-p[i]) for i in range(4))<per.cfg['min_marker_side_px']:continue
        x,y=entry['right_m'],-entry['up_m']
        obj.extend([[x-w/2,y-h/2,0],[x+w/2,y-h/2,0],[x+w/2,y+h/2,0],[x-w/2,y+h/2,0]])
        pixels.extend(p);report['ids'].append(mid)
    count=len(report['ids'])
    if count<2 and not (count==1 and prior is not None):
        report['reason']='board_needs_pair_or_confirmed_plane';return None,report
    obj=np.asarray(obj,float);pixels=np.asarray(pixels,float)
    normal=np.asarray(target['normal'],float);normal/=np.linalg.norm(normal)
    solutions=[]
    for method in (cv2.SOLVEPNP_IPPE,cv2.SOLVEPNP_ITERATIVE):
        try:result=cv2.solvePnPGeneric(obj,pixels,per.K,per.D,flags=method)
        except cv2.error:continue
        if not result[0]:continue
        for rv,tv in zip(result[1],result[2]):
            R,_=cv2.Rodrigues(rv);t=tv.ravel()
            if np.min((obj@R.T+t)[:,2])<=.1:continue
            projected,_=cv2.projectPoints(obj,rv,tv,per.K,per.D)
            error=float(np.sqrt(np.mean(np.sum((projected.reshape(-1,2)-pixels)**2,axis=1))))
            if error>per.cfg['max_reprojection_px']:continue
            worldR=state.R_arena_body@per.Rbc@R
            if worldR[:,2]@normal<np.cos(per.cfg.get('gate_guidance',{}).get('normal_tolerance_rad',.35)) or worldR[2,1]>-np.cos(.35):continue
            relative=per.tbc+per.Rbc@t
            center=state.position+state.R_arena_body@relative
            if np.linalg.norm(center-np.asarray(target['position']))>per.cfg.get('gate_guidance',{}).get('map_association_m',1.5):continue
            if prior is not None and np.linalg.norm(state.odom+state.R_arena_body@relative-prior)>rules.get('tracked_association_m',.3):continue
            solutions.append((error,relative,-per.Rbc@R[:,2],rv,tv))
    if not solutions:report['reason']='board_geometry_rejected';return None,report
    error,relative,face,rv,tv=min(solutions,key=lambda s:s[0])
    w,h=target['width']/2,target['height']/2
    aperture=np.array([[-w,-h,0],[w,-h,0],[w,h,0],[-w,h,0]])
    q,_=cv2.projectPoints(aperture,rv,tv,per.K,per.D)
    report.update(reason='board_pose_valid',error_px=error,corners=q.reshape(4,2).tolist())
    return (relative,face,error),report
