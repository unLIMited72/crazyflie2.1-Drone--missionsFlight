"""Optional road-direction evidence. No position, task completion or fault authority."""
import math
import cv2
import numpy as np
from crazyflie_aruco_drop_test.pad_observation import body_rotation


def candidates(image):
    if image is None or image.shape!=(160,160):return []
    lines=cv2.createLineSegmentDetector().detect(image)[0]
    if lines is None:return []
    selected=[]
    for line in lines[:,0]:
        a,b=line.reshape(2,2).astype(float);length=float(np.linalg.norm(b-a))
        if length<18 or min(a[1],b[1])<65 or abs(b[1]-a[1])<8:continue
        bottom=float(a[0]+(155-a[1])*(b[0]-a[0])/(b[1]-a[1]))
        if not -20<bottom<180:continue
        selected.append((a,b,length,bottom))
    selected=sorted(selected,key=lambda x:-x[2])[:24];out=[]
    for i,(a,b,length,x) in enumerate(selected):
        for c,d,other,y in selected[i+1:]:
            if not 25<abs(x-y)<145:continue
            cross=np.cross(np.r_[a,1.],np.r_[b,1.]);second=np.cross(np.r_[c,1.],np.r_[d,1.])
            point=np.cross(cross,second)
            if abs(point[2])<1e-6:continue
            vp=point[:2]/point[2]
            if not (20<vp[0]<140 and 30<vp[1]<125 and min(x,y)<vp[0]<max(x,y)
                    and vp[1]<min((a[1]+b[1])/2,(c[1]+d[1])/2)-5):continue
            out.append(dict(vp=vp.tolist(),score=length+other,lines=[a.tolist(),b.tolist(),c.tolist(),d.tolist()]))
    return out


class RoadAlignment:
    def __init__(self,calibration,landing):
        self.K=np.asarray(calibration['K'],float);self.D=np.asarray(calibration['D'],float)
        self.Rbc=np.asarray(landing['R_body_camera'],float)
        self.last=None;self.count=0;self.correction=0.;self.updated=None
        self.report=dict(accepted=False,reason='not_observed')

    def observe(self,image,now,state,planned_yaw):
        # Fail open to the existing path: no exception can escape this optional module.
        try:
            pool=candidates(image);R=body_rotation(state);scored=[]
            for p in pool:
                ray=cv2.undistortPoints(np.array(p['vp'],float).reshape(1,1,2),self.K,self.D).reshape(2)
                world=R@self.Rbc@np.r_[ray,1.]
                if abs(world[2])/np.linalg.norm(world)>.12:continue
                heading=math.atan2(world[1],world[0]);delta=math.atan2(math.sin(heading-planned_yaw),math.cos(heading-planned_yaw))
                if abs(delta)>.15:continue
                scored.append((p['score'],delta,p))
            scored.sort(key=lambda x:-x[0]);self.report=dict(accepted=False,reason='no_supported_direction',candidates=len(pool))
            if not scored:self.last=None;self.count=0;return self.report
            score,delta,p=scored[0]
            if any(score-q[0]<10 and abs(delta-q[1])>.06 for q in scored[1:]):
                self.last=None;self.count=0;self.report['reason']='ambiguous_direction';return self.report
            coherent=self.last is not None and 0<now-self.last[0]<=.75 and abs(delta-self.last[1])<.04
            self.count=self.count+1 if coherent else 1;self.last=(now,delta)
            accepted=self.count>=3
            if accepted:self.correction=float(np.clip(.5*delta,-.08,.08));self.updated=now
            self.report.update(accepted=accepted,reason='confirmed_direction' if accepted else 'building_direction',
                observations=self.count,correction_rad=self.correction if accepted else 0.,**p)
        except Exception as exc:
            self.last=None;self.count=0;self.updated=None
            self.report=dict(accepted=False,reason='optional_detector_error',error=type(exc).__name__)
        return self.report

    def at(self,now):
        return self.correction if self.report.get('accepted') and self.updated is not None and 0<=now-self.updated<=.5 else 0.
