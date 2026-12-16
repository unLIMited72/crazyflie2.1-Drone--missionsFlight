"""Raw rectangular code corners, calibrated PnP; no pad-position inference."""
import math
import time
import cv2
import numpy as np

class ArucoDetector:
    def __init__(self, config, calibration):
        self.c=config
        self.K=np.array(calibration['K'],dtype=float)
        self.D=np.array(calibration['D'],dtype=float)
        self.dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.params=cv2.aruco.DetectorParameters_create()
        w,h=config['code_width_m']/2,config['code_height_m']/2
        self.obj=np.array([[-w,h,0],[w,h,0],[w,-h,0],[-w,-h,0]],np.float64)

    def detect(self, image, frame_id, received):
        out=dict(frame_id=frame_id,received=received,process_start=time.monotonic(),valid=False,reason='not_detected',marker_id=None)
        if image.shape!=(160,160):
            out.update(reason='wrong_image_shape',process_end=time.monotonic()); return out
        corners,ids,_=cv2.aruco.detectMarkers(image,self.dictionary,parameters=self.params)
        out['detected_ids']=[] if ids is None else ids.flatten().tolist()
        matches=[] if ids is None else np.where(ids.flatten()==self.c['marker_id'])[0].tolist()
        if len(matches)!=1:
            out.update(reason='duplicate_target' if matches else 'target_not_detected',process_end=time.monotonic()); return out
        pts=corners[matches[0]].reshape(4,2).astype(np.float64)
        lo,hi=pts.min(0),pts.max(0); center=pts.mean(0)
        out.update(marker_id=self.c['marker_id'],corners=pts.tolist(),center=center.tolist(),bbox=[*lo.tolist(),*(hi-lo).tolist()],
                   error=((center-80)/80).tolist(),width_fraction=float((hi-lo)[0]/160),height_fraction=float((hi-lo)[1]/160),
                   area_fraction=float(cv2.contourArea(pts.astype(np.float32))/25600),edge_margin=float(min(lo.min(),159-hi.max())))
        if out['edge_margin']<self.c['edge_margin_px']: out['reason']='edge_clipping_risk'
        elif min(hi-lo)<self.c['min_marker_side_px']: out['reason']='too_small'
        else:
            ok,rvec,tvec=cv2.solvePnP(self.obj,pts,self.K,self.D,flags=cv2.SOLVEPNP_ITERATIVE)
            if ok:
                projected,_=cv2.projectPoints(self.obj,rvec,tvec,self.K,self.D)
                error=float(np.sqrt(np.mean(np.sum((projected.reshape(4,2)-pts)**2,axis=1))))
                R,_=cv2.Rodrigues(rvec); normal=R[:,2]
                if normal[2]<0: normal=-normal
                out.update(rvec=rvec.ravel().tolist(),tvec=tvec.ravel().tolist(),distance_m=float(np.linalg.norm(tvec)),depth_m=float(tvec[2,0]),
                           reprojection_error_px=error,normal_camera=normal.tolist())
                out['valid']=bool(np.isfinite(tvec).all() and error<=self.c['max_reprojection_px'] and self.c['min_pose_distance_m']<=tvec[2,0]<=self.c['max_pose_distance_m'])
                out['reason']='accepted' if out['valid'] else 'pose_out_of_bounds'
                if self.c['R_body_camera'] is not None:
                    n=np.array(self.c['R_body_camera'])@normal
                    out['yaw_error_rad']=math.atan2(n[1],n[0])
                    out['position_body_m']=(np.array(self.c['R_body_camera'])@tvec.ravel()+np.array(self.c['t_body_camera_m'])).tolist()
            else: out['reason']='pnp_failed'
        out['process_end']=time.monotonic()
        return out
