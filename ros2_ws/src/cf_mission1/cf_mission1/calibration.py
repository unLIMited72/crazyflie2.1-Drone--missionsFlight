"""Validated raw-image calibration and diagnostic optical geometry."""
import hashlib
import json
import math
from pathlib import Path
import cv2
import numpy as np


class RawCalibration:
    def __init__(self, path):
        content = Path(path).read_bytes()
        self.metadata = p = json.loads(content)
        self.sha256 = hashlib.sha256(content).hexdigest()
        self.K, self.D = np.asarray(p['K'], float), np.asarray(p['D'], float)
        if (p.get('image_width'), p.get('image_height')) != (160,160):
            raise ValueError('calibration must describe raw 160x160 images')
        if p.get('distortion_model') != 'plumb_bob':
            raise ValueError('only plumb_bob calibration is supported')
        domain = p.get('image_domain', '')
        if domain and not domain.startswith('camera_raw'):
            raise ValueError('raw image calibration required; rectified parameters cannot be mixed')
        if (self.K.shape != (3,3) or self.D.shape != (5,)
                or not np.isfinite(self.K).all() or not np.isfinite(self.D).all()
                or self.K[0,0] <= 0 or self.K[1,1] <= 0
                or not 0 <= self.K[0,2] < 160 or not 0 <= self.K[1,2] < 160
                or not np.allclose(self.K[2], [0,0,1])
                or self.K[0,1] != 0 or self.K[1,0] != 0):
            raise ValueError('invalid camera K/D')
        if p.get('distortion_order', ['k1','k2','p1','p2','k3']) != ['k1','k2','p1','p2','k3']:
            raise ValueError('unsupported distortion coefficient order')
        # Legacy ROS-style duplicate arrays must agree with the PnP arrays.
        for key, matrix in [('camera_matrix',self.K), ('distortion_coefficients',self.D)]:
            if key in p:
                other = np.asarray(p[key]['data'],float)
                if other.size != matrix.size or not np.allclose(other.ravel(),matrix.ravel()):
                    raise ValueError('inconsistent calibration arrays: '+key)

    def ray(self, u, v):
        if not np.isfinite([u,v]).all() or not (0 <= u < 160 and 0 <= v < 160):
            raise ValueError('pixel outside calibrated image')
        xy = cv2.undistortPoints(np.array([[[u,v]]],float),self.K,self.D)[0,0]
        ray = np.array([xy[0],xy[1],1.])
        return ray / np.linalg.norm(ray)

    def gate_view(self, width, height, approach, border=2):
        """Centered front-parallel optical depth estimate, NOT a flight waypoint.

        Invert rays at the valid image edges rather than extrapolating a radial
        polynomial to extreme off-image angles (which may fold back spuriously).
        """
        if not all(math.isfinite(v) and v > 0 for v in (width,height,approach)):
            raise ValueError('positive finite gate dimensions and distance required')
        # Sample the entire perimeter so the narrowest angular extent is used.
        span = np.linspace(border,159-border,81)
        points = np.concatenate([np.column_stack([np.full(81,border),span]),
                                 np.column_stack([np.full(81,159-border),span]),
                                 np.column_stack([span,np.full(81,border)]),
                                 np.column_stack([span,np.full(81,159-border)])])
        rays = cv2.undistortPoints(points.reshape(-1,1,2),self.K,self.D).reshape(4,81,2)
        x_extent = min(float(np.min(-rays[0,:,0])),float(np.min(rays[1,:,0])))
        y_extent = min(float(np.min(-rays[2,:,1])),float(np.min(rays[3,:,1])))
        if min(x_extent,y_extent) <= 0:
            raise ValueError('calibration does not support gate visibility calculation')
        minimum = max(width/(2*x_extent),height/(2*y_extent))
        return dict(minimum_optical_depth_m=minimum, configured_approach_m=approach,
                    nominal_full_opening_visible=bool(approach >= minimum),
                    assumptions='centered front-parallel opening; camera offset/tilt and pose uncertainty excluded')

    def summary(self):
        return dict(calibration_id=self.metadata.get('calibration_id','legacy'),
                    status=self.metadata.get('status','UNKNOWN'),sha256=self.sha256,
                    image_domain='raw_160x160',K=self.K.tolist(),D=self.D.tolist())
