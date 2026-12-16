"""Ported unchanged from DroneArena-M2-marker-xy-remaining/ring_pose.py (center_from_square)."""
import math
import cv2
import numpy as np

def center_from_square(candidate, frame_camera, width_m, height_m, intrinsics, distortion):
    """Recover metric scale from both measured sides on the known opening plane."""
    try:
        corners = np.asarray(candidate.get('inner_corners_px'), np.float64)
        if (corners.shape!=(4,2) or not np.isfinite(corners).all()
                or np.any(corners<2) or np.any(corners>157) or frame_camera[2,0]<.55):
            return None
        normalized = cv2.undistortPoints(corners.reshape(4,1,2), intrinsics, distortion).reshape(4,2)
        rays = np.column_stack((normalized, np.ones(4)))
        projection = rays @ frame_camera[:,0]
        if np.any(projection<.25):
            return None
        plane = (rays/projection[:,None]) @ frame_camera[:,1:]
        low, high = plane.min(axis=0), plane.max(axis=0)
        span = high-low
        if np.any(span<.05):
            return None
        normalized_corners = (plane-low)/span
        snapped = np.rint(normalized_corners)
        if len(np.unique(snapped,axis=0))!=4 or np.max(np.abs(normalized_corners-snapped))>.14:
            return None
        lengths = np.linalg.norm(plane-np.roll(plane,1,axis=0),axis=1)
        opposite = np.roll(lengths,2)
        if np.any(np.minimum(lengths,opposite)<.82*np.maximum(lengths,opposite)):
            return None
        scales = np.array([width_m,height_m])/span
        scale = float(scales.mean())
        if not math.isfinite(scale) or scale<=0 or abs(scales[0]-scales[1])>.18*scale:
            return None
        center = frame_camera @ np.r_[1.,(low+high)/2]*scale
        return center if np.isfinite(center).all() and .35<center[2]<2.5 else None
    except (ValueError, TypeError, cv2.error):
        return None

