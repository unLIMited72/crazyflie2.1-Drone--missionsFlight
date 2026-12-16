"""Explicit reuse of M1's operator-accepted approximation, not a new measurement."""
import json
from pathlib import Path
import numpy as np


def profile():
    source=Path(__file__).resolve().parents[1]/'config/m1_camera_profile.json'
    if not source.exists():
        from ament_index_python.packages import get_package_share_directory
        source=Path(get_package_share_directory('crazyflie_aruco_drop_test'))/'config/m1_camera_profile.json'
    return json.loads(source.read_text())


def m1_assumption_allowed(c):
    if not (c.get('camera_profile')=='m1_operator_accepted' and c.get('camera_assumptions_accepted') is True and c['mode'] in ('DRY_RUN','MARKER_STOP_TEST')):
        return False
    original=profile()['camera']
    return c['R_body_camera']==original['R_body_camera'] and c['t_body_camera_m']==original['t_body_camera']


def validate_calibration(c,calibration):
    K=np.asarray(calibration['K'],dtype=float); D=np.asarray(calibration['D'],dtype=float)
    if K.shape!=(3,3) or not np.isfinite(K).all() or K[0,0]<=0 or K[1,1]<=0 or D.shape!=(5,) or not np.isfinite(D).all():
        raise ValueError('invalid camera calibration')
    if c.get('camera_profile')=='m1_operator_accepted' and not c.get('metric_verified'):
        expected=profile()['intrinsics']
        if calibration['K']!=expected['K'] or calibration['D']!=expected['D'] or calibration.get('image_width')!=160 or calibration.get('image_height')!=160:
            raise ValueError('M1 camera profile requires the original M1 intrinsic calibration')
