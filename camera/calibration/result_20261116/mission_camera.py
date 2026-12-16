"""160x160 raw-camera calibration helpers; camera-to-body extrinsics not included."""
from pathlib import Path
import argparse
import cv2 as cv
import numpy as np

PARAMS = Path(__file__).with_name('camera_160x160.npz')
with np.load(PARAMS) as calibration:
    K = calibration['K'].copy()
    D = calibration['D'].copy().reshape(-1)


def rectify_same_k(raw):
    """Return undistorted 160x160 image. Use K and zero D on this output."""
    if raw is None or raw.shape[:2] != (160, 160):
        raise ValueError('Expected raw 160x160 image with calibration orientation')
    return cv.undistort(raw, K, D, None, K)


def camera_ray_raw(u, v):
    """Unit bearing in camera axes (+x right, +y down, +z forward), not distance."""
    xy = cv.undistortPoints(np.array([[[u, v]]], dtype=np.float64), K, D)[0, 0]
    ray = np.array([xy[0], xy[1], 1.0])
    return ray / np.linalg.norm(ray)


def pose_from_raw(object_points_m, raw_image_points):
    """X_camera = R @ X_object + t; object/image correspondences must match.

    Input image points must be measured on raw frames, not rectified frames.
    Planar PnP can be ambiguous; mission code must check temporal consistency.
    """
    obj = np.ascontiguousarray(object_points_m, dtype=np.float64).reshape(-1, 3)
    pts = np.ascontiguousarray(raw_image_points, dtype=np.float64).reshape(-1, 2)
    if len(obj) != len(pts) or len(obj) < 4:
        raise ValueError('Need at least four matching object/image points')
    ok, rvec, tvec = cv.solvePnP(obj, pts, K, D, flags=cv.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RuntimeError('Pose estimation failed')
    R = cv.Rodrigues(rvec)[0]
    if np.any((R @ obj.T + tvec)[2] <= 0):
        raise ValueError('Pose places points behind the camera')
    projected = cv.projectPoints(obj, rvec, tvec, K, D)[0].reshape(-1, 2)
    rms = float(np.sqrt(np.mean(np.sum((projected - pts)**2, axis=1))))
    return R, tvec.reshape(3), rms


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('image', type=Path)
    parser.add_argument('--output', type=Path, default=Path('rectified_same_k.png'))
    args = parser.parse_args()
    raw = cv.imread(str(args.image), cv.IMREAD_GRAYSCALE)
    rectified = rectify_same_k(raw)
    if not cv.imwrite(str(args.output), rectified):
        raise RuntimeError('Could not save output')
    print(f'Saved {args.output}; use K with D=zeros(5) for this rectified image.')
