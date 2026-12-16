"""Perception-only replay of existing raw PNGs; never connects to radio."""
import argparse
import json
import time
from pathlib import Path
import cv2
import yaml
from .aruco_detector import ArucoDetector
from .data_logger import DataLogger

def main():
    from ament_index_python.packages import get_package_share_directory
    share=Path(get_package_share_directory('crazyflie_aruco_drop_test'))
    p=argparse.ArgumentParser(); p.add_argument('frames'); p.add_argument('--config',default=str(share/'config/test_params.yaml')); p.add_argument('--calibration',default=str(share/'config/camera_raw.json')); a=p.parse_args()
    c=yaml.safe_load(Path(a.config).read_text()); calibration=json.loads(Path(a.calibration).read_text()); detector=ArucoDetector(c,calibration)
    logger=DataLogger(c,dict(replay_source=a.frames,calibration=calibration,synthetic_receive_times=True))
    try:
        for fid,path in enumerate(sorted(Path(a.frames).glob('*.png'))):
            image=cv2.imread(str(path),cv2.IMREAD_GRAYSCALE)
            if image is None: logger.event('IMAGE_READ_FAILED',dict(path=str(path))); continue
            received=time.monotonic(); logger.log('detections',detector.detect(image,fid,received)); logger.frame(image,fid,received)
    finally: logger.close(dict(result='replay_complete',hardware_connected=False))
    from .analysis import analyze
    analyze(logger.path); print(logger.path)
