"""Rectify an unchanged 160x160 Mono8 image; never overwrite output."""
from pathlib import Path
import argparse, json
import cv2
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
def load(name):
    return json.loads((ROOT/'calibration'/name).read_text())
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--input',required=True,type=Path)
    p.add_argument('--output',required=True,type=Path)
    p.add_argument('--mode',choices=['same_K','alpha1'],default='same_K')
    a=p.parse_args()
    raw=load('raw_camera_160x160.yaml')
    rect=load('rectified_'+a.mode+'.yaml')
    im=cv2.imread(str(a.input),cv2.IMREAD_UNCHANGED)
    if im is None or im.shape!=(160,160) or im.dtype!=np.uint8:
        raise ValueError('Expected unchanged 160x160 uint8 Mono8 input')
    K,D=np.array(raw['K']),np.array(raw['D'])
    Ko=np.array(rect['K'])
    mx,my=cv2.initUndistortRectifyMap(K,D,None,Ko,(160,160),cv2.CV_32FC1)
    corrected=cv2.remap(im,mx,my,cv2.INTER_LINEAR)
    ok,encoded=cv2.imencode('.png',corrected)
    if not ok: raise RuntimeError('PNG encode failed')
    with a.output.open('xb') as f: f.write(encoded.tobytes())
    print('Output is PNG, uncropped 160x160. Use K below and D=0 for pose:')
    print(Ko)
if __name__=='__main__': main()
