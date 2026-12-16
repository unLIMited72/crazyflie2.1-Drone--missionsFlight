"""Offline consistency tests. Not a real-world accuracy or detector benchmark."""
from pathlib import Path
import hashlib,json
import cv2
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
def check(condition,message):
    if not condition: raise RuntimeError(message)
def main():
    count=0
    for line in (ROOT/'SHA256SUMS').read_text().splitlines():
        digest,name=line.split('  ',1)
        check(hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==digest,'Hash mismatch: '+name)
        count+=1
    raw=json.loads((ROOT/'calibration/raw_camera_160x160.yaml').read_text())
    K,D=np.array(raw['K']),np.array(raw['D'])
    with np.load(ROOT/'calibration/camera_160x160.npz') as z:
        check(np.allclose(z['K'],K),'NPZ K mismatch')
        check(np.allclose(z['D'].ravel(),D),'NPZ D mismatch')
    # Synthetic 10cm square in meters. This is not the measured ArUco size.
    obj=np.array([[0,0,0],[.1,0,0],[.1,.1,0],[0,.1,0]],dtype=np.float64)
    r=np.array([.15,-.2,.1]);t=np.array([.03,-.04,.8])
    uv=cv2.projectPoints(obj,r,t,K,D)[0]
    for mode in ['same_K','alpha1']:
        rect=json.loads((ROOT/('calibration/rectified_'+mode+'.yaml')).read_text())
        Ko=np.array(rect['K']);Do=np.array(rect['D'])
        check(np.all(Do==0),'Rectified D must be zero')
        P=np.array(rect['projection_matrix']['data']).reshape(3,4)
        check(np.allclose(P[:,:3],Ko) and np.all(P[:,3]==0),'Projection mismatch')
        corrected=cv2.undistortPoints(uv,K,D,P=Ko)
        expected=cv2.projectPoints(obj,r,t,Ko,Do)[0]
        check(np.max(np.abs(corrected-expected))<1e-5,'Pixel domain mismatch')
        ok,rv,tv=cv2.solvePnP(obj,corrected,Ko,Do)
        check(ok and np.max(np.abs(tv.ravel()-t))<1e-5,'Synthetic pose mismatch')
    for mode in ['original_copies','corrected_same_K','corrected_alpha1']:
        files=list((ROOT/'samples'/mode).glob('*.png'))
        check(len(files)==6,'Expected six samples per mode')
        for p in files:
            im=cv2.imread(str(p),cv2.IMREAD_UNCHANGED)
            check(im is not None and im.shape==(160,160) and im.dtype==np.uint8,'Bad sample '+str(p))
    print(f'PASS: {count} hashes; YAML/NPZ agreement; raw/rectified synthetic geometry; 18 Mono8 samples.')
if __name__=='__main__':main()
