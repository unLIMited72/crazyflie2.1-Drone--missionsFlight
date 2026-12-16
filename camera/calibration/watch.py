import cv2 as cv, numpy as np, json, time
from pathlib import Path
cv.setNumThreads(2)
import os
ROOT=Path(os.environ.get('CALI_ROOT','.')).resolve(); OUT=ROOT/'live_calibration'  # expects ROOT/dataset/*/camera_raw/*.png
obj=np.zeros((20,3),np.float32); obj[:,:2]=np.mgrid[:5,:4].T.reshape(-1,2)*.06
accepted=json.loads((OUT/'views.json').read_text()) if (OUT/'views.json').exists() else []; seen=None; last_accept=0; last_log=0; last_fit=0
prior=json.loads(Path(__import__('os').environ.get('CAMERA_PRIOR',str(Path(__file__).resolve().parents[1]/'perception_handoff/calibration/raw_camera_160x160.yaml'))).read_text())
K0=np.array(prior['K']); D0=np.array(prior['D'])
def write(name,data):
 p=OUT/name; t=p.with_suffix('.tmp'); t.write_text(json.dumps(data,indent=2)); t.replace(p)
while True:
 try:
  sessions=sorted((ROOT/'dataset').glob('*/camera_raw'))
  if not sessions: time.sleep(1); continue
  files=sorted(sessions[-1].glob('*.png'))
  if not files: time.sleep(1); continue
  p=files[-2] if len(files)>1 else files[-1]
  if str(p)==seen: time.sleep(.5); continue
  im=cv.imread(str(p),0)
  if im is None or im.shape!=(160,160): time.sleep(.5); continue
  seen=str(p); now=time.time()
  ok,c=cv.findChessboardCornersSB(im,(5,4),flags=cv.CALIB_CB_NORMALIZE_IMAGE)
  status=dict(time=now,path=str(p),age_s=now-p.stat().st_mtime,detected=bool(ok),accepted=len(accepted),status='COLLECTING_NOT_FINAL')
  preview=cv.cvtColor(im,cv.COLOR_GRAY2BGR)
  if ok:
   pts=c.reshape(-1,2); center=pts.mean(0); span=np.ptp(pts,axis=0)
   pose,r,t=cv.solvePnP(obj,c,K0,D0)
   R=cv.Rodrigues(r)[0]; tilt=np.degrees(np.arccos(np.clip(abs(R[2,2]),0,1)))
   status.update(center_px=center.tolist(),inner_span_px=span.tolist(),prior_based_z_m=float(t[2,0]),prior_based_tilt_deg=float(tilt))
   cv.drawChessboardCorners(preview,(5,4),c,True)
   # Reject repeated stationary views and their 180-degree corner-order equivalents.
   diff=min((min(np.sqrt(np.mean((pts-a['corners'])**2)),np.sqrt(np.mean((pts-a['corners'][::-1])**2))) for a in accepted),default=999)
   if now-last_accept>=2 and diff>=4 and min(span)>15 and len(accepted)<100:
    idx=len(accepted); role='validation' if idx%5==4 else 'train'
    dest=OUT/f'view_{idx:03d}.png'; cv.imwrite(str(dest),im)
    accepted.append(dict(path=str(p),saved=str(dest),time=now,role=role,corners=pts.tolist()))
    last_accept=now
    write('views.json',accepted)
    status['accepted']=len(accepted)
   train=[a for a in accepted if a['role']=='train']; val=[a for a in accepted if a['role']=='validation']
   if len(train)>=12 and len(accepted)!=last_fit:
    flags=cv.CALIB_ZERO_TANGENT_DIST|cv.CALIB_FIX_K2|cv.CALIB_FIX_K3
    rms,K,D,rv,tv=cv.calibrateCamera([obj]*len(train),[np.array(a['corners'],np.float32) for a in train],(160,160),None,None,flags=flags)
    errs=[]
    for a in val:
     corners=np.array(a['corners'],np.float32); _,r,t=cv.solvePnP(obj,corners,K,D)
     projected=cv.projectPoints(obj,r,t,K,D)[0].reshape(-1,2)
     errs.append(float(np.sqrt(np.mean(np.sum((projected-corners)**2,axis=1)))))
    write('provisional.json',dict(status='PROVISIONAL_NOT_FINAL',model='radial1',square_m=.06,image_size=[160,160],train=len(train),validation=len(val),training_rms_px=rms,validation_rms_px=float(np.sqrt(np.mean(np.square(errs)))) if errs else None,K=K.tolist(),D=D.ravel().tolist(),note='Validation pose fitted per image; not independent metric validation. Distance guidance uses previous provisional calibration.'))
    last_fit=len(accepted)
  write('status.json',status); cv.imwrite(str(OUT/'latest.png'),preview)
  if now-last_log>10: print(json.dumps(status),flush=True); last_log=now
  time.sleep(.7)
 except Exception as e:
  print(type(e).__name__,str(e),flush=True); time.sleep(2)
