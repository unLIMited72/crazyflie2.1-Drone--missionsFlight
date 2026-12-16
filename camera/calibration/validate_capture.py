from pathlib import Path
import json,cv2 as cv,numpy as np
cv.setNumThreads(2)
import os
r=Path(os.environ.get('CALI_LIVE_DIR','live_calibration')).resolve()
obj=np.zeros((20,3),np.float32);obj[:,:2]=np.mgrid[:5,:4].T.reshape(-1,2)*.06
prior=json.loads(Path(__import__('os').environ.get('CAMERA_PRIOR',str(Path(__file__).resolve().parents[1]/'perception_handoff/calibration/raw_camera_160x160.yaml'))).read_text())
v=json.loads((r/'views.json').read_text()); candidates={a['path']:a['saved'] for a in v}
for p in (r/'guided').glob('*.png'):candidates[str(p)]=str(p)
selected=[];rejected=[]
for source,saved in candidates.items():
 im=cv.imread(saved,0)
 if im is None:continue
 ok,c=cv.findChessboardCornersSB(im,(5,4))
 if not ok:rejected.append(dict(path=saved,reason='not_detected'));continue
 p=c.reshape(-1,2);H,_=cv.findHomography(obj[:,:2],p,0)
 if H is None:continue
 q=cv.perspectiveTransform(obj[:,:2].reshape(-1,1,2),H).reshape(-1,2)
 e=float(np.sqrt(np.mean(np.sum((p-q)**2,axis=1))))
 if e>.5:rejected.append(dict(path=saved,reason='planar_grid_residual',rms=e));continue
 diff=min((min(np.sqrt(np.mean((p-a['p'])**2)),np.sqrt(np.mean((p-a['p'][::-1])**2))) for a in selected),default=999)
 if diff<3:continue
 selected.append(dict(path=saved,p=p,homography_rms=e))
train=[a for i,a in enumerate(selected) if i%5!=4];val=[a for i,a in enumerate(selected) if i%5==4]
flags=cv.CALIB_USE_INTRINSIC_GUESS|cv.CALIB_ZERO_TANGENT_DIST|cv.CALIB_FIX_K2|cv.CALIB_FIX_K3
def fit(data):
 return cv.calibrateCamera([obj]*len(data),[a['p'] for a in data],(160,160),np.array(prior['K']),np.array(prior['D']),flags=flags)
def errors(data,K,D):
 out=[]
 for a in data:
  _,rv,t=cv.solvePnP(obj,a['p'],K,D);q=cv.projectPoints(obj,rv,t,K,D)[0].reshape(-1,2)
  out.append(dict(path=a['path'],rms_px=float(np.sqrt(np.mean(np.sum((a['p']-q)**2,axis=1))))))
 return out
rms,K,D,rv,tv=fit(train)
pe=errors(train,K,D);median=np.median([x['rms_px'] for x in pe]);threshold=max(.5,float(median+3*1.4826*np.median(abs(np.array([x['rms_px'] for x in pe])-median))))
clean=[a for a,e in zip(train,pe) if e['rms_px']<=threshold]
if len(clean)!=len(train):rms,K,D,rv,tv=fit(clean)
ve=errors(val,K,D);old=errors(val,np.array(prior['K']),np.array(prior['D']))
# Pose fitted on alternate corners, then predict the unused corners.
partial=[]
for a in val:
 _,rr,tt=cv.solvePnP(obj[::2].copy(),a['p'][::2].copy(),K,D);pred=cv.projectPoints(obj[1::2].copy(),rr,tt,K,D)[0].reshape(-1,2)
 partial.append(float(np.sqrt(np.mean(np.sum((a['p'][1::2]-pred)**2,axis=1)))))
sub=[]
for group in [clean[::2],clean[1::2]]:
 if len(group)>=10:
  z,kk,dd,_,_=fit(group);sub.append(dict(n=len(group),fx=float(kk[0,0]),fy=float(kk[1,1]),rms=z))
report=dict(status='PROVISIONAL_REQUIRES_STABILITY_AND_METRIC_VALIDATION',image_size=[160,160],pattern_inner_corners=[5,4],square_m=.06,model='radial1',K=K.tolist(),D=D.ravel().tolist(),training_views=len(clean),validation_views=len(val),training_rms_px=rms,validation_rms_px=float(np.sqrt(np.mean([a['rms_px']**2 for a in ve]))),previous_K_validation_rms_px=float(np.sqrt(np.mean([a['rms_px']**2 for a in old]))),heldout_corner_rms_px=float(np.sqrt(np.mean(np.square(partial)))),split_sensitivity=sub,limitations=['Interleaved same-session validation; not independent session or metric distance validation.','Planar-grid threshold 0.5 px may exclude extreme distortion; diagnostic capture filtering.','Board flatness, movement blur and printed dimensions not independently verified.'],rejected=rejected,validation_errors=ve,train_paths=[a['path'] for a in clean])
(r/'validated_capture.json').write_text(json.dumps(report,indent=2));np.savez(r/'camera_160x160_provisional.npz',K=K,D=D,image_size=[160,160],square_m=.06)
print(json.dumps({k:v for k,v in report.items() if k not in ['rejected','validation_errors','train_paths']},indent=2))
