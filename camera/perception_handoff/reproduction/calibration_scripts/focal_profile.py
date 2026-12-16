#!/usr/bin/env python3
"""Training-only focal sensitivity curve; diagnostic, no final model changes."""
import argparse,csv,json
from pathlib import Path
import cv2 as cv
import numpy as np
from calibration_base import dump,csvout,plt,canonical

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,required=True);a=ap.parse_args();out=a.out;rp=out/'reports';cv.setNumThreads(2)
 old=[dict(corners=canonical(json.loads(r['corners']))) for r in csv.DictReader(open('auto_calibration_2/reports/selected_frames.csv')) if r['split']=='train'];new=[r for r in json.loads((rp/'selected_corners.json').read_text()) if r['split']=='train'];obj=np.zeros((20,3),np.float32);obj[:,:2]=np.mgrid[0:5,0:4].T.reshape(-1,2)*.06;curves=[]
 for label,rows in [('Nov15_train',old),('Nov16_train',new),('three_session_train',old+new)]:
  for f in [80,84,87.3,90,92,95,98,102,106]:
   K=np.array([[f,0,80.],[0,f,80.],[0,0,1.]])
   rr,kk,dd,_,_=cv.calibrateCamera([obj]*len(rows),[np.array(r['corners'],np.float32) for r in rows],(160,160),K,None,flags=cv.CALIB_USE_INTRINSIC_GUESS|cv.CALIB_FIX_FOCAL_LENGTH|cv.CALIB_ZERO_TANGENT_DIST|cv.CALIB_FIX_K3,criteria=(cv.TERM_CRITERIA_EPS|cv.TERM_CRITERIA_MAX_ITER,150,1e-10));curves.append(dict(dataset=label,fixed_fx_fy=f,rms_px=rr,cx=float(kk[0,2]),cy=float(kk[1,2]),k1=float(dd.ravel()[0]),k2=float(dd.ravel()[1])))
 csvout(rp/'focal_profile_training_only.csv',curves);fig,ax=plt.subplots(figsize=(9,5))
 for label in ['Nov15_train','Nov16_train','three_session_train']:
  rows=[r for r in curves if r['dataset']==label];ax.plot([r['fixed_fx_fy'] for r in rows],[r['rms_px'] for r in rows],'o-',label=label)
 ax.set(xlabel='Fixed fx=fy (px); principal point, radial k1/k2 and poses free',ylabel='Training RMS px',title='Focal sensitivity; no independent metric truth');ax.legend();fig.tight_layout();fig.savefig(out/'figures/focal_profile_training_only.png');plt.close(fig)
 print('Training-only focal profile complete:',len(curves),'fits')
if __name__=='__main__':main()
