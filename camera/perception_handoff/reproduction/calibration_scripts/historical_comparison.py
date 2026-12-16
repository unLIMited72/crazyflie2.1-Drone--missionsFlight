#!/usr/bin/env python3
"""Read historical Nov15 calibration; cross-project all locked cameras.
No final-camera selection based on previously inspected holdouts.
"""
import argparse,csv,json,hashlib
from pathlib import Path
import cv2 as cv
import numpy as np
from calibration_base import dump,csvout,evaluate,fit,canonical,detect,plt
from recalibrate import contact,physics

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,required=True);a=ap.parse_args();out=a.out;rp=out/'reports';fg=out/'figures';base=Path('auto_calibration_2');raw=Path('recordings/2026-11-15-22-05-10/camera_raw').resolve();cv.setNumThreads(2)
 hist=json.loads((base/'reports/calibration_report.json').read_text());current=json.loads((rp/'calibration_report.json').read_text());previous=json.loads(Path('auto_calibration/reports/calibration_report.json').read_text());sel=list(csv.DictReader((base/'reports/selected_frames.csv').open()));hrows=[]
 for row in sel:
  r=dict(session='2026-11-15-22-05-10',filename='2026-11-15-22-05-10__'+row['filename'],original_filename=row['filename'],path=str(raw/row['filename']),time_s=float(row['time_s']),split=row['split'],corners=canonical(json.loads(row['corners'])).tolist(),center_x=float(row['center_u']),center_y=float(row['center_v']),area=float(row['hull_area_ratio']),saturation=float(row['saturation']),detected=True)
  assert hashlib.sha256(Path(r['path']).read_bytes()).hexdigest()==row['sha256'];hrows.append(r)
 inv=list(csv.DictReader((base/'reports/image_inventory.csv').open()));bad=[]
 for r in inv:
  p=raw/r['filename']
  if hashlib.sha256(p.read_bytes()).hexdigest()!=r['sha256']:bad.append(p.name)
 assert not bad
 currentrows=json.loads((rp/'selected_corners.json').read_text());sets={'Nov15_train':[r for r in hrows if r['split']=='train'],'Nov15_historical_holdout':[r for r in hrows if r['split']=='validation'],'Nov16_combined_train':[r for r in currentrows if r['split']=='train'],'Nov16_frozen_new_holdout':[r for r in currentrows if r['split']=='validation']};cameras={'Nov15_f87':(np.array(hist['K']),np.array(hist['D'])),'Nov16_previous_f94':(np.array(previous['K']),np.array(previous['D'])),'Nov16_current_f95':(np.array(current['K']),np.array(current['D']))};obj=np.zeros((20,3),np.float32);obj[:,:2]=np.mgrid[0:5,0:4].T.reshape(-1,2)*.06;table=[];pose_rows=[]
 for setname,rows in sets.items():
  for name,(K,D) in cameras.items():
   views,res,_=evaluate(rows,obj,K,D);rms=float(np.sqrt(np.mean(np.sum(res**2,axis=2))));table.append(dict(dataset=setname,n=len(rows),camera=name,rms_px=rms,median_view_rms=float(np.median([r['rms'] for r in views])),max_view_rms=max(r['rms'] for r in views)))
   pose_rows.extend([{**r,'dataset':setname,'camera':name} for r in views])
 csvout(rp/'historical_cross_projection.csv',table);csvout(rp/'historical_cross_projection_poses.csv',pose_rows)
 # Recompute historical calibration with same cached raw corners and same flags.
 recalc=fit(sets['Nov15_train'],obj,cv.CALIB_FIX_K3|cv.CALIB_ZERO_TANGENT_DIST)
 # Re-detect chosen old views using this executable to identify cache/library differences.
 redetected=[];differences=[]
 for r in sets['Nov15_train']:
  det=detect(Path(r['path']))
  if det['detected']:
   c=np.array(det['corners']);oldc=np.array(r['corners']);difference=float(np.sqrt(np.mean(np.sum((c-oldc)**2,axis=1))));differences.append(difference);redetected.append({**r,'corners':det['corners']})
 redfit=fit(redetected,obj,cv.CALIB_FIX_K3|cv.CALIB_ZERO_TANGENT_DIST) if len(redetected)>=15 else None
 # Diagnostic pooled fitting only; output NEVER replaces already-frozen delivery camera.
 combined=sets['Nov15_train']+sets['Nov16_combined_train'];pool=fit(combined,obj,cv.CALIB_FIX_K3|cv.CALIB_ZERO_TANGENT_DIST);pooled_scores={}
 for name,rows in sets.items():
  _,res,_=evaluate(rows,obj,pool[1],pool[2]);pooled_scores[name]=float(np.sqrt(np.mean(np.sum(res**2,axis=2))))
 # Matched-frame estimated Z ratio demonstrates potential metric consequence, not truth.
 newrows=sets['Nov16_frozen_new_holdout'];oldpose,_,_=evaluate(newrows,obj,cameras['Nov15_f87'][0],cameras['Nov15_f87'][1]);newpose,_,_=evaluate(newrows,obj,cameras['Nov16_current_f95'][0],cameras['Nov16_current_f95'][1]);zratios=[b['z_m']/a['z_m'] for a,b in zip(oldpose,newpose)]
 result=dict(historical_input=str(raw.parent),historical_results=str(base.resolve()),all_historical_png_hashes_checked=len(inv),changed_files=bad,comparison=table,historical_reproduction=dict(rms=recalc[0],K=recalc[1],D=recalc[2].ravel(),max_K_difference_from_saved=float(abs(recalc[1]-cameras['Nov15_f87'][0]).max())),redetection=dict(attempted=len(sets['Nov15_train']),detected=len(redetected),corner_RMS_difference_median=float(np.median(differences)),corner_RMS_difference_max=float(np.max(differences)),K=redfit[1] if redfit else None,D=redfit[2].ravel() if redfit else None,rms=redfit[0] if redfit else None),pooled_sensitivity_only=dict(n=len(combined),K=pool[1],D=pool[2].ravel(),training_rms=pool[0],physics=physics(pool[1],pool[2]),scores=pooled_scores,not_delivered=True),current_vs_historical_focal_relative_difference=[current['K'][0][0]/hist['K'][0][0]-1,current['K'][1][1]/hist['K'][1][1]-1],new_holdout_Z_ratio_current_over_Nov15=zratios,interpretation='Cross-session focal discrepancy is reproducible; low pose-refitted RMS does not identify metric truth. No averaging or replacement of frozen delivery camera based on historical/new holdout results. Board/exposure/pose-conditioning or optical changes cannot be separated without independent measurements.')
 dump(rp/'historical_comparison.json',result);contact(hrows,fg/'Nov15_selected_corners.png')
 current['historical_comparison']=result;current['warnings'].append('Nov15 versus Nov16 focal estimates differ about 8.7%; cross-session metric calibration is not resolved');current['warnings']=list(dict.fromkeys(current['warnings']));dump(rp/'calibration_report.json',current)
 fig,ax=plt.subplots(figsize=(10,5));names=list(sets);x=np.arange(len(names));
 for i,cam in enumerate(cameras):ax.bar(x+(i-1)*.25,[next(r['rms_px'] for r in table if r['dataset']==s and r['camera']==cam) for s in names],.25,label=cam)
 ax.set_xticks(x,names,rotation=12);ax.set_ylabel('Same observed corners, pose refitted RMS (px)');ax.legend();fig.tight_layout();fig.savefig(fg/'historical_cross_projection.png');plt.close(fig)
 print(json.dumps(result,indent=2,default=lambda x:x.tolist()))
if __name__=='__main__':main()
