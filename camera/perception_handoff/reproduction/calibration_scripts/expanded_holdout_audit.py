#!/usr/bin/env python3
"""Expand holdout detection after K,D freeze; no model refitting or tuning."""
import argparse,json
from pathlib import Path
from collections import Counter
import cv2 as cv
import numpy as np
from calibration_base import dump,csvout,evaluate,rms
from recalibrate import select,contact,duplicates_to

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,required=True);a=ap.parse_args();out=a.out;rp=out/'reports';report=json.loads((rp/'calibration_report.json').read_text());frozen=json.loads((rp/'selected_corners.json').read_text());train=[r for r in frozen if r['split']=='train'];original=[r for r in frozen if r['split']=='validation'];K=np.array(report['K']);D=np.array(report['D']);allnew=json.loads((rp/'new_detection.json').read_text());cut=report['holdout_reserved_start_s'];eligible=[]
 for r in allnew:
  if r['time_s']<cut or not r['detected'] or r['reason']:continue
  r=r.copy();r['original_filename']=r['filename'];r['filename']=r['session']+'__'+r['filename'];r['split']='validation_expanded'
  if all(abs(r['time_s']-v['time_s'])>=2 for v in original):eligible.append(r)
 extra=select(eligible,20-len(original),spacing=2,exclude=train+original);rows=original+extra;assert not duplicates_to(rows,train).any();times=sorted(r['time_s'] for r in rows);assert all(b-a>=2 for a,b in zip(times,times[1:]))
 obj=np.zeros((20,3),np.float32);obj[:,:2]=np.mgrid[0:5,0:4].T.reshape(-1,2)*.06;views,res,_=evaluate(rows,obj,K,D);prior=json.loads(Path('auto_calibration/reports/calibration_report.json').read_text());pv,pr,_=evaluate(rows,obj,np.array(prior['K']),np.array(prior['D']));parity=(np.indices((4,5)).sum(0)%2).ravel();unfitted=[]
 for r in rows:
  c=np.array(r['corners'],np.float32)
  for k in [0,1]:
   learn=parity==k;check=~learn;ok,rv,tv=cv.solvePnP(obj[learn],c[learn],K,D);pp=cv.projectPoints(obj[check],rv,tv,K,D)[0].reshape(-1,2);unfitted.extend((pp-c[check]).tolist())
 csvout(rp/'expanded_holdout_per_view.csv',[{**v,'previous_rms':p['rms'],'original_frozen_holdout':r['filename'] in {s['filename'] for s in original}} for r,v,p in zip(rows,views,pv)]);dump(rp/'expanded_holdout_corners.json',rows);contact(rows,out/'figures/corner_detection_expanded_holdout.png')
 for r in extra:
  folder=out/'selected/validation_expanded';folder.mkdir(parents=True,exist_ok=True);path=folder/r['filename']
  if not path.exists():path.symlink_to(Path(r['path']))
 all_inventory=list(__import__('csv').DictReader((rp/'new_all_images.csv').open()));hold_inventory=[r for r in all_inventory if float(r['time_s'])>=cut];scanned_names={r['filename'] for r in allnew};assert all(r['filename'] in scanned_names for r in hold_inventory)
 extended=dict(original_frozen_count=len(original),additional_count=len(extra),total_count=len(rows),training_unchanged=True,model_parameters_unchanged=True,new_rms_px=rms(res.reshape(-1,2)),previous_rms_px=rms(pr.reshape(-1,2)),unfitted_corner_rms_px=rms(np.array(unfitted)),time_range_s=[min(times),max(times)],holdout_all_raw_frames_tested=len(hold_inventory),total_new_frames_detection_tested=len(allnew),new_detected=sum(r['detected'] for r in allnew),new_accepted=sum(r['detected'] and not r['reason'] for r in allnew),reason_counts=Counter(r['reason'] or 'accepted' for r in allnew),selection='Frozen original holdout retained; additional quality-selected views >=2s apart and geometry-deduplicated against all training and original holdout; no parameter or model changes',warning='Expanded evaluation selected after first holdout inspection; original frozen holdout remains primary confirmatory result')
 dump(rp/'expanded_holdout_report.json',extended);report['expanded_holdout_audit']=extended;dump(rp/'calibration_report.json',report)
 print(json.dumps(extended,indent=2))
if __name__=='__main__':main()
