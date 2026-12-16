#!/usr/bin/env python3
"""Final descriptive checks; never selects/refits the delivered K,D."""
import argparse,csv,json,hashlib
from pathlib import Path
from collections import Counter
import cv2 as cv
import numpy as np
from calibration_base import dump,csvout,evaluate,rms,plt
from recalibrate import load_data,duplicates_to,physics

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,required=True);a=ap.parse_args();out=a.out.resolve();rp=out/'reports';fg=out/'figures';rs=out/'results';project=Path.cwd();cv.setNumThreads(2)
 report=json.loads((rp/'calibration_report.json').read_text());sel=json.loads((rp/'selected_corners.json').read_text());train=[r for r in sel if r['split']=='train'];val=[r for r in sel if r['split']=='validation'];K=np.array(report['K']);D=np.array(report['D']);obj=np.zeros((20,3),np.float32);obj[:,:2]=np.mgrid[0:5,0:4].T.reshape(-1,2)*.06;old,new=load_data(out,project);prior=json.loads((project/'auto_calibration/reports/calibration_report.json').read_text());oldK=np.array(prior['K']);oldD=np.array(prior['D'])
 # Full original-input integrity check, including old-session saved hashes.
 manifests=[project/'auto_calibration/run_02/reports/all_images.csv',rp/'new_all_images.csv'];integrity=[]
 for manifest in manifests:
  rows=list(csv.DictReader(manifest.open()));bad=[r['path'] for r in rows if hashlib.sha256(Path(r['path']).read_bytes()).hexdigest()!=r['sha256']];assert not bad;integrity.append(dict(manifest=str(manifest),checked=len(rows),changed=len(bad)))
 ni=json.loads((rp/'new_inventory.json').read_text());assert hashlib.sha256((project/'recordings'/ni['session']/'metadata.csv').read_bytes()).hexdigest()==ni['metadata_sha256']
 assert not duplicates_to(train,val).any();assert all(r['time_s']<report['holdout_reserved_start_s']-3 for r in train if r['session']==ni['session']);assert all(r['time_s']>=report['holdout_reserved_start_s'] for r in val)
 vt=sorted(r['time_s'] for r in val);assert all(b-a>=2 for a,b in zip(vt,vt[1:]));assert not {r['filename'] for r in train}&{r['filename'] for r in val}
 # Verify previous camera and new camera on EXACTLY same validation corners.
 per,delta,poses=evaluate(sel,obj,K,D);csvout(rp/'per_view_errors.csv',per)
 cornerrows=[]
 for r,e,(rv,tv),m in zip(sel,delta,poses,per):
  c=np.array(r['corners']);p=cv.projectPoints(obj,rv,tv,K,D)[0].reshape(-1,2);R=cv.Rodrigues(rv)[0];assert np.all((obj@R.T+tv.ravel())[:,2]>0)
  for i in range(20):cornerrows.append(dict(filename=r['filename'],split=r['split'],corner=i,column=i%5,row=i//5,observed_u=c[i,0],observed_v=c[i,1],projected_u=p[i,0],projected_v=p[i,1],residual_u=e[i,0],residual_v=e[i,1],error_px=float(np.linalg.norm(e[i]))))
 csvout(rp/'per_corner_reprojection.csv',cornerrows)
 vr=rms(delta[len(train):].reshape(-1,2));assert abs(vr-report['validation_rms_px'])<1e-6
 assert abs(rms(delta[:len(train)].reshape(-1,2))-report['training_rms_px'])<1e-5
 # All accepted candidate diagnostics: unused candidates are exploratory, not a new test set.
 candidate_rows=[];diag={}
 for label,rows in [('old_accepted',[r for r in old if r['detected'] and not r['reason']]),('new_accepted',[r for r in new if r['detected'] and not r['reason']])]:
  metrics,res,_=evaluate(rows,obj,K,D);pm,pr,_=evaluate(rows,obj,oldK,oldD)
  for m,r in zip(metrics,rows):candidate_rows.append({**m,'session':r['session'],'selected':r['filename'] in {s['filename'] for s in sel},'saturation':r['saturation']})
  diag[label]=dict(n=len(rows),new_rms=rms(res.reshape(-1,2)),previous_rms=rms(pr.reshape(-1,2)),estimated_z_range_m=[min(m['z_m'] for m in metrics),max(m['z_m'] for m in metrics)],n_z_ge_1_5m=sum(m['z_m']>=1.5 for m in metrics))
 csvout(rp/'all_candidate_pose_errors.csv',candidate_rows)
 # Per-view/corner distributions; pose/region bins.
 distributions={}
 for label,indices in [('train',range(len(train))),('validation',range(len(train),len(sel)))]:
  indices=list(indices);e=np.linalg.norm(delta[indices],axis=2);v=np.array([per[i]['rms'] for i in indices]);distributions[label]=dict(corner_error_median_p95_max=np.percentile(e,[50,95,100]),view_rms_min_median_p95_max=np.percentile(v,[0,50,95,100]),center_grid_3x3=np.array([[sum(int(r['center_x']//(160/3))==x and int(r['center_y']//(160/3))==y for r in (train if label=='train' else val)) for x in range(3)] for y in range(3)]))
 bins=[]
 for prop,edges in [('z_m',[0,.5,1,1.5,2,10]),('tilt_deg',[0,15,30,45,60,90]),('area',[0,.02,.05,.1,.2,1])]:
  for lo,hi in zip(edges[:-1],edges[1:]):
   ix=[i for i,r in enumerate(per[:len(train)]) if lo<=r[prop]<hi];bins.append(dict(property=prop,low=lo,high=hi,count=len(ix),rms=rms(delta[ix].reshape(-1,2)) if ix else None))
 csvout(rp/'residual_by_pose_bins.csv',bins)
 # Reprojection overlays: observed green rings, projected red crosses; all validation and 7 worst train.
 worst=sorted(range(len(train)),key=lambda i:per[i]['rms'],reverse=True)[:7]+list(range(len(train),len(sel)));canvas=np.full((len(worst)*220,800,3),235,np.uint8)
 for row,i in enumerate(worst):
  r=sel[i];im=cv.imread(r['path']);c=np.array(r['corners']);pred=c+delta[i];big=cv.resize(im,(640,640),interpolation=cv.INTER_NEAREST)
  for q,p in zip(c,pred):
   qi=tuple(np.round(q*4).astype(int));pi=tuple(np.round(p*4).astype(int));cv.circle(big,qi,4,(0,210,0),1);cv.drawMarker(big,pi,(0,0,255),cv.MARKER_CROSS,6,1)
  # Put small raw view alongside a 2x zoom visualization; no coordinate changes in fit.
  y=row*220;canvas[y:y+160,:160]=im;view=cv.resize(big,(400,400),interpolation=cv.INTER_AREA);canvas[y:y+200,180:580]=view[100:300,:,:]
  cv.putText(canvas,f"{r['split']} {r['filename']} RMS {per[i]['rms']:.3f}px",(5,y+207),0,.39,(0,0,0),1)
 cv.imwrite(str(fg/'reprojection_overlay_worst_and_holdout.png'),canvas)
 # Full 4x overlays without cropping saved individually.
 overlay_dir=fg/'reprojection';overlay_dir.mkdir(exist_ok=True)
 for i in worst:
  r=sel[i];im=cv.resize(cv.imread(r['path']),(640,640),interpolation=cv.INTER_NEAREST);c=np.array(r['corners']);p=c+delta[i]
  for q,z in zip(c,p):cv.circle(im,tuple(np.round(q*4).astype(int)),4,(0,210,0),1);cv.drawMarker(im,tuple(np.round(z*4).astype(int)),(0,0,255),cv.MARKER_CROSS,6,1)
  cv.imwrite(str(overlay_dir/(r['filename'])),im)
 # Known synthetic camera recovery verifies object point order, units and reprojection.
 rng=np.random.default_rng(703);kt=np.array([[95.,0,82],[0,96,81],[0,0,1]]);dt=np.array([-.08,0,0,0,0.]);imgs=[]
 for _ in range(30):imgs.append(cv.projectPoints(obj,rng.uniform(-.6,.6,3),np.array([rng.uniform(-.18,.03),rng.uniform(-.13,.03),rng.uniform(.4,1.4)]),kt,dt)[0])
 sr,sk,sd,_,_=cv.calibrateCamera([obj]*30,imgs,(160,160),None,None,flags=report['flags']);assert abs(sk-kt).max()<.01;assert abs(sd.ravel()-dt).max()<.001
 archive=np.load(rs/'camera_160x160.npz');assert np.allclose(archive['K'],K);assert np.allclose(archive['D'],D)
 for filename in ['camera_160x160.yaml','camera_info_ros2.yaml']:
  data=json.loads((rs/filename).read_text());assert np.allclose(np.array(data['camera_matrix']['data']).reshape(3,3),K);assert np.allclose(data['distortion_coefficients']['data'],D)
 # Quantify split/model sensitivity as warnings, not an excuse to tune using final validation.
 subsets=[s for s in report['subset_sensitivity'][:2] if 'K' in s];pp=np.array([np.array(s['K'])[:2,2] for s in subsets]);foc=np.array([[s['K'][0][0],s['K'][1][1]] for s in subsets]);pp_range=np.ptp(pp,axis=0);f_range=np.ptp(foc,axis=0)
 if max(pp_range)>3:report['warnings'].append('Temporal-half principal point range exceeds 3px; pose/board/exposure systematic effects remain')
 if diag['new_accepted']['n_z_ge_1_5m']==0:report['warnings'].append('No accepted new-session pose estimates at >=1.5m; long-distance accuracy unverified')
 audit=dict(integrity=integrity,new_metadata_hash_unchanged=True,verification='PASS',synthetic_K_max_error=float(abs(sk-kt).max()),synthetic_D_max_error=float(abs(sd.ravel()-dt).max()),split_guard_and_duplicates='PASS',positive_depth_all_selected=True,export_consistency='PASS',distributions=distributions,all_candidates_exploratory=diag,training_saturation_median=float(np.median([r['saturation'] for r in train])),temporal_half_principal_point_range_px=pp_range,temporal_half_focal_range_px=f_range,new_detection_counts=Counter(r['reason'] or 'accepted' for r in new),old_detection_counts=Counter(r['reason'] or 'accepted' for r in old),source_warning='No independent metric distance/angle truth; corner held-out validation still uses same physical board',originals_total_checked=sum(x['checked'] for x in integrity))
 dump(rp/'final_audit.json',audit);report['warnings']=list(dict.fromkeys(report['warnings']));report['audit']=audit;dump(rp/'calibration_report.json',report)
 # Inspect matched per-view effect without selecting a model on it.
 pv,pr,_=evaluate(val,obj,oldK,oldD);comparison=[dict(filename=r['filename'],previous_rms=p['rms'],new_rms=m['rms'],delta_new_minus_previous=m['rms']-p['rms']) for r,p,m in zip(val,pv,per[len(train):])];csvout(rp/'same_holdout_previous_vs_new.csv',comparison)
 fig,ax=plt.subplots(1,2,figsize=(12,5));ax[0].plot([r['previous_rms'] for r in comparison],'o-',label='previous K,D');ax[0].plot([r['new_rms'] for r in comparison],'s-',label='new K,D');ax[0].legend();ax[0].set(xlabel='Frozen new holdout view index',ylabel='RMS pixels');
 for session in sorted({r['session'] for r in candidate_rows}):
  rows=[r for r in candidate_rows if r['session']==session];ax[1].scatter([r['time_s'] for r in rows],[r['z_m'] for r in rows],s=8,label=session)
 ax[1].set(xlabel='Time within recording (s)',ylabel='Estimated board origin Z (m)');ax[1].legend();fig.tight_layout();fig.savefig(fg/'same_holdout_and_distances.png');plt.close(fig)
 print(json.dumps(audit,indent=2,default=lambda x:x.tolist()))
if __name__=='__main__':main()
