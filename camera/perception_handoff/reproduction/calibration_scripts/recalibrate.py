#!/usr/bin/env python3
"""Multi-session HM01B0 calibration with frozen final temporal holdout.
Uses only raw 160x160 coordinates; never uses inferred distances as ground truth.
"""
import argparse,csv,hashlib,json,os,sys,platform
from pathlib import Path
from collections import Counter
import cv2 as cv
import numpy as np
from calibration_base import dump,csvout,feature,fit,evaluate,rms,plt

SEED=16112026

def load_data(out,project):
 detection_source=out/'reports/new_detection_model_selection.json'
 if not detection_source.exists():detection_source=out/'reports/new_detection.json'
 new=json.loads(detection_source.read_text())
 metrics=list(csv.DictReader((project/'auto_calibration/run_02/reports/candidate_metrics.csv').open()))
 names={r['filename'] for r in metrics}
 old={r['filename']:r for r in map(json.loads,(project/'auto_calibration/run_02/reports/detection_cache.jsonl').read_text().splitlines())}
 old=[r for n,r in old.items() if n in names]
 for session,rows in [('2026-11-16-14-29-08',old),('2026-11-16-14-56-55',new)]:
  for r in rows:
   r['original_filename']=r['filename'];r['filename']=session+'__'+r['filename'];r['session']=session
   # Keep identical exploratory threshold to previous completed calibration.
   if r['detected']:
    reasons=[z for z in r['reason'].split(';') if z and z!='saturation']
    if r.get('saturation',1)>.65:reasons.append('saturation')
    r['reason']=';'.join(reasons)
 return old,new

def duplicates_to(pool,selected):
 if not pool:return np.array([],bool)
 if not selected:return np.zeros(len(pool),bool)
 a=np.array([r['corners'] for r in pool]);areas=np.array([r['area'] for r in pool]);dup=np.zeros(len(pool),bool)
 for r in selected:
  b=np.array(r['corners']);d=np.minimum(np.sqrt(np.mean(np.sum((a-b)**2,axis=2),axis=1)),np.sqrt(np.mean(np.sum((a-b[::-1])**2,axis=2),axis=1)))
  dup|=(d<2.5)&(abs(np.log(areas/r['area']))<.12)
 return dup

def select(pool,n,spacing=.8,exclude=()):
 pool=[r for r,d in zip(pool,duplicates_to(pool,exclude)) if not d]
 if not pool:return []
 f=np.array([feature(r) for r in pool]);q=np.array([r['quality'] for r in pool]);q/=q.max();available=np.ones(len(pool),bool);dist=np.full(len(pool),np.inf);chosen=[]
 for _ in range(n):
  score=q.copy() if not chosen else dist*(.6+.4*q);score[~available]=-np.inf;i=int(score.argmax())
  if not np.isfinite(score[i]) or (chosen and score[i]<.15):break
  r=pool[i];chosen.append(r);dist=np.minimum(dist,np.linalg.norm(f-f[i],axis=1));available&=~duplicates_to(pool,[r]);available&=np.array([not(x['session']==r['session'] and abs(x['time_s']-r['time_s'])<spacing) for x in pool]);available[i]=False
 return chosen

def physics(K,D,rows=None):
 D=np.asarray(D).ravel();f=np.array([K[0,0],K[1,1]]);pp=K[:2,2]
 corners=np.array([[0,0],[159,0],[159,159],[0,159]],np.float64)
 inv=cv.undistortPoints(corners[:,None],K,D).reshape(-1,2)
 radius=max(float(np.linalg.norm((corners-pp)/f,axis=1).max()),float(np.linalg.norm(inv,axis=1).max()))
 r=np.linspace(0,radius,400);der=1+3*D[0]*r**2+5*D[1]*r**4+7*D[4]*r**6
 plausible=bool(np.isfinite(K).all() and np.isfinite(D).all() and np.all((f>30)&(f<200)) and .8<f[0]/f[1]<1.25 and np.all((pp>30)&(pp<130)) and der.min()>0)
 return dict(plausible=plausible,minimum_radial_derivative=float(der.min()),tested_normalized_radius=radius)

def contact(rows,path):
 canvas=np.full((int(np.ceil(len(rows)/8))*188,1280,3),235,np.uint8)
 for i,r in enumerate(rows):
  im=cv.imread(r['path']);cv.drawChessboardCorners(im,(5,4),np.array(r['corners'],np.float32).reshape(-1,1,2),True);y=i//8*188;x=i%8*160;canvas[y:y+160,x:x+160]=im;cv.putText(canvas,f"{r['session'][-8:]} {r['time_s']:.1f}s",(x+1,y+177),0,.32,(0,0,0),1)
 if rows:cv.imwrite(str(path),canvas)

def multistart(rows,obj,flags,reference_K):
 trials=[];solutions=[]
 for name,initial in [('planar',None),('f60',np.array([[60.,0,79.5],[0,60,79.5],[0,0,1]])),('f84',np.array([[84.,0,79.5],[0,84,79.5],[0,0,1]])),('f110',np.array([[110.,0,79.5],[0,110,79.5],[0,0,1]])),('f140',np.array([[140.,0,70],[0,140,90],[0,0,1]])),('previous',reference_K.copy())]:
  try:
   result=cv.calibrateCamera([obj]*len(rows),[np.array(r['corners'],np.float32) for r in rows],(160,160),initial,None,flags=flags|(cv.CALIB_USE_INTRINSIC_GUESS if initial is not None else 0),criteria=(cv.TERM_CRITERIA_EPS|cv.TERM_CRITERIA_MAX_ITER,250,1e-11))
   rr,K,D,_,_=result;ph=physics(K,D);trials.append(dict(initial=name,rms=rr,K=K,D=D.ravel(),physics=ph));solutions.append(result)
  except cv.error as e:trials.append(dict(initial=name,error=str(e)));solutions.append(None)
 usable=[i for i,x in enumerate(trials) if x.get('physics',{}).get('plausible')]
 if not usable:usable=[i for i,s in enumerate(solutions) if s is not None]
 idx=min(usable,key=lambda i:trials[i]['rms']);return solutions[idx],trials

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,required=True);ap.add_argument('--bootstrap',type=int,default=60);a=ap.parse_args();out=a.out.resolve();project=Path.cwd();rp=out/'reports';fg=out/'figures';rs=out/'results';rs.mkdir(parents=True,exist_ok=True);cv.setNumThreads(2);rng=np.random.default_rng(SEED)
 if (rp/'calibration_report.json').exists():raise FileExistsError('Final report exists; preserve it and choose a new output')
 old,new=load_data(out,project);goodold=[r for r in old if r['detected'] and not r['reason']];goodnew=[r for r in new if r['detected'] and not r['reason']]
 inventory=json.loads((rp/'new_inventory.json').read_text());cutoff=inventory['duration_s']-90
 valpool=[r for r in goodnew if r['time_s']>=cutoff];val=select(valpool,20,spacing=2)
 newpool=[r for r in goodnew if r['time_s']<cutoff-3];oldpool=[r for r in goodold if r['time_s']<244.809235]
 newtrain=select(newpool,60,exclude=val);oldtrain=select(oldpool,20,exclude=val+newtrain)
 for r in newtrain+oldtrain:r['split']='train'
 for r in val:r['split']='validation'
 print('SELECTED new',len(newtrain),'old',len(oldtrain),'holdout',len(val),flush=True)
 dump(rp/'frozen_split.json',dict(holdout_start_s=cutoff,guard_s=3,min_validation_spacing_s=2,new_training=[r['filename'] for r in newtrain],old_training=[r['filename'] for r in oldtrain],validation=[r['filename'] for r in val],fixed_before_model_fitting=True))
 contact(newtrain+oldtrain,fg/'corners_train_before_calibration.png');contact(val,fg/'corners_holdout_before_calibration.png')
 assert len(newtrain)>=15,'Insufficient new training poses'
 obj=np.zeros((20,3),np.float32);obj[:,:2]=np.mgrid[0:5,0:4].T.reshape(-1,2)*.06
 models={'brown5':(0,5),'brown4':(cv.CALIB_FIX_K3,4),'radial2':(cv.CALIB_FIX_K3|cv.CALIB_ZERO_TANGENT_DIST,2),'radial1':(cv.CALIB_FIX_K2|cv.CALIB_FIX_K3|cv.CALIB_ZERO_TANGENT_DIST,1)}
 ordered=sorted(newtrain,key=lambda r:r['time_s']);folds=np.array_split(np.arange(len(ordered)),5);comparisons=[]
 for strategy in ['new_only','combined']:
  extra=oldtrain if strategy=='combined' else []
  for name,(flags,dof) in models.items():
   scores=[];details=[]
   for k,fold in enumerate(folds):
    check=[ordered[i] for i in fold];learn=[r for i,r in enumerate(ordered) if i not in fold and all(abs(r['time_s']-v['time_s'])>2 for v in check)]+extra
    f=fit(learn,obj,flags);vv,rr,_=evaluate(check,obj,f[1],f[2]);score=rms(rr.reshape(-1,2));scores.append(score);details.append(dict(fold=k,n_train=len(learn),n_check=len(check),rms=score,K=f[1],D=f[2].ravel(),physics=physics(f[1],f[2])))
   f=fit(newtrain+extra,obj,flags);row=dict(strategy=strategy,model=name,flags=flags,dof=dof,fold_rms=scores,cv_rms=float(np.sqrt(np.mean(np.array(scores)**2))),folds=details,full_train_rms=f[0],K=f[1],D=f[2].ravel(),physics=physics(f[1],f[2]));comparisons.append(row);dump(rp/'model_comparisons.json',comparisons);print('CV',strategy,name,row['cv_rms'],'fit',f[0],row['physics'],flush=True)
 feasible=[r for r in comparisons if r['physics']['plausible']];best=min(feasible or comparisons,key=lambda r:r['cv_rms']);eligible=[r for r in (feasible or comparisons) if r['cv_rms']<=best['cv_rms']+.01]
 # Prefer fewer free distortion terms; within a model use lower CV error.
 chosen=min(eligible,key=lambda r:(r['dof'],r['cv_rms']));train=newtrain+(oldtrain if chosen['strategy']=='combined' else []);flags=chosen['flags'];prior=json.loads((project/'auto_calibration/reports/calibration_report.json').read_text());oldK=np.array(prior['K']);oldD=np.array(prior['D'])
 initial,trials=multistart(train,obj,flags,oldK);trviews,trres,_=evaluate(train,obj,initial[1],initial[2]);ee=np.array([r['rms'] for r in trviews]);threshold=max(.8,float(np.median(ee)+4*1.4826*np.median(abs(ee-np.median(ee)))));bad=[i for i,e in enumerate(ee) if e>threshold];removed=[]
 if 0<len(bad)<=max(1,int(.05*len(train))) and len(train)-len(bad)>=40:
  removed=[dict(filename=train[i]['filename'],rms=float(ee[i]),threshold=threshold,reason='training_only_robust_outlier') for i in bad];train=[r for i,r in enumerate(train) if i not in bad];final,second=multistart(train,obj,flags,oldK)
 else:final=initial;second=[]
 trr,K,D,_,_=final;D=D.ravel();dump(rp/'fit_frozen_before_holdout.json',dict(strategy=chosen['strategy'],model=chosen['model'],flags=flags,K=K,D=D,train=[r['filename'] for r in train],holdout_used_to_select=False))
 print('FROZEN',chosen['strategy'],chosen['model'],'RMS',trr,'K',K,'D',D,flush=True)
 trviews,trres,trposes=evaluate(train,obj,K,D);vviews,vres,vposes=evaluate(val,obj,K,D) if val else ([],np.empty((0,20,2)),[])
 vr=rms(vres.reshape(-1,2)) if val else None
 prevval,prevres,_=evaluate(val,obj,oldK,oldD) if val else ([],np.empty((0,20,2)),[])
 zero_views,zero_res,_=evaluate(val,obj,K,np.zeros(5)) if val else ([],np.empty((0,20,2)),[])
 # New-session blocked bootstrap respects contiguous observations; old session separate blocks.
 groups=sorted({(r['session'],int(r['time_s']//10)) for r in train});boot=[];failures=[]
 for i in range(a.bootstrap):
  picks=rng.integers(0,len(groups),len(groups));sample=[r for ix in picks for r in train if (r['session'],int(r['time_s']//10))==groups[ix]]
  try:
   f=fit(sample,obj,flags);boot.append(np.r_[f[1][0,0],f[1][1,1],f[1][0,2],f[1][1,2],f[2].ravel()]);failures.append(not physics(f[1],f[2])['plausible'])
  except cv.error:failures.append(True)
  if (i+1)%10==0:print('BOOTSTRAP',i+1,flush=True)
 boot=np.array(boot);np.save(rs/'bootstrap_parameters.npy',boot)
 subsets=[]
 for label,subset in [('time_early',sorted(train,key=lambda r:(r['session'],r['time_s']))[:len(train)//2]),('time_late',sorted(train,key=lambda r:(r['session'],r['time_s']))[len(train)//2:]),('less_clipped',[r for r in train if r['saturation']<.35])]:
  if len(subset)<12:subsets.append(dict(label=label,n=len(subset),status='insufficient'));continue
  f=fit(subset,obj,flags);subsets.append(dict(label=label,n=len(subset),rms=f[0],K=f[1],D=f[2].ravel(),physics=physics(f[1],f[2])))
 for i in range(15):
  ix=rng.choice(len(train),max(15,int(.75*len(train))),replace=False);subset=[train[j] for j in ix];f=fit(subset,obj,flags);subsets.append(dict(label=f'random75_{i:02}',n=len(subset),rms=f[0],K=f[1],D=f[2].ravel(),physics=physics(f[1],f[2])))
 stable=dict(names=['fx','fy','cx','cy','k1','k2','p1','p2','k3'],n=len(boot),std=boot.std(0),percentile_2_5=np.percentile(boot,2.5,axis=0),percentile_97_5=np.percentile(boot,97.5,axis=0),nonphysical_or_failed_trials=sum(failures),method='10-second blocks within session; conditional on fixed model and target geometry')
 # Per-corner held-out reprojection: fit board pose with 10 corners, score other 10.
 # This is stricter than using all corners to estimate pose, still not metric truth.
 checker=(np.indices((4,5)).sum(0)%2).ravel();cross=[]
 for r in val:
  c=np.array(r['corners'],np.float32)
  for parity in [0,1]:
   aidx=checker==parity;bidx=~aidx;ok,rv,tv=cv.solvePnP(obj[aidx],c[aidx],K,D);pred=cv.projectPoints(obj[bidx],rv,tv,K,D)[0].reshape(-1,2);cross.append(dict(filename=r['filename'],fit_corner_parity=parity,test_corners=10,rms=rms(pred-c[bidx])))
 csvout(rp/'holdout_unfitted_corner_errors.csv',cross)
 selected=train+val;csvout(rp/'selected_frames.csv',[{k:v for k,v in r.items() if k not in ['corners','outer']} for r in selected]);csvout(rp/'per_view_errors.csv',[{**r,'session':r['filename'].split('__')[0]} for r in trviews+vviews]);csvout(rp/'outlier_removals.csv',removed)
 allrows=old+new;selectednames={r['filename'] for r in selected};rejects=[]
 for r in allrows:
  reason=r['reason'] if r['reason'] else ('selected' if r['filename'] in selectednames else 'valid_not_selected_or_split_guard_or_similarity')
  rejects.append(dict(session=r['session'],filename=r['filename'],time_s=r['time_s'],detected=r['detected'],reason=reason))
 csvout(rp/'candidate_decisions.csv',rejects);dump(rp/'selected_corners.json',selected)
 for r in selected:
  folder=out/'selected'/r['split'];folder.mkdir(parents=True,exist_ok=True);p=folder/r['filename'];
  if not p.exists():p.symlink_to(Path(r['path']))
 contact(train,fg/'corner_detection_train.png');contact(val,fg/'corner_detection_validation.png')
 ca=np.concatenate([np.array(r['corners']) for r in train]);cov=float(cv.contourArea(cv.convexHull(ca.astype(np.float32)))/25600);nk,roi=cv.getOptimalNewCameraMatrix(K,D,(160,160),1,(160,160));mx,my=cv.initUndistortRectifyMap(K,D,None,nk,(160,160),cv.CV_32FC1);mapfrac=float(((mx>=0)&(mx<=159)&(my>=0)&(my<=159)).mean());ph=physics(K,D)
 warnings=[]
 if np.median([r['saturation'] for r in train])>.2:warnings.append('White-square saturation remains; localization bias not captured by bootstrap')
 if len(val)<10:warnings.append('Fewer than 10 distinct held-out board poses at >=2 second separation')
 if len({int(r['time_s']//10) for r in val})<3:warnings.append('Limited temporal independence of final holdout')
 if not ph['plausible']:warnings.append('Nonphysical/invertibility warning for final full-field camera model')
 if sum(failures):warnings.append('Some bootstrap fits fail full-field physical plausibility')
 if np.max(stable['std'][:2]/np.array([K[0,0],K[1,1]]))>.05:warnings.append('Focal uncertainty exceeds 5 percent')
 if cov<.6:warnings.append('Training corner hull covers less than 60 percent of image')
 warnings.append('No independently measured distances/angles; no camera-to-body calibration')
 report=dict(status='PROVISIONAL_RECAPTURE_AND_METRIC_VALIDATION_REQUIRED',K=K,D=D,distortion_order=['k1','k2','p1','p2','k3'],image_size=[160,160],square_mm=60,strategy=chosen['strategy'],model=chosen['model'],flags=flags,model_selection='5 contiguous new-training time folds, same targets for new-only and pooled fits; simplest physically plausible model within 0.01px CV RMS of best',train_count=len(train),train_by_session=Counter(r['session'] for r in train),validation_count=len(val),training_rms_px=trr,validation_rms_px=vr,previous_KD_same_new_holdout_rms_px=rms(prevres.reshape(-1,2)) if val else None,zero_D_same_new_holdout_rms_px=rms(zero_res.reshape(-1,2)) if val else None,holdout_unfitted_corner_rms_px=float(np.sqrt(np.mean([r['rms']**2 for r in cross]))) if cross else None,holdout_time_range_s=[min(r['time_s'] for r in val),max(r['time_s'] for r in val)] if val else None,holdout_reserved_start_s=cutoff,stability=stable,initialization_trials=trials,post_outlier_trials=second,outliers=removed,outlier_threshold=threshold,training_rms_before_removal=initial[0],subset_sensitivity=subsets,model_comparisons=comparisons,corner_hull_fraction=cov,corner_bounds_px=[ca.min(0),ca.max(0)],estimated_train_z_range_m=[min(r['z_m'] for r in trviews),max(r['z_m'] for r in trviews)],estimated_train_tilt_range_deg=[min(r['tilt_deg'] for r in trviews),max(r['tilt_deg'] for r in trviews)],physics=ph,new_K_alpha1=nk,roi_alpha1=roi,remap_valid_fraction=mapfrac,warnings=warnings,user_confirmed_settings='Exposure/gain unchanged; distances approximate, not independently measured',seed=SEED)
 dump(rp/'calibration_report.json',report)
 camera=dict(camera_name='aideck_hm01b0_160',image_width=160,image_height=160,distortion_model='plumb_bob',camera_matrix=dict(rows=3,cols=3,data=K.ravel().tolist()),distortion_coefficients=dict(rows=1,cols=5,data=D.tolist()),rectification_matrix=dict(rows=3,cols=3,data=np.eye(3).ravel().tolist()),projection_matrix=dict(rows=3,cols=4,data=np.c_[K,np.zeros(3)].ravel().tolist()))
 dump(rs/'camera_info_ros2.yaml',camera);dump(rs/'camera_160x160.yaml',{**camera,'K':K,'D':D,'status':report['status'],'model':chosen['model'],'training_rms_px':trr,'validation_rms_px':vr});np.savez(rs/'camera_160x160.npz',K=K,D=D,new_K=nk,roi=roi,map_x=mx,map_y=my,image_size=[160,160],square_mm=60)
 dump(rp/'environment.json',dict(python=sys.version,executable=sys.executable,opencv=cv.__version__,numpy=np.__version__,platform=platform.platform(),seed=SEED,scripts_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in Path(__file__).resolve().parent.glob('*.py')}))
 # Visualization at full resolution; only layout changes, never detection coordinates.
 panels=[]
 for r in train[::max(1,len(train)//6)][:6]+val[:4]:
  im=cv.imread(r['path'],0);panels.append(np.concatenate([im,cv.undistort(im,oldK,oldD,None,K),cv.undistort(im,K,D,None,K),cv.remap(im,mx,my,cv.INTER_LINEAR)],axis=1))
 cv.imwrite(str(fg/'original_previous_new_sameK_new_alpha1.png'),np.concatenate(panels))
 fig,axs=plt.subplots(2,3,figsize=(16,10))
 for rows,label,col in [(train,'train','tab:blue'),(val,'new holdout','tab:orange')]:
  axs[0,0].scatter([r['center_x'] for r in rows],[r['center_y'] for r in rows],s=[r['area']*1500 for r in rows],alpha=.5,label=label,c=col)
 axs[0,0].set(xlim=(0,160),ylim=(160,0),title='Board centers; size = corner area');axs[0,0].legend();axs[0,1].hist(np.linalg.norm(trres,axis=2).ravel(),30,alpha=.6,label='train')
 if len(val):axs[0,1].hist(np.linalg.norm(vres,axis=2).ravel(),20,alpha=.6,label='holdout')
 axs[0,1].legend();axs[0,1].set_xlabel('Reprojection residual px');axs[0,2].quiver(ca[:,0],ca[:,1],trres.reshape(-1,2)[:,0],trres.reshape(-1,2)[:,1],angles='xy',scale_units='xy',scale=.1);axs[0,2].set(xlim=(0,160),ylim=(160,0),title='Training residual vectors x10')
 axs[1,0].scatter([r['z_m'] for r in trviews],[r['tilt_deg'] for r in trviews],c=[r['rms'] for r in trviews]);axs[1,0].set(xlabel='Estimated board Z (m)',ylabel='Tilt (degrees)');axs[1,1].hist([r['saturation'] for r in train],15);axs[1,1].set_xlabel('Board clipped-pixel fraction');axs[1,2].boxplot(boot[:,:4],tick_labels=['fx','fy','cx','cy']);axs[1,2].set_ylabel('Bootstrap pixels');fig.tight_layout();fig.savefig(fg/'calibration_diagnostics.png');plt.close(fig)
 print('COMPLETE',report['status'],'holdout',vr,'previous same holdout',report['previous_KD_same_new_holdout_rms_px'],flush=True)
if __name__=='__main__':main()
