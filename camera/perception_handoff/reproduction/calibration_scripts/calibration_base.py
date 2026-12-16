#!/usr/bin/env python3
"""Read-only HM01B0 dataset calibration; resumable detection, isolated holdout."""
import argparse, csv, hashlib, json, os, sys, platform
from pathlib import Path
from collections import Counter
os.environ.setdefault('MPLCONFIGDIR','/tmp/hm01b0-mpl')
import cv2 as cv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def dump(p,v):
    p.write_text(json.dumps(v,indent=2,ensure_ascii=False,default=lambda a:a.tolist() if isinstance(a,np.ndarray) else a.item()))
def csvout(p,rows):
    if not rows: return
    keys=list(dict.fromkeys(k for r in rows for k in r))
    with p.open('w',newline='') as f:
        w=csv.DictWriter(f,keys);w.writeheader();w.writerows(rows)
def rms(v): return float(np.sqrt(np.mean(np.sum(np.asarray(v)**2,axis=-1))))
def canonical(c):
    c=np.asarray(c,np.float32).reshape(20,2)
    return c[::-1].copy() if tuple(c[0])>tuple(c[-1]) else c

def detect(path):
    im=cv.imread(str(path),cv.IMREAD_UNCHANGED)
    rec={'detected':False,'reason':'corners_not_found'}
    ok,c=cv.findChessboardCornersSB(im,(5,4),cv.CALIB_CB_NORMALIZE_IMAGE|cv.CALIB_CB_EXHAUSTIVE|cv.CALIB_CB_ACCURACY)
    rec['method']='SB'
    if not ok:
        ok,c=cv.findChessboardCorners(im,(5,4),cv.CALIB_CB_ADAPTIVE_THRESH|cv.CALIB_CB_NORMALIZE_IMAGE)
        rec['method']='classic_subpix'
        if ok: c=cv.cornerSubPix(im,c,(3,3),(-1,-1),(cv.TERM_CRITERIA_EPS|cv.TERM_CRITERIA_MAX_ITER,40,.001))
    if not ok:return rec
    c=canonical(c);grid=c.reshape(4,5,2);rec['detected']=True;rec['corners']=c.tolist()
    lengths=np.r_[np.linalg.norm(np.diff(grid,axis=0),axis=2).ravel(),np.linalg.norm(np.diff(grid,axis=1),axis=2).ravel()]
    obj=np.mgrid[0:5,0:4].T.reshape(-1,2).astype(np.float32)
    H,_=cv.findHomography(obj,c,0)
    if H is None:rec['reason']='degenerate_grid';return rec
    proj=cv.perspectiveTransform(obj[None],H)[0]
    # Extrapolate the actual outside boundary (one square beyond inner corners).
    outer=cv.perspectiveTransform(np.array([[[-1,-1],[5,-1],[5,4],[-1,4]]],np.float32),H)[0]
    mask=np.zeros(im.shape,np.uint8);cv.fillConvexPoly(mask,cv.convexHull(c).astype(np.int32),255)
    vals=im[mask>0]
    contrast=float(np.percentile(vals,90)-np.percentile(vals,10))
    sharp=float(cv.Laplacian(im,cv.CV_64F)[mask>0].var())
    area=float(cv.contourArea(cv.convexHull(c))/25600)
    # A second detector is a quality diagnostic, not an independent observation.
    classic,q=cv.findChessboardCorners(im,(5,4),cv.CALIB_CB_ADAPTIVE_THRESH|cv.CALIB_CB_NORMALIZE_IMAGE)
    agreement=None
    if classic:
        q=cv.cornerSubPix(im,q,(2,2),(-1,-1),(cv.TERM_CRITERIA_EPS|cv.TERM_CRITERIA_MAX_ITER,30,.001)).reshape(20,2)
        agreement=min(rms(q-c),rms(q[::-1]-c))
    rec.update(center_x=float(c[:,0].mean()),center_y=float(c[:,1].mean()),area=area,sharpness=sharp,contrast=contrast,
        saturation=float(np.mean((vals<=1)|(vals>=254))),mean=float(vals.mean()),spacing_min=float(lengths.min()),
        homography_rms=rms(proj-c),agreement=agreement,outer=outer.tolist(),
        roll_deg=float(np.degrees(np.arctan2(*(grid[0,-1]-grid[0,0])[::-1]))),
        perspective_x=float(np.linalg.norm(grid[0,-1]-grid[0,0])/np.linalg.norm(grid[-1,-1]-grid[-1,0])),
        perspective_y=float(np.linalg.norm(grid[-1,0]-grid[0,0])/np.linalg.norm(grid[-1,-1]-grid[0,-1])))
    reasons=[]
    if lengths.min()<3:reasons.append('too_small_spacing')
    if np.any(outer<1) or np.any(outer>158):reasons.append('outer_board_clipped_or_too_close_to_border')
    if contrast<35:reasons.append('low_contrast')
    if sharp<60:reasons.append('blur_low_laplacian')
    if rec['saturation']>.65:reasons.append('saturation')
    if rec['mean']<15 or rec['mean']>240:reasons.append('exposure')
    if rec['homography_rms']>1.5:reasons.append('inconsistent_grid')
    if agreement is not None and agreement>1:reasons.append('detector_disagreement')
    rec['reason']=';'.join(reasons)
    rec['quality']=float(np.log1p(sharp)*min(contrast/100,1)/(1+rec['homography_rms']))
    return rec

def feature(r):
    c=np.array(r['corners']);c-=c.mean(0);c/=max(np.sqrt(r['area']*25600),1)
    return np.r_[r['center_x']/40,r['center_y']/40,np.log(r['area'])/0.5,c.ravel()*1.5]
def near(a,b):
    ca=np.array(a['corners']);cb=np.array(b['corners'])
    d=min(rms(ca-cb),rms(ca-cb[::-1]))
    return d<2.5 and abs(np.log(a['area']/b['area']))<.12

def select(pool,n,exclude=()):
    pool=[r for r in pool if not any(near(r,b) for b in exclude)]
    if not pool:return []
    f=np.array([feature(r) for r in pool]);quality=np.array([r['quality'] for r in pool]);quality/=quality.max()
    chosen=[int(np.argmax(quality))]
    while len(chosen)<n:
        dist=np.min(np.linalg.norm(f[:,None]-f[chosen][None],axis=2),axis=1)
        scores=dist*(.65+.35*quality);scores[chosen]=-1
        idx=int(scores.argmax())
        if scores[idx]<.15:break
        if any(near(pool[idx],pool[j]) for j in chosen):f[idx]=f[chosen[np.argmin(np.linalg.norm(f[chosen]-f[idx],axis=1))]];scores[idx]=-1
        else:chosen.append(idx)
        # Explicit removal avoids loops when near-duplicate geometry differs in descriptor.
        for j,r in enumerate(pool):
            if j not in chosen and any(near(r,pool[k]) for k in chosen):f[j]=f[chosen[0]]
    return [pool[i] for i in chosen]

def fit(rows,obj,flags):
    return cv.calibrateCamera([obj]*len(rows),[np.array(r['corners'],np.float32) for r in rows],(160,160),None,None,flags=flags,
        criteria=(cv.TERM_CRITERIA_EPS|cv.TERM_CRITERIA_MAX_ITER,150,1e-10))
def evaluate(rows,obj,K,D):
    out=[];res=[];poses=[]
    for r in rows:
        c=np.array(r['corners'],np.float32)
        ok,rv,tv=cv.solvePnP(obj,c,K,D,flags=cv.SOLVEPNP_ITERATIVE)
        if not ok:raise RuntimeError('PnP failure '+r['filename'])
        p=cv.projectPoints(obj,rv,tv,K,D)[0].reshape(-1,2);delta=p-c;e=np.linalg.norm(delta,axis=1)
        R=cv.Rodrigues(rv)[0];tilt=float(np.degrees(np.arccos(np.clip(abs(R[2,2]),0,1))))
        out.append(dict(filename=r['filename'],split=r.get('split','internal'),rms=rms(delta),median=float(np.median(e)),p95=float(np.percentile(e,95)),maximum=float(e.max()),z_m=float(tv[2,0]),distance_to_first_corner_m=float(np.linalg.norm(tv)),tilt_deg=tilt,center_x=r['center_x'],center_y=r['center_y'],area=r['area'],time_s=r['time_s'],rvec=rv.ravel().tolist(),tvec=tv.ravel().tolist()))
        res.append(delta);poses.append((rv,tv))
    return out,np.array(res),poses

def sheet(rows,root,path,overlay=True):
    rows=rows[:48];canvas=np.full((int(np.ceil(len(rows)/8))*190,8*160,3),235,np.uint8)
    for i,r in enumerate(rows):
        im=cv.imread(str(root/r['filename']));
        if overlay and r.get('detected'):cv.drawChessboardCorners(im,(5,4),np.array(r['corners'],np.float32).reshape(-1,1,2),True)
        y=(i//8)*190;x=(i%8)*160;canvas[y:y+160,x:x+160]=im
        cv.putText(canvas,r['filename'],(x+2,y+173),cv.FONT_HERSHEY_SIMPLEX,.36,(0,0,0),1)
    if rows:cv.imwrite(str(path),canvas)

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--input',type=Path,required=True);ap.add_argument('--output',type=Path,default=Path('auto_calibration'));ap.add_argument('--square-mm',type=float,default=60);ap.add_argument('--interval',type=float,default=.4);ap.add_argument('--bootstrap',type=int,default=30);ap.add_argument('--seed',type=int,default=160);a=ap.parse_args()
    cv.setNumThreads(2);rng=np.random.default_rng(a.seed);out=a.output.resolve();root=a.input.resolve()/'camera_raw'
    for d in ['reports','figures','results','selected/train','selected/validation']: (out/d).mkdir(parents=True,exist_ok=True)
    rp=out/'reports';fg=out/'figures';rs=out/'results'
    if (rp/'calibration_report.json').exists():raise FileExistsError('Completed output exists; choose a new --output directory')
    meta=list(csv.DictReader((root.parent/'metadata.csv').open()));md={r['filename']:r for r in meta}
    files=sorted(root.glob('*.png'));assert files,'No input images'
    ts=np.array([int(md[p.name]['frame_gap8_timestamp']) for p in files],np.int64);times=(ts-ts[0])/1e6
    assert np.all(np.diff(times)>0),'Nonmonotonic timestamps: resolve before sampling'
    cutoff=float(times[-1]-20);print('Inventory',len(files),'duration',times[-1],'holdout starts',cutoff,flush=True)
    inventory=[];hashes={};valid=[]
    for i,p in enumerate(files):
        im=cv.imread(str(p),cv.IMREAD_UNCHANGED);sha=hashlib.sha256(p.read_bytes()).hexdigest();stat=p.stat()
        reason='' if im is not None and im.shape==(160,160) and im.dtype==np.uint8 else 'invalid_format'
        duplicate=hashes.get(sha,'');hashes.setdefault(sha,p.name)
        r=dict(filename=p.name,path=str(p),size_bytes=stat.st_size,mtime_ns=stat.st_mtime_ns,sha256=sha,time_s=float(times[i]),frame_id=md[p.name]['frame_id'],valid=not reason,reason=reason,duplicate_of=duplicate)
        inventory.append(r)
        if not reason and not duplicate:valid.append(r)
    csvout(rp/'all_images.csv',inventory)
    dt=np.diff(times);ids=np.array([int(md[p.name]['frame_id']) for p in files]);idstep=(np.diff(ids)%256)
    dump(rp/'dataset_inventory.json',dict(total=len(files),valid=sum(r['valid'] for r in inventory),exact_duplicate_files=sum(bool(r['duplicate_of']) for r in inventory),duration_s=times[-1],observed_average_fps=(len(files)-1)/times[-1],median_interval_s=np.median(dt),interval_percentiles_s=np.percentile(dt,[0,50,95,99,100]),timestamp_reversals=int(sum(dt<=0)),frame_id_range=[int(ids.min()),int(ids.max())],frame_id_modulo256_gap_estimate=int(np.maximum(idstep-1,0).sum()),metadata_rows=len(meta),metadata_columns=list(meta[0]),missing_metadata_images=sorted(set(md)-{p.name for p in files}),timestamp_unit_evidence='cpx/streamer.py: GAP end-of-frame timestamp [usec]',input=str(root.parent)))
    dump(rp/'environment.json',dict(python=sys.version,executable=sys.executable,opencv=cv.__version__,numpy=np.__version__,matplotlib=matplotlib.__version__,platform=platform.platform(),seed=a.seed,arguments={k:str(v) if isinstance(v,Path) else v for k,v in vars(a).items()},square_mm_source='User confirmed 6 cm x 6 cm',sensor='HM01B0 HALF 162x162 cropped 1px each side; stored 160x160 unchanged; orientation already applied'))
    cachepath=rp/'detection_cache.jsonl';cache={}
    if cachepath.exists():
        for line in cachepath.read_text().splitlines():
            try:r=json.loads(line);cache[(r['filename'],r['sha256'])]=r
            except json.JSONDecodeError:pass
    tested={};stages=[]
    for interval in [a.interval,.1,0.0]:
        last=-1e9;stage=[]
        for r in valid:
            if r['time_s']-last<interval-1e-6:continue
            last=r['time_s'];key=(r['filename'],r['sha256'])
            if r['filename'] in tested:continue
            if key not in cache:
                v={**r,**detect(root/r['filename'])};cache[key]=v
                with cachepath.open('a') as f:f.write(json.dumps(v)+'\n')
            v=cache[key].copy()
            if v.get('detected'):
                reasons=[z for z in v['reason'].split(';') if z and z!='saturation']
                if v['saturation']>.65:reasons.append('saturation')
                v['reason']=';'.join(reasons)
            tested[r['filename']]=v;stage.append(r['filename'])
            if len(tested)%100==0:print('Detected/tested',sum(x['detected'] for x in tested.values()),len(tested),flush=True)
        good=[r for r in tested.values() if r['detected'] and not r['reason']]
        trainpool=[r for r in good if r['time_s']<cutoff-2];valpool=[r for r in good if r['time_s']>=cutoff]
        train=select(trainpool,70);val=select(valpool,20,train)
        stages.append(dict(interval=interval,new_tested=len(stage),accepted=len(good),train=len(train),validation=len(val)))
        print('Selection',stages[-1],flush=True)
        if len(train)>=40 and len(val)>=10:break
    for r in train:r['split']='train'
    for r in val:r['split']='validation'
    selected=train+val;selectednames={r['filename'] for r in selected}
    # Preserve reasons for every file including unsampled and valid but redundant frames.
    rejects=[]
    for r in inventory:
        if r['filename'] in selectednames:continue
        d=tested.get(r['filename'])
        reason=r['reason'] or ('exact_duplicate' if r['duplicate_of'] else 'not_sampled')
        if d:reason=d['reason'] or ('temporal_guard' if cutoff-2<=r['time_s']<cutoff else 'redundant_or_selection_capacity_or_holdout_similarity')
        rejects.append(dict(filename=r['filename'],time_s=r['time_s'],reason=reason))
    csvout(rp/'reject_reasons.csv',rejects);csvout(rp/'rejected_frames.csv',rejects)
    csvout(rp/'candidate_metrics.csv',[{k:v for k,v in r.items() if k not in ['corners','outer']} for r in tested.values()])
    dump(rp/'detection_stats.json',dict(tested=len(tested),detected=sum(r['detected'] for r in tested.values()),accepted=len(good),stages=stages,rejection_counts=Counter(r['reason'] for r in rejects),thresholds=dict(min_spacing=3,min_contrast=35,min_laplacian_variance=60,max_saturation=.65,max_homography_rms=1.5,max_detector_disagreement=1,outer_board_margin_px=1),holdout_start_s=cutoff,guard_s=2))
    sheet(train,root,fg/'corner_detection_train.png');sheet(val,root,fg/'corner_detection_validation.png')
    sheet([tested[r['filename']] for r in rejects if r['filename'] in tested][:48],root,fg/'rejected_examples.png',False)
    plt.figure(figsize=(7,6))
    for rows,label,color in [(good,'candidates','lightgray'),(train,'train','blue'),(val,'holdout','orange')]:
        if rows:plt.scatter([r['center_x'] for r in rows],[r['center_y'] for r in rows],s=[r['area']*900 for r in rows],label=label,c=color,alpha=.5)
    plt.xlim(0,160);plt.ylim(160,0);plt.legend();plt.grid();plt.title('Before calibration: board centers and area');plt.savefig(fg/'selection_distribution.png');plt.close()
    if len(train)<10:
        dump(rp/'calibration_report.json',dict(status='INSUFFICIENT_DATA',train_count=len(train),validation_count=len(val)));raise RuntimeError('Too few distinct training observations')
    obj=np.zeros((20,3),np.float32);obj[:,:2]=np.mgrid[0:5,0:4].T.reshape(-1,2)*a.square_mm/1000
    # Training-only contiguous time folds, including a one-second exclusion zone.
    ordered=sorted(train,key=lambda r:r['time_s']);folds=np.array_split(np.arange(len(ordered)),3)
    models={'brown5':0,'brown4_k3_fixed':cv.CALIB_FIX_K3,'radial2_tangential_fixed':cv.CALIB_FIX_K3|cv.CALIB_ZERO_TANGENT_DIST}
    comparisons=[]
    for name,flags in models.items():
        scores=[]
        for fold in folds:
            check=[ordered[i] for i in fold];learn=[r for i,r in enumerate(ordered) if i not in fold and all(abs(r['time_s']-v['time_s'])>1 for v in check)]
            fitres=fit(learn,obj,flags);_,rr,_=evaluate(check,obj,fitres[1],fitres[2]);scores.append(rms(rr.reshape(-1,2)))
        full=fit(train,obj,flags)
        comparisons.append(dict(model=name,flags=flags,internal_fold_rms=scores,internal_mean=float(np.mean(scores)),training_rms=full[0],K=full[1],D=full[2].ravel()))
        print('Model',name,'internal',scores,'fit',full[0],flush=True)
    best=min(comparisons,key=lambda r:r['internal_mean']);eligible=[r for r in comparisons if r['internal_mean']<=best['internal_mean']+.015]
    chosen=eligible[-1];flags=chosen['flags'];before=fit(train,obj,flags);initialviews,_,_=evaluate(train,obj,before[1],before[2]);errors=np.array([r['rms'] for r in initialviews]);threshold=max(.8,float(np.median(errors)+3.5*1.4826*np.median(abs(errors-np.median(errors)))))
    outliers=[i for i,e in enumerate(errors) if e>threshold];outlierlog=[]
    if 0<len(outliers)<=max(1,int(.1*len(train))) and len(train)-len(outliers)>=40:
        for i in outliers:outlierlog.append(dict(filename=train[i]['filename'],reason='training_RMS_above_robust_threshold',rms=float(errors[i]),threshold=threshold))
        train=[r for i,r in enumerate(train) if i not in outliers]
    final=fit(train,obj,flags);fitrms,K,D,rvs,tvs=final;D=D.ravel()
    print('Final K',K,'D',D,'RMS',fitrms,flush=True)
    trainviews,trres,poses=evaluate(train,obj,K,D);valviews,vres,_=evaluate(val,obj,K,D) if val else ([],np.empty((0,20,2)),[])
    boot=[]
    # Time-group resampling, preserving correlation within five-second blocks.
    groups={int(r['time_s']//5) for r in train}
    for j in range(a.bootstrap):
        gs=rng.choice(sorted(groups),len(groups),replace=True);sample=[r for g in gs for r in train if int(r['time_s']//5)==g]
        try:
            rr,kk,dd,_,_=fit(sample,obj,flags);boot.append(np.r_[kk[0,0],kk[1,1],kk[0,2],kk[1,2],dd.ravel()])
        except cv.error:pass
        if (j+1)%10==0:print('Bootstrap',j+1,flush=True)
    boot=np.array(boot);np.save(rs/'bootstrap_parameters.npy',boot)
    stability=dict(parameter_names=['fx','fy','cx','cy','k1','k2','p1','p2','k3'],successful=len(boot),std=np.std(boot,axis=0),percentile_2_5=np.percentile(boot,2.5,axis=0),percentile_97_5=np.percentile(boot,97.5,axis=0),method='resample 5-second training blocks; conditional on selected model and board geometry')
    # Full-image inverse-map diagnostics plus forward radial monotonicity.
    nk,roi=cv.getOptimalNewCameraMatrix(K,D,(160,160),1,(160,160));mx,my=cv.initUndistortRectifyMap(K,D,None,nk,(160,160),cv.CV_32FC1)
    pix=np.array([[0,0],[159,0],[159,159],[0,159]],np.float64);radmax=np.linalg.norm((pix-K[:2,2])/np.array([K[0,0],K[1,1]]),axis=1).max();rad=np.linspace(0,radmax,300);k1,k2,p1,p2,k3=D;scale=1+k1*rad**2+k2*rad**4+k3*rad**6;deriv=1+3*k1*rad**2+5*k2*rad**4+7*k3*rad**6
    validmap=(mx>=0)&(mx<=159)&(my>=0)&(my<=159)
    cornerall=np.concatenate([np.array(r['corners']) for r in train]);hullarea=cv.contourArea(cv.convexHull(cornerall.astype(np.float32)))/25600
    warnings=[]
    if np.median([r['saturation'] for r in train])>.2:warnings.append('White squares extensively clipped: saturation-related localization bias not excluded; lower-exposure recapture required')
    if len(train)<40:warnings.append('Fewer than 40 diverse training frames')
    if len(val)<10:warnings.append('Fewer than 10 independent final-20-second validation frames')
    if min(K[0,0],K[1,1])<=0 or not(.75<K[0,0]/K[1,1]<1.33):warnings.append('Implausible focal lengths/aspect ratio')
    if np.any(K[:2,2]<30) or np.any(K[:2,2]>130):warnings.append('Principal point far from image center')
    if np.any(deriv<=0):warnings.append('Radial mapping folds inside full-image radius; unsafe full-field correction')
    if np.max(np.std(boot[:,:2],axis=0)/np.array([K[0,0],K[1,1]]))>.05:warnings.append('Focal length bootstrap standard deviation exceeds 5 percent')
    if np.max(np.std(boot[:,2:4],axis=0))>3:warnings.append('Principal point bootstrap standard deviation exceeds 3 pixels')
    if hullarea<.5:warnings.append('Less than half image covered by training corner convex hull; edge extrapolation uncertain')
    if fitrms>.5:warnings.append('Training RMS above 0.5px reference')
    vrms=rms(vres.reshape(-1,2)) if len(val) else None
    if vrms is not None and vrms>.5:warnings.append('Holdout RMS above 0.5px reference')
    status='PROVISIONAL_RECAPTURE_RECOMMENDED' if warnings else 'INTERNALLY_VALIDATED_EXTERNAL_DISTANCE_TEST_REQUIRED'
    selected=train+val;csvout(rp/'selected_frames.csv',[{k:v for k,v in r.items() if k not in ['corners','outer']} for r in selected]);csvout(rp/'per_view_errors.csv',trainviews+valviews)
    for r in selected:
        link=out/'selected'/r['split']/r['filename']
        if not link.exists():link.symlink_to(root/r['filename'])
    csvout(rp/'outlier_removals.csv',outlierlog)
    report=dict(status=status,K=K,D=D,distortion_order=['k1','k2','p1','p2','k3'],image_size=[160,160],square_mm=a.square_mm,train_count=len(train),validation_count=len(val),training_rms_px=fitrms,holdout_rms_px=vrms,model=chosen['model'],model_selection='3 contiguous training-only folds; simplest model within 0.015 px of best mean',model_comparisons=comparisons,stability=stability,outlier_threshold=threshold,outlier_removals=outlierlog,training_rms_before=before[0],warnings=warnings,corner_hull_image_fraction=hullarea,corner_bounds=[cornerall.min(0),cornerall.max(0)],estimated_train_z_range_m=[min(r['z_m'] for r in trainviews),max(r['z_m'] for r in trainviews)],estimated_tilt_range_deg=[min(r['tilt_deg'] for r in trainviews),max(r['tilt_deg'] for r in trainviews)],new_K_alpha1=nk,roi_alpha1=roi,valid_remap_fraction=float(validmap.mean()),minimum_radial_derivative=float(deriv.min()),limitations=['Board pose estimates are not independent distance/angle truth.','Board flatness, seams and anisotropic print scale cannot be separated completely from optical errors.','No camera-to-body extrinsics estimated.','Bootstrap reflects selected dataset, not systematic board or sensor errors.'],holdout_start_s=cutoff)
    dump(rp/'calibration_report.json',report)
    camera=dict(camera_name='aideck_hm01b0_160',image_width=160,image_height=160,distortion_model='plumb_bob',camera_matrix=dict(rows=3,cols=3,data=K.ravel().tolist()),distortion_coefficients=dict(rows=1,cols=5,data=D.tolist()),rectification_matrix=dict(rows=3,cols=3,data=np.eye(3).ravel().tolist()),projection_matrix=dict(rows=3,cols=4,data=np.c_[K,np.zeros(3)].ravel().tolist()))
    # JSON is YAML 1.2 compatible, with no PyYAML dependency.
    dump(rs/'camera_info_ros2.yaml',camera);dump(rs/'camera_160x160.yaml',{**camera,'status':status,'square_mm':a.square_mm,'K':K,'D':D,'training_rms_px':fitrms,'validation_rms_px':vrms})
    np.savez(rs/'camera_160x160.npz',K=K,D=D,image_size=[160,160],new_K=nk,roi=roi,map_x=mx,map_y=my,square_mm=a.square_mm)
    panels=[]
    for r in (train[::max(1,len(train)//5)][:5]+val[:3]):
        im=cv.imread(str(root/r['filename']),0);u=cv.undistort(im,K,D,None,nk);v=cv.remap(im,mx,my,cv.INTER_LINEAR);panel=np.concatenate([im,u,v],axis=1);panels.append(panel)
    cv.imwrite(str(fg/'undistortion_original_undistort_remap.png'),np.concatenate(panels))
    fig,ax=plt.subplots(2,2,figsize=(11,9));ax[0,0].hist(np.linalg.norm(trres,axis=2).ravel(),30,label='train',alpha=.6)
    if len(val):ax[0,0].hist(np.linalg.norm(vres,axis=2).ravel(),30,label='holdout',alpha=.6)
    ax[0,0].set_xlabel('Corner residual px');ax[0,0].legend();ax[0,1].quiver(cornerall[:len(train)*20,0],cornerall[:len(train)*20,1],trres.reshape(-1,2)[:,0],trres.reshape(-1,2)[:,1],angles='xy',scale_units='xy',scale=.1);ax[0,1].set(xlim=(0,160),ylim=(160,0),title='Residual vectors magnified 10x')
    ax[1,0].scatter([r['z_m'] for r in trainviews],[r['tilt_deg'] for r in trainviews],c=[r['rms'] for r in trainviews]);ax[1,0].set(xlabel='Estimated board origin Z (m)',ylabel='Estimated board tilt (deg)')
    ax[1,1].plot(rad,rad*scale,label='distorted radius');ax[1,1].plot(rad,rad,'--',label='identity');ax[1,1].legend();ax[1,1].set_xlabel('Normalized radius');fig.tight_layout();fig.savefig(fg/'residual_pose_distortion.png');plt.close(fig)
    text=f'''# HM01B0 160×160 calibration\n\nStatus: **{status}**\n\nInput: `{root.parent}`; all {len(files)} PNGs inspected. Original pixels and metadata were read only.\n\nK (px):\n```\n{K}\n```\nD [k1,k2,p1,p2,k3]: `{D.tolist()}`\n\nTraining {len(train)}, holdout {len(val)}. Training RMS {fitrms:.6f}px; holdout RMS {vrms}px. Model {chosen['model']}.\n\nSquare size 60 mm confirmed by user (CLI can change). No flip, crop or resize applied before calibration.\n\n## Reproduce\n```bash\nMPLCONFIGDIR=/tmp/hm01b0-mpl {sys.executable} auto_calibration/scripts/calibrate.py --input {root.parent} --output auto_calibration/rerun_01 --square-mm 60\n```\nUse a new output folder for each completed run to preserve results. Interrupted detection can resume in the same folder using SHA256-keyed cache.\n\n## Method and limitations\nAll files streamed, decoded and SHA256 hashed. Sample interval 0.4s, then 0.1s then all frames only if selection is insufficient. SB first, classic subpixel fallback. Board outer boundary is extrapolated by homography; this is a conservative clipping heuristic, not proof of physical board visibility. Laplacian and detector agreement are blur/localization proxies. Last 20s fixed before model fitting, 2s guard, cross-set 20-corner geometry similarity exclusion. Greedy geometry coverage with quality weighting. Final validation never selects models. Training-only time folds compare 5, 4, 2 distortion degrees of freedom. At most 10% robust RMS outlier removal. 5-second block bootstrap measures parameter stability. No estimated distance is recycled as ground truth.\n\nWarnings:\n{chr(10).join('- '+w for w in warnings) or '- No configured numerical warning.'}\n\nEstimated training board Z range: {report['estimated_train_z_range_m']} m. Tilt range: {report['estimated_tilt_range_deg']} deg. These are camera-model estimates, not verified measurements. Image convex hull coverage {hullarea:.1%}.\n\n## Application\nUse original K,D with raw 160×160 corner coordinates for solvePnP. OpenCV camera axes: x right, y down, z forward. Do not flip again. For remapped images use new_K and zero distortion; never undistort twice. Alpha=1 new_K and ROI are in NPZ/report, with retained-source map fraction {validmap.mean():.1%}; bilinear interpolation and black borders affect edges. Comparison columns: original / undistort / remap. ROS YAML uses R=I and P=[K|0], referring to rectification with original K; it is not the alpha=1 display new_K. YAML files use JSON syntax (YAML 1.2 subset).\n\nBefore flight metric perception: measure board square dimensions in both directions, flatten seams, capture stationary boards across all edges/corners at several distances and strong positive/negative tilts. Validate PnP with independently measured ArUco/board distances and angles. Extrinsic camera-to-body transform requires a separate experiment.\n\nReference: https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html\n'''
    (out/'README.md').write_text(text)
    print('COMPLETE',status,vrms,flush=True)
if __name__=='__main__':main()
