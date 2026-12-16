#!/usr/bin/env python3
import argparse,csv,hashlib,json,sys
from pathlib import Path
import cv2 as cv
import numpy as np
from calibration_base import dump,csvout,detect

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--input',type=Path,required=True);ap.add_argument('--out',type=Path,required=True);ap.add_argument('--interval',type=float,default=.4);ap.add_argument('--start',type=float,default=0);ap.add_argument('--end',type=float,default=float('inf'));a=ap.parse_args();cv.setNumThreads(2)
 rp=a.out/'reports';fg=a.out/'figures';rp.mkdir(parents=True,exist_ok=True);fg.mkdir(exist_ok=True)
 root=a.input.resolve();meta=list(csv.DictReader((root/'metadata.csv').open()));md={r['filename']:r for r in meta};files=sorted((root/'camera_raw').glob('*.png'));start=int(md[files[0].name]['frame_gap8_timestamp']);rows=[];seen={}
 for p in files:
  im=cv.imread(str(p),cv.IMREAD_UNCHANGED);st=p.stat();sha=hashlib.sha256(p.read_bytes()).hexdigest();m=md.get(p.name)
  r=dict(session=root.name,filename=p.name,path=str(p),time_s=(int(m['frame_gap8_timestamp'])-start)/1e6 if m else None,frame_id=m['frame_id'] if m else None,size_bytes=st.st_size,mtime_ns=st.st_mtime_ns,sha256=sha,valid=im is not None and im.shape==(160,160) and im.dtype==np.uint8,duplicate_of=seen.get(sha,''));seen.setdefault(sha,p.name);rows.append(r)
 csvout(rp/'new_all_images.csv',rows);times=np.array([r['time_s'] for r in rows]);dt=np.diff(times);assert np.all(dt>0)
 dump(rp/'new_inventory.json',dict(session=root.name,total=len(rows),valid=sum(r['valid'] for r in rows),duplicates=sum(bool(r['duplicate_of']) for r in rows),duration_s=times[-1],fps=(len(rows)-1)/times[-1],interval_percentiles_s=np.percentile(dt,[0,50,95,99,100]),metadata_sha256=hashlib.sha256((root/'metadata.csv').read_bytes()).hexdigest(),metadata_columns=list(meta[0]),metadata_rows=len(meta)))
 cachep=rp/'new_detection_cache.jsonl';cache={}
 if cachep.exists():
  for s in cachep.read_text().splitlines():
   try:r=json.loads(s);cache[(r['filename'],r['sha256'])]=r
   except json.JSONDecodeError:pass
 last=-1e9;tested=[]
 for r in rows:
  if not r['valid'] or r['duplicate_of'] or not a.start<=r['time_s']<=a.end or r['time_s']-last<a.interval-1e-6:continue
  last=r['time_s'];key=r['filename'],r['sha256']
  if key not in cache:
   q={**r,**detect(Path(r['path']))};cache[key]=q
   with cachep.open('a') as f:f.write(json.dumps(q)+'\n')
  tested.append(cache[key])
  if len(tested)%100==0:print('scan',len(tested),'detected',sum(x['detected'] for x in tested),'good',sum(x['detected'] and not x['reason'] for x in tested),flush=True)
 tested=sorted(cache.values(),key=lambda r:r['time_s'])
 dump(rp/'new_detection.json',tested)
 # Time contact sheet displays raw pixels enlarged only for viewing, never for calibration.
 chosen=[rows[i] for i in np.linspace(0,len(rows)-1,48).astype(int)];canvas=np.full((6*184,8*160,3),225,np.uint8)
 for i,r in enumerate(chosen):
  im=cv.imread(r['path']);y=i//8*184;x=i%8*160;canvas[y:y+160,x:x+160]=im;cv.putText(canvas,f"{r['time_s']:.1f}s",(x+2,y+176),0,.42,(0,0,0),1)
 cv.imwrite(str(fg/'new_session_time_contact.png'),canvas)
 print('DONE',len(tested),flush=True)
if __name__=='__main__':main()
