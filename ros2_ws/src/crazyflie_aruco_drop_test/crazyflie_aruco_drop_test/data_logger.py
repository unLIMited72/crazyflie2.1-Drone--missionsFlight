import math
import csv
import json
import queue
import threading
import time
import uuid
from datetime import datetime
from pathlib import Path
import cv2
import yaml

def finite_json(value):
    if isinstance(value,float) and not math.isfinite(value): return None
    if isinstance(value,dict): return {k:finite_json(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)): return [finite_json(v) for v in value]
    return value

class DataLogger:
    def __init__(self,c,metadata):
        self.path=Path(c['run_root'])/(datetime.now().strftime('%Y-%m-%d_%H-%M-%S')+'_'+uuid.uuid4().hex[:8])
        for sub in ('video/raw_frames','diagnostics','analysis','rosbag'): (self.path/sub).mkdir(parents=True,exist_ok=True)
        (self.path/'parameters.yaml').write_text(yaml.safe_dump(c))
        (self.path/'metadata.json').write_text(json.dumps(dict(metadata,wall_time_ns=time.time_ns(),host_monotonic_ns=time.monotonic_ns(),exposure_timestamps_available=False),indent=2))
        self.records=queue.Queue(maxsize=20000); self.frames=queue.Queue(maxsize=c['frame_queue_size'])
        self.dropped_frames=0; self.dropped_records=0; self.errors=[]; self.done=False; self.files={}
        self.worker=threading.Thread(target=self._work,daemon=True); self.worker.start()
    def log(self,kind,data):
        try: self.records.put_nowait((kind,dict(host_time=time.monotonic(),wall_time_ns=time.time_ns(),**data)))
        except queue.Full: self.dropped_records+=1
    def event(self,name,data=None):
        row=dict(event=name,**(data or {})); self.log('events',row)
        if name=='STATE_TRANSITION': self.log('state_transitions',row)
    def frame(self,image,frame_id,received):
        try: self.frames.put_nowait((image.copy(),frame_id,received))
        except queue.Full:
            self.dropped_frames+=1; self.log('video/frames',dict(frame_id=frame_id,received=received,saved=False,reason='queue_full'))
    def _write(self,kind,row):
        if kind not in self.files:
            f=(self.path/(kind+'.csv')).open('w',newline=''); w=csv.writer(f); w.writerow(['host_time','payload_json']); self.files[kind]=(f,w)
        self.files[kind][1].writerow([row.get('host_time',time.monotonic()),json.dumps(finite_json(row),allow_nan=False)])
    def _work(self):
        for kind in ('events','telemetry','telemetry_raw','commands','detections','state_transitions','video/frames'):
            f=(self.path/(kind+'.csv')).open('w',newline=''); w=csv.writer(f); w.writerow(['host_time','payload_json']); self.files[kind]=(f,w)
        while not self.done or not self.records.empty() or not self.frames.empty():
            try:
                for _ in range(100):
                    try: kind,row=self.records.get_nowait()
                    except queue.Empty: break
                    self._write(kind,row)
                try:
                    image,fid,recv=self.frames.get(timeout=.01)
                    filename=f'video/raw_frames/{fid:08d}.png'
                    saved=cv2.imwrite(str(self.path/filename),image)
                    self._write('video/frames',dict(frame_id=fid,received=recv,path=filename,saved=saved))
                    if not saved: self.errors.append('imwrite_failed')
                except queue.Empty: pass
            except Exception as exc: self.errors.append(repr(exc))
        for f,_ in self.files.values(): f.close()
    def close(self,summary):
        self.done=True; self.worker.join()
        (self.path/'summary.json').write_text(json.dumps(dict(summary,dropped_frames=self.dropped_frames,dropped_records=self.dropped_records,logging_errors=self.errors,motor_output_confirmed=False),indent=2))
