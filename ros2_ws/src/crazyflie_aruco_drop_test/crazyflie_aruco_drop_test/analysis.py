"""Offline measurements only. Null/missing values stay missing."""
import argparse
import csv
import json
import math
from pathlib import Path

def rows(path,name):
    p=path/(name+'.csv')
    if not p.exists(): return []
    with p.open() as f: return [json.loads(r['payload_json']) for r in csv.DictReader(f)]

def ballistic_prediction(mass,height):
    if not (math.isfinite(mass) and math.isfinite(height) and mass>0 and height>0): raise ValueError('positive mass / drop height required')
    return dict(mass_kg=mass,drop_height_m=height,fall_time_s=math.sqrt(2*height/9.80665),impact_speed_mps=math.sqrt(2*9.80665*height),potential_energy_j=mass*9.80665*height,impact_force_n=None,assumptions='rest start, vertical fall, no drag, registered surface directly below; theoretical, not measured; impact force needs stopping distance/time')

def analyze(path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    path=Path(path); dest=path/'analysis'; dest.mkdir(exist_ok=True)
    telemetry=rows(path,'telemetry'); detections=rows(path,'detections'); commands=rows(path,'commands'); events=rows(path,'events'); frames=rows(path,'video/frames')
    fig,axes=plt.subplots(6,2,figsize=(16,22)); ax=axes.ravel()
    def plot(index,data,keys,title,timekey='host_time'):
        for key in keys:
            pairs=[(r.get(timekey),r.get(key)) for r in data if isinstance(r.get(key),(int,float)) and r.get(timekey) is not None]
            if pairs: ax[index].plot(*zip(*pairs),label=key)
        ax[index].set_title(title); ax[index].set_xlabel('host monotonic seconds'); ax[index].grid(True)
        if ax[index].lines: ax[index].legend()
    plot(0,telemetry,['z','tof'],'Altitude / downward ToF (m)')
    plot(1,telemetry,['vx','vy','vz'],'Measured velocity (m/s)')
    plot(2,telemetry,['roll','pitch'],'Roll / pitch (degrees)')
    plot(3,telemetry,['yaw'],'Yaw (radians)')
    augmented=[]
    for d in detections:
        a=dict(d)
        for key in ('center','error'):
            for i in range(2): a[key+str(i)]=d.get(key,[None,None])[i]
        augmented.append(a)
    plot(4,augmented,['center0','center1'],'Marker center (px)')
    plot(5,augmented,['error0','error1'],'Normalized center error')
    plot(6,detections,['width_fraction','height_fraction','area_fraction'],'Marker image fractions')
    plot(7,detections,['depth_m','distance_m'],'PnP depth / range (m)')
    plot(8,commands,['vx','vy','height','yaw_rate'],'Requested commands; see API success flags')
    for key in ('vx','vy'): 
        pairs=[(r['host_time'],r[key]) for r in telemetry if isinstance(r.get(key),(int,float))]
        if pairs: ax[8].plot(*zip(*pairs),linestyle=':',label='measured_'+key)
    intervals=[]
    for a,b in zip(detections,detections[1:]):
        dt=b['received']-a['received']
        if dt>0: intervals.append(dict(host_time=b['received'],fps=1/dt,interval=dt))
    plot(9,intervals,['fps'],'Processed-frame FPS (not camera exposure FPS)')
    plot(10,intervals,['interval'],'Image receive intervals (seconds)')
    raw=rows(path,'telemetry_raw')
    for block in 'ABCDEFGH':
        stamps=[r['host_monotonic_ns']/1e9 for r in raw if r.get('block')==block]
        if len(stamps)>1: ax[10].plot(stamps[1:],np.diff(stamps),label='telemetry '+block)
    if ax[10].lines: ax[10].legend()
    transitions=[r for r in events if r['event']=='STATE_TRANSITION']
    if transitions:
        ax[11].step([r['time'] for r in transitions],range(len(transitions)),where='post'); ax[11].set_yticks(range(len(transitions)),[r['new'] for r in transitions])
        for axis in ax[:11]:
            for r in transitions: axis.axvline(r['time'],alpha=.1,color='gray')
    ax[11].set_title('FSM transitions')
    fig.tight_layout(); fig.savefig(dest/'experiment.png',dpi=130); plt.close(fig)
    report=dict(processed_frames=len(detections),accepted_detections=sum(bool(d.get('valid')) for d in detections),saved_frames=sum(bool(f.get('saved')) for f in frames),
                motor_stop_events=[r for r in events if r['event'].startswith('MOTOR_STOP')],motor_output_confirmed=False,contact_confirmed=False,
                exposure_latency_known=False,warning='Host receive-time association; no synchronized exposure time. Position and height are onboard estimates, not external ground truth.')
    # Only label a ballistic estimate when a requested airborne stop and a configured surface exist.
    import yaml
    c=yaml.safe_load((path/'parameters.yaml').read_text())
    requests=[r for r in events if r['event']=='MOTOR_STOP_REQUESTED' and not r.get('ground')]
    if requests and c['mode']=='CONTROLLED_DROP_TEST':
        h=requests[-1]['state']['z']-c['pad_center_estimator_m'][2]
        if h>0: report['theoretical_only']=ballistic_prediction(c['vehicle_mass_kg'],h)
    (dest/'report.json').write_text(json.dumps(report,indent=2)); return report

def main():
    p=argparse.ArgumentParser(); p.add_argument('run_directory'); a=p.parse_args(); print(json.dumps(analyze(a.run_directory),indent=2))
