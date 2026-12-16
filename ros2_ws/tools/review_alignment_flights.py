#!/usr/bin/env python3
"""Recorded-observation guidance comparison. No hardware, no closed-loop flight claim."""
import argparse,bisect,csv,json,math,sys
from collections import Counter
from pathlib import Path
import numpy as np
import yaml
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/crazyflie_aruco_drop_test'))
from crazyflie_aruco_drop_test.experiment_fsm import ExperimentFSM
from crazyflie_aruco_drop_test.marker_tracker import MarkerTracker


def read(run,name):
    with (run/(name+'.csv')).open() as f:return [json.loads(r['payload_json']) for r in csv.DictReader(f)]


def review(run,out):
    events=read(run,'events');ds=read(run,'detections');cs=read(run,'commands');ts=read(run,'telemetry')
    raw=read(run,'telemetry_raw');pred=read(run,'prediction')
    start=next(e['time'] for e in events if e['event']=='TAKEOFF_COMPLETED')
    end=min((e.get('time',e['host_time']) for e in events if e['event'] in ('TOF_STOP_TRIGGERED','ABORT_TRIGGERED')),default=cs[-1]['host_time'])
    valid=[d for d in ds if d.get('valid') and start<=d['received']<end]
    tt=[s['host_time'] for s in ts]
    c=yaml.safe_load((ROOT/'src/crazyflie_aruco_drop_test/config/test_params.yaml').read_text())
    c.update(mode='MARKER_STOP_TEST',air_stop_launch_approved=True)
    c['camera_K']=json.loads((run/'metadata.json').read_text())['calibration']['K']
    nav=[x for x in cs if start<x['requested_at']<=end and x.get('state') in ('MARKER_APPROACH','MARKER_ALIGNMENT','MARKER_LOST')]
    emitted=[];f=ExperimentFSM(c,lambda e,d:emitted.append(dict(event=e,**d)))
    f.started=start;f.entered=start;f.state='MARKER_APPROACH';f.airborne=True;f.height=nav[0]['height'];f.takeoff_local_target=f.height
    f.ground=f.height-c['takeoff_height_m']+c['ground_body_z_m']
    tracker=MarkerTracker(c);di=0;previous=start;rows=[]
    for actual in nav:
        now=actual['requested_at'];idx=bisect.bisect_right(tt,now)-1
        if idx<0:continue
        s=ts[idx]
        while di<len(ds) and ds[di]['host_time']<=now:
            tracker.update(ds[di]);f.arm_tof_trigger(now,tracker);di+=1
        cmd=f.step(now,s,tracker,min(.1,max(0.,now-previous)));previous=now
        fresh=tracker.fresh(now);d=tracker.last if fresh else None
        row=dict(time=now-start,old_vx=actual.get('vx',0.),old_vy=actual.get('vy',0.),old_yaw_rate=actual.get('yaw_rate',0.),
            new_vx=(cmd or {}).get('vx',0.),new_vy=(cmd or {}).get('vy',0.),new_yaw_rate=(cmd or {}).get('yaw_rate',0.),
            new_action=(cmd or {}).get('action'),observed_anchor=f.predictor.anchor is not None,
            fresh_marker=fresh,x_error_px=d['error'][0]*80 if d else None,
            raw_yaw_deg=math.degrees(d['yaw_error_rad']) if d else None,
            alignment=dict(f.alignment.status))
        rows.append(row)
        if cmd and cmd['action']=='tof_stop':break
        if cmd:f.last_sent_command=cmd
    tracked=[r for r in rows if r['fresh_marker']]
    bad=[r for r in tracked if abs(r['x_error_px'])>8 or abs(r['raw_yaw_deg'])>20]
    # Raw E changes after the recorded range latch, using the same gap/window rules.
    arm=next((e['time'] for e in events if e['event']=='MARKER_RANGE_TRIGGER_ARMED'),None)
    history=[];max_decline=0.
    for e in raw:
        if e.get('block')!='E' or not start<=e['host_time']<=end:continue
        stamp=e['host_monotonic_ns']/1e9;v=e['data']['range.zrange']/1000
        if history and stamp-history[-1][0]>.25:history=[]
        history=[a for a in history if stamp-a[0]<=.75]
        if history and arm is not None and stamp>=arm and v<history[-1][1]:max_decline=max(max_decline,max(a[1] for a in history)-v)
        history.append((stamp,v))
    summary=dict(run=str(run),start_time=start,flight_navigation_duration_s=end-start,
        actual_summary=json.loads((run/'summary.json').read_text()),
        valid_observations=len(valid),max_abs_center_error_px=max(abs(d['error'][0]*80) for d in valid),
        min_raw_yaw_deg=min(math.degrees(d['yaw_error_rad']) for d in valid),max_raw_yaw_deg=max(math.degrees(d['yaw_error_rad']) for d in valid),
        actual_alignment_entries=sum(e['event']=='STATE_TRANSITION' and e.get('new')=='MARKER_ALIGNMENT' for e in events),
        actual_range_armed_at_s=None if arm is None else arm-start,
        largest_contiguous_tof_decline_after_arm_m=max_decline,
        prediction_reasons=dict(Counter(p['reason'] for p in pred)),
        compared_ticks=len(rows),observed_bad_alignment_ticks=len(bad),
        old_forward_outside_previous_pixel_yaw_gate_ticks=sum(r['old_vx']>0 for r in bad),new_forward_outside_previous_pixel_yaw_gate_ticks=sum(r['new_vx']>0 for r in bad),
        old_forward_after_marker_loss_ticks=sum(r['old_vx']>0 and r['observed_anchor'] and not r['fresh_marker'] for r in rows),
        new_forward_after_marker_loss_ticks=sum(r['new_vx']>0 and r['observed_anchor'] and not r['fresh_marker'] for r in rows),
        comparison_excludes_final_motor_stop_or_operator_abort=True,
        replay_is_recorded_observation_comparison_only=True,hardware_commands_sent=False,new_flight_path_validated=False)
    summary['new_forward_during_metric_correction_ticks']=sum(r['new_vx']>0 and r['alignment'].get('reason')=='correcting_advance' for r in rows)
    summary['new_forward_without_fresh_geometry_ticks']=sum(r['new_vx']>0 and r['observed_anchor'] and not r['alignment'].get('forward_allowed') for r in rows)
    # Fresh visual evidence is optional after a real anchor under the predictive profile.
    if not c.get('continue_predicted_approach'):assert summary['new_forward_without_fresh_geometry_ticks']==0
    if not c.get('continue_predicted_approach'):assert summary['new_forward_after_marker_loss_ticks']==0
    out.mkdir(parents=True,exist_ok=True)
    (out/(run.name+'.json')).write_text(json.dumps(dict(summary=summary,comparison=rows),indent=2))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(4,1,figsize=(12,10),sharex=True)
    times=[d['received']-start for d in valid]
    ax[0].plot(times,[d['position_body_m'][1] for d in valid],'.',ms=2);ax[0].axhline(.1,color='g',ls='--');ax[0].axhline(-.1,color='g',ls='--');ax[0].set_ylabel('Body FLU marker Y (m)')
    ax[1].plot(times,[math.degrees(d['yaw_error_rad']) for d in valid],'.',ms=2,label='raw PnP')
    rr=[r for r in rows if 'filtered_yaw_error_rad' in r['alignment']]
    ax[1].plot([r['time'] for r in rr],[math.degrees(r['alignment']['filtered_yaw_error_rad']) for r in rr],label='new filter (recorded observations)');ax[1].set_ylabel('Yaw error (deg)');ax[1].legend(loc='upper right')
    ax[2].plot([r['time'] for r in rows],[r['old_vx'] for r in rows],label='recorded forward command')
    ax[2].plot([r['time'] for r in rows],[r['new_vx'] for r in rows],label='new command on same observations');ax[2].set_ylabel('Forward (m/s)');ax[2].legend()
    es=[e for e in raw if e.get('block')=='E' and start<=e['host_time']<=end]
    ax[3].plot([e['host_time']-start for e in es],[e['data']['range.zrange']/1000 for e in es]);ax[3].set_ylabel('Raw ToF (m)');ax[3].set_xlabel('Seconds since takeoff completed')
    for a in ax:
        a.grid(alpha=.25)
        if arm:a.axvline(arm-start,color='orange',ls=':',label='range armed')
    fig.suptitle(run.name+'\nRecorded observations only; new flight trajectory not simulated')
    fig.tight_layout();fig.savefig(out/(run.name+'.png'),dpi=150);plt.close(fig)
    return summary

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('runs',type=Path,nargs='+');p.add_argument('--out',type=Path,default=ROOT/'results/alignment_20261118');a=p.parse_args()
    summaries=[review(r,a.out) for r in a.runs]
    (a.out/'summary.json').write_text(json.dumps(summaries,indent=2))
    print(json.dumps(summaries,indent=2))
