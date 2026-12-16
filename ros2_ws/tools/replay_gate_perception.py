#!/usr/bin/env python3
"""Offline detector/association replay; never connects to Radio or simulates a new flight."""
import argparse
import bisect
import json
import sys
import time
from collections import Counter
from pathlib import Path
import cv2
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/cf_mission1'))
from cf_mission1.geometry import quat,rz
from cf_mission1.reference import Reference,load_settings
from cf_mission1.telemetry import State
from cf_mission1.m1_runtime import M1Runtime


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--clahe-clip-limit',type=float,default=0.)
    args=parser.parse_args();run=args.run
    cfg=load_settings(run/'bundle/settings.json')
    policy=json.loads((ROOT/'config/m1_m2_sequence.json').read_text())
    cfg['gate_perception']=dict(policy['gate_perception'],clahe_clip_limit=args.clahe_clip_limit)
    ref=Reference.load(run/'bundle/reference.json',mode='marker_sequence')
    rt=M1Runtime(ref,cfg);target=ref.gate
    if target is None:parser.error('recording has no M1 gate')
    # Use recorded navigation, not a newly controlled trajectory.
    records=[json.loads(line) for line in (run/'m1.jsonl').open()]
    states=[r for r in records if r.get('navigation')];stamps=[r['stamp'] for r in states]
    attitude=[]
    for line in (run/'io.jsonl').open():
        row=json.loads(line)
        if row.get('event')=='sample' and row.get('block')=='B' and row.get('accepted',True):attitude.append(row)
    attitude_times=[r['host_monotonic_ns']/1e9 for r in attitude]
    first=quat([attitude[0]['data']['stateEstimate.q'+axis] for axis in 'xyzw'])
    initial_yaw=np.arctan2(first[1,0],first[0,0]) if cfg['registration'].get('align_initial_body_forward',False) else 0.
    registration=rz(cfg['registration']['yaw']-initial_yaw)
    frames=[json.loads(line) for line in (run/'gate_frames/frames.jsonl').open()]
    frames=[f for f in frames if f['phase']=='APPROACH' and f['target']==target['id']]
    mission=rt.mission
    # Gate-only replay association; a recorded M1 marker leg is not replayed as new control.
    while mission.target['id']!=target['id'] and mission.index<len(ref.points)-1:mission.advance()
    gate=mission.gate_guidance;durations=[];reasons=Counter();detections=[];first_five=None;max_count=0;confirmed=None
    for frame in frames:
        now=frame['received_at'];r=states[max(0,bisect.bisect_right(stamps,now)-1)]
        b=attitude[max(0,bisect.bisect_right(attitude_times,now)-1)]['data']
        state=State(now,np.asarray(r['navigation']['host_odom']),np.asarray(r['navigation']['arena_position']),np.zeros(3),
            registration@quat([b['stateEstimate.q'+a] for a in 'xyzw']),r['estimator_diagnostics']['onboard_z'],.1,r['source_epoch'],True)
        image=cv2.imread(str(run/'gate_frames'/frame['file']),cv2.IMREAD_GRAYSCALE)
        started=time.perf_counter()
        context={'state':state}
        if confirmed is not None:context['tracked_center_odom']=confirmed
        observations=rt.perception.detect(image,target,frame['frame'],now,state.epoch,gate_context=context)
        durations.append((time.perf_counter()-started)*1000);d=rt.perception.diagnostics;reasons[d['reason']]+=1
        for obs in observations:
            accepted=gate.observe(mission,obs,state,now);max_count=max(max_count,gate.count)
            if gate.count>=gate.cfg['min_observations']:confirmed=gate.center.copy()
            if gate.count>=gate.cfg['min_observations'] and first_five is None:first_five=dict(file=frame['file'],time=now)
            detections.append(dict(file=frame['file'],time=now,corners=d['selected_gate_corners'],score=d['selected_gate_score'],
                accepted=accepted,count=gate.count,relative_body=obs.relative_body.tolist(),normal_body=obs.normal_body.tolist()))
    report=dict(run=str(run.resolve()),settings=cfg['gate_perception'],frames=len(frames),detections=len(detections),
        accepted=sum(r['accepted'] for r in detections),max_consistent_count=max_count,first_five=first_five,reasons=dict(reasons),
        median_ms=float(np.median(durations)),p95_ms=float(np.percentile(durations,95)),max_ms=max(durations),
        scope='Detector and gate association only. Recorded host odometry/latest quaternion; no new dynamics, no flight validation.',
        attitude_note='Initial heading reconstructed from first recorded accepted quaternion; not exact exposure-time compensation.')
    args.output.mkdir(parents=True,exist_ok=True)
    (args.output/'summary.json').write_text(json.dumps(report,indent=2))
    (args.output/'detections.json').write_text(json.dumps(detections,indent=2))
    print(json.dumps(report,indent=2))

if __name__=='__main__':main()
