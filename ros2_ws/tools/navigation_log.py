#!/usr/bin/env python3
"""Read-only competition CSV export; optional ROS process wrapper. No radio/ROS imports."""
import argparse
import bisect
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys


def read_rows(path, warnings):
    if not path.exists():
        warnings.append('missing '+path.name)
        return []
    rows=[]
    with path.open() as stream:
        for n,line in enumerate(stream,1):
            try:
                row=json.loads(line)
                if isinstance(row,dict):rows.append(row)
            except (ValueError,TypeError):warnings.append(f'{path.name}:{n}: invalid/incomplete JSON skipped')
    return rows


def finite_vector(p):
    return isinstance(p,list) and len(p)==3 and all(isinstance(v,(int,float)) and math.isfinite(v) for v in p)


def export(directory):
    directory=Path(directory);warnings=[]
    streams={name:read_rows(directory/(name+'.jsonl'),warnings) for name in ('m1','m2','m3')}
    # Competition forward is arena +Y; use right-handed +y left (arena -X).
    # Host odometry is unaffected by visual map alignment. Stitch the explicitly
    # logged post-takeoff odometry reset; do not reset the exported frame.
    points=[];origin=None;offset=[0.,0.,0.];last_raw=None;last_position=None
    run=None;epoch=None;rebase=None;rebases=[];excluded=0
    for row in streams['m1']:
        t=row.get('stamp');nav=row.get('navigation') or {};raw=nav.get('host_odom')
        if not isinstance(t,(int,float)) or not math.isfinite(t) or not finite_vector(raw):continue
        if run is None:run=row.get('run_id');epoch=row.get('source_epoch')
        if row.get('run_id')!=run or row.get('source_epoch')!=epoch:
            excluded+=1;continue
        if points and t<=points[-1][0]:continue
        new_rebase=(row.get('navigation_origin') or {}).get('stamp')
        if new_rebase is not None and new_rebase!=rebase and last_raw is not None:
            # The runtime zeros host_odom at this recorded event. Translation
            # during the unsampled reset interval cannot be reconstructed.
            offset=list(last_position)
            rebases.append({'stamp':new_rebase,'sample_stamp':t,'previous_sample_stamp':points[-1][0]})
        rebase=new_rebase
        position=[raw[i]+offset[i] for i in range(3)]
        if origin is None:origin=list(position)
        d=[position[i]-origin[i] for i in range(3)]
        points.append((float(t),[d[1],-d[0],d[2]]))
        last_raw=raw;last_position=position
    if excluded:warnings.append(f'{excluded} positions excluded after run/epoch change; no coordinate reset invented')
    if rebases:warnings.append('Known post-takeoff host-odometry reset stitched; motion inside the reset sample interval is not recoverable')
    events=[];seen=set()
    def event(row,name):
        t=row.get('stamp')
        if name in seen or not isinstance(t,(int,float)) or not math.isfinite(t):return
        if run is not None and (row.get('run_id')!=run or row.get('source_epoch')!=epoch):return
        seen.add(name);events.append((float(t),name))
    for row in streams['m1']:
        if row.get('phase') in ('ARMING','TAKEOFF','AIRBORNE_CHECK','APPROACH'):
            event(row,'STAGE_1_START')
        status=row.get('m1_status') or {}
        if row.get('gate_complete') and status.get('handoff_ready') and 'STAGE_1_START' in seen:
            event(row,'STAGE_1_COMPLETE');event(row,'STAGE_2_START')
    for row in streams['m2']:
        if 'STAGE_2_START' not in seen:continue
        for ring in (row.get('tracking') or {}).get('completed',[]):
            if ring.get('plane_crossed'):
                event(dict(row,stamp=ring.get('time',row.get('stamp'))),'RING_'+str(ring.get('marker_id'))+'_COMPLETE')
        if row.get('m2_complete'):
            event(row,'STAGE_2_COMPLETE');event(row,'STAGE_3_START')
    for row in streams['m3']:
        if 'STAGE_3_START' in seen and row.get('event')=='command' and row.get('m3_complete') and row.get('disarm_confirmed'):
            event(row,'STAGE_3_COMPLETE')
    events.sort(key=lambda e:e[0])
    times=[p[0] for p in points]
    t0=min([p[0] for p in points]+[e[0] for e in events],default=0.)
    def position_at(t):
        i=bisect.bisect_left(times,t)
        if i<len(times) and times[i]==t:return points[i][1]
        if 0<i<len(times) and times[i]-times[i-1]<=.2:
            u=(t-times[i-1])/(times[i]-times[i-1])
            return [a+(b-a)*u for a,b in zip(points[i-1][1],points[i][1])]
        candidates=[j for j in (i-1,i) if 0<=j<len(times)]
        if candidates:
            j=min(candidates,key=lambda j:abs(times[j]-t))
            if abs(times[j]-t)<=.075:return points[j][1]
        warnings.append(f'{t}: event position unavailable; CSV position cells left empty')
        return None
    # Merge event rows with every recorded position, preserving same-time events.
    output=[(t,1,i,p,None) for i,(t,p) in enumerate(points)]
    output += [(t,0,i,position_at(t),name) for i,(t,name) in enumerate(events)]
    output.sort(key=lambda r:(r[0],r[1],r[2]))
    dest=directory/'navigation_log.csv';tmp=dest.with_suffix('.csv.tmp');status='PRE_FLIGHT'
    next_status={'STAGE_1_START':'STAGE_1','STAGE_1_COMPLETE':'STAGE_1_COMPLETE',
                 'STAGE_2_START':'STAGE_2','STAGE_2_COMPLETE':'STAGE_2_COMPLETE',
                 'STAGE_3_START':'STAGE_3','STAGE_3_COMPLETE':'STAGE_3_COMPLETE'}
    with tmp.open('w',newline='') as stream:
        writer=csv.writer(stream);writer.writerow(['timestamp','x','y','z','status'])
        for t,_,_,p,name in output:
            writer.writerow([f'{t-t0:.6f}']+(['','',''] if p is None else [f'{v:.6f}' for v in p])+[name or status])
            if name in next_status:status=next_status[name]
    tmp.replace(dest)
    gaps=[b-a for a,b in zip(times,times[1:])]
    summary=dict(csv=str(dest),position_rows=len(points),event_rows=len(events),
        timestamp_units='seconds since earliest exported position/event',host_monotonic_origin_s=t0,
        coordinate_source='M1 continuous host_odom, explicit takeoff reset stitched',
        axes='x=arena +Y (forward), y=arena -X (left), z=up; fixed for entire file',
        origin='first valid preflight host odometry sample (assumes drone on takeoff pad)',
        origin_observed_preflight=bool(points and any(r.get('phase')=='WAIT_READY' and r.get('stamp')==points[0][0] for r in streams['m1'])),
        run_id=run,source_epoch=epoch,rebase_stitches=rebases,
        events=[dict(timestamp=t-t0,status=s) for t,s in events],
        max_position_gap_s=max(gaps,default=None),gaps_over_0_1_s=sum(g>.100001 for g in gaps),
        mean_position_hz=(len(points)-1)/(times[-1]-times[0]) if len(points)>1 else None,
        mission_software_complete='STAGE_3_COMPLETE' in seen,physical_pad_landing_verified=False,
        completion_evidence='existing mission completion flags and M3 disarm; not independent contact/pad verification',warnings=warnings)
    if not summary['origin_observed_preflight']:warnings.append('Preflight origin not observed; submission coverage is incomplete')
    if not points:warnings.append('No valid positions: CSV contains no reconstructed trajectory')
    (directory/'navigation_summary.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False)+'\n')
    print(json.dumps({'navigation_csv':str(dest),'position_rows':len(points),'events':[s for _,s in events]},ensure_ascii=False))
    return summary


def run(directory,command):
    """Forward user signals to ROS; export only after ROS has closed its logs."""
    child=None
    def forward(signum,_frame):
        if child is not None and child.poll() is None:
            try:os.killpg(child.pid,signum)
            except ProcessLookupError:pass
    previous={sig:signal.signal(sig,forward) for sig in (signal.SIGINT,signal.SIGTERM)}
    code=1
    try:
        child=subprocess.Popen(command,start_new_session=True)
        code=child.wait()
    finally:
        try:export(directory)
        except Exception as exc:print('Navigation CSV export failed; raw logs preserved: '+repr(exc),file=sys.stderr)
        for sig,handler in previous.items():signal.signal(sig,handler)
    return code if code>=0 else 128-code


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--record-dir',required=True,type=Path)
    parser.add_argument('command',nargs=argparse.REMAINDER)
    args=parser.parse_args();command=args.command
    if command and command[0]=='--':command=command[1:]
    if command:return run(args.record_dir,command)
    export(args.record_dir);return 0

if __name__=='__main__':sys.exit(main())
