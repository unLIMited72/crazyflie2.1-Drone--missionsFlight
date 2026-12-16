#!/usr/bin/env python3
"""Read-only replay of raw range edges and latched marker-range stop logic."""
import argparse,bisect,csv,json,sys
from types import SimpleNamespace
from datetime import datetime,timezone,timedelta
from pathlib import Path
import yaml
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/crazyflie_aruco_drop_test'))
from crazyflie_aruco_drop_test.experiment_fsm import ExperimentFSM
from crazyflie_aruco_drop_test.marker_tracker import MarkerTracker
from crazyflie_aruco_drop_test.motor_stop_interface import MotorStopInterface
from crazyflie_aruco_drop_test.radio_bridge import RadioBridge
from crazyflie_aruco_drop_test.approach_controller import aligned

def exercise_stop_path(c,f,s,t,now):
    """Run production FSM/stop/bridge methods with an inert transport, no radio init."""
    calls=[];logs=[];pulse_commands=[];waits=[]
    def pulse(command,now):
        calls.append('level_attitude' if command.get('mode')=='level_height' else 'forward_pulse');pulse_commands.append(command)
    radio=RadioBridge.__new__(RadioBridge)
    import threading
    radio.lock=threading.Lock();radio.times={};radio.data={};radio.connected=True
    radio.seq=0;radio.stopped=False
    radio.log=SimpleNamespace(event=lambda event,data:logs.append(dict(event=event,**data)),log=lambda kind,row:logs.append(dict(kind=kind,**row)))
    radio.transport=SimpleNamespace(cf=SimpleNamespace(commander=SimpleNamespace(
        send_stop_setpoint=lambda:calls.append('send_stop_setpoint'))),
        send=pulse,arm=lambda enabled:calls.append('disarm' if not enabled else 'arm'))
    cmd=f.step(now,s,t,.05)
    assert cmd=={'action':'tof_stop'}, 'FSM did not request immediate stop'
    stopper=MotorStopInterface(c,lambda *a:None,sleep=waits.append)
    stopper.execute(radio,s,now,f.approved_at,detection=None,visual_stable=False,tof_triggered_at=f.tof_triggered_at,stop_height=f.height)
    blocked=False
    try:radio.send(dict(action='hover'),'MARKER_APPROACH')
    except RuntimeError:blocked=True
    assert calls[-2:]==['send_stop_setpoint','disarm'] and calls.count('forward_pulse')<=c['tof_stop_pulse_count'] and calls.count('level_attitude')<=1 and blocked, 'Stop/disarm or motion latch failed'
    return dict(action=cmd['action'],transport_calls=calls,pulse_commands=pulse_commands,simulated_waits_s=waits,subsequent_motion_blocked=blocked,
        current_marker_fresh=t.fresh(now),current_marker_aligned=bool(t.last and aligned(c,t.last)),
        stop_called_with_detection_none=True,stop_called_with_visual_stable_false=True,
        transport_is_stub=True,hardware_commands_sent=False,motor_ramp_note='Historical replay has no motor-output sample: ramp skipped; direct-stop fallback exercised')


def read(run,name):
    with (run/(name+'.csv')).open() as f:return [json.loads(r['payload_json']) for r in csv.DictReader(f)]

def review(run,config_overrides=None):
    c=yaml.safe_load((ROOT/'src/crazyflie_aruco_drop_test/config/test_params.yaml').read_text())
    c.update(mode='MARKER_STOP_TEST',air_stop_launch_approved=True)
    c.update(config_overrides or {})
    c['camera_K']=json.loads((run/'metadata.json').read_text())['calibration']['K']
    telemetry=read(run,'telemetry'); detections=read(run,'detections'); commands=read(run,'commands')
    events=read(run,'events'); transitions=[e for e in events if e['event']=='STATE_TRANSITION']
    samples=[e for e in read(run,'telemetry_raw') if e.get('block')=='E']
    valid=[d for d in detections if d.get('valid')]
    replay_events=[]
    t=MarkerTracker(c);f=ExperimentFSM(c,lambda e,d:replay_events.append(dict(event=e,**d)))
    di=ci=ri=ti=0;replayed=None
    for s in telemetry:
        now=s['stamp']+s['block_ages_s']['A'] if 'A' in s.get('block_ages_s',{}) else s['host_time']
        pending=[]
        while di<len(detections) and detections[di]['host_time']<=now:
            pending.append(detections[di]);di+=1
        while ci<len(commands) and commands[ci]['host_time']<=now:
            if commands[ci].get('api_success'):
                f.last_sent_command=commands[ci]
                if 'height' in commands[ci]: f.height=commands[ci]['height']
            ci+=1
        while ti<len(transitions) and transitions[ti]['time']<now:
            f.state=transitions[ti]['new']
            if f.state=='ARMING': f.ground=s['z']
            if f.state=='TAKEOFF': f.airborne=True
            ti+=1
        for detection in pending:
            t.update(detection)
            f.arm_tof_trigger(now,t)
        batch=[]
        while ri<len(samples) and samples[ri]['host_time']<=now:
            e=samples[ri];batch.append(dict(stamp=e['host_monotonic_ns']/1e9,range_m=e['data']['range.zrange']/1000));ri+=1
        s=dict(s,tof_samples=s.get('tof_samples',batch))
        if f.check_tof_trigger(now,s,t):
            replayed=dict(time=now,**f.tof_stop.status,evidence=replay_events[-1],
                stop_path=exercise_stop_path(c,f,s,t,now));break
    jumps=[]
    for a,b in zip(samples,samples[1:]):
        old,new=a['data']['range.zrange'],b['data']['range.zrange']
        if abs(new-old)<100:continue
        now=b['host_time']; prior=[d for d in valid if d['received']<=now]
        state=[e for e in transitions if e['time']<=now]
        jumps.append(dict(time=now,wall_time_kst=datetime.fromtimestamp(b['wall_time_ns']/1e9,timezone(timedelta(hours=9))).isoformat(),
            before_mm=old,after_mm=new,delta_mm=new-old,interval_s=now-a['host_time'],
            sensor_health_valid=bool(b['data']['ddHealth.tofHealth']&(1<<24)),
            marker_age_s=now-prior[-1]['received'] if prior else None,phase=state[-1]['new'] if state else None))
    return dict(run=str(run),raw_E_samples=len(samples),valid_marker_observations=len(valid),
        actual_summary=json.loads((run/'summary.json').read_text()),first_raw_jumps=jumps[:5],
        original_stop_triggers=sum(e['event']=='TOF_STOP_TRIGGERED' for e in events),
        marker_range_arm_events=[e for e in replay_events if e['event']=='MARKER_RANGE_TRIGGER_ARMED'],
        minimum_valid_marker_distance_m=min((sum(v*v for v in d['position_body_m'])**.5 for d in valid if 'position_body_m' in d),default=None),
        proposed_logic_replay_trigger=replayed,replay_is_not_hardware_verification=True,
        height_commands_after_takeoff=sorted(set(round(x['height'],6) for x in commands if x.get('state') in ('MARKER_APPROACH','MARKER_ALIGNMENT','MARKER_LOST') and 'height' in x)),
        rejection_events=[e for e in events if e['event']=='COMMAND_REJECTED'])

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('run',type=Path);args=parser.parse_args()
    print(json.dumps(review(args.run),ensure_ascii=False,indent=2))
