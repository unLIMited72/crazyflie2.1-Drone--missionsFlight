import copy
import json
import math
from pathlib import Path
import cv2
import numpy as np
import pytest
import yaml
from crazyflie_aruco_drop_test.aruco_detector import ArucoDetector
from crazyflie_aruco_drop_test.marker_tracker import MarkerTracker
from crazyflie_aruco_drop_test.approach_controller import command,near
from crazyflie_aruco_drop_test.safety_guard import validate_config,SafetyGuard
from crazyflie_aruco_drop_test.experiment_fsm import ExperimentFSM
from crazyflie_aruco_drop_test.motor_stop_interface import MotorStopInterface
from crazyflie_aruco_drop_test.camera_receiver import decode_frame,ProtocolError
from crazyflie_aruco_drop_test.data_logger import DataLogger

ROOT=Path(__file__).parents[1]
@pytest.fixture
def c():
    c=yaml.safe_load((ROOT/'config/test_params.yaml').read_text())
    c['landing_backend']='legacy'  # Historical STOP/ramp fixtures; firmware A has separate tests.
    c['motor_power_ramp_enabled']=False  # Legacy direct-STOP tests; ramp has its own suite.
    c['tof_jump_stop_enabled']=False
    c['m3_enabled']=False
    c['m3_start_requires_observation']=False
    c['require_pad_projection']=False
    c['camera_K']=json.loads((ROOT/'config/camera_raw.json').read_text())['K']
    c.update(R_body_camera=[[0,0,1],[-1,0,0],[0,-1,0]],t_body_camera_m=[0,0,0],extrinsics_verified=True,metric_verified=True,code_dimensions_verified=True)
    return c

def observation(now,fid=1,close=False):
    return dict(frame_id=fid,received=now,valid=True,corners=[[20,20],[140,20],[140,140],[20,140]],error=[0.,0.],yaw_error_rad=0.,width_fraction=.8 if close else .2,height_fraction=.8 if close else .2,edge_margin=10.,depth_m=.16 if close else 1.)

def state(now,z=.01):
    return dict(connected=True,block_times={b:now for b in 'ABDEFG'},stamp=now,x=0.,y=0.,z=z,vx=0.,vy=0.,vz=0.,roll=0.,pitch=0.,battery=4.,tof=z,tof_valid=True,flow_valid=True,estimator_valid=True,can_arm=True,armed=True,motor_allowed=True,flying=True,position_variances=[.001,.001,.001],safety_flags=1,battery_state=0)

def test_defaults_reuse_authorized_m1_camera(c):
    raw=yaml.safe_load((ROOT/'config/test_params.yaml').read_text())
    validate_config(raw)
    validate_config(raw,True)
    assert raw['metric_verified'] is False and raw['extrinsics_measured'] is False
    raw['camera_assumptions_accepted']=False
    with pytest.raises(ValueError): validate_config(raw,True)
    validate_config(c,True)

@pytest.mark.parametrize('change',[{'ascent_m':.3},{'near_fraction':.99},{'max_forward_mps':float('nan')},{'R_body_camera':[[1,0,0],[0,1,0],[0,0,1]]},{'mode':'bad'}])
def test_invalid_configuration(c,change):
    c.update(change)
    with pytest.raises(ValueError): validate_config(c,True)

def test_real_aruco_rectangular_pnp(c):
    cal=json.loads((ROOT/'config/camera_raw.json').read_text()); detector=ArucoDetector(c,cal)
    image=np.full((160,160),255,np.uint8)
    marker=cv2.aruco.drawMarker(detector.dictionary,4,100)
    image[25:135,22:138]=cv2.resize(marker,(116,110),interpolation=cv2.INTER_NEAREST)
    d=detector.detect(image,1,0.)
    assert d['valid'] and d['marker_id']==4 and .14<d['depth_m']<.20
    assert detector.obj[1,0]-detector.obj[0,0]==pytest.approx(.21)
    assert detector.obj[0,1]-detector.obj[3,1]==pytest.approx(.20)
    assert d['reprojection_error_px']<2

def test_other_id_not_accepted(c):
    detector=ArucoDetector(c,json.loads((ROOT/'config/camera_raw.json').read_text()))
    image=np.full((160,160),255,np.uint8); image[30:130,30:130]=cv2.aruco.drawMarker(detector.dictionary,2,100)
    assert not detector.detect(image,1,0.)['valid']

def test_blank_and_wrongshape(c):
    detector=ArucoDetector(c,json.loads((ROOT/'config/camera_raw.json').read_text()))
    assert not detector.detect(np.zeros((160,160),np.uint8),1,0.)['valid']
    assert detector.detect(np.zeros((320,320),np.uint8),1,0.)['reason']=='wrong_image_shape'

def test_repeat_frame_does_not_become_stable(c):
    t=MarkerTracker(c); d=observation(0.)
    for _ in range(100): t.update(d)
    assert t.count==1 and not t.stable(.2)
    assert not t.fresh(1.)

def test_alignment_while_advancing_with_large_error_gate(c):
    d=observation(0.); d['error']=[.3,.3]
    cmd=command(c,d,.7,.05)
    assert cmd['vx']==pytest.approx(c['max_forward_mps']) and cmd['vy']<0 and cmd['height']==.7
    d['error']=[.8,0.]
    assert command(c,d,.7,.05)['vx']==0

def test_near_requires_pose_and_edges(c):
    d=observation(0.,close=True); assert near(c,d)
    d['depth_m']=1.; assert not near(c,d)
    d['depth_m']=.16; d['edge_margin']=0.; assert not near(c,d)

@pytest.mark.parametrize('kind',['stale','jump','surface','tilt','battery','flow','travel'])
def test_safety_faults(c,kind):
    g=SafetyGuard(c); assert g.check(state(0.,.6),0.,True) is None
    s=state(.05,.6)
    if kind=='stale': s['block_times']['A']=-1; c['telemetry_age_checks']=True
    if kind=='jump': s['z']=.8
    if kind=='surface': s['tof']=.2
    if kind=='tilt': s['roll']=30
    if kind=='battery': s['battery']=3.
    if kind=='flow': s['flow_valid']=False; c['continue_without_valid_flow']=False
    if kind=='travel': g.record_command(dict(action='hover',vx=.3,vy=0.),s,(c['max_travel_m']+1)/.3)
    if kind=='battery':
        for i in range(16):
            now=.05+i*.2;s=state(now,.6);s['battery']=3.
            assert g.check(s,now,True)==('BATTERY_LOW' if i==15 else None)
        return
    assert g.check(s,.05,True)

def test_dry_run_complete_ascent_and_landing(c):
    c.update(experiment_stage='ASCENT',ascent_m=.1) # optional legacy stage, not current default
    events=[]; f=ExperimentFSM(c,lambda n,d:events.append((n,d))); t=MarkerTracker(c); z=.01; saw=[]; ascent_base=None
    for i in range(2200):
        now=i*.05; t.update(observation(now,i,close=now>10))
        s=state(now,z); cmd=f.step(now,s,t,.05); saw.append(f.state)
        if cmd:
            if cmd['action']=='hover': z=max(.01,z+float(np.clip(cmd['height']-z,-.006,.006)))
            if cmd['action']=='ground_stop': break
            assert cmd['action']!='approved_stop'
    else: pytest.fail(f'not complete: {f.state} z={z} target={f.height}')
    assert 'ASCEND_10CM' in saw and 'PRE_STOP_CHECK' in saw and 'NORMAL_LANDING' in saw
    event=next(d for n,d in events if n=='ASCENT_STARTED')
    assert event['target']-event['base']==pytest.approx(.1)
    assert any(n=='MOTOR_STOP_PLANNED_DRY_RUN' for n,d in events)

def test_loss_holds_without_landing_and_resumes(c):
    c['initial_search_enabled']=False
    f=ExperimentFSM(c,lambda *a:None); t=MarkerTracker(c)
    f.started=0.; f.entered=0.; f.state='MARKER_APPROACH'; f.height=.7; f.ground=.01; f.airborne=True
    cmd=f.step(1.,state(1.,.7),t,.05)
    assert cmd['vx']==0 and f.state=='MARKER_LOST'
    for i in range(1,5000):
        now=1.+i*.05; cmd=f.step(now,state(now,.7),t,.05)
        assert f.state=='MARKER_LOST' and cmd['vx']==0 and cmd['vy']==0 and cmd['height']==.7
    for i in range(20):
        now=251.+i*.05; t.update(observation(now,10000+i)); f.step(now,state(now,.7),t,.05)
    assert f.state in ('MARKER_APPROACH','MARKER_ALIGNMENT')

def test_no_approval_in_wrong_state(c):
    f=ExperimentFSM(c,lambda *a:None); assert not f.approve(0)
    f.state='PRE_STOP_CHECK'; assert not f.approve(0)

class FakeRadio:
    def __init__(self): self.calls=0
    def stop(self): self.calls+=1

def test_dry_run_airborne_stop_rejected(c):
    r=FakeRadio(); m=MotorStopInterface(c,lambda *a:None)
    with pytest.raises(ValueError): m.execute(r,state(1.,.8),1.,.9)
    assert r.calls==0

def test_bench_approval_and_one_shot(c):
    c.update(mode='BENCH_TEST',bench_props_removed=True,bench_fixed=True)
    r=FakeRadio(); m=MotorStopInterface(c,lambda *a:None)
    with pytest.raises(ValueError): m.execute(r,state(1.),1.,None)
    m.execute(r,state(1.),1.,.9)
    with pytest.raises(RuntimeError): m.execute(r,state(1.),1.,.9)
    assert r.calls==1

def test_drop_geometry_height_and_expiry(c):
    c.update(mode='CONTROLLED_DROP_TEST',enable_drop=True,drop_cushion_confirmed=True,pad_registration_verified=True,pad_offset_body_m=[0,0,0],pad_center_estimator_m=[0,0,.27])
    r=FakeRadio(); m=MotorStopInterface(c,lambda *a:None)
    with pytest.raises(ValueError): m.execute(r,state(20.,.5),20.,0.)
    with pytest.raises(ValueError): m.execute(r,state(20.,.8),20.,19.)
    assert r.calls==0
    m.execute(r,state(20.,.5),20.,19.); assert r.calls==1

def test_camera_wire_metadata():
    import struct
    data=bytearray(148+25600); struct.pack_into('<BHHBBBI',data,0,10,160,160,1,0,7,1234)
    image,seq,tick=decode_frame(data); assert image.shape==(160,160) and (seq,tick)==(7,1234)
    with pytest.raises(ProtocolError): decode_frame(b'bad')

def test_logger_missing_is_null_and_analysis(c,tmp_path):
    c['run_root']=str(tmp_path)
    log=DataLogger(c,{}); log.log('telemetry',dict(z=float('nan'))); log.frame(np.zeros((160,160),np.uint8),1,1.); log.close(dict(result='test'))
    from crazyflie_aruco_drop_test.analysis import analyze,rows
    assert rows(log.path,'telemetry')[0]['z'] is None
    assert analyze(log.path)['saved_frames']==1
    assert (log.path/'analysis/experiment.png').exists()

def test_landing_target_never_tracks_estimator_up(c):
    f=ExperimentFSM(c,lambda *a:None); f.started=0.; f.entered=0.; f.state='NORMAL_LANDING'; f.airborne=True; f.height=.7; f.ground=.01
    old=f.height
    for i,z in enumerate([.7,.72,.73,.71,.69]):
        cmd=f.step(.1+i*.05,state(.1+i*.05,z),MarkerTracker(c),.05)
        assert cmd['height']<=old; old=cmd['height']

def test_stop_approval_rejected_after_drift(c):
    c.update(mode='CONTROLLED_DROP_TEST')
    f=ExperimentFSM(c,lambda *a:None); f.started=0.; f.entered=0.; f.state='PRE_STOP_CHECK'; f.airborne=True; f.height=.8; f.target=.8; f.ground=.01
    assert f.approve(1.)
    f.step(1.1,state(1.1,.65),MarkerTracker(c),.05)
    assert f.approved_at is None and f.state=='NORMAL_LANDING'

def test_pad_xy_interlock(c):
    c.update(mode='CONTROLLED_DROP_TEST',enable_drop=True,drop_cushion_confirmed=True,pad_registration_verified=True,pad_offset_body_m=[0,0,0],pad_center_estimator_m=[1,0,.27])
    r=FakeRadio()
    with pytest.raises(ValueError,match='not over'): MotorStopInterface(c,lambda *a:None).execute(r,state(1.,.5),1.,.9)
    assert r.calls==0

def test_arming_waits_for_ack(c):
    f=ExperimentFSM(c,lambda *a:None); f.started=0.; f.entered=0.; f.state='ARMING'; f.height=.01; f.ground=.01
    s=state(.1); s['armed']=False; s['motor_allowed']=False
    assert f.step(.1,s,MarkerTracker(c),.05) is None and not f.airborne
    s['armed']=True; s['motor_allowed']=True; f.step(1.1,s,MarkerTracker(c),.05)
    assert f.state=='TAKEOFF'

def test_approach_only_skips_ascent(c):
    c['experiment_stage']='APPROACH_ONLY'
    f=ExperimentFSM(c,lambda *a:None); f.started=0.; f.entered=0.; f.state='STOP_HORIZONTAL_MOTION'; f.height=.7; f.ground=.01; f.airborne=True
    for i in range(20): f.step(i*.05,state(i*.05,.7),MarkerTracker(c),.05)
    assert f.state=='NORMAL_LANDING' and f.target is None

def test_reset_is_not_new_registration(c):
    guard=SafetyGuard(c); s=state(0.,.5); s['reset_count']=1
    assert guard.check(s,0.,True) is None
    s=state(.1,.5); s['reset_count']=2
    assert guard.check(s,.1,True)=='ESTIMATOR_RESET'

def test_takeoff_without_ground_marker(c):
    f=ExperimentFSM(c,lambda *a:None); t=MarkerTracker(c); arm=False
    for i in range(70):
        cmd=f.step(i*.05,state(i*.05),t,.05)
        arm=arm or bool(cmd and cmd['action']=='arm')
    assert arm and f.state=='TAKEOFF'

def test_prediction_moves_without_frames_but_never_completes(c):
    from crazyflie_aruco_drop_test.prediction_guidance import PredictionGuidance
    p=PredictionGuidance(c); s=state(0.,.7)
    d=observation(0.); d['position_body_m']=[1.,0.,0.]
    p.observe(d,s)
    cmd,info=p.predict(1.,state(1.,.7),.7,.05)
    assert 0<cmd['vx']<=c['prediction_speed_mps'] and not info['completion_evidence']
    shifted=state(1.,.7); shifted['x']=100.; shifted['vx']=.2
    p.advance(1.,shifted,None)
    cmd2,info2=p.predict(1.,shifted,.7,.05)
    assert info2['relative_body_m'][0]==pytest.approx(.8)
    assert p.predict(4.,shifted,.7,.05)[0]['vx']>0
    c['prediction_expiry_enabled']=True
    assert p.predict(4.,shifted,.7,.05)[0] is None

def test_predicted_nearness_not_evidence(c):
    from crazyflie_aruco_drop_test.prediction_guidance import PredictionGuidance
    p=PredictionGuidance(c); d=observation(0.); d['position_body_m']=[.2,0,0]
    p.observe(d,state(0.,.7))
    cmd,report=p.predict(1.,state(1.,.7),.7,.05)
    assert cmd['vx']==0 and not report['completion_evidence']

def test_disarm_requires_fresh_post_command_status(c):
    f=ExperimentFSM(c,lambda *a:None); f.state='MOTOR_STOP'; f.entered=0.; f.started=0.; f.stop_sent_at=.1; f.stop_ground=True
    s=state(4.); s['block_times']['G']=0.; s['armed']=False
    f.step(4.,s,MarkerTracker(c),.05)
    assert not f.disarm_confirmed and f.abort_reason=='disarm_confirmation_missing'
    f=ExperimentFSM(c,lambda *a:None); f.state='MOTOR_STOP'; f.entered=0.; f.started=0.; f.stop_sent_at=.1; f.stop_ground=True
    s['block_times']['G']=4.
    f.step(4.,s,MarkerTracker(c),.05)
    assert f.disarm_confirmed and f.state=='COMPLETE'

def test_mass_energy_not_impact_force():
    from crazyflie_aruco_drop_test.analysis import ballistic_prediction
    p=ballistic_prediction(.035,.43)
    assert p['potential_energy_j']==pytest.approx(.1475900825)
    assert p['impact_speed_mps']==pytest.approx(2.9040866,rel=1e-5)
    assert p['impact_force_n'] is None


def test_m1_camera_profile_transform_and_intrinsics():
    from crazyflie_aruco_drop_test.camera_profile import profile,validate_calibration
    c=yaml.safe_load((ROOT/'config/test_params.yaml').read_text())
    original=profile()
    assert c['R_body_camera']==original['camera']['R_body_camera']
    assert c['t_body_camera_m']==original['camera']['t_body_camera']
    assert np.allclose(np.array(c['R_body_camera'])@np.array([0.,0.,1.])+c['t_body_camera_m'],[1.025,0.,.01])
    calibration=json.loads((ROOT/'config/camera_raw.json').read_text())
    validate_calibration(c,calibration)
    calibration['K'][0][0]+=1
    with pytest.raises(ValueError): validate_calibration(c,calibration)

@pytest.mark.parametrize('change',[{'t_body_camera_m':[0,0,0]}, {'R_body_camera':None}, {'mode':'CONTROLLED_DROP_TEST'}, {'camera_profile':'unknown'}, {'code_dimensions_verified':False}])
def test_m1_assumption_does_not_bypass_other_conditions(change):
    c=yaml.safe_load((ROOT/'config/test_params.yaml').read_text()); c.update(change)
    with pytest.raises(ValueError): validate_config(c,True)


@pytest.mark.parametrize('phase',['PREFLIGHT_CHECK','ARMING','TAKEOFF','NORMAL_LANDING','MARKER_APPROACH'])
def test_m1_flow_policy_keeps_commands_possible(c,phase):
    s=state(0.,.03); s['flow_valid']=False; s['battery']=3.35
    assert c['min_battery_v']==3.1
    assert SafetyGuard(c).check(s,0.,True,phase=phase,ground_height=.025) is None

def test_landing_operational_exception_never_masks_tof(c):
    s=state(0.,.03); s['battery']=3.; s['tof_valid']=False
    assert SafetyGuard(c).check(s,0.,True,phase='NORMAL_LANDING',allow_operational_limits=True)=='TOF_INVALID'
    s['tof_valid']=True
    assert SafetyGuard(c).check(s,0.,True,phase='NORMAL_LANDING') is None
    assert SafetyGuard(c).check(s,0.,True,phase='NORMAL_LANDING',allow_operational_limits=True) is None
    guard=SafetyGuard(c)
    for i in range(16):
        now=i*.2;s=state(now,.03);s['battery']=3.
        assert guard.check(s,now,True,phase='NORMAL_LANDING',allow_operational_limits=True)==('BATTERY_LOW' if i==15 else None)

def test_flow_xy_cap_preserves_height(c):
    from crazyflie_aruco_drop_test.safety_guard import constrain_flow_command
    s=state(0.); s['flow_valid']=False
    out=constrain_flow_command(c,s,dict(action='hover',vx=.3,vy=.4,height=.65,yaw_rate=.1))
    assert math.hypot(out['vx'],out['vy'])==pytest.approx(c['flow_invalid_max_horizontal_mps'])
    assert out['height']==.65 and out['yaw_rate']==.1

def test_no_flow_takeoff_stream_and_low_battery_boundary(c):
    f=ExperimentFSM(c,lambda *a:None); t=MarkerTracker(c); guard=SafetyGuard(c); z=.025; sent=[]
    for i in range(350):
        now=i*.05; s=state(now,z); s['flow_valid']=False; s['battery']=3.35
        assert guard.check(s,now,f.airborne,phase=f.state) is None
        out=f.step(now,s,t,.05)
        if out and out['action']=='hover':
            z=max(.025,z+float(np.clip(out['height']-z,-.01,.01)))
            if f.state=='TAKEOFF': sent.append(now)
        if f.state=='MARKER_APPROACH': break
    assert f.state=='MARKER_APPROACH' and len(sent)>20
    assert max(b-a for a,b in zip(sent,sent[1:]))<.051
    s['battery']=3.09
    assert guard.check(s,now,True,phase=f.state) is None
    start=now
    for i in range(1,17):
        now=start+i*.2;s=state(now,z);s['battery']=3.09
        assert guard.check(s,now,True,phase=f.state)==('BATTERY_LOW' if i==16 else None)

def test_actual_failed_startup_samples_no_longer_rejected(c):
    samples=json.loads((ROOT/'tests/fixtures/startup_94c88a03.json').read_text())
    guard=SafetyGuard(c)
    assert any(not s['flow_valid'] for s in samples)
    assert min(s['battery'] for s in samples)<3.5
    for s in samples:
        assert guard.check(s,s['host_time'],True,phase='TAKEOFF',ground_height=.025) is None

def test_takeoff_target_rises_even_if_ekf_z_falls(c):
    from crazyflie_aruco_drop_test.safety_guard import height_command_valid
    f=ExperimentFSM(c,lambda *a:None); f.started=0.; f.entered=0.; f.state='TAKEOFF'; f.height=.025; f.ground=.025
    targets=[]
    for i in range(50):
        s=state(i*.05,max(-.02,.025-i*.001))
        cmd=f.step(i*.05,s,MarkerTracker(c),.05)
        assert height_command_valid(c,cmd,s,'TAKEOFF')
        targets.append(cmd['height'])
    assert all(b>=a for a,b in zip(targets,targets[1:]))
    assert targets[-1]==pytest.approx(min(.525,c['takeoff_height_m']))

def test_takeoff_exception_does_not_allow_unsafe_height_or_other_phases(c):
    from crazyflie_aruco_drop_test.safety_guard import height_command_valid
    cmd=dict(height=.3,vx=0.,vy=0.,yaw_rate=0.); s=state(0.,.025)
    assert height_command_valid(c,cmd,s,'TAKEOFF')
    assert not height_command_valid(c,cmd,s,'NORMAL_LANDING')
    cmd['height']=c['takeoff_height_m']+.2
    assert not height_command_valid(c,cmd,s,'TAKEOFF')
    cmd['height']=.3; s['z']=-.04
    assert height_command_valid(c,cmd,s,'TAKEOFF')
    assert not height_command_valid(c,cmd,s,'NORMAL_LANDING')

def test_m1_telemetry_delay_window(c):
    c['telemetry_age_checks']=True
    s=state(1.,.1); s['block_times']={b:.5 for b in 'ABDEFG'}
    assert SafetyGuard(c).check(s,1.,True,phase='TAKEOFF',ground_height=.025) is None
    s['block_times']['A']=.2
    assert SafetyGuard(c).check(s,1.,True,phase='TAKEOFF')=='TELEMETRY_TIMEOUT_A'
    s['block_times']['A']=.5; s['block_times']['G']=-1.5
    assert SafetyGuard(c).check(s,1.,True,phase='TAKEOFF',ground_height=.025) is None


def test_takeoff_profile_matches_m1_immediate_branch(c):
    from crazyflie_aruco_drop_test.m1_takeoff import takeoff_step
    for height in (.025,.1,.4,.635):
        for z in (.02,.3,.60):
            s=state(0.,z); target=.635; dt=.05
            cmd,reached=takeoff_step(height,target,dt,s,c)
            expected=height+float(np.clip(target-height,-c['takeoff_speed_mps']*dt,c['takeoff_speed_mps']*dt))
            assert cmd['height']==pytest.approx(expected)
            assert reached==(abs(z-target)<.10 and abs(expected-target)<.01 and s['flying'])
            assert (cmd['vx'],cmd['vy'],cmd['yaw_rate'])==(0,0,0)
    s=state(0.,.635); s['flying']=False
    assert not takeoff_step(.635,.635,.05,s,c)[1]


@pytest.mark.parametrize('enabled,mode,expected',[(False,'DRY_RUN',False),(True,'DRY_RUN',True),(True,'BENCH_TEST',False)])
def test_estimator_reset_matches_m1_only_on_flight_start(c,monkeypatch,enabled,mode,expected):
    from types import SimpleNamespace as N
    import crazyflie_aruco_drop_test.radio_bridge as bridge
    seen={}
    class Transport:
        def __init__(self,*args,**kwargs):
            seen.update(kwargs); self.cf=N(log=N(toc=N(toc={})),param=N(toc=N(toc={})))
    monkeypatch.setattr(bridge,'Radio',Transport)
    c.update(enable_flight=enabled,mode=mode)
    bridge.RadioBridge(c,N(event=lambda *a,**k:None))
    assert seen['reset_before_logging'] is expected


def test_initial_forward_search_without_anchor_is_bounded(c):
    from crazyflie_aruco_drop_test.initial_search import InitialSearch
    search=InitialSearch(c); distance=0.
    for i in range(500):
        cmd,report=search.command(i*.05,state(i*.05,.65),.65,.05)
        if cmd:
            assert 0<=cmd['vx']<=c['initial_search_speed_mps'] and cmd['height']==.65
            distance+=cmd['vx']*.05
    assert distance==pytest.approx(c['initial_search_forward_m'])
    assert search.exhausted
    assert search.command(30.,state(30.,.65),.65,.05)[0] is None

def test_initial_search_preserves_heading_and_uses_displacement(c):
    from crazyflie_aruco_drop_test.initial_search import InitialSearch
    search=InitialSearch(c); s=state(0.,.65); s['yaw']=0.
    assert search.command(0.,s,.65,.05)[0]['vx']>0
    s['yaw']=.5
    cmd,_=search.command(.1,s,.65,.05)
    assert cmd['vx']==0 and cmd['yaw_rate']<0
    s['x']=1.3
    assert search.command(.2,s,.65,.05)[0] is None

def test_initial_search_handoff_approaches_on_first_valid_pose(c):
    f=ExperimentFSM(c,lambda *a:None); f.started=0.; f.entered=0.; f.state='MARKER_LOST'; f.height=.65; f.ground=.025; f.airborne=True
    tracker=MarkerTracker(c)
    assert f.step(0.,state(0.,.65),tracker,.05)['vx']>0
    for i in range(1,20):
        now=i*.05; d=observation(now,i); d['position_body_m']=[1.5,0,0]; tracker.update(d)
        cmd=f.step(now,state(now,.65),tracker,.05)
        if i==1: assert cmd['vx']==pytest.approx(c['max_forward_mps'])
        if f.state=='MARKER_APPROACH': break
    assert f.state=='MARKER_APPROACH' and f.predictor.anchor is not None

def test_telemetry_age_disabled_still_requires_data_and_sensor_health(c):
    s=state(0.,.65)
    assert c['telemetry_age_checks'] is False
    assert SafetyGuard(c).check(s,100.,True,phase='MARKER_LOST') is None
    del s['block_times']['G']
    assert SafetyGuard(c).check(s,100.,True,phase='MARKER_LOST')=='TELEMETRY_MISSING_G'
    s=state(0.,.65); s['tof_valid']=False
    assert SafetyGuard(c).check(s,100.,True)=='TOF_INVALID'
    s['tof_valid']=True; c['mode']='CONTROLLED_DROP_TEST'
    assert SafetyGuard(c).check(s,100.,True)=='TELEMETRY_TIMEOUT_A'

def test_radio_snapshot_does_not_turn_old_valid_health_into_timeout(c):
    import threading
    from crazyflie_aruco_drop_test.radio_bridge import RadioBridge
    bridge=RadioBridge.__new__(RadioBridge); bridge.c=c; bridge.lock=threading.Lock(); bridge.connected=True
    good=(1<<24)|(1<<25)|(1<<27)
    bridge.data={'ddHealth.tofHealth':good,'ddHealth.flowHealth':good}
    bridge.times={'A':0.,'E':0.,'D':0.}
    assert bridge.snapshot(100.)['tof_valid']
    c['telemetry_age_checks']=True
    assert not bridge.snapshot(100.)['tof_valid']

def test_m1_ground_readiness_matches_original_source(c):
    import ast
    from types import SimpleNamespace
    from crazyflie_aruco_drop_test.m1_startup import ground_ready
    original=ROOT.parent/'cf_mission1/cf_mission1/m1_runtime.py'
    tree=ast.parse(original.read_text())
    node=next(n for n in ast.walk(tree) if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='grounded' for t in n.targets))
    expression=compile(ast.Expression(node.value),str(original),'eval')
    trial=dict(vertical_takeoff=True,landing_tof_max_m=.03,ground_body_z=.04,landing_height_tolerance_m=.04)
    for vx in (0.,.3,.6,1.5):
        for vz in (0.,.03,.06):
            for z in (.02,.04,.1):
                s=state(0.,z); s.update(vx=vx,vz=vz,tof=.9,flow_valid=False)
                m1state=SimpleNamespace(velocity=np.array([0.,0.,vz]),ekf_z=z)
                expected=eval(expression,{'np':np,'abs':abs},{'trial':trial,'tof':s['tof'],'state':m1state})
                assert ground_ready(c,s)==bool(expected)

def test_startup_does_not_layer_navigation_guards(c):
    s=state(0.,.02); s.update(vx=.8,vy=-.7,x=100.,y=-50.,tof=0.,tof_valid=False,flow_valid=False)
    for phase in ('PREFLIGHT_CHECK','ARMING','TAKEOFF'):
        assert SafetyGuard(c).check(s,0.,phase=='TAKEOFF',phase=phase,ground_height=.02) is None
    assert SafetyGuard(c).check(s,0.,True,phase='MARKER_APPROACH')=='TOF_INVALID'
    s['z']=.13
    assert SafetyGuard(c).check(s,0.,True,phase='TAKEOFF',ground_height=.02)=='TOF_INVALID'

def test_m1_startup_retains_real_m1_conditions(c):
    s=state(0.,.02); s['position_variances']=[100.,100.,.6]
    assert SafetyGuard(c).check(s,0.,False,phase='PREFLIGHT_CHECK')=='EKF_VARIANCE_EXCESSIVE'
    s['position_variances']=[100.,100.,.1]; s['roll']=21.
    assert SafetyGuard(c).check(s,0.,False,phase='PREFLIGHT_CHECK')=='VERTICAL_MODE_EXCESSIVE_TILT'
    s['roll']=0.; s['vz']=2.1
    assert SafetyGuard(c).check(s,0.,False,phase='PREFLIGHT_CHECK')=='IMPLAUSIBLE_VERTICAL_VELOCITY'

def test_real_stationary_flow_drift_reaches_arming_and_takeoff(c):
    from crazyflie_aruco_drop_test.m1_startup import ground_ready
    samples=json.loads((ROOT/'tests/fixtures/startup_6c36023a.json').read_text())
    assert max(math.hypot(s['vx'],s['vy']) for s in samples)>.4
    guard=SafetyGuard(c); f=ExperimentFSM(c,lambda *a:None); tracker=MarkerTracker(c); actions=[]
    for s in samples:
        now=s['host_time']
        reason=guard.check(s,now,f.airborne,phase=f.state,ground_height=f.ground)
        assert reason is None
        out=f.step(now,s,tracker,.05)
        if out: actions.append(out)
    assert any(a['action']=='arm' for a in actions)
    assert sum(a['action']=='hover' for a in actions)>10
    assert f.state=='TAKEOFF'  # Original run contains no actual takeoff, so don't claim completion.
    assert all(a.get('vx',0.)==0 and a.get('vy',0.)==0 for a in actions)

def test_horizontal_handoff_matches_original_m1_condition(c):
    import ast
    from types import SimpleNamespace as N
    from crazyflie_aruco_drop_test.m1_takeoff import takeoff_step
    original=ROOT.parent/'cf_mission1/cf_mission1/m1_runtime.py'
    tree=ast.parse(original.read_text())
    assignment=next(n for n in ast.walk(tree) if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='reached' for t in n.targets))
    expression=compile(ast.Expression(assignment.value),str(original),'eval')
    for z in (.50,.60,.635,.70):
        for speed in (.0,.3,.36):
            for height in (.5,.635):
                s=state(0.,z); s['vx']=speed
                cmd,reached=takeoff_step(height,.635,.05,s,c)
                original_result=eval(expression,{'np':np,'abs':abs},{'immediate':True,'state':N(position=np.array([0,0,z+.015]),velocity=np.array([speed,0,0])),'target':.65,'local_target':.635,'self':N(height=cmd['height']),'raw_speed':speed,'trial':{'airborne_speed_limit':.35}})
                assert reached==bool(original_result)

def test_handoff_has_no_extra_stop_dwell_and_rebases_xy(c):
    f=ExperimentFSM(c,lambda *a:None); f.started=0.; f.entered=0.; f.state='TAKEOFF'; f.height=.635; f.ground=.025; f.takeoff_local_target=.635
    s=state(.05,.60); s.update(x=50.,y=-30.,vx=.3)
    cmd=f.step(.05,s,MarkerTracker(c),.05)
    assert f.state=='MARKER_APPROACH' and cmd['mode']=='takeoff_hover'
    guard=SafetyGuard(c); guard.begin_navigation(s)
    s['vx']=.49
    assert guard.check(s,.05,True,phase='MARKER_APPROACH') is None
    assert guard.origin==(50.,-30.)


def test_marker_stop_mode_no_ascent_and_explicit_approval(c):
    c.update(mode='MARKER_STOP_TEST',air_stop_launch_approved=True)
    f=ExperimentFSM(c,lambda *a:None); f.started=0.; f.entered=0.; f.state='MARKER_APPROACH'; f.height=.65; f.ground=.01; f.airborne=True
    tracker=MarkerTracker(c); action=None
    for i in range(60):
        now=i*.05; tracker.update(observation(now,i,True))
        action=f.step(now,state(now,.65),tracker,.05)
        assert f.state not in ('ASCEND_10CM','STABILIZE','NORMAL_LANDING')
        if action and action['action']=='approved_stop': break
    assert action['action']=='approved_stop' and f.target is None
    class Radio:
        calls=0
        def stop(self): self.calls+=1
    radio=Radio(); stopper=MotorStopInterface(c,lambda *a:None)
    stopper.execute(radio,state(now,.65),now,f.approved_at,detection=tracker.last,visual_stable=True)
    assert radio.calls==1
    with pytest.raises(RuntimeError): stopper.execute(radio,state(now,.65),now,f.approved_at,detection=tracker.last,visual_stable=True)

@pytest.mark.parametrize('fault',['approval','stale_image','stale_state','far','misaligned','predicted','moving','height','unstable'])
def test_marker_air_stop_rejects_missing_evidence(c,fault):
    from crazyflie_aruco_drop_test.marker_stop_guard import marker_stop_reason
    c.update(mode='MARKER_STOP_TEST',air_stop_launch_approved=True)
    s=state(10.,.65); d=observation(10.,1,True); stable=True
    if fault=='approval': c['air_stop_launch_approved']=False
    if fault=='stale_image': d['received']=0.
    if fault=='stale_state': s['block_times']['A']=0.
    if fault=='far': d['depth_m']=1.
    if fault=='misaligned': d['position_body_m']=[.16,.11,0.]
    if fault=='predicted': d['predicted']=True
    if fault=='moving': s['vx']=.3
    if fault=='height': s['z']=1.5
    if fault=='unstable': stable=False
    assert marker_stop_reason(c,s,d,10.,stable)
    class Radio:
        def stop(self): raise AssertionError('must not transmit')
    with pytest.raises(ValueError): MotorStopInterface(c,lambda *a:None).execute(Radio(),s,10.,10.,detection=d,visual_stable=stable)

def test_missing_detection_retains_anchor_and_predicts_without_flow(c):
    f=ExperimentFSM(c,lambda *a:None); f.started=0.; f.entered=0.; f.state='MARKER_LOST'; f.height=.65; f.ground=.01; f.airborne=True
    tracker=MarkerTracker(c); d=observation(0.); d['position_body_m']=[2.,0.,0.]; tracker.update(d)
    cmd=f.step(0.,state(0.,.65),tracker,.05)
    assert cmd['vx']==pytest.approx(c['max_forward_mps'])
    requested_travel=0.
    for i in range(1,81):
        now=i*.05; s=state(now,.65); s['flow_valid']=False; s['x']=100.
        tracker.update(dict(valid=False,frame_id=i+1,received=now))
        requested_travel+=cmd["vx"]*.05
        f.last_sent_command=cmd; cmd=f.step(now,s,tracker,.05)
        assert cmd['vx']>0 and cmd['action']=='hover'
        assert tracker.last is d
    assert f.predictor.motion_source=='command_model_not_measured'
    assert f.predictor.relative_world[0]==pytest.approx(2.-requested_travel,abs=.02)
    assert f.state=='MARKER_LOST'

def test_m3_starts_only_after_stable_takeoff(c):
    c['m3_enabled']=True
    f=ExperimentFSM(c,lambda *a:None); f.started=0.; f.entered=0.; f.state='TAKEOFF'; f.height=.97; f.takeoff_local_target=.97; f.ground=.01; f.airborne=True; f.arm_requested_at=0.
    tracker=MarkerTracker(c)
    f.step(1.,state(1.,.97),tracker,.05)
    assert f.state=='POST_TAKEOFF_STABILIZE'
    for i in range(10):
        now=1.05+i*.05; s=state(now,.97); s['vz']=.2
        out=f.step(now,s,tracker,.05)
        assert f.state=='POST_TAKEOFF_STABILIZE' and out['vx']==out['vy']==0
    for i in range(24):
        now=2.+i*.05; f.step(now,state(now,.97),tracker,.05)
        if f.state=='MARKER_APPROACH': break
    assert f.state=='MARKER_APPROACH'

def test_current_profile_65_percent_marker_height_no_ascent():
    c=yaml.safe_load((ROOT/'config/test_params.yaml').read_text())
    assert c['marker_center_height_m']==1.
    assert c['takeoff_height_m']==pytest.approx(.65*c['marker_center_height_m'])
    assert c['experiment_stage']=='APPROACH_ONLY' and c['ascent_m']==0
    assert c['m3_session']['pad_width_m']==c['m3_session']['pad_length_m']==.22

def test_m3_worker_shared_link_nonblocking_and_status(c):
    import time
    from types import SimpleNamespace
    from crazyflie_aruco_drop_test.m3_runtime import M3Runtime
    from crazyflie_aruco_drop_test.m3_host.m3_protocol import Status,Reason,Surface
    class Client:
        def __init__(self,cf): self.cf=cf; self.last_error=None; self.calls=0; self.status=None; self.closed=False
        def start(self,config):
            time.sleep(.03); self.calls+=1
            self.status=Status(Reason.OK,1,1,100,Surface.WAIT,1,0,0,65535,65535,0,0,0)
        def latest_status(self): return self.status
        def close(self): self.closed=True
    events=[]; logger=SimpleNamespace(event=lambda n,d:events.append(n),log=lambda *a:None)
    cf=object(); runtime=M3Runtime(cf,c,logger,Client)
    try:
        assert runtime.client.cf is cf and runtime.client.calls==0
        runtime.start_after_stabilized();runtime.start_after_stabilized()
        deadline=time.monotonic()+1
        while not runtime.report['active'] and time.monotonic()<deadline: time.sleep(.01)
        assert runtime.client.calls==1 and runtime.report['active'] and not runtime.report['observations_ready']
        with pytest.raises(ValueError): runtime.submit({'frame_id':'cf_world','capture_time_verified':False})
    finally: runtime.close()
    assert runtime.client.closed


def test_marker_stop_travel_abort_holds_height_instead_of_descending(c):
    c['mode']='MARKER_STOP_TEST'
    f=ExperimentFSM(c,lambda *a:None); f.started=0.; f.entered=0.; f.state='MARKER_APPROACH'; f.airborne=True; f.height=.97; f.takeoff_local_target=.97; f.ground=.01
    f.abort(10.,'TRAVEL_LIMIT')
    assert f.state=='APPROACH_HOLD'
    for now in (10.1,20.,200.):
        out=f.step(now,state(now,.92),MarkerTracker(c),.05)
        assert out['height']==.97 and out['vx']==out['vy']==0 and f.state=='APPROACH_HOLD'
    f.abort(201.,'operator_signal')
    assert f.state=='NORMAL_LANDING'

def test_marker_stop_near_uses_metric_lateral_band(c):
    c['mode']='MARKER_STOP_TEST';d=observation(0.,close=True)
    d.update(error=[.08,.4],yaw_error_rad=.15,width_fraction=.55,height_fraction=.5,depth_m=.20)
    assert near(c,d)
    d['yaw_error_rad']=.5
    assert near(c,d) # yaw no longer blocks metric centering
    d['position_body_m']=[.2,.11,0.]
    assert not near(c,d)
    d['error'][0]=0.;d['depth_m']=.4
    assert not near(c,d)

def test_fixed_height_real_run_replay(c):
    p=Path(__file__).resolve().parents[3]/'runs'/'aruco_drop/2026-11-18_17-03-45_066c6c38/detections.csv'
    if not p.exists(): pytest.skip('flight recording unavailable')
    import csv
    for row in csv.DictReader(p.open()):
        d=json.loads(row['payload_json'])
        if d['valid']:
            assert command(c,d,.9767098119854927,.05)['height']==.9767098119854927

def test_fixed_height_does_not_reject_last_flight_height_difference(c):
    from crazyflie_aruco_drop_test.safety_guard import height_command_valid
    cmd=dict(height=.648,vx=0.,vy=0.,yaw_rate=0.)
    assert height_command_valid(c,cmd,state(0.,.520),'MARKER_APPROACH',locked_height=.648)
    assert not height_command_valid(c,cmd,state(0.,.520),'MARKER_APPROACH',locked_height=.9)
    assert not height_command_valid(c,cmd,state(0.,float('nan')),'MARKER_APPROACH',locked_height=.648)

def test_short_tof_dropout_recovers_without_latched_fault(c):
    g=SafetyGuard(c)
    assert g.check(state(0.,.98),0.,True,phase='MARKER_LOST') is None
    for now in (.1,.15):
        s=state(now,.98);s.update(tof_valid=False,tof=.905)
        assert g.check(s,now,True,phase='MARKER_LOST') is None
        assert g.tof_grace_active
    assert g.check(state(.2,.98),.2,True,phase='MARKER_LOST') is None
    assert not g.tof_grace_active
    s=state(.8,.98);s['tof_valid']=False
    assert g.check(s,.8,True,phase='MARKER_LOST')=='TOF_INVALID'

def test_tof_grace_does_not_hide_bad_estimator_or_attitude(c):
    g=SafetyGuard(c);g.check(state(0.,.98),0.,True,phase='MARKER_LOST')
    s=state(.1,.98);s.update(tof_valid=False,estimator_valid=False)
    assert g.check(s,.1,True,phase='MARKER_LOST')=='ESTIMATOR_INVALID'
    s.update(estimator_valid=True,roll=40.)
    assert g.check(s,.1,True,phase='MARKER_LOST')=='ATTITUDE_LIMIT'

def test_171458_actual_tof_gap_replay(c):
    import csv
    p=Path(__file__).resolve().parents[3]/'runs'/'aruco_drop/2026-11-18_17-14-58_c571861b/telemetry.csv'
    if not p.exists():pytest.skip('recording unavailable')
    g=SafetyGuard(c);grace=0;recovered=False
    for row in csv.DictReader(p.open()):
        s=json.loads(row['payload_json']);now=s['host_time']
        if not 14335.30<=now<=14335.82:continue
        assert g.check(s,now,True,phase='MARKER_LOST') is None
        if g.tof_grace_active:grace+=1
        elif grace:recovered=True
    assert grace==2 and recovered


def test_marker_stop_continues_on_tof_health_flag_with_valid_estimator(c):
    c['mode']='MARKER_STOP_TEST'
    g=SafetyGuard(c)
    s=state(1.,1.);s.update(tof_valid=False,tof=.5)
    assert g.check(s,1.,True,phase='MARKER_LOST') is None
    s=state(10.,1.);s.update(tof_valid=False,tof=.5)
    assert g.check(s,10.,True,phase='MARKER_APPROACH') is None
    s['estimator_valid']=False
    assert g.check(s,10.,True,phase='MARKER_APPROACH')=='ESTIMATOR_INVALID'
    s.update(estimator_valid=True,connected=False)
    assert g.check(s,10.,True,phase='MARKER_APPROACH')=='CONNECTION_LOST'


def test_pad_projection_requires_observed_pose_and_inside_region(c):
    from crazyflie_aruco_drop_test.approach_controller import pad_projection_close
    c.update(mode='MARKER_STOP_TEST',require_pad_projection=True)
    d=observation(0.,close=True)
    assert not pad_projection_close(c,d)
    d.update(normal_camera=[0.,0.,1.],position_body_m=[.20,0.,-.01])
    assert pad_projection_close(c,d)
    d['position_body_m']=[.25,0.,-.01]
    assert not pad_projection_close(c,d)
    d['position_body_m']=[.18,.1,-.01]
    assert not pad_projection_close(c,d)

def test_pad_world_geometry_and_uncertainty(c):
    from crazyflie_aruco_drop_test.pad_observation import PadObservationBuilder
    b=PadObservationBuilder(c);s=state(10.,1.);s['yaw']=math.pi/2;b.add_state(s)
    d=observation(10.,close=True)
    d.update(marker_id=4,observation_time_valid=True,observation_monotonic_s=10.,time_uncertainty_s=.01,
             normal_camera=[0.,0.,1.],position_body_m=[.2,0.,0.],bbox=[0,0,100,100],reprojection_error_px=.3)
    payload,report=b.build(d,10.01)
    assert payload['pad']['relative_world_m']==pytest.approx([0.,.05,-.73])
    assert payload['pad']['yaw_world_rad']==pytest.approx(math.pi/2)
    assert payload['rover']['velocity_world_mps']==[0.,0.,0.]
    assert payload['pad']['position_sigma_m']>0.01
    assert report['motion_source']=='operator_confirmed_stationary_scene_model'
    d['observation_time_valid']=False
    with pytest.raises(ValueError):b.build(d,10.01)
    d['observation_time_valid']=True;d['time_uncertainty_s']=.03
    with pytest.raises(ValueError):b.build(d,10.01)
    d['time_uncertainty_s']=.01
    with pytest.raises(ValueError):b.build(d,11.)

def test_m3_wire_contains_combined_camera_clock_uncertainty():
    import threading,struct
    from types import SimpleNamespace
    from crazyflie_aruco_drop_test.m3_host.m3_client import M3Client,M3Error
    from crazyflie_aruco_drop_test.m3_host.m3_protocol import Config,PadObservation,RoverMotion
    client=M3Client.__new__(M3Client)
    client._publish_lock=threading.Lock();client._condition=threading.Condition();client._active=True
    client.config=Config(stationary=True,target_id=4);client.session=1;client._seq=0
    client._last_pad_time=client._last_motion_time=None
    client.latest_status=lambda:SimpleNamespace(active=True)
    client._stamp=lambda t:(1000,4)
    packets=[];client.cf=SimpleNamespace(appchannel=SimpleNamespace(send_packet=packets.append))
    pad=PadObservation(1.,(.05,0.,-.73),.02,target_id=4)
    motion=RoverMotion(1.,(0.,0.,0.),.01,target_id=4)
    client.send_observation(pad,motion,.010)
    assert len(packets)==2
    assert struct.unpack_from('<H',packets[0],28)[0]==14
    assert struct.unpack_from('<H',packets[1],26)[0]==14
    client._last_pad_time=client._last_motion_time=None
    with pytest.raises(M3Error):client.send_observation(pad,motion,.022)
    assert len(packets)==2

def test_camera_uses_receive_time_and_sends_no_reply(monkeypatch):
    import struct
    from crazyflie_aruco_drop_test.camera_receiver import NanoCamera
    metadata=bytearray(148);struct.pack_into('<BHHBBBI',metadata,0,10,160,160,1,0,1,1000000)
    frame=bytes(metadata)+bytes(25600)
    # CPX buffers arrive in legal 4088-byte chunks.
    payload=struct.pack('<BBII2x',0x10,1,len(frame),0)+frame[:2000]
    wire=struct.pack('<HBB',len(payload),3|(4<<3),6)+payload
    for start in range(2000,len(frame),2000):
        payload=bytes([0x11,0,0,0])+frame[start:start+2000]
        wire+=struct.pack('<HBB',len(payload),3|(4<<3),6)+payload
    class Socket:
        def __init__(self):self.data=wire;self.sent=[]
        def setsockopt(self,*a):pass
        def settimeout(self,*a):pass
        def recv(self,n):out=self.data[:n];self.data=self.data[n:];return out
        def sendall(self,data):self.sent.append(data)
    sock=Socket();monkeypatch.setattr('socket.create_connection',lambda *a,**kw:sock)
    camera=NanoCamera('test');image,_=camera.receive()
    assert image.shape==(160,160) and camera.timing['observation_time_valid']
    assert camera.timing['timing_source']=='host_receive'
    assert camera.timing['exposure_time_known'] is False and sock.sent==[]

def test_m3_runtime_transmits_pad_and_motion_on_shared_client(c):
    import time
    from types import SimpleNamespace
    from crazyflie_aruco_drop_test.m3_runtime import M3Runtime
    from crazyflie_aruco_drop_test.m3_host.m3_protocol import Status,Reason,Surface
    class Client:
        def __init__(self,cf):self.last_error=None;self.status=None;self.sent=[]
        def start(self,config):self.status=Status(Reason.OK,1,1,100,Surface.WAIT,1,0,0,65535,65535,0,0,0)
        def latest_status(self):return self.status
        def send_observation(self,*args):self.sent.append(args);return (2,3)
        def close(self):pass
    runtime=M3Runtime(object(),c,SimpleNamespace(log=lambda *a:None,event=lambda *a:None),Client)
    try:
        runtime.start_after_stabilized()
        end=time.monotonic()+1
        while runtime.start_ack_time is None and time.monotonic()<end:time.sleep(.005)
        now=time.monotonic()
        runtime.submit(dict(frame_id='cf_world',capture_time_verified=True,capture_uncertainty_s=.005,
          pad=dict(captured_monotonic_s=now,relative_world_m=[.05,0.,-.73],position_sigma_m=.02,target_id=4),
          rover=dict(captured_monotonic_s=now,velocity_world_mps=[0.,0.,0.],velocity_sigma_mps=.01,target_id=4)))
        while runtime.observations_sent==0 and time.monotonic()<end:time.sleep(.005)
        assert runtime.observations_sent==1
        pad,motion,uncertainty=runtime.client.sent[0]
        assert pad.relative_world_m==[.05,0.,-.73] and motion.target_id==4 and uncertainty==.005
    finally:runtime.close()


def test_marker_navigation_timeout_is_not_abort_when_enabled(c):
    c.update(mode='MARKER_STOP_TEST',continue_navigation_on_timeout=True)
    f=ExperimentFSM(c,lambda *a:None);f.started=0.;f.entered=0.;f.height=1.;f.state='MARKER_APPROACH';f.airborne=True
    tracker=MarkerTracker(c);d=observation(1000.);d['error']=[.2,0.];tracker.update(d)
    out=f.step(1000.,state(1000.,1.),tracker,.05)
    assert out['action']=='hover' and f.abort_reason is None and f.state=='MARKER_APPROACH'

def test_m3_expired_base_restarts_but_risk_does_not(c):
    import time
    from types import SimpleNamespace
    from crazyflie_aruco_drop_test.m3_runtime import M3Runtime
    from crazyflie_aruco_drop_test.m3_host.m3_protocol import Status,Reason,Surface
    clients=[];events=[]
    class Client:
        def __init__(self,cf):self.last_error=None;self.status=None;self.sent=[];clients.append(self)
        def start(self,config):self.status=Status(Reason.OK,1,1,100,Surface.WAIT,1,0,0,65535,65535,0,0,0)
        def latest_status(self):return self.status
        def send_observation(self,*args):self.sent.append(args);return (2,3)
        def close(self):pass
    runtime=M3Runtime(object(),c,SimpleNamespace(log=lambda *a:None,event=lambda n,d:events.append((n,d))),Client)
    def wait(condition):
        end=time.monotonic()+1
        while not condition() and time.monotonic()<end:time.sleep(.005)
        assert condition()
    def submit():
        now=time.monotonic()
        runtime.submit(dict(frame_id='cf_world',observation_time_valid=True,time_reference='host_receive',capture_uncertainty_s=.001,
          pad=dict(captured_monotonic_s=now,relative_world_m=[.05,0.,-.73],position_sigma_m=.02,target_id=4),
          rover=dict(captured_monotonic_s=now,velocity_world_mps=[0.,0.,0.],velocity_sigma_mps=.01,target_id=4)))
    try:
        runtime.start_after_stabilized();wait(lambda:runtime.start_ack_time is not None)
        clients[0].status=Status(Reason.EXPIRED,1,1,200,Surface.BASE,0,0,0,65535,65535,0,0,0)
        submit();wait(lambda:len(clients)==2 and runtime.client.status is not None)
        submit();wait(lambda:runtime.observations_sent==1)
        clients[1].status=Status(Reason.EXPIRED,1,1,300,Surface.EXIT,2,0,0,65535,65535,0,0,0)
        submit();wait(lambda:any('exposure risk' in str(d) for n,d in events))
        assert len(clients)==2 and runtime.observations_sent==1
    finally:runtime.close()


def test_m3_does_not_activate_empty_session_before_observation(c):
    import time
    from types import SimpleNamespace
    from crazyflie_aruco_drop_test.m3_runtime import M3Runtime
    from crazyflie_aruco_drop_test.m3_host.m3_protocol import Status,Reason,Surface
    c['m3_start_requires_observation']=True
    class Client:
        def __init__(self,cf):self.last_error=None;self.start_calls=0;self.status=None
        def sync(self):
            self.status=Status(Reason.OK,1,1,100,Surface.BASE,0,65535,65535,65535,65535,0,0,0)
            return self.status
        def start(self,config):self.start_calls+=1
        def latest_status(self):return self.status
        def close(self):pass
    events=[];r=M3Runtime(object(),c,SimpleNamespace(log=lambda *a:None,event=lambda n,d:events.append(n)),Client)
    try:
        r.start_after_stabilized();end=time.monotonic()+1
        while 'M3_READY_FOR_OBSERVATION' not in events and time.monotonic()<end:time.sleep(.005)
        assert 'M3_READY_FOR_OBSERVATION' in events
        assert r.client.start_calls==0 and not r.report['active']
    finally:r.close()


def tof_sequence(c,distance=.57):
    c.update(mode='MARKER_STOP_TEST',tof_jump_stop_enabled=True,air_stop_launch_approved=True)
    events=[]; f=ExperimentFSM(c,lambda e,d:events.append((e,d)))
    f.started=0.; f.state='MARKER_ALIGNMENT'; f.entered=0.; f.airborne=True
    f.height=1.; f.takeoff_local_target=1.
    t=MarkerTracker(c)
    for i in range(5):
        d=observation(-.1+i*.05,i)
        d.update(position_body_m=[distance,0.,0.],normal_camera=[0.,0.,1.])
        t.update(d)
    f.step(.1,dict(state(.1,1.),yaw=0.),t,.05)
    return f,t,events


@pytest.mark.parametrize('tof,valid',[(.75,True),(.75,False)])
def test_raw_jump_stops_same_tick_without_additional_motion(c,tof,valid):
    f,t,events=tof_sequence(c)
    s=dict(state(.2,1.),tof=tof,tof_valid=valid,yaw=0.)
    assert f.step(.2,s,t,.05)=={'action':'tof_stop'}
    assert f.state!='TOF_FORWARD'
    radio=type('Radio',(),{'stop':lambda self:setattr(self,'stopped',True)})()
    stopper=MotorStopInterface(c,lambda *a:None)
    stopper.execute(radio,s,.2,f.approved_at,tof_triggered_at=f.tof_triggered_at)
    assert stopper.latched and radio.stopped
    assert sum(e=='TOF_STOP_TRIGGERED' for e,d in events)==1


@pytest.mark.parametrize('fault',['small','health_only','duplicate','stale','unapproved','dry_run','takeoff'])
def test_raw_stop_requires_fresh_range_jump_and_authorization(c,fault):
    f,t,_=tof_sequence(c); s=dict(state(.2,1.),tof=.75,yaw=0.)
    if fault=='small': s['tof']=.95
    if fault=='health_only': s.update(tof=1.,tof_valid=False)
    if fault=='duplicate': s['block_times']['E']=.1
    if fault=='stale': s['block_times']['E']=-1.
    if fault=='unapproved': c['air_stop_launch_approved']=False
    if fault=='dry_run': c['mode']='DRY_RUN'
    if fault=='takeoff': f.state='TAKEOFF'
    f.step(.2,s,t,.05)
    assert f.tof_triggered_at is None


def test_raw_stop_latch_persists_after_marker_loss_without_expiry(c):
    f,t,_=tof_sequence(c); f.state='MARKER_LOST'
    for now in (.2,1.,5.,8.7):
        f.check_tof_trigger(now,dict(state(now,1.),yaw=0.),t)
    assert f.step(8.75,dict(state(8.75,1.),tof=.68,yaw=0.),t,.05)=={'action':'tof_stop'}
    f,t,_=tof_sequence(c); f.state='MARKER_LOST'
    f.check_tof_trigger(11.,dict(state(11.,1.),yaw=0.),t)
    assert f.check_tof_trigger(11.05,dict(state(11.05,1.),tof=.68,yaw=0.),t)


def test_raw_queue_preserves_short_dip_recovered_before_control_tick(c):
    f,t,_=tof_sequence(c)
    s=dict(state(.2,1.),yaw=0.,tof_samples=[dict(stamp=.15,range_m=.65),dict(stamp=.18,range_m=1.)])
    assert f.step(.2,s,t,.05)=={'action':'tof_stop'}


def test_stop_never_requires_recovered_tof_or_stationary_vehicle(c):
    f,t,_=tof_sequence(c); s=dict(state(.2,1.),tof=.75,tof_valid=False,vx=.3,yaw=0.)
    f.check_tof_trigger(.2,s,t)
    stop=MotorStopInterface(c,lambda *a:None)
    with pytest.raises(ValueError): stop.execute(None,s,.2,f.approved_at)
    radio=type('Radio',(),{'stop':lambda self:None})()
    stop.execute(radio,s,.2,f.approved_at,tof_triggered_at=f.tof_triggered_at)
    f.transition('MOTOR_STOP',.2); f.stop_sent_at=.2
    f.step(4.,s,t,.05)
    assert f.finished and f.abort_reason=='disarm_confirmation_missing'


def test_radio_stop_attempts_disarm_even_if_stop_packet_fails():
    from types import SimpleNamespace
    from crazyflie_aruco_drop_test.radio_bridge import RadioBridge
    calls=[]
    def fail_stop():
        calls.append('stop'); raise OSError('radio send failed')
    bridge=RadioBridge.__new__(RadioBridge)
    bridge.seq=0; bridge.stopped=False
    bridge.log=SimpleNamespace(log=lambda *a:None)
    bridge.transport=SimpleNamespace(cf=SimpleNamespace(commander=SimpleNamespace(send_stop_setpoint=fail_stop)),arm=lambda enabled:calls.append(('arm',enabled)))
    with pytest.raises(OSError): bridge.stop()
    assert calls==['stop',('arm',False)] and bridge.stopped
    with pytest.raises(RuntimeError): bridge.send({},'MARKER_APPROACH')


@pytest.mark.parametrize('change',[{'tof_marker_arm_distance_m':float('nan')},{'tof_marker_arm_distance_m':0.},{'tof_marker_arm_distance_m':.6},{'tof_jump_threshold_m':0.}])
def test_tof_stop_config_bounds(c,change):
    c.update(tof_jump_stop_enabled=True,**change)
    with pytest.raises(ValueError): validate_config(c)


def test_no_marker_never_arms(c):
    f,t,_=tof_sequence(c,distance=.58)
    t=MarkerTracker(c); f.state='MARKER_LOST'
    assert not f.check_tof_trigger(.2,dict(state(.2,1.),tof=.75,yaw=0.),t)
    assert f.tof_stop.armed_at is None


def test_latched_stop_does_not_depend_on_motion_prediction(c):
    f,t,_=tof_sequence(c)
    assert f.check_tof_trigger(.2,dict(state(.2,1.),tof=.75,yaw=float('inf')),t)


def test_raw_stop_in_hold_never_uses_old_visual_only_stop_path(c):
    f,t,_=tof_sequence(c); f.state='APPROACH_HOLD'
    assert f.step(.2,dict(state(.2,1.),yaw=0.),t,.05)['action']=='hover'
    assert f.state=='APPROACH_HOLD'
    assert f.step(.25,dict(state(.25,1.),tof=.7,yaw=0.),t,.05)=={'action':'tof_stop'}


def test_tof_change_spread_across_samples_stops_before_rebound(c):
    f,t,_=tof_sequence(c)
    for i in range(1,4):
        now=.1+i*.1
        assert not f.check_tof_trigger(now,dict(state(now,1.),tof=1.-i*.02,yaw=0.),t)
    assert f.step(.5,dict(state(.5,1.),tof=.92,yaw=0.),t,.05)=={'action':'tof_stop'}


def test_tof_window_does_not_accumulate_slow_drift(c):
    f,t,_=tof_sequence(c)
    for i in range(1,25):
        now=.1+i*.1
        assert not f.check_tof_trigger(now,dict(state(now,1.),tof=1.-i*.005,yaw=0.),t)


def test_tof_window_resets_after_missing_samples(c):
    f,t,_=tof_sequence(c)
    assert not f.check_tof_trigger(.5,dict(state(.5,1.),tof=.91,yaw=0.),t)
    assert not f.check_tof_trigger(.6,dict(state(.6,1.),tof=.89,yaw=0.),t)


@pytest.mark.parametrize('distance,armed',[(.57,True),(.5701,False),(.56,True)])
def test_marker_distance_threshold(c,distance,armed):
    f,t,events=tof_sequence(c,distance)
    assert f.tof_stop.status['armed'] is armed
    assert sum(e=='MARKER_RANGE_TRIGGER_ARMED' for e,d in events)==int(armed)


@pytest.mark.parametrize('visual',['missing','misaligned'])
def test_prior_alignment_allows_full_stop_path_without_current_visual(c,visual):
    from types import SimpleNamespace
    from crazyflie_aruco_drop_test.radio_bridge import RadioBridge
    f,t,_=tof_sequence(c)
    if visual=='missing':
        t=MarkerTracker(c);f.state='MARKER_LOST'
    else:
        d=observation(.2,99);d.update(error=[.8,0.],yaw_error_rad=1.,position_body_m=[2.,0.,0.],normal_camera=[0.,0.,1.])
        t.update(d);f.state='MARKER_APPROACH'
    s=dict(state(.2,1.),tof=.87,yaw=0.)
    assert f.step(.2,s,t,.05)=={'action':'tof_stop'}
    assert f.tof_stop.status['armed_marker_frame']==4
    calls=[];radio=RadioBridge.__new__(RadioBridge)
    radio.seq=0;radio.stopped=False;radio.log=SimpleNamespace(log=lambda *a:None)
    radio.transport=SimpleNamespace(cf=SimpleNamespace(commander=SimpleNamespace(send_stop_setpoint=lambda:calls.append('stop'))),arm=lambda value:calls.append(('arm',value)))
    stop=MotorStopInterface(c,lambda *a:None)
    stop.execute(radio,s,.2,f.approved_at,detection=None,visual_stable=False,tof_triggered_at=f.tof_triggered_at)
    assert calls==['stop',('arm',False)]
    with pytest.raises(RuntimeError):radio.send(dict(action='hover'),'MARKER_APPROACH')


def test_tof_rise_never_triggers_stop(c):
    f,t,_=tof_sequence(c)
    for i,value in enumerate([1.02,1.06,1.13,1.20]):
        now=.15+i*.05
        assert not f.check_tof_trigger(now,dict(state(now,1.),tof=value,yaw=0.),t)


def test_tof_rebound_after_arming_does_not_trigger(c):
    f,t,_=tof_sequence(c,distance=.58)
    assert not f.check_tof_trigger(.2,dict(state(.2,1.),tof=.85,yaw=0.),t)
    d=observation(.25,99);d.update(position_body_m=[.3,0.,0.])
    t.update(d)
    assert not f.check_tof_trigger(.25,dict(state(.25,1.),tof=.87,yaw=0.),t)
    assert f.tof_stop.armed_at==.25
    assert f.check_tof_trigger(.3,dict(state(.3,1.),tof=.86,yaw=0.),t)


def test_queued_decline_before_arming_does_not_trigger_retroactively(c):
    f,t,_=tof_sequence(c,distance=.58)
    d=observation(.2,99);d.update(position_body_m=[.3,0.,0.]);t.update(d)
    s=dict(state(.2,1.),tof_samples=[dict(stamp=.15,range_m=.8)])
    assert not f.check_tof_trigger(.2,s,t)
    assert f.tof_stop.status['armed']
    assert f.check_tof_trigger(.25,dict(state(.25,1.),tof=.79),t)


@pytest.mark.parametrize('fault',['stale','predicted','nonfinite','outside_3d','invalid'])
def test_arming_requires_fresh_valid_measured_3d_distance(c,fault):
    f,t,_=tof_sequence(c,distance=.58)
    d=observation(.2,99);d.update(position_body_m=[.2,0.,0.])
    if fault=='stale':d['received']=-1.
    if fault=='predicted':d['predicted']=True
    if fault=='nonfinite':d['position_body_m']=[float('nan'),0.,0.]
    if fault=='outside_3d':d['position_body_m']=[.41,.41,0.]
    if fault=='invalid':d['valid']=False
    t.update(d)
    assert not f.check_tof_trigger(.2,dict(state(.2,1.),tof=.75),t)
    assert f.tof_stop.armed_at is None


def test_one_unaligned_observation_is_enough_to_arm(c):
    f,t,events=tof_sequence(c,distance=.58)
    d=observation(.2,99);d.update(position_body_m=[.3,0.,0.],error=[.8,0.],yaw_error_rad=1.)
    t=MarkerTracker(c);t.update(d)
    assert not t.stable(.2)
    assert f.check_tof_trigger(.2,dict(state(.2,1.),tof=.75),t)
    assert sum(e=='MARKER_RANGE_TRIGGER_ARMED' for e,d in events)==1


def test_transient_near_marker_latches_before_later_far_frame(c):
    f,t,events=tof_sequence(c,distance=.58)
    for fid,distance in [(99,.29),(100,.6)]:
        d=observation(.2,fid);d.update(position_body_m=[distance,0.,0.])
        t.update(d);f.arm_tof_trigger(.2,t)
    assert f.tof_stop.status['armed_marker_frame']==99
    assert f.tof_stop.status['current_marker_distance_m']==.6
    assert sum(e=='MARKER_RANGE_TRIGGER_ARMED' for e,d in events)==1
    assert f.check_tof_trigger(.25,dict(state(.25,1.),tof=.75),t)
