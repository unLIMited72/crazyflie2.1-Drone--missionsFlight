import copy
import json
from pathlib import Path
import numpy as np
import pytest
from cf_mission1.telemetry import HostEstimator
from cf_mission2.guidance import RingGuidance
from cf_mission3.shared_radio import adapter
from cf_mission3.road_alignment import RoadAlignment
from crazyflie_aruco_drop_test.safety_guard import SafetyGuard
from tests.fixtures.simulation import fixture,telemetry_rows
from tests.test_m2_chain import route,state
from tests.test_m2_imported_methods import observe
from tests.test_m3_chain import profile,ROOT


def battery_estimator():
    _,cfg=fixture();cfg.update(min_battery_v=3.1,battery_low_hold_s=3.,battery_low_by_voltage=True)
    return HostEstimator(cfg)


def sample(est,t,volts):
    for row in telemetry_rows(t,[0,0,1.],[0,0,0],0,overrides={'G':{'pm.vbat':volts,'pm.state':3}}):est.ingest(row)


def test_battery_continuous_three_seconds_including_exact_threshold():
    e=battery_estimator()
    for t in np.arange(10.,13.,.2):
        sample(e,float(t),3.1);assert not e.battery_low()
    sample(e,13.,3.1);assert e.battery_low() and e.reason(13.)=='battery_low'
    sample(e,13.2,3.11);assert not e.battery_low()


def test_battery_dip_recovery_duplicate_and_gap_do_not_accumulate():
    e=battery_estimator()
    for t in np.arange(10.,12.,.2):sample(e,float(t),3.)
    sample(e,12.,3.2);sample(e,12.2,3.)
    assert not e.battery_low()
    sample(e,12.2,3.);assert not e.battery_low()
    sample(e,16.,3.);assert not e.battery_low()  # missing samples are not low-voltage evidence


def test_shared_radio_battery_debounce_uses_all_received_samples():
    c=profile();r=adapter(c,lambda *a:None)
    for t in np.arange(10.,13.01,.2):
        r.receive(dict(event='sample',block='G',host_monotonic_ns=round(t*1e9),data={'pm.vbat':3.1}))
    assert r.snapshot(20.)['battery_low_duration_s']==pytest.approx(3.)
    r.receive(dict(event='sample',block='G',host_monotonic_ns=13200000000,data={'pm.vbat':3.2}))
    assert r.snapshot(13.2)['battery_low_duration_s']==0.


def test_shared_radio_duplicate_firmware_sample_cannot_extend_low_interval():
    r=adapter(profile(),lambda *a:None)
    for t in (10.,10.2,10.4,11.,12.,13.):
        r.receive(dict(event='sample',block='G',firmware_timestamp_ms24=10000,host_monotonic_ns=round(t*1e9),data={'pm.vbat':3.1}))
    assert r.snapshot(13.)['battery_low_duration_s']==0.
    assert r.times['G']==10.


def test_m3_guard_waits_three_seconds_even_when_operational_limits_bypassed():
    c=profile();g=SafetyGuard(c)
    for i in range(16):
        t=10+i*.2
        s=dict(connected=True,block_times={b:t for b in 'ABDEFG'},x=0.,y=0.,z=.6,vx=0.,vy=0.,vz=0.,roll=0.,pitch=0.,battery=3.1,tof=.6,
               estimator_valid=True,safety_flags=1,position_variances=[.001]*3,motor_allowed=True,tof_valid=True,battery_state=3)
        result=g.check(s,t,True,phase='TAKEOFF',allow_operational_limits=True)
        assert result==('BATTERY_LOW' if i==15 else None)


def test_m2_bad_plane_enters_scan_without_completion_or_landing():
    g=RingGuidance(route(),{'retry_perception':True});r=g.rings[0];s=state(1,np.asarray(r['position'])-[0,.3,0]);g.activate(s,1)
    g.frozen=np.asarray(r['position']);g.previous=g.frozen-np.array([0,.1,0]);g.last_time=1.
    s.odom=g.frozen+np.array([.5,.1,0]);s.position=s.odom.copy()
    cmd=g.command(s,1.05)
    assert g.phase=='REACQUIRE_SCAN' and cmd['vx']==cmd['vy']==0
    assert not g.done and not g.completed and g.recovery_reason
    assert g.command(s,100.) is not None


def test_road_failure_and_missing_lines_do_not_escape_or_steer(monkeypatch):
    from cf_mission3 import road_alignment
    cal=json.loads((ROOT/'src/crazyflie_aruco_drop_test/config/camera_raw.json').read_text())
    road=RoadAlignment(cal,profile());s=dict(roll=0.,pitch=0.,yaw=0.)
    assert not road.observe(np.zeros((160,160),np.uint8),1.,s,0.)['accepted']
    assert road.at(1.)==0.
    monkeypatch.setattr(road_alignment,'candidates',lambda _:(_ for _ in ()).throw(RuntimeError('test')))
    assert road.observe(np.zeros((160,160),np.uint8),2.,s,0.)['reason']=='optional_detector_error'
    assert road.at(2.)==0.


def test_road_candidates_do_not_change_default_search_commands():
    from cf_mission3.runtime import Runtime
    from tests.test_m3_chain import left_entry_plan
    p=left_entry_plan();p['policy']['road_yaw_correction']=False
    cal=json.loads((ROOT/'src/crazyflie_aruco_drop_test/config/camera_raw.json').read_text())
    rt=Runtime(p,cal,lambda *a:None);rt.entry_complete=True;rt.height=.6;rt.index=2;rt.run_id='test';rt.epoch=0
    rt.road.report={'accepted':True};rt.road.correction=.08;rt.road.updated=1.
    a=dict(x=1.2,y=10.2,z=.6,yaw=np.pi/2);s={'z':.6}
    first=rt.search(a,s,1.,0.)
    rt.road.report={'accepted':False}
    second=rt.search(a,s,1.,0.)
    assert first['yaw_rate']==second['yaw_rate'] and first['vx']==second['vx']


def test_m1_marker_search_restarts_instead_of_failing(tmp_path):
    from tests.test_visual_sequence import make_guidance
    m,cfg,s=make_guidance(tmp_path);m.cfg['mission_chain']={'enabled':True,'retry_perception':True}
    m.sequence.search_since=1.
    m.sequence.guide(m,s,100.)
    assert not m.failed and m.phase=='LOCAL_SEARCH'
    assert m.sequence.search_since==100. and not m.completed


def test_m1_detector_exception_is_nonterminal(monkeypatch):
    from tests.test_gate_sequence import prepared_gate
    from cf_mission1.trial import TrialRuntime
    from cf_mission1.runtime import Runtime
    ref,cfg,_=prepared_gate();cfg['mission_chain']={'enabled':True,'retry_perception':True}
    cfg['trial']['rebase_after_takeoff']=False
    rt=TrialRuntime(ref,cfg);rt.estimator.link_policy['enabled']=False
    monkeypatch.setattr(Runtime,'image',lambda *args:(_ for _ in ()).throw(RuntimeError('test detector')))
    before=rt.phase
    assert rt.image(np.zeros((160,160),np.uint8),1.)==0
    assert rt.phase==before and not rt.landing_requested
    assert rt.perception.diagnostics['reason']=='perception_error_retry'


def test_m1_unconfirmed_gate_crossing_returns_live_scan_not_land(monkeypatch):
    from tests.test_gate_sequence import prepared_gate
    from cf_mission1.trial import TrialRuntime
    ref,cfg,_=prepared_gate();cfg['mission_chain']={'enabled':True,'retry_perception':True}
    rt=TrialRuntime(ref,cfg);rt.phase='APPROACH';rt.phase_since=10.;rt.height=1.1;rt.last_image_stamp=10.
    rt.state=state(10.,[2.,4.,1.1]);rt.error=None
    for row in telemetry_rows(10.,[0,0,1.1],[0,0,0],0,overrides={'G':{'ddSafety.flags':1,'supervisor.info':27}}):rt.estimator.ingest(row)
    monkeypatch.setattr(rt,'update_state',lambda now:(rt.state,None))
    monkeypatch.setattr(rt.mission,'command',lambda *args:dict(valid=False,reason='gate_corridor_or_timeout'))
    first=rt.tick(10.05);second=rt.tick(10.1)
    assert first['valid'] and second['valid'] and rt.phase=='APPROACH'
    assert second['tracking']['guidance_phase']=='REACQUIRE_SCAN'
    assert not rt.landing_requested and not second['gate_complete']


def test_road_requires_three_consistent_frames_and_expires(monkeypatch):
    from cf_mission3 import road_alignment
    cal=dict(K=[[100.,0,80],[0,100.,80],[0,0,1.]],D=[0.]*5)
    c=profile();c['R_body_camera']=[[0,0,1],[-1,0,0],[0,-1,0]]
    road=RoadAlignment(cal,c);s=dict(roll=0.,pitch=0.,yaw=0.)
    candidate=dict(vp=[80-100*np.tan(.1),80.],score=100.,lines=[])
    monkeypatch.setattr(road_alignment,'candidates',lambda _: [candidate])
    for i in range(3):
        report=road.observe(np.zeros((160,160),np.uint8),1+i*.1,s,0.)
        assert report['accepted']==(i==2)
    assert road.at(1.3)==pytest.approx(.05)
    assert road.at(1.71)==0.
    monkeypatch.setattr(road_alignment,'candidates',lambda _: [])
    road.observe(np.zeros((160,160),np.uint8),1.4,s,0.)
    assert road.at(1.4)==0.


def test_enabled_road_assists_yaw_only_after_left_entry_and_marker_wins():
    from cf_mission3.runtime import Runtime
    from tests.test_m3_chain import left_entry_plan
    p=left_entry_plan();assert p['policy']['road_yaw_correction']
    p['policy']['wait_for_rover_straight']=False  # Exercise optional moving-scan mode independently of the marker wait.
    cal=json.loads((ROOT/'src/crazyflie_aruco_drop_test/config/camera_raw.json').read_text())
    rt=Runtime(p,cal,lambda *a:None);rt.height=.6;rt.index=2;rt.run_id='test';rt.epoch=0
    rt.road.report={'accepted':True};rt.road.correction=.05;rt.road.updated=3.
    a=dict(x=1.2,y=10.2,z=.6,yaw=np.pi/2);s={'z':.6}
    before=rt.search(a,s,3.,0.);assert before['yaw_rate']==pytest.approx(0.,abs=1e-9)
    rt.entry_complete=True;assisted=rt.search(a,s,3.,0.)
    assert assisted['yaw_rate']==pytest.approx(.05)
    assert [assisted[k] for k in ('vx','vy','height')]==pytest.approx([before[k] for k in ('vx','vy','height')])
    rt.tracker.last=dict(valid=True,received=3.,position_body_m=[1.,-.1,0.])
    marked=rt.search(a,s,3.,0.)
    assert marked['yaw_rate']==pytest.approx(np.arctan2(-.1,1.))
    assert not rt.terminal and not rt.done


@pytest.mark.parametrize('reason',['not_observed','no_supported_direction','ambiguous_direction','optional_detector_error','expired'])
def test_enabled_road_loss_never_stops_horizontal_scan(reason):
    from cf_mission3.runtime import Runtime
    from tests.test_m3_chain import left_entry_plan
    p=left_entry_plan();assert p['policy']['road_yaw_correction']
    p['policy']['wait_for_rover_straight']=False  # Exercise optional moving-scan mode independently of the marker wait.
    cal=json.loads((ROOT/'src/crazyflie_aruco_drop_test/config/camera_raw.json').read_text())
    rt=Runtime(p,cal,lambda *a:None);rt.height=.6;rt.index=2;rt.entry_complete=True;rt.run_id='test';rt.epoch=0
    a=dict(x=1.2251,y=10.1545,z=.6,yaw=np.pi/2);s={'z':.6}
    rt.road.report={'accepted':True};rt.road.correction=.05;rt.road.updated=3.
    visible=rt.search(a,s,3.,0.)
    rt.road.report={'accepted':reason=='expired','reason':reason}
    if reason=='expired':rt.road.updated=2.
    lost=rt.search(a,s,3.,0.)
    assert np.hypot(lost['vx'],lost['vy'])>0
    assert [lost[k] for k in ('vx','vy','height')]==pytest.approx([visible[k] for k in ('vx','vy','height')])
    assert lost['tracking']['phase']=='FORWARD_SCAN'
    assert lost['action']=='hover' and not rt.terminal
