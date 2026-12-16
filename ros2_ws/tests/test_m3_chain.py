import copy
import math
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
import yaml
from tests.test_m2_chain import route
from cf_mission3.plan import prepare,associate
from cf_mission2.coordinator import MissionMux
from cf_mission3.authority import Authority
from crazyflie_aruco_drop_test.motor_stop_interface import MotorStopInterface

ROOT=Path(__file__).resolve().parents[1]

def profile():return yaml.safe_load((ROOT/'src/crazyflie_aruco_drop_test/config/test_params.yaml').read_text())
def data(mid=14,height=.9):
    r=route();rover=dict(id='rover1',kind='rover',position=[2.,11.,0.],size=[.322,.22,.251],route=[[2.,11.],[2.,14.]],speeds=[.3],dwell=[0,0],pattern='pingpong',start_time=100,start_time_known=False,handoff_time=120,marker_id=mid,marker_offset=[0,0,height],marker_yaw=math.pi,pad_offset=[0,0,.27],standoff=1.,measured=False)
    r['configuration']['objects'].append(rover);r['configuration']['sequence'].append(dict(mission='M3',object='rover1'))
    return r

def test_planner_id_height_speed_flow_into_landing_and_scan():
    p=prepare(data(),profile())
    assert p['landing']['marker_id']==14
    assert p['landing']['takeoff_height_m']==pytest.approx(.9*.65)
    assert p['search_height_m']==pytest.approx(1.15)
    assert p['stations'][0]['speed_mps']==.3
    assert not p['rover_start_known']
    assert p['landing']['landing_backend']=='firmware_a'
    assert not p['landing']['motor_power_ramp_enabled']

@pytest.mark.parametrize('mid',[None,50,1])
def test_missing_or_ambiguous_rover_id_rejected(mid):
    with pytest.raises(ValueError):prepare(data(mid),profile())

def test_unknown_departure_does_not_change_route_association():
    rover=data()['configuration']['objects'][-1]
    match=associate(rover,[2.,12.,.9],-math.pi/2,[0,.3])
    assert match['segment']==0
    assert match['fraction']==pytest.approx(1/3)
    assert match['direction']==[0.,1.]
    assert match['heading_error_rad']==pytest.approx(0)

def command(mid,now=1.,**kw):
    return dict(run_id='r',source_epoch=0,valid=True,stamp=now,valid_until=now+.15,mission_id=mid,height=.65,phase='APPROACH',**kw)

def test_mux_waits_for_m3_without_m2_landing_and_rejects_stale_owner():
    mux=MissionMux(m3_enabled=True)
    m1=command('M1',m1_status={'handoff_ready':True});m2=command('M2',m2_complete=True)
    selected,land=mux.select(m1,m2,1.01)
    assert selected is m2 and land is None
    m3=command('M3');selected,land=mux.select(m1,m2,1.02,m3)
    assert selected is m3 and mux.owner=='M3' and land is None
    assert mux.select(m1,m2,1.2,m3)==(None,None)
    m3=command('M3',now=1.21,m3_complete=True)
    mux.select(m1,m2,1.22,m3);assert mux.m3_complete


def test_firmware_a_replaces_raw_ramp_after_two_pulses_and_level():
    c=profile();c.update(mode='MARKER_STOP_TEST',air_stop_launch_approved=True)
    events=[];radio=SimpleNamespace(send=lambda cmd,state:events.append(cmd['mode']),stop=lambda:events.append('stop'))
    radio.motor_power_ramp=lambda:pytest.fail('raw ramp called')
    radio.firmware_landing=SimpleNamespace(execute=lambda radio,height:events.append('firmware_a'))
    s=dict(connected=True,motor_allowed=True,estimator_valid=True,stamp=1.,z=.65,roll=0.,pitch=0.)
    MotorStopInterface(c,lambda *a:None,sleep=lambda _:None).execute(radio,s,1.,1.,tof_triggered_at=1.,stop_height=.65)
    assert events==['tof_stop_pulse']*2+['level_height','firmware_a','stop']


def test_bridge_cutoff_needs_own_raw_tof_drop_and_session():
    plan=prepare(data(),profile());guard=Authority(plan)
    arm=dict(armed=True,armed_marker_frame=4,armed_marker_distance_m=.5,armed_at=1.)
    c=command('M3',action='m3_cutoff',task='rover1',vx=0.,vy=0.,vz=0.,yaw_rate=0.,tracking={'tof':arm},tof_triggered_at=1.)
    s=dict(tof_samples=[dict(stamp=1.,range_m=.65)])
    assert not guard.accept(c,s,1.01,'r',0)
    c.update(stamp=1.05,valid_until=1.2)
    s['tof_samples']=[dict(stamp=1.05,range_m=.55)]
    assert guard.accept(c,s,1.06,'r',0)
    c['run_id']='wrong';assert not guard.accept(c,s,1.07,'r',0)


def test_firmware_capability_mismatch_refuses_before_start(monkeypatch):
    import crazyflie_aruco_drop_test.firmware_landing as module
    calls=[]
    class Client:
        def __init__(self,cf):pass
        def capability(self):return SimpleNamespace(profile=2,phase=0,reason=0,flags=0)
        def close(self):calls.append('closed')
        def start(self,*a):pytest.fail('START during capability check')
    monkeypatch.setattr(module,'LandingClient',Client)
    with pytest.raises(ValueError,match='capability'):module.FirmwareLanding(None,lambda *a:None)
    assert calls==['closed']

@pytest.mark.parametrize('fail',[False,True])
def test_firmware_start_once_no_raw_fallback(monkeypatch,fail):
    import crazyflie_aruco_drop_test.firmware_landing as module
    from crazyflie_aruco_drop_test.landing_client import Status
    calls=[]
    status=Status(1,123,1,0,0,0,100.,50.,50.,0)
    class Client:
        def __init__(self,cf):pass
        def capability(self):return status
        def start(self,profile):calls.append(('start',profile));return status
        def wait_done(self):
            if fail:raise RuntimeError('status lost')
            return status
        def safe_stop(self):calls.append('stop')
        def close(self):pass
    monkeypatch.setattr(module,'LandingClient',Client)
    fw=module.FirmwareLanding(None,lambda *a:None)
    radio=SimpleNamespace(send=lambda *a:None)
    if fail:
        with pytest.raises(RuntimeError,match='status lost'):fw.execute(radio,.65)
        assert not fw.completed and 'stop' in calls
    else:fw.execute(radio,.65);assert fw.completed
    with pytest.raises(RuntimeError,match='already'):fw.execute(radio,.65)
    assert calls.count(('start',1))==1


def test_runtime_search_and_straight_observation_handoff():
    from cf_mission3.runtime import Runtime
    p=prepare(data(height=1.),profile());cal=json.loads((ROOT/'src/crazyflie_aruco_drop_test/config/camera_raw.json').read_text())
    rt=Runtime(p,cal,lambda *a:None)
    s=dict(x=0.,y=0.,z=1.,vx=0.,vy=0.,vz=0.,roll=0.,pitch=0.,yaw=math.pi/2,stamp=0.,connected=True,estimator_valid=True,flow_valid=True,armed=True,tof=.7,block_times={'E':0.})
    nav=dict(run_id='r',source_epoch=0,position=[2.,10.,1.],R_arena_body=[[0,-1,0],[1,0,0],[0,0,1]])
    rt.activate(nav,s,0.)
    first=rt.tick(s,.02)
    assert first['tracking']['phase']=='PATROL_SCAN'
    assert math.hypot(first['vx'],first['vy'])<=.2+1e-9
    # Marker moving along +Y, facing back towards the drone. No departure clock.
    for i in range(1,25):
        now=i*.05;s['stamp']=now;s['block_times']['E']=now
        rt.tracker.update(dict(frame_id=i,received=now,valid=True,marker_id=14,corners=[[30,30],[50,30],[50,50],[30,50]],error=[0.,0.],yaw_error_rad=0.,normal_camera=[0,0,1],position_body_m=[1.+.3*now,0.,0.],depth_m=1.+.3*now,width_fraction=.1,height_fraction=.1,edge_margin=20))
        rt.tick(s,now)
    assert rt.approaching
    assert rt.c['tof_trigger_inhibited']  # Descending to 65% marker height is not pad detection.
    rt.height=.65;s.update(z=.65,stamp=1.3);rt.tick(s,1.3)
    assert rt.approach_height_locked and not rt.c['tof_trigger_inhibited']
    s.update(z=.8,stamp=1.35);rt.tick(s,1.35)
    assert not rt.c['tof_trigger_inhibited']  # A pad-edge EKF jump cannot disable the latched trigger.


def test_editor_rover_properties_roundtrip_into_json(tmp_path):
    from PyQt5.QtWidgets import QApplication
    from arena_planner.editor_forms import PropertyPanel,default_object
    app=QApplication.instance() or QApplication([])
    panel=PropertyPanel();obj=default_object('rover',1.,10.5);panel.show_object(obj)
    panel.fields['marker_id_known'].setChecked(True);panel.fields['marker_id'].setValue(14)
    panel.fields['marker_height_world'].setValue(.9);panel.fields['marker_code_width_m'].setValue(.21)
    panel.fields['start_time_known'].setChecked(False)
    panel.route_table.item(0,2).setText('0.3')
    edited=panel.read()
    assert edited['marker_id']==14 and edited['marker_offset'][2]+edited['position'][2]==pytest.approx(.9)
    assert edited['speeds']==[.3] and not edited['start_time_known']
    file=tmp_path/'rover.json';file.write_text(json.dumps(edited));assert json.loads(file.read_text())==edited


def test_search_station_lookahead_uses_exported_rover_speed():
    slow=prepare(data(),profile());r=data();r['configuration']['objects'][-1]['speeds']=[.5]
    fast=prepare(r,profile())
    assert fast['stations'][0]['position'][1]>slow['stations'][0]['position'][1]


def test_rover_is_available_in_placement_palette():
    from PyQt5.QtWidgets import QApplication
    from PyQt5.QtCore import Qt
    from arena_planner.editor_canvas import Toolbox
    app=QApplication.instance() or QApplication([])
    toolbox=Toolbox()
    kinds=[toolbox.item(i).data(Qt.UserRole) for i in range(toolbox.count())]
    assert 'rover' in kinds
    assert 'wall' not in kinds and 'pillar' not in kinds


def left_entry_plan():
    r=json.loads((ROOT/'config/drone.json').read_text())
    policy=json.loads((ROOT/'config/m1_m2_sequence.json').read_text())['m3']
    rover=next(o for o in r['configuration']['objects'] if o['kind']=='rover')
    xy=np.asarray(rover['route'])
    if np.sum(xy[:-1,0]*xy[1:,1]-xy[1:,0]*xy[:-1,1])>0:
        rover['route'].reverse();rover['speeds'].reverse();rover['dwell'].reverse()
    policy['entry_forward_m']=.7  # Preserve the historical optional-entry fixture.
    policy['entry_left_m']=1.7  # Retain coverage for the older clockwise lateral-entry mode.
    return prepare(r,profile(),policy)


def test_measured_rover_and_clockwise_left_entry_plan():
    p=left_entry_plan();r=p['rover'];xy=np.asarray(r['route'])
    assert np.array_equal(xy[0],xy[-1]) and r['pattern']=='loop'
    assert np.sum(xy[:-1,0]*xy[1:,1]-xy[1:,0]*xy[:-1,1])<0
    assert set(r['speeds'])=={.3}
    assert p['landing']['marker_id']==9
    assert p['landing']['marker_center_height_m']==pytest.approx(1.05)
    assert p['landing']['pad_height_m']==pytest.approx(.23)
    assert p['landing']['takeoff_height_m']==pytest.approx(.6825)
    assert p['landing']['code_height_m']==.2
    assert p['landing']['target_ff_nominal_rover_mps']==.3
    start=np.array(p['patrol'][0]);left=np.array(p['entry']['left_target'])
    assert left-start==pytest.approx([-1.7,.7,.15])
    forward=np.array(p['entry']['forward_target'])
    assert forward-start==pytest.approx([0,.7,.15])
    assert p['entry']['forward_end_index']<p['entry']['left_end_index']
    i=p['entry']['target_segment'];v=xy[i+1]-xy[i]
    assert v[1]>4 and abs(v[0])<.2  # left long straight heading away from ring 8
    assert p['loop_index']==len(p['patrol'])-1


def test_left_scan_keeps_heading_and_requires_selected_straight():
    from cf_mission3.runtime import Runtime
    p=left_entry_plan();cal=json.loads((ROOT/'src/crazyflie_aruco_drop_test/config/camera_raw.json').read_text())
    rt=Runtime(p,cal,lambda *a:None);start=p['patrol'][0]
    s=dict(x=0.,y=0.,z=start[2],vx=0.,vy=0.,vz=0.,roll=0.,pitch=0.,yaw=math.pi/2,stamp=0.,connected=True,estimator_valid=True,flow_valid=True,armed=True,tof=.45,block_times={'E':0.})
    nav=dict(run_id='r',source_epoch=0,position=start,R_arena_body=[[0,-1,0],[1,0,0],[0,0,1]])
    rt.activate(nav,s,0.);cmd=rt.tick(s,.02)
    assert cmd['tracking']['phase']=='ENTRY_FORWARD_SCAN'
    assert cmd['vx']==pytest.approx(.2) and abs(cmd['vy'])<1e-8
    assert cmd['yaw_rate']==pytest.approx(0.)
    forward=np.asarray(p['entry']['forward_target'])
    s.update(x=forward[0]-start[0],y=forward[1]-start[1],z=forward[2])
    cmd=rt.search(rt.arena_state(s),s,.08,.05)
    assert cmd['tracking']['phase']=='ENTRY_LEFT_SCAN'
    assert cmd['vy']==pytest.approx(.2) and abs(cmd['vx'])<1e-8
    assert cmd['yaw_rate']==pytest.approx(0.)
    match=dict(segment=p['entry']['target_segment'],cross_track_m=.05,direction=[0.,1.],heading_error_rad=0.)
    assert not rt.straight_match(match,np.array([0.,.3]))
    left=np.asarray(p['entry']['left_target']);s.update(x=left[0]-start[0],y=left[1]-start[1],z=left[2]);rt.height=left[2]
    a=rt.arena_state(s);cmd=rt.search(a,s,.1,.05)
    assert rt.entry_complete and cmd['tracking']['phase']=='WAIT_ROVER_STRAIGHT'
    assert cmd['vx']==cmd['vy']==0.
    assert rt.straight_match(match,np.array([0.,.3]))
    assert not rt.straight_match(dict(match,segment=0),np.array([0.,.3]))
    assert not rt.straight_match(dict(match,cross_track_m=1.),np.array([0.,.3]))
    assert not rt.straight_match(match,np.array([0.,-.3]))
    assert not rt.straight_match(match,np.zeros(2))
    assert rt.c['target_ff_max_command_mps']==.75  # fast approach retains old FF envelope


def test_id9_selected_straight_switches_from_scan_to_unclipped_approach():
    from cf_mission3.runtime import Runtime
    p=left_entry_plan();cal=json.loads((ROOT/'src/crazyflie_aruco_drop_test/config/camera_raw.json').read_text())
    rt=Runtime(p,cal,lambda *a:None);left=np.asarray(p['entry']['left_target'])
    s=dict(x=0.,y=0.,z=left[2],vx=0.,vy=0.,vz=0.,roll=0.,pitch=0.,yaw=math.pi/2,stamp=0.,connected=True,estimator_valid=True,flow_valid=True,armed=True,tof=.6,block_times={'E':0.})
    nav=dict(run_id='r',source_epoch=0,position=left.tolist(),R_arena_body=[[0,-1,0],[1,0,0],[0,0,1]])
    rt.activate(nav,s,0.);rt.entry_complete=True;rt.index=p['entry']['left_end_index']+1
    # A controller output above scan speed must pass through the mode handoff unchanged.
    rt.fsm.step=lambda *args:dict(action='hover',height=rt.height,vx=.6,vy=0.,yaw_rate=0.)
    segment=p['entry']['target_segment'];a,b=np.asarray(p['rover']['route'][segment:segment+2]);direction=(b-a)/np.linalg.norm(b-a)
    for i in range(1,35):
        now=i*.05;s.update(stamp=now);s['block_times']['E']=now
        xy=a+direction*(.6+.3*now);delta=xy-left[:2];relative=[delta[1],-delta[0],1.05-left[2]]
        rt.tracker.update(dict(frame_id=i,received=now,valid=True,marker_id=9,corners=[[30,30],[50,30],[50,50],[30,50]],error=[0.,0.],yaw_error_rad=math.atan2(direction[1],direction[0])-math.pi/2,normal_camera=[0,0,1],position_body_m=relative,depth_m=relative[0],width_fraction=.1,height_fraction=.1,edge_margin=20))
        cmd=rt.tick(s,now)
        if rt.approaching:break
        assert math.hypot(cmd['vx'],cmd['vy'])<=.2+1e-9
    assert rt.approaching
    assert cmd['vx']==.6 and cmd['tracking']['phase']=='MARKER_APPROACH'


def test_wait_at_left_endpoint_scans_yaw_without_translating():
    from cf_mission3.runtime import Runtime
    p=left_entry_plan();assert p['policy']['wait_for_rover_straight']
    cal=json.loads((ROOT/'src/crazyflie_aruco_drop_test/config/camera_raw.json').read_text())
    rt=Runtime(p,cal,lambda *a:None);left=np.asarray(p['entry']['left_target'])
    rt.height=left[2];rt.index=p['entry']['left_end_index'];rt.entry_complete=True;rt.run_id='test';rt.epoch=0
    a=dict(x=left[0],y=left[1],z=left[2],yaw=p['entry']['yaw']);s={'z':left[2]}
    for visible in (False,True):
        rates=[]
        for now in (1.5,4.5,7.5,10.5):
            if visible:rt.tracker.last=dict(valid=True,received=now,marker_id=9,position_body_m=[1.,0.,0.])
            cmd=rt.search(a,s,now,.05);rates.append(cmd['yaw_rate'])
            assert cmd['vx']==cmd['vy']==0. and cmd['tracking']['phase']=='WAIT_ROVER_STRAIGHT'
            assert rt.index==p['entry']['left_end_index']
        assert rates==pytest.approx([.12,-.12,.12,-.12])

@pytest.mark.parametrize('backend',['firmware_a','host_pwm'])
@pytest.mark.parametrize('done',[False,True])
def test_terminal_completion_matches_selected_backend(backend,done):
    from cf_mission3.shared_radio import terminal_result
    r=SimpleNamespace(c={'landing_backend':backend},motor_ramp_completed=done)
    if backend=='firmware_a':r.firmware_landing=SimpleNamespace(completed=done)
    result=terminal_result(r)
    assert result['landing_done']==done
    assert result['landing_a_done']==(done and backend=='firmware_a')
    assert (result['landing_error'] is None)==done


def test_host_pwm_requires_ramp_and_firmware_excludes_it():
    from crazyflie_aruco_drop_test.safety_guard import validate_config
    c=profile();c.update(landing_backend='host_pwm',motor_power_ramp_enabled=True)
    validate_config(c)
    c['motor_power_ramp_enabled']=False
    with pytest.raises(ValueError,match='requires motor ramp'):validate_config(c)
    c.update(landing_backend='firmware_a',motor_power_ramp_enabled=True)
    with pytest.raises(ValueError,match='cannot run together'):validate_config(c)


def test_current_forward_only_entry_waits_without_lateral_patrol():
    from cf_mission3.runtime import Runtime
    r=json.loads((ROOT/'config/drone.json').read_text())
    policy=json.loads((ROOT/'config/m1_m2_sequence.json').read_text())['m3']
    assert policy['entry_left_m']==0 and policy['entry_forward_m']==.4
    p=prepare(r,profile(),policy);entry=p['entry'];start=np.asarray(p['patrol'][0])
    end=np.asarray(entry['left_target'])
    assert end-start==pytest.approx([0,.4,.15])
    assert entry['left_end_index']==entry['forward_end_index']==1
    assert entry['hold_at_end']
    xy=np.asarray(p['rover']['route'])
    assert np.sum(xy[:-1,0]*xy[1:,1]-xy[1:,0]*xy[:-1,1])>0
    i=entry['target_segment'];a0,b0=xy[i],xy[i+1]
    assert a0[0]>2.8 and b0[0]>2.8 and b0[1]-a0[1]>3.5
    cal=json.loads((ROOT/'src/crazyflie_aruco_drop_test/config/camera_raw.json').read_text())
    rt=Runtime(p,cal,lambda *a:None);rt.index=1;rt.height=end[2];rt.run_id='test';rt.epoch=0
    a=dict(x=end[0],y=end[1],z=end[2],yaw=entry['yaw'])
    cmd=rt.search(a,{'z':end[2]},1.5,.05)
    assert rt.entry_complete and rt.index==1
    assert cmd['vx']==cmd['vy']==0
    assert cmd['tracking']['phase']=='WAIT_ROVER_STRAIGHT'


def test_counterclockwise_right_straight_only_releases_wait():
    from cf_mission3.runtime import Runtime
    r=json.loads((ROOT/'config/drone.json').read_text())
    policy=json.loads((ROOT/'config/m1_m2_sequence.json').read_text())['m3']
    p=prepare(r,profile(),policy)
    cal=json.loads((ROOT/'src/crazyflie_aruco_drop_test/config/camera_raw.json').read_text())
    rt=Runtime(p,cal,lambda *a:None);rt.entry_complete=True
    match=dict(segment=p['entry']['target_segment'],cross_track_m=.05,direction=[0.,1.],heading_error_rad=0.)
    assert match['segment']==0
    assert rt.straight_match(match,np.array([0.,.3]))
    assert not rt.straight_match(dict(match,segment=2),np.array([0.,.3]))
    assert not rt.straight_match(match,np.array([0.,-.3]))
    assert not rt.straight_match(match,np.zeros(2))
    rt.entry_complete=False
    assert not rt.straight_match(match,np.array([0.,.3]))
