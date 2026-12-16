"""No radio: geometry, irregular observations, five plane passages, ownership handoff."""
import copy
import json
import math
from pathlib import Path
import numpy as np
import pytest
from cf_mission1.geometry import rz
from cf_mission1.telemetry import State
from cf_mission2.rings import load_rings,axes,ring_center_from_marker
from cf_mission2.guidance import RingGuidance
from cf_mission2.coordinator import MissionMux

ROOT=Path(__file__).resolve().parents[1]

def route():
    # Uses the same model fields as the editor; path list explicitly contains each entry plane/exit.
    c=json.loads((ROOT/'drone_arena/configs/m1_m2_five_rings.json').read_text());points=[]
    for r in [o for o in c['objects'] if o['id'].startswith('m2_ring_')]:
        n=axes(r)[:,0];p=np.asarray(r['position'])
        for e,point in [('APPROACH',p-n*r['approach']),('CROSS_GATE',p),('EXIT',p+n*.2)]:
            points.append(dict(object_id=r['id'],event_type=e,position=point.tolist(),mission_id='M2',yaw=math.pi/2))
    return dict(configuration=c,path=dict(points=points))


def state(t,p,yaw=math.pi/2,epoch=0):
    p=np.array(p,float);return State(t,p.copy(),p.copy(),np.zeros(3),rz(yaw),p[2],.1,epoch,True)

@pytest.mark.parametrize('index',range(5))
def test_id_and_upper_lower_marker_to_rectangular_center(index):
    r=load_rings(route())[index];s=state(0,[2,4.8,1.1]);marker=np.asarray(r['position'])+axes(r)@r['marker_offset_local']
    relative=s.R_arena_body.T@(marker-s.position)
    assert ring_center_from_marker(r,relative,s)==pytest.approx(r['position'])
    assert (marker[2]>r['position'][2])==(r['marker_offset_local'][2]>0)


def test_non_square_and_duplicate_ids():
    data=route();assert load_rings(data)[-1]['height']==.2
    next(o for o in data['configuration']['objects'] if o['id']=='m2_ring_5')['marker_id']=1
    with pytest.raises(ValueError,match='duplicate'):load_rings(data)


def test_five_ring_ideal_motion_with_irregular_frames_and_prefetch():
    g=RingGuidance(route());s=state(0,[2,4.7,1.1]);frame=0
    # Prefetch before M1 body-clearance handoff, not a control activation.
    for r in g.rings[:2]:
        marker=np.asarray(r['position'])+axes(r)@r['marker_offset_local']
        assert g.observe(r['marker_id'],s.R_arena_body.T@(marker-s.odom),s,frame,0.)
    assert not g.active and len(g.cache)==2
    g.activate(s,0.,velocity=np.array([0,.5,0]))
    previous=s.position.copy();rows=[]
    for i in range(1,2001):
        now=i*.05;s.time=now
        if i%13 in (0,2,7):
            frame+=1
            for r in g.rings[g.index:min(g.index+2,5)]:
                marker=np.asarray(r['position'])+axes(r)@r['marker_offset_local']
                relative=s.R_arena_body.T@(marker-s.odom)
                if relative[0]>.45:g.observe(r['marker_id'],relative,s,frame,now)
        cmd=g.command(s,now)
        if g.done:break
        assert cmd is not None
        world=s.R_arena_body@np.array([cmd['vx'],cmd['vy'],0.])
        s.position+=world*.05;s.position[2]=cmd['height'];s.odom=s.position.copy();s.ekf_z=cmd['height'];s.velocity=(s.position-previous)/.05;previous=s.position.copy()
        yaw=math.atan2(s.R_arena_body[1,0],s.R_arena_body[0,0])+cmd['yaw_rate']*.05;s.R_arena_body=rz(yaw)
        rows.append(dict(time=now,index=g.index,phase=g.phase))
    assert g.done, (g.index,g.phase,s.position.tolist(),g.diagnostic)
    assert [e['marker_id'] for e in g.completed]==[1,2,3,0,5]
    assert all(e['plane_crossed'] for e in g.completed)
    assert now<100.


def test_no_plane_completion_from_single_observation_or_epoch_reset():
    g=RingGuidance(route());s=state(0,[2,4.7,1.1]);r=g.rings[0]
    marker=np.asarray(r['position'])+axes(r)@r['marker_offset_local']
    assert g.observe(r['marker_id'],s.R_arena_body.T@(marker-s.odom),s,1,0.)
    assert not g.observe(r['marker_id'],[1,0,0],s,1,.2)
    g.activate(s,0.);g.command(s,.1);assert not g.completed
    with pytest.raises(ValueError,match='epoch'):g.command(state(.2,s.position,epoch=1),.2)


def proposal(now,mission='M1',ready=False,complete=False):
    return dict(valid=True,stamp=now,valid_until=now+.15,source_epoch=0,run_id='same-session',phase='APPROACH',height=1.,
                m1_status=dict(handoff_ready=ready),m2_complete=complete,mission_id=mission)


def test_mux_prefetch_cannot_take_control_and_handoff_preserves_session():
    m=MissionMux();a=proposal(1.);b=proposal(1.,'M2')
    assert m.select(a,b,1.01)[0] is a
    a['m1_status']['handoff_ready']=True
    assert m.select(a,b,1.02)[0] is b and m.owner=='M2'
    b['m2_complete']=True
    _,land=m.select(a,b,1.03);assert land==dict(run_id='same-session',height=1.)
    a['phase']='LAND';assert m.select(a,b,1.04)[0] is a
    assert m.select(a,b,2.)[0] is None


def test_manual_landing_preempts_m2():
    m=MissionMux();a=proposal(1.,ready=True);b=proposal(1.,'M2');m.select(a,b,1.01)
    a['phase']='LAND';assert m.select(a,b,1.02)[0] is a


def test_m1_chain_gate_finishes_at_body_clearance_without_stop_dwell():
    from tests.test_gate_sequence import gate_aligned
    m,s=gate_aligned();m.cfg['mission_chain']={'enabled':True};g=m.gate_guidance
    s.odom[1]=5.05;g.guide(m,s,10.3)
    assert g.crossed and not g.done
    s.odom[1]=5.+m.target['thickness']/2+m.cfg['body_radius']+g.cfg['exit_clearance_m']+.01;error,_=g.guide(m,s,10.4)
    assert g.done and g.stop_since is None and error[1]>0


def test_guard_accepts_m2_envelope_only_for_named_chain_rings():
    from tests.test_gate_speed_guard import setup_guard
    guard,cmd,_=setup_guard();guard.cfg['mission_chain']=dict(enabled=True,ring_ids=['ring1']);guard.cfg['m2']=RingGuidance(route()).cfg
    cmd.update(mode='hover',mission_id='M2',task='ring1',vx=.7,yaw_rate=.7)
    assert guard.accept(cmd,10.)
    cmd.update(stamp=10.05,valid_until=10.2,task='unregistered')
    assert not guard.accept(cmd,10.05)


@pytest.mark.parametrize('markerless',[False,True])
def test_ground_start_m1_handoff_five_rings_landing_single_arm(tmp_path,markerless):
    """Shared telemetry estimator and actual runtime/guard; ideal dynamics, no radio."""
    from arena_planner.trajectory import generate
    from cf_mission1.sequence import prepare
    from cf_mission1.reference import Reference
    from cf_mission1.m1_runtime import M1Runtime
    from cf_mission1.flight_guard import FlightGuard
    from cf_mission1.perception import Observation
    from tests.fixtures.simulation import telemetry_rows
    from cf_mission2.guidance import DEFAULTS
    filename='m1_m2_no_markers.json' if markerless else 'm1_m2_five_rings.json'
    full=generate(json.loads((ROOT/'drone_arena/configs'/filename).read_text()))
    source=tmp_path/'route.json';source.write_text(json.dumps(full))
    data,cfg,_=prepare(source,ROOT/'scenarios/marker0_approach/replanned_20261117/settings.field.json',ROOT/'config/m1_m2_sequence.json',ROOT/'drone_arena',handoff=True)
    if markerless:
        assert not any(o['kind']=='marker' for o in data['configuration']['objects'])
        assert [p['event_type'] for p in data['path']['points']]==['START','APPROACH','CROSS_GATE','EXIT']
    g=RingGuidance(full);cfg['m2']=dict(DEFAULTS);cfg['mission_chain']['ring_ids']=[r['id'] for r in g.rings]
    rt=M1Runtime(Reference(data,mode='marker_sequence'),cfg);guard=FlightGuard(cfg);mux=MissionMux()
    position=np.array(cfg['registration']['arena_start'],float);velocity=np.zeros(3);yaw=cfg['registration']['yaw']
    armed=False;arms=0;owners=[];handoff_time=None;prefetched=False
    for i in range(5000):
        now=1+i*.05;flying=armed and position[2]>.10
        info=1|((1<<3)|(1<<1) if armed else 0)|((1<<4) if flying else 0)
        overrides={'G':{'ddSafety.flags':int(armed),'supervisor.info':info},'E':{'range.zrange':int(round(1000*max(.001,position[2]-cfg['trial']['ground_body_z']+.02)))}}
        for row in telemetry_rows(now,position+[20,-10,0],velocity,yaw,overrides=overrides):rt.telemetry(row);guard.estimator.ingest(row)
        s,_=rt.update_state(now)
        if s is not None and i%7 in (0,2):
            rt.last_image_stamp=now;t=rt.mission.target;body=rz(yaw).T@(np.array(t['position'])-position)
            if not rt.handoff_ready and body[0]>.1 and abs(math.atan2(body[2],body[0]))<.6:
                rt.mission.observe(Observation(t['kind'],t['id'],i,now,s.epoch,body,rz(yaw).T@np.array(t['normal'])*(-1 if t['kind']=='gate' else 1),.1),s,now)
            if rt.navigation_origin and (t['kind']=='gate' or g.active):
                for r in g.rings[g.index:min(g.index+2,5)]:
                    marker=np.asarray(r['position'])+axes(r)@r['marker_offset_local'];rel=rz(yaw).T@(marker-position)
                    if .4<rel[0]<2.5:g.observe(r['marker_id'],rel,s,i,now)
                if g.cache and not rt.handoff_ready:prefetched=True
        a=rt.tick(now);s=rt.state;b=None
        if rt.handoff_ready and not g.active:
            handoff_time=now;g.activate(s,now,rt.handoff_velocity,rt.height)
        if g.active and rt.phase not in ('LAND','STOPPING','DONE','FAULT'):
            out=g.command(s,now) or dict(vx=0.,vy=0.,vz=0.,yaw_rate=0.,height=g.height)
            b=dict(stamp=now,valid_until=now+.15,valid=True,action='hover',phase='APPROACH',mode='hover',frame_id='body_heading_flu',height_frame='onboard_local_z',source_epoch=s.epoch,run_id=rt.run_id,mission_id='M2',task=g.rings[min(g.index,4)]['id'],m2_complete=g.done,**out)
        c,land=mux.select(a,b,now)
        owners.append(mux.owner)
        if land and rt.handoff_ready:rt.height=land['height'];rt.request_landing()
        assert rt.phase!='FAULT',(rt.error,rt.abort_reason)
        accepted=guard.accept(c,now) if c else False
        if c and c['valid']:
            assert accepted,json.dumps(c)
            if c['action']=='arm':armed=True;arms+=1
            elif c['action']=='stop':armed=False
        if armed and c and c['valid'] and c['action']=='hover':
            desired=rz(yaw)@np.array([c['vx'],c['vy'],0.]);desired[2]=np.clip(2*(c['height']-position[2]),-.2,.2);yaw+=c['yaw_rate']*.05
        else:desired=np.zeros(3)
        velocity+=.3*(desired-velocity);position+=velocity*.05
        if position[2]<cfg['trial']['ground_body_z']:position[2]=cfg['trial']['ground_body_z'];velocity[2]=0.
        if rt.phase=='DONE':break
    assert rt.phase=='DONE',(rt.phase,g.phase,g.index,position.tolist(),rt.abort_reason)
    assert arms==1 and not armed and g.done and a['mission_success']
    assert prefetched and handoff_time is not None and owners.count('M2')>10
    assert len(g.completed)==5 and not rt.abort_reason


def test_short_exit_export_prepares_body_clearance_without_braking_or_source_edit(tmp_path):
    # Separate CLI process also isolates this planner from legacy tests importing
    # ros2_ws/drone_arena into Python's shared module cache.
    import os
    import subprocess
    import sys
    from cf_mission1.reference import Reference
    project=json.loads((ROOT/'config/mission_reference_11_19_02.json').read_text())['configuration']
    next(o for o in project['objects'] if o['id']=='m1_m2_opening')['exit_m']=.15
    source=tmp_path/'project.json';source.write_text(json.dumps(project));before=source.read_bytes()
    bundle=tmp_path/'bundle'
    env=dict(os.environ,PYTHONPATH=os.pathsep.join(str(ROOT/p) for p in ('src/cf_mission1','src/cf_mission2','drone_arena')))
    subprocess.run([sys.executable,'-m','cf_mission2.prepare',str(source),'--settings',str(ROOT/'scenarios/marker0_approach/replanned_20261117/settings.field.json'),
        '--policy',str(ROOT/'config/m1_m2_sequence.json'),'--planner',str(ROOT/'drone_arena'),'--output',str(bundle)],env=env,check=True,capture_output=True)
    data=json.loads((bundle/'reference.json').read_text());cfg=json.loads((bundle/'settings.json').read_text());report=json.loads((bundle/'report.json').read_text())
    ref=Reference(data,mode='marker_sequence');g=ref.gate
    actual=float((np.array(ref.points[-1]['position'])-g['position'])@np.array(g['normal']))
    required=g['thickness']/2+cfg['body_radius']+cfg['gate_guidance']['exit_clearance_m']
    assert actual==pytest.approx(required)
    assert report['gate_exit_adjustments'][0]['requested_m']==.15
    assert report['gate_exit_adjustments'][0]['prepared_m']==pytest.approx(.195)
    assert source.read_bytes()==before


def test_large_visual_height_error_cannot_replace_surveyed_ring_height():
    g=RingGuidance(route());g.index=3;r=g.rings[3]
    p=np.asarray(r['position']);s=state(0,p-[0,.5,0])
    # Nonzero arena-to-odometry and onboard-height offsets must be respected.
    s.odom=s.position-np.array([.2,.3,.4]);s.ekf_z=s.position[2]+.25
    marker=p+axes(r)@r['marker_offset_local']+np.array([.03,0,.79])
    for frame,t in [(1,.1),(2,.2)]:
        assert g.observe(r['marker_id'],s.R_arena_body.T@(marker-s.position),s,frame,t)
    g.activate(s,.2)
    for i in range(1,81):cmd=g.command(s,.2+i*.05)
    assert g.diagnostic['visual_height_m']==pytest.approx(p[2]+.79)
    assert g.diagnostic['guidance_height_m']==pytest.approx(p[2]+.15)
    assert cmd['height']<=p[2]+.25+.15+1e-8
    assert g.index==3 and not g.completed


def test_small_visual_height_correction_is_retained():
    g=RingGuidance(route());r=g.rings[0];p=np.asarray(r['position']);s=state(0,p-[0,.8,0])
    marker=p+axes(r)@r['marker_offset_local']+[0,0,.02]
    assert g.observe(r['marker_id'],s.R_arena_body.T@(marker-s.position),s,1,.1)
    g.activate(s,.1);g.command(s,.15)
    assert g.diagnostic['guidance_height_m']==pytest.approx(p[2]+.02)
