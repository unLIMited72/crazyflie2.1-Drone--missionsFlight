"""Gate-only and marker-then-gate use the ground-start ROS runtime and guard."""
import copy
import json
import math
from pathlib import Path
import cv2
import numpy as np
import pytest
from cf_mission1.sequence import prepare
from cf_mission1.reference import Reference
from cf_mission1.trial import TrialRuntime
from cf_mission1.telemetry import State
from cf_mission1.perception import Observation
from cf_mission1.geometry import rz
from .fixtures.trial_simulation import run,render_gate
from .test_sequence import BASE,PLANNER

ROOT=Path(__file__).resolve().parents[1]
SOURCE=ROOT/'config/mission_reference_11_18_02_23.json'
POLICY=ROOT/'config/m1_gate_test.json'


def prepared_gate(source=SOURCE):
    data,cfg,report=prepare(source,BASE/'settings.field.json',POLICY,PLANNER)
    return Reference(data,mode='marker_sequence'),cfg,report


def test_gate_import_height_and_ground_takeoff():
    ref,cfg,report=prepared_gate()
    assert not ref.markers and ref.gate['position']==[2.,5.,1.1]
    assert ref.points[0]['position']==[2.,1.,pytest.approx(1.)]
    assert [p['event_type'] for p in ref.points]==['START','APPROACH','CROSS_GATE','EXIT']
    assert cfg['trial']['takeoff_height_m']==pytest.approx(1.)
    assert report['gate_overrides']['opaque_partition_provisional']['center_height_m']==1.1


def test_rendered_gate_crosses_then_stops_two_seconds(tmp_path):
    ref,cfg,_=prepared_gate();log=tmp_path/'gate.jsonl'
    result=run(log,rendered=True,prepared=(ref,cfg))
    assert result['disarmed'] and result['completed']==[ref.gate['id']]
    rows=[json.loads(l) for l in log.read_text().splitlines()]
    gate_rows=[r for r in rows if (r.get('tracking') or {}).get('guidance_phase')=='GATE_CROSS' and r['phase']=='APPROACH']
    assert gate_rows and max(math.hypot(r['vx'],r['vy']) for r in gate_rows)==pytest.approx(cfg['gate_speed_limit'],abs=.001)
    event=next(e for e in result['events'] if e['phase']=='GATE_COMPLETE')
    assert event['tracking']['plane_crossed'] and event['tracking']['stop_elapsed_s']>=2.
    assert rows[-1]['mission_success'] and rows[-1]['gate_complete']
    assert 5.2<result['final_position'][1]<5.6


def test_missing_gate_never_crosses_or_reports_success(tmp_path):
    ref,cfg,_=prepared_gate();cfg['gate_guidance']['retry_search']=False;log=tmp_path/'hidden.jsonl'
    result=run(log,rendered=True,prepared=(ref,cfg),expect_success=False,
               image_filter=lambda image,target,position,now:np.full_like(image,255))
    rows=[json.loads(l) for l in log.read_text().splitlines()]
    assert result['status']=='INCOMPLETE' and result['disarmed']
    assert 'gate_not_visually_aligned' in result['abort_reason']
    assert max(r['truth'][1] for r in rows)<4.2
    assert not rows[-1]['gate_complete'] and not rows[-1]['mission_success']


def test_frame_and_panel_opening_detection():
    ref,cfg,_=prepared_gate();rt=TrialRuntime(ref,cfg)
    image=np.full((160,160),255,np.uint8);cv2.rectangle(image,(40,40),(120,120),0,-1)
    frame=copy.deepcopy(ref.gate);frame['opaque_panel']=False
    assert rt.perception.detect(image,frame,1,10.,0)==[]
    assert rt.perception.detect(np.zeros((160,160),np.uint8),ref.gate,1,10.,0)==[]
    position=np.array([2.,4.,1.1]);image=render_gate(rt.perception,ref.gate,position,math.pi/2)
    found=rt.perception.detect(image,ref.gate,2,10.1,0)
    assert found and all(o.kind=='gate' for o in found)
    assert np.linalg.norm(found[0].relative_body-np.array([1.,0.,0.]))<.08


def test_markers_then_terminal_gate(tmp_path):
    raw=json.loads(SOURCE.read_text());data=raw['configuration']
    data['objects'].append(dict(id='test_marker',kind='marker',position=[2.,2.8,1.1],normal=[0.,-1.,0.],
                               marker_id=17,code_size=.21,print_size=.21,standoff=.5,measured=False))
    data['sequence'].insert(0,dict(mission='M1',object='test_marker'))
    from arena_planner.trajectory import generate
    source=tmp_path/'combined.json';source.write_text(json.dumps(generate(data)))
    ref,cfg,_=prepared_gate(source)
    result=run(tmp_path/'combined.jsonl',rendered=True,prepared=(ref,cfg))
    assert result['completed']==['test_marker',ref.gate['id']] and result['disarmed']
    events=[e['phase'] for e in result['events']]
    assert events.index('MARKER_COMPLETE')<events.index('GATE_COMPLETE')<events.index('LAND')


def gate_aligned():
    ref,cfg,_=prepared_gate();m=TrialRuntime(ref,cfg).mission
    p=np.array(m.point['position']);up=cfg['gate_guidance']['aim_up_m'];p[2]+=up;state=State(10.,p.copy(),p.copy(),np.zeros(3),rz(math.pi/2),p[2],.1,0)
    for frame in range(5):
        obs=Observation('gate',m.target['id'],frame,10.+frame*.05,0,np.array([1.,0.,-up]),np.array([-1.,0.,0.]),.1)
        assert m.observe(obs,state,10.+frame*.05)
    m.gate_guidance.guide(m,state,10.2)
    assert m.gate_guidance.phase=='GATE_CROSS'
    return m,state


def test_crossing_corridor_violation_fails():
    m,state=gate_aligned();state.odom[0]+=.15
    m.gate_guidance.guide(m,state,10.25)
    assert m.failed and m.reason=='gate_corridor_or_timeout'


def test_gap_cannot_certify_unobserved_plane_crossing():
    m,state=gate_aligned();g=m.gate_guidance
    g.resume_after_gap(.5)
    distance=m.target['thickness']/2+m.cfg['body_radius']+g.cfg['exit_clearance_m']+m.cfg['gate_speed_limit']**2/(2*g.cfg['brake_acceleration'])+.05
    state.odom=np.array([2.,5.+distance,1.1+g.cfg['aim_up_m']])
    g.guide(m,state,11.)
    assert not g.crossed and not g.done
    g.guide(m,state,13.1)
    assert m.failed and m.reason=='gate_crossing_unconfirmed_after_gap'


def test_gap_before_plane_can_resume_and_cross():
    m,state=gate_aligned();g=m.gate_guidance;g.resume_after_gap(.5)
    state.odom[1]=4.8;g.guide(m,state,11.)
    state.odom[1]=5.1;g.guide(m,state,11.1)
    assert g.crossed and not m.failed


def test_two_distinct_openings_rejected_as_ambiguous(monkeypatch):
    from cf_mission1.runtime import Runtime
    ref,cfg,_=prepared_gate();rt=TrialRuntime(ref,cfg)
    p=np.array([2.,4.,1.1]);state=State(10.,p.copy(),p.copy(),np.zeros(3),rz(math.pi/2),1.1,.1,0)
    monkeypatch.setattr(rt.estimator,'at',lambda *args,**kwargs:state)
    left=copy.deepcopy(ref.gate);right=copy.deepcopy(ref.gate)
    left['position'][0]-=.4;right['position'][0]+=.4
    image=np.maximum(render_gate(rt.perception,left,p,math.pi/2),render_gate(rt.perception,right,p,math.pi/2))
    assert Runtime.image(rt,image,10.)==0
    assert rt.vision_diagnostics['last_reason']=='ambiguous_pose'
    assert rt.mission.gate_guidance.count==0


@pytest.mark.parametrize('change',[{'normal_body':np.zeros(3)},{'object_id':'other'},{'epoch':3},
                                   {'relative_body':np.array([3.,0.,0.])}])
def test_invalid_or_unassociated_gate_observations_rejected(change):
    ref,cfg,_=prepared_gate();m=TrialRuntime(ref,cfg).mission
    p=np.array(m.point['position']);state=State(10.,p.copy(),p.copy(),np.zeros(3),rz(math.pi/2),1.1,.1,0)
    args=dict(kind='gate',object_id=m.target['id'],frame=1,stamp=10.,epoch=0,
              relative_body=np.array([1.,0.,0.]),normal_body=np.array([-1.,0.,0.]),error_px=.1)
    args.update(change)
    assert not m.observe(Observation(**args),state,10.)
    assert m.gate_guidance.cross_started is None


def test_gate_flow_invalid_cap_only_before_visual_commit(tmp_path):
    ref,cfg,_=prepared_gate();log=tmp_path/'slow_gate.jsonl'
    result=run(log,rendered=True,prepared=(ref,cfg),flow_invalid=True)
    rows=[json.loads(l) for l in log.read_text().splitlines()]
    motion=[r for r in rows if r['phase']=='APPROACH']
    assert result['disarmed'] and result['completed']==[ref.gate['id']]
    approach=[r for r in motion if r.get('mode') not in ('gate_cross','gate_brake','gate_recover')]
    assert max(math.hypot(r['vx'],r['vy']) for r in approach)<=.120001
    crossing=[r for r in motion if r.get('mode')=='gate_cross']
    assert max(math.hypot(r['vx'],r['vy']) for r in crossing)==pytest.approx(.5,abs=.001)
    brake=[r for r in motion if r.get('mode')=='gate_brake']
    speeds=[math.hypot(r['vx'],r['vy']) for r in brake]
    assert all(b<=a+1e-6 for a,b in zip(speeds,speeds[1:]))


def test_gate_short_gap_before_plane_resumes_runtime(tmp_path):
    ref,cfg,_=prepared_gate();log=tmp_path/'gap_gate.jsonl'
    result=run(log,rendered=True,prepared=(ref,cfg),telemetry_dropout=lambda now,phase:20.5<=now<20.95)
    rows=[json.loads(l) for l in log.read_text().splitlines()]
    assert any(r.get('mode')=='link_hold' for r in rows)
    assert result['disarmed'] and result['completed']==[ref.gate['id']]
    assert rows[-1]['gate_complete']
