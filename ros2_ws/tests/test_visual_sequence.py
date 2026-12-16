import copy
import json
import math
import numpy as np
import pytest
from cf_mission1.reference import Reference
from cf_mission1.trial import TrialRuntime
from cf_mission1.perception import Observation
from cf_mission1.telemetry import State,HostEstimator
from cf_mission1.sequence_guidance import settings
from .test_sequence import prepared
from .fixtures.trial_simulation import run


def make_guidance(tmp_path):
    data,cfg,_=prepared(tmp_path)
    m=TrialRuntime(Reference(data,mode='marker_sequence'),cfg).mission
    m.target['measured']=False
    point=np.asarray(m.point['position'])
    state=State(10.,np.zeros(3),point.copy(),np.zeros(3),np.eye(3),point[2],.2,0)
    return m,cfg,state


def observe(m,state,frame=1,now=10.,error=.05):
    relative=-np.asarray(m.target['normal'])*m.target['standoff']+np.array([error,0,0])
    obs=Observation('marker',m.target['id'],frame,now,0,relative,np.array([-1.,0.,0.]),.1)
    return m.observe(obs,state,now)


def test_approximate_map_drift_no_longer_vetoes_relative_observation(tmp_path):
    m,cfg,state=make_guidance(tmp_path)
    state.position+=np.array([1.2,0.,0.])
    for f in range(3):assert observe(m,state,f,10.+f*.05)
    assert m.sequence.diagnostic['map_innovation_m']>cfg['map_innovation_limit']
    assert m.sequence.evidence(m,state,10.1)['qualified']
    m.target['measured']=True
    assert not observe(m,state,3,10.15)
    assert m.sequence.diagnostic['reason']=='surveyed_map_innovation'


def test_path_arrival_never_substitutes_for_visual_evidence(tmp_path):
    m,_,state=make_guidance(tmp_path)
    evidence=m.sequence.evidence(m,state,10.)
    assert evidence['target_error_m']==0.
    assert not evidence['qualified']
    error,yaw=m.sequence.guide(m,state,10.)
    assert m.phase=='LOCAL_SEARCH' and np.linalg.norm(error)>0
    m.sequence.guide(m,state,70.1)
    assert m.failed and 'marker_not_visually_confirmed' in m.reason


def test_dead_reckoning_crossing_cannot_certify_old_distant_observation(tmp_path):
    m,_,state=make_guidance(tmp_path)
    for f in range(3):assert observe(m,state,f,10.+f*.05,error=.15)
    state.odom[0]+=.1  # Predicted error is now < radius, actual last image was outside.
    e=m.sequence.evidence(m,state,10.15)
    assert e['target_error_m']<e['trigger_radius_m']
    assert e['observed_target_error_m']>e['trigger_radius_m']
    assert not e['qualified']


def test_reception_loss_and_blind_travel_invalidate_track(tmp_path):
    m,_,state=make_guidance(tmp_path)
    for f in range(3):assert observe(m,state,f,10.+f*.05)
    assert m.sequence.evidence(m,state,10.1)['qualified']
    assert not m.sequence.evidence(m,state,11.)['qualified']
    state.odom[1]=.2
    assert not m.sequence.evidence(m,state,10.15)['qualified']


def test_inconsistent_track_recovers_and_duplicates_do_not_count(tmp_path):
    m,_,state=make_guidance(tmp_path)
    assert observe(m,state,1)
    assert not observe(m,state,1)
    assert m.count==1
    assert observe(m,state,2,10.05,error=.5)
    assert m.count==1 and m.sequence.diagnostic['track_restarted']
    assert observe(m,state,3,10.10,error=.5)
    assert observe(m,state,4,10.15,error=.5)
    assert m.count==3
    assert not m.sequence.evidence(m,state,10.15)['qualified']


def test_route_alignment_bounded_xy_persistent_without_false_precision(tmp_path):
    m,cfg,state=make_guidance(tmp_path)
    e=HostEstimator(cfg)
    before=e.offset.copy();sigma=e.sigma2;odom=e.odom.copy()
    landmark=np.asarray(m.target['position'])-before-np.array([1.2,.4,.3])
    assert e.align_route(m.target,landmark,1,.02)
    assert np.linalg.norm((e.offset-before)[:2])==pytest.approx(.02)
    assert e.offset[2]==before[2] and e.sigma2==sigma
    np.testing.assert_array_equal(e.odom,odom)
    assert not e.align_route(m.target,landmark,1,.02)
    m.advance()
    assert e.route_alignment['source']=='approximate_marker_route_alignment'
    assert not e.route_alignment['absolute_position_verified']
    assert not np.allclose(e.offset,before)


@pytest.mark.parametrize('bad',[{'min_observations':1},{'min_observations':3.5},
    {'observation_gap_s':float('nan')},{'blind_travel_m':0},{'unknown':1},
    {'search_yaw_amplitude_rad':4.}])
def test_invalid_guidance_policy_rejected(bad):
    with pytest.raises(ValueError):settings({'sequence_guidance':bad})


@pytest.mark.parametrize('bias',[[.035,0,0],[-.035,.02,0]])
def test_rendered_sequence_with_velocity_bias(tmp_path,bias):
    data,cfg,_=prepared(tmp_path)
    path=tmp_path/'biased.jsonl'
    result=run(path,rendered=True,prepared=(Reference(data,mode='marker_sequence'),cfg),velocity_bias=bias,flow_invalid=True)
    assert result['completed']==['marker0','second'] and result['disarmed']
    rows=[json.loads(l) for l in path.read_text().splitlines()]
    for event in result['events']:
        if event['phase']!='MARKER_COMPLETE':continue
        row=next(r for r in rows if r['stamp']==event['time'])
        marker=next(o for o in data['configuration']['objects'] if o['id']==event['object_id'])
        true_goal=np.asarray(marker['position'])+np.asarray(marker['normal'])*marker['standoff']
        assert np.linalg.norm(true_goal-row['truth'])<.15
        assert event['tracking']['goal_source']=='vision_corrected'


def test_lost_second_marker_rendered_lands_incomplete(tmp_path):
    data,cfg,_=prepared(tmp_path)
    result=run(tmp_path/'lost.jsonl',rendered=True,prepared=(Reference(data,mode='marker_sequence'),cfg),
        hide_marker=lambda target,now:target['id']=='second',expect_success=False)
    assert result['completed']==['marker0'] and result['disarmed']
    assert 'marker_not_visually_confirmed:19' in result['abort_reason']


def test_id_subset_policy_keeps_source_and_replans(tmp_path):
    from .test_sequence import export_fixture,BASE,PLANNER
    from cf_mission1.sequence import prepare
    source,policy=export_fixture(tmp_path)
    original=source.read_bytes()
    rules=json.loads(policy.read_text());rules['marker_ids']=[19]
    policy.write_text(json.dumps(rules))
    data,cfg,report=prepare(source,BASE/'settings.field.json',policy,PLANNER)
    assert [m['marker_id'] for m in report['markers']]==[19]
    ref=Reference(data,mode='marker_sequence')
    assert len(ref.markers)==1 and ref.points[-1]['object_id']=='second'
    assert source.read_bytes()==original
    rules['marker_ids']=[49];policy.write_text(json.dumps(rules))
    with pytest.raises(ValueError,match='subset'):prepare(source,BASE/'settings.field.json',policy,PLANNER)


def test_landing_does_not_update_visual_registration(tmp_path,monkeypatch):
    data,cfg,_=prepared(tmp_path)
    r=TrialRuntime(Reference(data,mode='marker_sequence'),cfg)
    def unexpected(*args):raise AssertionError('perception during landing')
    monkeypatch.setattr(r.perception,'detect',unexpected)
    for phase in ('LAND','STOPPING','DONE','FAULT'):
        r.phase=phase
        assert r.image(np.zeros((160,160),np.uint8),10.)==0
        assert r.last_image_stamp==10.-cfg['camera_latency_s']


def test_runtime_records_detection_and_association_failures(tmp_path):
    from .fixtures.trial_simulation import render_marker
    from .fixtures.simulation import telemetry_rows
    data,cfg,_=prepared(tmp_path)
    r=TrialRuntime(Reference(data,mode='marker_sequence'),cfg)
    r.phase='APPROACH';r.navigation_origin={'test':True}
    position=np.asarray(r.mission.point['position'])
    # A surveyed map disagreement must be distinguishable from a blank image.
    r.mission.target['measured']=True
    for t in (10.,10.05,10.1):
        for row in telemetry_rows(t,position,[0,0,0],0):r.telemetry(row)
        r.update_state(t)
    assert r.image(np.full((160,160),255,np.uint8),10.05)==0
    assert r.vision_diagnostics['last_reason']=='no_marker_detected'
    image=render_marker(r.perception,r.mission.target,position,0.)
    r.image(image,10.1)
    assert r.vision_diagnostics['perception']['reason']=='pose_valid'
    assert r.vision_diagnostics['last_reason']=='surveyed_map_innovation'
    assert r.vision_diagnostics['targets']['0']['frames']==2
