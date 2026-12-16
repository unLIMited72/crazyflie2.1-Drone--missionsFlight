import copy
import json
import math
import numpy as np
import pytest
from cf_mission1.perception import BearingObservation,Perception
from cf_mission1.reference import Reference
from cf_mission1.flight_guard import FlightGuard
from cf_mission1.telemetry import HostEstimator
from cf_mission1.link_recovery import hold_allowed,settings
from .test_visual_sequence import make_guidance
from .test_sequence import prepared
from .fixtures.trial_simulation import run,render_marker
from .fixtures.simulation import telemetry_rows


def bearing(m,state,frame,now,direction=(1.,0.,0.)):
    ray=np.asarray(direction);ray/=np.linalg.norm(ray)
    return m.sequence.observe_bearing(m,BearingObservation(m.target['id'],frame,now,state.epoch,ray,7.),state,now)


def test_bearing_creep_never_certifies_range_or_completion(tmp_path):
    m,cfg,state=make_guidance(tmp_path)
    for f in range(3):assert bearing(m,state,f,10.+f*.05)
    error,yaw=m.sequence.guide(m,state,10.1)
    assert m.phase=='BEARING_APPROACH'
    assert .8*np.linalg.norm(error[:2])==pytest.approx(.06)
    assert not m.sequence.evidence(m,state,10.1)['qualified']
    assert m.count==0 and m.landmark_odom is None
    # No odometry movement still cannot permit unlimited commanded creep.
    for f in range(3,150):
        now=10.+f*.05
        assert bearing(m,state,f,now)
        error,yaw=m.sequence.guide(m,state,now)
    assert m.phase=='LOCAL_SEARCH' and np.linalg.norm(error[:2])>0
    assert not m.sequence.evidence(m,state,now)['qualified']


def test_single_bearing_yaws_without_forward_motion_and_expires(tmp_path):
    m,_,state=make_guidance(tmp_path)
    assert bearing(m,state,1,10.,(1.,.4,0.))
    error,yaw=m.sequence.guide(m,state,10.)
    assert m.phase=='LOCAL_SEARCH' and np.linalg.norm(error[:2])>0
    error,_=m.sequence.guide(m,state,10.4)
    assert m.phase=='LOCAL_SEARCH' and np.linalg.norm(error[:2])>0
    wrong=BearingObservation('wrong',2,10.5,state.epoch,np.array([1.,0,0]),8.)
    assert not m.sequence.observe_bearing(m,wrong,state,10.5)


def test_small_decoded_marker_provides_bearing_without_pnp(tmp_path):
    m,cfg,state=make_guidance(tmp_path)
    per=Perception(cfg)
    # Force the same gate rejection as the latest flight without weakening PnP.
    per.cfg=copy.deepcopy(cfg);per.cfg['min_marker_side_px']=100
    image=render_marker(per,m.target,np.asarray(m.point['position']),0.)
    assert per.detect(image,m.target,1,10.,0)==[]
    assert per.diagnostics['pose_rejections']==['marker_too_small']
    assert len(per.bearings)==1 and per.bearings[0].direction_body[0]>0


@pytest.mark.parametrize('duration',[.45,.95])
def test_radio_gap_holds_then_resumes_on_recovery(tmp_path,duration):
    data,cfg,_=prepared(tmp_path)
    log=tmp_path/'gap.jsonl'
    result=run(log,rendered=True,prepared=(Reference(data,mode='marker_sequence'),cfg),expect_success=True,
        telemetry_dropout=lambda now,phase:15.<=now<15.+duration)
    rows=[json.loads(l) for l in log.read_text().splitlines()]
    holds=[r for r in rows if r.get('mode')=='link_hold']
    assert holds and all(r['tx_accepted'] for r in holds)
    assert all(r['vx']==r['vy']==r['yaw_rate']==0 for r in holds)
    assert len({r['height'] for r in holds})==1
    assert result['disarmed'] and result['completed']==['marker0','second']
    assert rows[-1]['mission_success'] and not result['abort_reason']
    resumed=next(r for r in rows if r.get('link_recovery',{}).get('state')=='recovered_resumed')
    assert resumed['phase']=='APPROACH' and resumed['tracking']['observation_count']==0
    assert math.hypot(resumed['vx'],resumed['vy'])<=cfg['acceleration']*.051


def guard_setup(tmp_path):
    _,cfg,_=prepared(tmp_path)
    guard=FlightGuard(cfg)
    for row in telemetry_rows(10.,[0,0,1.],[0,0,0],0,
                overrides={'G':{'ddSafety.flags':1,'supervisor.info':27}}):guard.estimator.ingest(row)
    assert guard.estimator.update(10.)[0] is not None
    guard.owner='flight';guard.epoch=0;guard.hover_started=True
    guard.floor_local=.04;guard.last_hover_height=1.
    cmd=dict(valid=True,action='hover',mode='link_hold',phase='APPROACH',run_id='flight',source_epoch=0,
             stamp=10.3,valid_until=10.45,height=1.,vx=0.,vy=0.,vz=0.,yaw_rate=0.)
    return guard,cmd


def test_guard_hold_never_allows_translation_descent_arm_or_stop(tmp_path):
    for change in ({'vx':.01},{'yaw_rate':.01},{'height':.9},{'action':'stop'},{'action':'arm'},
                   {'run_id':'other'},{'source_epoch':1},{'valid_until':11.}, {'vx':float('nan')}):
        guard,c=guard_setup(tmp_path)
        c.update(change)
        assert not guard.accept(c,10.3)
    guard,c=guard_setup(tmp_path)
    assert guard.accept(c,10.3)
    c.update(stamp=10.8,valid_until=10.95)
    assert guard.accept(c,10.8)
    c.update(stamp=11.6,valid_until=11.75)
    assert not guard.accept(c,11.6)
    assert not guard.finished


def test_stale_block_does_not_mask_new_supervisor_fault(tmp_path):
    guard,c=guard_setup(tmp_path)
    guard.estimator.blocks['G'][2]['supervisor.info']|=1<<5
    c.update(stamp=10.9,valid_until=11.05)
    assert not guard.accept(c,10.9)


def test_gap_recovery_never_integrates_missing_xy_or_resets_epoch(tmp_path):
    guard,_=guard_setup(tmp_path);e=guard.estimator
    e.link_pause_active=True
    original=e.odom.copy();sigma=e.sigma2
    for row in telemetry_rows(11.,[0,0,1.1],[.4,0,0],0,
                overrides={'G':{'ddSafety.flags':1,'supervisor.info':27}}):e.ingest(row)
    state,reason=e.update(11.)
    assert state is not None and reason is None and state.epoch==0
    np.testing.assert_array_equal(state.odom[:2],original[:2])
    assert state.odom[2]-original[2]==pytest.approx(.1)
    assert e.sigma2>sigma
    # Reset/reboot are still terminal, even inside the recovery window.
    e.ingest(dict(event='connection_lost'))
    assert not hold_allowed(e,11.1,11.)


def test_low_priority_logging_preserves_critical_rates(tmp_path):
    _,cfg,_=prepared(tmp_path)
    e=HostEstimator(cfg)
    assert e.periods['A']==e.periods['B']==.05 and e.periods['E']==.1
    assert e.periods['C']==.2 and e.periods['H']==.5
    cfg['radio_log_period_ms']={'A':200}
    with pytest.raises(ValueError,match='critical'):HostEstimator(cfg)


@pytest.mark.parametrize('policy',[{'max_gap_s':5.},{'enabled':1},{'soft_age_s':2.},{'max_gap_s':float('nan')}])
def test_invalid_gap_policy(policy):
    with pytest.raises(ValueError):settings({'link_recovery':policy})


def test_long_radio_outage_never_fabricates_landing_or_success(tmp_path):
    data,cfg,_=prepared(tmp_path)
    log=tmp_path/'long_gap.jsonl'
    with pytest.raises(AssertionError,match='stale_A'):
        run(log,rendered=True,prepared=(Reference(data,mode='marker_sequence'),cfg),
            telemetry_dropout=lambda now,phase:now>=15.)
    rows=[json.loads(l) for l in log.read_text().splitlines()]
    assert any(r.get('mode')=='link_hold' for r in rows)
    assert rows[-1]['phase']=='FAULT' and not rows[-1]['mission_success']
    assert rows[-1]['link_recovery']['state']=='expired_or_unrecoverable'
    assert not any(r['action']=='stop' for r in rows)


def test_radio_recovery_does_not_refill_bearing_motion_budget(tmp_path):
    m,_,state=make_guidance(tmp_path)
    q=m.sequence;q.search_since=10.;q.bearing_active_s=2.
    q.bearing_command_travel=.3;q.bearing_travel=.2
    q.resume_after_gap(.5)
    assert q.bearing_command_travel==.3 and q.bearing_travel==.2
    assert q.search_since==10.5 and q.bearing_active_s==2.
    assert q.bearing is None and q.bearing_count==0


def test_turning_and_grid_travel_do_not_exhaust_bearing_approach(tmp_path):
    m,_,state=make_guidance(tmp_path)
    # Marker visible to the side for longer than the approach budget.
    for f in range(130):
        now=10.+f*.05
        assert bearing(m,state,f,now,(1.,.5,0.))
        m.sequence.guide(m,state,now)
        state.odom[1]+=.01  # grid travel, not movement toward the observed bearing
    assert m.phase=='LOCAL_SEARCH'
    assert m.sequence.bearing_active_s==0
    assert m.sequence.bearing_travel==m.sequence.bearing_command_travel==0
    # Once aligned, still has its full bounded approach opportunity.
    for f in range(130,134):
        assert bearing(m,state,f,10.+f*.05)
        m.sequence.guide(m,state,10.+f*.05)
    assert m.phase=='BEARING_APPROACH'
    assert 0<m.sequence.bearing_active_s<.2
    assert not m.sequence.evidence(m,state,16.65)['qualified']


def test_bearing_approach_does_not_plan_unused_grid_legs(tmp_path,monkeypatch):
    m,_,state=make_guidance(tmp_path)
    for f in range(3):assert bearing(m,state,f,10.+f*.05)
    def unused(*args):raise AssertionError('unused grid planning')
    monkeypatch.setattr(m.sequence,'search_leg',unused)
    m.sequence.guide(m,state,10.1)
    assert m.phase=='BEARING_APPROACH'


def test_gap_during_landing_resumes_landing_and_confirms_disarm(tmp_path):
    data,cfg,_=prepared(tmp_path)
    first_land=[None]
    def dropout(now,phase):
        if phase=='LAND' and first_land[0] is None:first_land[0]=now
        return first_land[0] is not None and first_land[0]+8.<=now<first_land[0]+8.9
    log=tmp_path/'landing_gap.jsonl'
    result=run(log,rendered=True,prepared=(Reference(data,mode='marker_sequence'),cfg),telemetry_dropout=dropout)
    rows=[json.loads(l) for l in log.read_text().splitlines()]
    holds=[r for r in rows if r.get('mode')=='link_hold']
    assert holds and all(r['phase']=='LAND' and r['action']=='hover' and r['tx_accepted'] for r in holds)
    assert result['disarmed'] and rows[-1]['mission_success']
    assert any(r['phase']=='LAND' and r['link_recovery']['state']=='recovered_resumed' for r in rows)
