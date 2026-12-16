import json
import numpy as np
import pytest
from cf_mission1.reference import Reference
from cf_mission1.telemetry import HostEstimator,State
from cf_mission1.trial import LandingEvidence
from cf_mission1.flight_guard import FlightGuard
from cf_mission1.safety import segment_reason
from .test_visual_sequence import make_guidance,observe
from .test_sequence import prepared,export_fixture,BASE,PLANNER
from .fixtures.trial_simulation import run
from .fixtures.simulation import telemetry_rows


@pytest.mark.parametrize('remaining',[.34,.2,.08])
def test_route_travel_continues_inside_old_stop_radius(tmp_path,remaining):
    m,cfg,state=make_guidance(tmp_path)
    state.position[0]-=remaining
    error,yaw=m.sequence.guide(m,state,10.)
    assert m.phase=='PATH_SEARCH' and error[0]==pytest.approx(remaining)
    assert m.sequence.search_since is None
    assert abs(yaw-m.point['yaw'])<=m.sequence.cfg['moving_search_yaw_rad']
    # One sighting and loss of a formerly reliable track must not lock SEARCH.
    observe(m,state,1,10.1,error=.3)
    error,_=m.sequence.guide(m,state,11.1)
    assert m.phase=='PATH_SEARCH' and error[0]>0


def test_search_moves_through_clear_legs_after_endpoint(tmp_path):
    m,cfg,state=make_guidance(tmp_path)
    goals=[]
    for i in range(12):
        error,yaw=m.sequence.guide(m,state,10.+i*.1)
        assert m.phase=='LOCAL_SEARCH'
        goal=state.position+error
        assert segment_reason(m.ref,cfg,state.position,goal) is None
        goals.append(goal.copy())
        state.position=goal
    assert np.ptp(np.asarray(goals)[:,1])>.3
    assert np.ptp(np.asarray(goals)[:,2])>.2
    assert not m.sequence.evidence(m,state,12.)['qualified']


def test_search_skips_obstacle_instead_of_commanding_through_it(tmp_path):
    m,cfg,state=make_guidance(tmp_path)
    # First planned lateral leg is in -Y for normal -X.
    block=state.position+np.array([0,-.2,0])
    m.ref.config['objects'].append(dict(id='search_block',kind='no_fly',position=block.tolist(),size=[.08,.08,.4]))
    error,_=m.sequence.guide(m,state,10.)
    assert m.sequence.search_skipped>=1
    assert segment_reason(m.ref,cfg,state.position,state.position+error) is None


def test_marker_only_visible_close_to_route_endpoint_is_reached(tmp_path):
    data,cfg,_=prepared(tmp_path)
    def visible_near(image,target,position,now):
        goal=np.asarray(target['position'])+np.asarray(target['normal'])*target['standoff']
        return image if np.linalg.norm(position-goal)<.16 else np.full_like(image,255)
    result=run(tmp_path/'near.jsonl',rendered=True,prepared=(Reference(data,mode='marker_sequence'),cfg),image_filter=visible_near)
    assert result['completed']==['marker0','second'] and result['disarmed']


def test_marker_found_during_local_flight_search(tmp_path):
    data,cfg,_=prepared(tmp_path);seen_search=[False]
    def visible_off_axis(image,target,position,now):
        # First marker becomes visible only after lateral exploration, not on route.
        goal=np.asarray(target['position'])+np.asarray(target['normal'])*target['standoff']
        if target['id']=='marker0' and abs(position[1]-goal[1])>.12:seen_search[0]=True
        return image if seen_search[0] else np.full_like(image,255)
    log=tmp_path/'explore.jsonl'
    result=run(log,rendered=True,prepared=(Reference(data,mode='marker_sequence'),cfg),image_filter=visible_off_axis)
    assert result['disarmed'] and result['completed']==['marker0','second']
    rows=[json.loads(l) for l in log.read_text().splitlines()]
    assert any((r.get('tracking') or {}).get('guidance_phase')=='LOCAL_SEARCH' for r in rows)


def test_recorded_two_millimetre_floor_difference_uses_shared_sample(tmp_path):
    _,cfg,_=prepared(tmp_path);cfg['trial']['vertical_takeoff']=True
    guard=FlightGuard(cfg)
    floor=.015141389332711697;new_z=.01768402010202408
    for t,z in [(10.,floor),(10.05,new_z)]:
        for row in telemetry_rows(t,[0,0,z],[0,0,0],0,overrides={'G':{'ddSafety.flags':0,'supervisor.info':1}}):
            guard.estimator.ingest(row)
    command=dict(valid=True,action='arm',phase='ARMING',stamp=10.06,valid_until=10.21,
                 source_epoch=0,run_id='floor-test',ground_reference=dict(stamp=10.,z=floor))
    assert guard.accept(command,10.07)
    assert guard.floor_local==floor
    guard.horizontal_ready=True
    for row in telemetry_rows(10.1,[0,0,.02],[0,0,0],0,overrides={'G':{'ddSafety.flags':1,'supervisor.info':27}}):guard.estimator.ingest(row)
    command.update(action='hover',phase='LAND',stamp=10.1,valid_until=10.25,mode='hover',
                   vx=0.,vy=0.,vz=-.12,yaw_rate=0.,height=floor-.03)
    assert guard.accept(command,10.11)


def test_unobserved_floor_reference_cannot_override_guard(tmp_path):
    _,cfg,_=prepared(tmp_path);guard=FlightGuard(cfg)
    for row in telemetry_rows(10.,[0,0,.04],[0,0,0],0,overrides={'G':{'ddSafety.flags':0,'supervisor.info':1}}):guard.estimator.ingest(row)
    command=dict(valid=True,action='arm',phase='ARMING',stamp=10.,valid_until=10.15,source_epoch=0,run_id='bad',
                 ground_reference=dict(stamp=9.99,z=.039))
    assert not guard.accept(command,10.01)


def test_ground_cutoff_uses_current_sensors_not_integrated_map_height(tmp_path):
    _,cfg,_=prepared(tmp_path);e=HostEstimator(cfg);landing=LandingEvidence();floor=.0151413893
    for t in np.arange(10.,11.,.1):
        for row in telemetry_rows(t,[0,0,.020536],[0,0,0],0,
                overrides={'E':{'range.zrange':21},'G':{'ddSafety.flags':1,'supervisor.info':27}}):e.ingest(row)
        state=State(t,np.zeros(3),np.array([1.5,1.85,-.118794]),np.zeros(3),np.eye(3),.020536,.2,0)
        ready=landing.update(t,e,state,floor-.03,floor,cfg['trial'])
    assert ready and landing.current_valid
    assert not landing.diagnostics['arena_height_used_for_cutoff']
    # Bad/missing range remains a veto.
    e.blocks['E'][2]['range.zrange']=0
    assert not landing.update(t,e,state,floor-.03,floor,cfg['trial'])


def test_user_battery_threshold_31_applies_to_both_estimators(tmp_path):
    from cf_mission1.sequence import prepare
    source,policy=export_fixture(tmp_path)
    rules=json.loads(policy.read_text());rules['min_battery_v']=3.1;policy.write_text(json.dumps(rules))
    _,cfg,report=prepare(source,BASE/'settings.field.json',policy,PLANNER)
    assert cfg['min_battery_v']==report['min_battery_v']==3.1
    for e in (HostEstimator(cfg),FlightGuard(cfg).estimator):
        for volts,expected in [(3.11,None),(3.1,None),(3.09,'battery_low')]:
            fresh=HostEstimator(e.cfg)
            for row in telemetry_rows(10.,[0,0,1.],[0,0,0],0,
                    overrides={'G':{'pm.vbat':volts,'pm.state':3}}):fresh.ingest(row)
            assert fresh.reason(10.)==expected


def test_search_altitude_command_respects_transmitter_height_limit(tmp_path):
    m,cfg,state=make_guidance(tmp_path)
    state.ekf_z=cfg['trial']['max_local_height_m']
    m.sequence.search_since=10.;m.sequence.search_leg_since=10.
    m.sequence.search_goal=state.position+np.array([0.,0.,.15])
    command=m.command(10.05,state)
    assert command['valid'] and command['height']<=cfg['trial']['max_local_height_m']
