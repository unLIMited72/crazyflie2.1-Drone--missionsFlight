import json
import numpy as np
import pytest
from cf_mission1.reference import Reference
from cf_mission1.trial import TrialRuntime
from tests.fixtures.trial_simulation import fixture,run
from tests.fixtures.simulation import telemetry_rows
from cf_mission1.flight_guard import FlightGuard
from cf_mission1.perception import Observation


def ingest(runtime,t,z=.04,armed=False,reset=2):
    info=1|((1<<3)|(1<<1)|(1<<4) if armed else 0)
    for row in telemetry_rows(t,[1,2,z],[0,0,0],0,reset,{'G':{'supervisor.info':info,'ddSafety.flags':int(armed)}}):
        runtime.telemetry(row)
    runtime.last_image_stamp=t


def test_full_reference_still_requires_gate():
    ref,cfg=fixture()
    with pytest.raises(ValueError,match='terminal CROSS_GATE'):
        Reference(ref.data)
    assert Reference(ref.data,mode='marker_trial').gate is None


def test_trial_requires_ground_and_survey():
    ref,cfg=fixture();cfg['trial']['landing_area_verified']=False
    with pytest.raises(ValueError,match='landing area'):TrialRuntime(ref,cfg)
    cfg['trial']['landing_area_verified']=True;cfg['registration']['arena_start'][2]=1.
    with pytest.raises(ValueError,match='ground-start'):TrialRuntime(ref,cfg)


@pytest.mark.parametrize('rendered',[False,True])
def test_takeoff_approach_five_second_hold_and_land(tmp_path,rendered):
    report=run(tmp_path/'trial.jsonl',rendered=rendered)
    assert report['held_s']>=5 and report['disarmed']
    assert [e['phase'] for e in report['events']]==['ARMING','TAKEOFF','APPROACH','HOLD','LAND','STOPPING','DONE']
    events={e['phase']:e['time'] for e in report['events']}
    assert events['LAND']-events['HOLD']>=5
    assert report['final_position'][2]==pytest.approx(.04)
    rows=[json.loads(x) for x in (tmp_path/'trial.jsonl').read_text().splitlines()]
    at_landing=next(r for r in rows if r['phase']=='LAND')
    assert abs(3.-at_landing['truth'][0]-1.)<.05
    assert all(r['tx_accepted'] for r in rows if r['valid'])


def test_ekf_reset_during_takeoff_faults_without_old_height():
    ref,cfg=fixture();r=TrialRuntime(ref,cfg)
    for i in range(43):
        t=1+i*.05;ingest(r,t,armed=i>=41);c=r.tick(t)
    assert r.phase=='TAKEOFF'
    ingest(r,3.15,armed=True,reset=3);c=r.tick(3.15)
    assert c['phase']=='FAULT' and not c['valid'] and c['height'] is None


def test_transmitter_refuses_stop_in_air_and_replay():
    ref,cfg=fixture();g=FlightGuard(cfg)
    def feed(t,z):
        for row in telemetry_rows(t,[1,2,z],[0,0,0],0,overrides={'G':{'ddSafety.flags':1,'supervisor.info':9}}):
            g.estimator.ingest(row)
    feed(1,.04)
    c=dict(valid=True,stamp=1.,valid_until=1.15,action='arm',source_epoch=0,run_id='a',phase='ARMING')
    assert g.accept(c,1.01)
    assert not g.accept(c,1.02)
    feed(1.05,1.)
    c.update(stamp=1.05,valid_until=1.2,action='stop',phase='STOPPING',height=.01,vx=0,vy=0,vz=0,yaw_rate=0)
    assert not g.accept(c,1.06)
    c.update(action='hover',phase='TAKEOFF',height=1.,run_id='other')
    assert not g.accept(c,1.06)
    c['run_id']='a';assert not g.accept(c,1.3)


def test_camera_loss_with_healthy_radio_requests_descent():
    ref,cfg=fixture();r=TrialRuntime(ref,cfg)
    r.phase='HOLD';r.phase_since=1.;r.floor_local=.04;r.height=1.3
    r.estimator.offset=np.array([2.,2.,1.3])
    ingest(r,2.,z=1.3,armed=True);r.last_image_stamp=0.
    c=r.tick(2.)
    assert c['phase']=='LAND' and c['action']=='hover' and c['height']<1.3
    assert 'camera' in c['reason']


def test_verified_dwell_restarts_after_lost_marker():
    ref,cfg=fixture();r=TrialRuntime(ref,cfg)
    r.phase='HOLD';r.phase_since=1.;r.floor_local=.04;r.height=1.3
    r.estimator.offset=np.array([2.,2.,1.3]);m=r.mission
    m.phase='SERVO';m.count=3;m.normal=np.array([-1.,0,0]);m.landmark_odom=np.array([1.,0,0])
    m.observation=Observation('marker','marker0',1,1.,0,np.array([1.,0,0]),np.array([-1.,0,0]),.1)
    for i in range(130):
        t=1+i*.05;ingest(r,t,z=1.3,armed=True)
        # Continuous camera stream but a target detection gap > vision_timeout.
        if not 2.8<t<3.4:m.observation.stamp=t
        c=r.tick(t)
    assert c['phase']=='HOLD' and c['hold_elapsed_s']==pytest.approx(4.05)
    assert c['hold_elapsed_s']<5.


def test_experimental_flow_policy_is_opt_in_and_honest():
    from cf_mission1.telemetry import HostEstimator
    ref,cfg=fixture()
    overrides={'D':{'ddHealth.flowHealth':(1<<25)|(1<<27)|40000},
               'F':{'kalman.varX':100.,'kalman.varY':100.}}
    strict=HostEstimator(cfg)
    for row in telemetry_rows(1.,[0,0,.04],[0,0,0],0,overrides=overrides):strict.ingest(row)
    assert strict.update(1.)[1]=='invalid_flowHealth'
    cfg['experimental']=dict(enabled=True,continue_without_valid_flow=True,
                             xy_position_variance_diagnostic_only=True)
    experimental=HostEstimator(cfg)
    for row in telemetry_rows(1.,[0,0,.04],[0,0,0],0,overrides=overrides):experimental.ingest(row)
    assert experimental.update(1.)[0] is not None
    diag=experimental.diagnostics(1.)
    assert not diag['flow_valid'] and diag['navigation_quality']=='DEGRADED_DEAD_RECKONING'
    assert diag['ekf_position_variance']['X']==100.
    assert experimental.update(1.2)[0] is None  # freshness still enforced
    for row in telemetry_rows(1.25,[0,0,.04],[0,0,0],0,reset=3,overrides=overrides):experimental.ingest(row)
    assert 'reset' in experimental.update(1.25)[1]


def test_experimental_does_not_bypass_tof_or_emergency_or_zvariance():
    from cf_mission1.telemetry import HostEstimator
    ref,cfg=fixture()
    cfg['experimental']=dict(enabled=True,continue_without_valid_flow=True,
                             xy_position_variance_diagnostic_only=True)
    for bad,expected in [({'E':{'ddHealth.tofHealth':0}},'invalid_tofHealth'),
                         ({'G':{'ddSafety.flags':3}},'supervisor_fault'),
                         ({'F':{'kalman.varZ':100.}},'ekf_variance_excessive')]:
        e=HostEstimator(cfg)
        for row in telemetry_rows(1.,[0,0,.04],[0,0,0],0,overrides=bad):e.ingest(row)
        assert e.update(1.)[1]==expected


def test_initial_heading_alignment_uses_body_forward():
    from cf_mission1.telemetry import HostEstimator
    ref,cfg=fixture();cfg['registration']['align_initial_body_forward']=True
    e=HostEstimator(cfg)
    for row in telemetry_rows(1.,[0,0,.04],[0,0,0],np.pi/2):e.ingest(row)
    state,_=e.update(1.)
    np.testing.assert_allclose(state.R_arena_body,np.eye(3),atol=1e-8)


def test_operator_land_request():
    ref,cfg=fixture();r=TrialRuntime(ref,cfg)
    r.phase='HOLD';r.phase_since=1.;r.floor_local=.04;r.height=1.3
    r.estimator.offset=np.array([2.,2.,1.3]);ingest(r,2.,z=1.3,armed=True)
    r.request_landing();c=r.tick(2.)
    assert c['phase']=='LAND' and c['valid'] and c['height']<1.3
    assert c['reason']=='operator_requested_landing'


def test_whole_trial_can_run_with_explicit_invalid_flow_experiment(tmp_path,monkeypatch):
    import tests.fixtures.trial_simulation as sim
    original_fixture=sim.fixture
    original_rows=sim.telemetry_rows
    def experimental_fixture():
        ref,cfg=original_fixture()
        cfg['experimental']=dict(enabled=True,continue_without_valid_flow=True,
                                 xy_position_variance_diagnostic_only=True)
        return ref,cfg
    def invalid_rows(*args,**kwargs):
        for row in original_rows(*args,**kwargs):
            if row['block']=='D':row['data']['ddHealth.flowHealth']=(1<<25)|(1<<27)|40000
            if row['block']=='F':row['data'].update({'kalman.varX':100.,'kalman.varY':100.})
            yield row
    monkeypatch.setattr(sim,'fixture',experimental_fixture)
    monkeypatch.setattr(sim,'telemetry_rows',invalid_rows)
    path=tmp_path/'invalid_flow_experiment.jsonl'
    report=sim.run(path,rendered=True)
    assert report['held_s']>=5. and report['disarmed']
    rows=[json.loads(line) for line in path.read_text().splitlines()]
    assert all(r['estimator_diagnostics']['navigation_quality']=='DEGRADED_DEAD_RECKONING' for r in rows)


def test_bad_ground_xy_velocity_uses_level_takeoff_then_recovers(tmp_path,monkeypatch):
    import tests.fixtures.trial_simulation as sim
    original_fixture=sim.fixture;original_rows=sim.telemetry_rows
    def config():
        ref,cfg=original_fixture();cfg['trial']['vertical_takeoff']=True
        return ref,cfg
    def ground_bad(*args,**kwargs):
        for row in original_rows(*args,**kwargs):
            if args[0]<10 and args[1][2]<.2:
                if row['block']=='A':row['data'].update({'stateEstimate.vx':-3.,'stateEstimate.vy':-2.5})
                if row['block']=='D':row['data']['ddHealth.flowHealth']=0
                if row['block']=='E' and args[1][2]<.14:
                    row['data'].update({'ddHealth.tofHealth':0,'range.zrange':8190})
            yield row
    monkeypatch.setattr(sim,'fixture',config);monkeypatch.setattr(sim,'telemetry_rows',ground_bad)
    path=tmp_path/'level_takeoff.jsonl'
    report=sim.run(path,rendered=True)
    assert report['disarmed'] and report['held_s']>=5
    rows=[json.loads(x) for x in path.read_text().splitlines()]
    level=[r for r in rows if r['mode']=='level_height' and r['action']=='hover']
    assert level and all(r['vx']==0 and r['vy']==0 for r in level)
    assert any(r['phase']=='AIRBORNE_CHECK' for r in rows)


def test_vertical_estimator_does_not_integrate_bad_xy():
    from cf_mission1.telemetry import HostEstimator
    ref,cfg=fixture();e=HostEstimator(cfg);e.vertical_only=True;e.allow_ground_tof_invalid=True
    for t in (1.,1.05,1.1):
        for row in telemetry_rows(t,[0,0,.04],[4,3,0],0,overrides={'D':{'ddHealth.flowHealth':0},'E':{'ddHealth.tofHealth':0}}):e.ingest(row)
        state,error=e.update(t)
        assert error is None
        np.testing.assert_allclose(state.odom[:2],[0,0])
    e.vertical_only=False
    assert e.update(1.1)[1]=='invalid_flowHealth'


def test_level_height_radio_packet_uses_attitude_not_velocity():
    from cf_mission1.radio import Radio
    class Commander:
        def send_zdistance_setpoint(self,*args):self.values=args
        def send_hover_setpoint(self,*args):raise AssertionError('must not use velocity feedback')
    class CF:commander=Commander()
    radio=Radio.__new__(Radio);radio.cf=CF()
    c=dict(valid=True,stamp=1.,valid_until=1.15,vx=0.,vy=0.,height=.5,yaw_rate=0.,mode='level_height')
    radio.send(c,1.05)
    assert radio.cf.commander.values==(0.,0.,0.,.5)


def test_unrecovered_xy_after_takeoff_descends_without_approach(tmp_path,monkeypatch):
    import tests.fixtures.trial_simulation as sim
    original_fixture=sim.fixture;original_rows=sim.telemetry_rows
    def config():
        ref,cfg=original_fixture();cfg['trial']['vertical_takeoff']=True
        return ref,cfg
    def bad_xy(*args,**kwargs):
        for row in original_rows(*args,**kwargs):
            if row['block']=='A':row['data'].update({'stateEstimate.vx':-3.,'stateEstimate.vy':-2.5})
            if row['block']=='D':row['data']['ddHealth.flowHealth']=0
            yield row
    monkeypatch.setattr(sim,'fixture',config);monkeypatch.setattr(sim,'telemetry_rows',bad_xy)
    path=tmp_path/'no_xy_recovery.jsonl'
    with pytest.raises(AssertionError,match='trial landed without completing mission: airborne_velocity_not_recovered'):
        sim.run(path,rendered=True)
    rows=[json.loads(x) for x in path.read_text().splitlines()]
    assert rows[-1]['phase']=='DONE'
    assert max(r['truth'][2] for r in rows)>.98
    assert not any(r['phase'] in ('APPROACH','HOLD') for r in rows)
    assert all(r['mode']=='level_height' and r['vx']==r['vy']==0
               for r in rows if r['action']=='hover')
    assert all(r['tx_accepted'] for r in rows if r['valid'])


def test_vertical_tof_exception_ends_above_ground_band():
    ref,cfg=fixture();cfg['trial']['vertical_takeoff']=True
    runtime=TrialRuntime(ref,cfg)
    runtime.phase='TAKEOFF';runtime.floor_local=.04;runtime.height=.3
    for row in telemetry_rows(1.,[0,0,.15],[0,0,.1],0,
                             overrides={'E':{'ddHealth.tofHealth':0}}):runtime.telemetry(row)
    assert runtime.update_state(1.)[1]=='invalid_tofHealth'


def test_motion_commander_style_takeoff_then_marker_trial(tmp_path,monkeypatch):
    import tests.fixtures.trial_simulation as sim
    original=sim.fixture
    def fixture_mc():
        ref,cfg=original()
        cfg['trial'].update(vertical_takeoff=True,motion_commander_takeoff=True,takeoff_speed=.2)
        return ref,cfg
    monkeypatch.setattr(sim,'fixture',fixture_mc)
    p=tmp_path/'mc_takeoff.jsonl'
    report=sim.run(p,rendered=True)
    assert report['disarmed'] and report['held_s']>=5
    rows=[json.loads(x) for x in p.read_text().splitlines()]
    takeoff=[r for r in rows if r['phase']=='TAKEOFF' and r['action']=='hover']
    assert takeoff and all(r['mode']=='takeoff_hover' and r['vx']==r['vy']==r['yaw_rate']==0 for r in takeoff)
    events={e['phase']:e['time'] for e in report['events']}
    assert events['TAKEOFF']-events['ARMING']>=1.


def test_motion_commander_reset_and_hover_packet(monkeypatch):
    from cf_mission1 import radio as module
    calls=[]
    class Param:
        def set_value(self,*args):calls.append(args)
    class Commander:
        def send_hover_setpoint(self,*args):calls.append(args)
        def send_zdistance_setpoint(self,*args):raise AssertionError('expected hover packet')
    class CF:param=Param();commander=Commander()
    r=module.Radio.__new__(module.Radio);r.cf=CF()
    monkeypatch.setattr(module.time,'sleep',lambda seconds:calls.append(seconds))
    r.reset_position_estimator()
    assert calls==[('kalman.resetEstimation','1'),.1,('kalman.resetEstimation','0'),2.]
    r.send(dict(valid=True,stamp=1.,valid_until=1.15,mode='takeoff_hover',
                vx=0.,vy=0.,height=.3,yaw_rate=0.),1.05)
    assert calls[-1]==(0.,0.,0.,.3)


def test_airborne_origin_zeros_relative_height_and_completes_mission(tmp_path,monkeypatch):
    import tests.fixtures.trial_simulation as sim
    original=sim.fixture
    def config():
        ref,cfg=original()
        cfg['trial'].update(vertical_takeoff=True,motion_commander_takeoff=True,rebase_after_takeoff=True)
        return ref,cfg
    monkeypatch.setattr(sim,'fixture',config)
    p=tmp_path/'airborne_origin.jsonl'
    report=sim.run(p,rendered=True)
    assert report['held_s']>=5 and report['disarmed']
    rows=[json.loads(x) for x in p.read_text().splitlines()]
    first=next(r for r in rows if r['navigation_origin'] is not None)
    np.testing.assert_allclose(first['navigation']['host_odom'],[0,0,0],atol=1e-9)
    assert first['navigation']['arena_position'][2]==pytest.approx(1.,abs=.02)
    # Marker at arena Z=1.3 needs only ~0.3m climb from the new origin.
    assert 1.3-first['navigation_origin']['arena_position'][2]==pytest.approx(.3,abs=.02)
    assert first['navigation_origin']['ground_onboard_z']==pytest.approx(.04)
    land=next(r for r in rows if r['phase']=='LAND')
    assert land['truth'][2]==pytest.approx(1.3,abs=.06)
    assert report['final_position'][2]==pytest.approx(.04)


def test_navigation_rebase_drops_old_velocity_and_vision_history():
    from cf_mission1.telemetry import HostEstimator
    ref,cfg=fixture();e=HostEstimator(cfg)
    for row in telemetry_rows(1.,[0,0,1.],[0,0,0],0):e.ingest(row)
    e.update(1.)
    e.odom[:]=[8.,-5.,1.]
    e.previous_velocity=np.array([9.,-8.,1.])
    e.last_anchor['marker0']=1
    sigma=e.sigma2;epoch=e.epoch
    state,error=e.rebase_navigation([1.,2.,1.],1.01)
    assert error is None
    np.testing.assert_allclose(state.odom,[0,0,0])
    np.testing.assert_allclose(state.position,[1,2,1])
    assert e.at(1.) is None and not e.last_anchor
    assert e.sigma2==sigma and e.epoch==epoch
    for row in telemetry_rows(1.05,[0,0,1.],[0,0,0],0):e.ingest(row)
    state,error=e.update(1.05)
    np.testing.assert_allclose(state.odom,[0,0,0])


def test_takeoff_images_do_not_update_navigation_landmarks():
    ref,cfg=fixture();cfg['trial'].update(vertical_takeoff=True,rebase_after_takeoff=True)
    runtime=TrialRuntime(ref,cfg)
    ingest(runtime,1.)
    runtime.update_state(1.)
    def unexpected(*args):raise AssertionError('takeoff must not run mission perception')
    runtime.perception.detect=unexpected
    assert runtime.image(np.zeros((160,160),np.uint8),1.)==0
    assert runtime.last_image_stamp==1.
    assert runtime.mission.observation is None


def test_replanned_map_resolves_recorded_boundary_failure():
    from pathlib import Path
    from cf_mission1.reference import load_settings
    from cf_mission1.telemetry import State
    from cf_mission1.safety import corridor_reason
    root=Path(__file__).resolve().parents[1]
    old=Reference.load(root/'scenarios/marker0_approach/confirmed_dimensions/reference.json',mode='marker_trial')
    base=root/'scenarios/marker0_approach/replanned_20261117'
    new=Reference.load(base/'reference.json',mode='marker_trial')
    cfg=load_settings(base/'settings.field.json')
    state=State(1.,np.zeros(3),np.array([.99959051045,1.99820410698,1.0086117069]),
                np.array([-.007607,-.039036,-.010388]),np.eye(3),.987,.14174684107,0)
    velocity=np.array([.009598931,.000200584,0.])
    assert corridor_reason(old,cfg,state,velocity) is None
    state.position[:2]+=np.array([1.5,.5])
    assert corridor_reason(new,cfg,state,velocity) is None
    start=np.array(new.points[0]['position'])
    marker=np.array(new.markers[0]['position'])
    np.testing.assert_allclose(marker-start,[2.,0.,.3])
    np.testing.assert_allclose(marker-np.array(new.points[-1]['position']),[1.,0.,0.])
    # Entire regenerated reference must fit even at the accepted sigma limit.
    for sample in new.samples:
        state.position=np.array([sample[a] for a in 'xyz'])
        state.sigma=cfg['max_odom_sigma']
        assert corridor_reason(new,cfg,state,np.array([.2,0,0])) is None


def test_replanned_field_settings_complete_rendered_trial(tmp_path):
    from pathlib import Path
    base=Path(__file__).resolve().parents[1]/'scenarios/marker0_approach/replanned_20261117'
    report=run(tmp_path/'replanned.jsonl',rendered=True,scenario_dir=base)
    assert report['disarmed'] and report['held_s']>=1
    assert 'AIRBORNE_CHECK' not in [e['phase'] for e in report['events']]
    assert report['final_position'][0]==pytest.approx(3.5,abs=.10)
    assert report['final_position'][2]==pytest.approx(.04)


def test_disabled_image_age_does_not_block_takeoff_or_trigger_camera_landing():
    ref,cfg=fixture();cfg['vision_age_checks']=False
    runtime=TrialRuntime(ref,cfg)
    for i in range(100):
        now=1+i*.05
        ingest(runtime,now,armed=i>=41)
        runtime.last_image_stamp=1.  # One initial frame, then a long stream pause.
        command=runtime.tick(now)
        assert command['reason'] not in ('camera_stream_lost','camera_missing_or_stale')
    assert runtime.phase=='TAKEOFF'


def test_disabled_vision_age_accepts_delayed_observations_and_preserves_count():
    from cf_mission1.telemetry import HostEstimator
    ref,cfg=fixture();cfg['vision_age_checks']=False
    runtime=TrialRuntime(ref,cfg)
    ingest(runtime,1.)
    state,_=runtime.estimator.update(1.)
    assert runtime.estimator.at(1.4) is None
    assert runtime.estimator.at(1.4,check_age=False) is not None
    target=runtime.mission.target
    for frame,stamp in [(1,1.),(2,2.)]:
        obs=Observation('marker',target['id'],frame,stamp,state.epoch,
                        np.array(target['position'])-state.position,np.array(target['normal']),.1)
        assert runtime.mission.observe(obs,state,stamp+2.)
    assert runtime.mission.count==2
    cfg['vision_age_checks']=True
    assert not runtime.mission.observe(Observation('marker',target['id'],3,3.,state.epoch,
                         np.array(target['position'])-state.position,np.array(target['normal']),.1),state,5.)


def test_image_age_policy_keeps_clock_order_and_initial_frame_requirement():
    from cf_mission1.reference import vision_age_ok
    assert vision_age_ok({'vision_age_checks':False},20.,.2)
    assert not vision_age_ok({},.21,.2)
    assert not vision_age_ok({'vision_age_checks':False},float('inf'),.2)
    assert not vision_age_ok({'vision_age_checks':False},-.01,.2)


def test_marker_search_timer_does_not_expire_while_tracking():
    from cf_mission1.trial import MarkerApproach
    from cf_mission1.telemetry import State
    ref,cfg=fixture();cfg['vision_age_checks']=False
    state=State(1.,np.zeros(3),np.array([2.,2.,1.3]),np.zeros(3),np.eye(3),1.3,.1,0)
    mission=MarkerApproach(ref,cfg)
    mission.phase='SERVO';mission.count=3;mission.normal=np.array([-1.,0,0])
    mission.landmark_odom=np.array([1.,0,0])
    mission.observation=Observation('marker','marker0',1,1.,0,np.array([1.,0,0]),np.array([-1.,0,0]),.1)
    for i in range(700):
        c=mission.command(1+i*.05,state)
        assert c['valid']
    assert mission.search_since is None and not mission.completed
    missing=MarkerApproach(ref,cfg);missing.phase='ACQUIRE'
    for i in range(605):c=missing.command(1+i*.05,state)
    assert not c['valid'] and c['reason']=='marker_timeout'


def test_immediate_takeoff_handoff_moves_before_marker_detection():
    ref,cfg=fixture()
    cfg['trial'].update(vertical_takeoff=True,motion_commander_takeoff=True,
                        rebase_after_takeoff=True,immediate_approach_after_takeoff=True)
    runtime=TrialRuntime(ref,cfg)
    ingest(runtime,1.);runtime.update_state(1.)
    runtime.phase='TAKEOFF';runtime.phase_since=1.;runtime.floor_local=.04;runtime.height=1.
    ingest(runtime,1.05,z=.95,armed=True)
    c=runtime.tick(1.05)
    assert c['phase']=='APPROACH' and runtime.navigation_origin is not None
    assert runtime.mission.observation is None
    ingest(runtime,1.10,z=.95,armed=True)
    c=runtime.tick(1.10)
    assert c['valid'] and c['vx']>0 and c['action']=='hover'
    assert runtime.mission.observation is None


def test_landing_zero_xy_ignores_host_position_drift():
    ref,cfg=fixture();cfg['trial']['landing_mode']='hover_zero_xy'
    runtime=TrialRuntime(ref,cfg)
    runtime.phase='LAND';runtime.phase_since=1.;runtime.floor_local=.04;runtime.height=1.3
    runtime.landing_xy=np.array([2.,2.]);runtime.last_world_xy=np.array([.1,.05,0.])
    runtime.estimator.offset=np.array([2.2,2.1,1.3])
    ingest(runtime,2.,z=1.3,armed=True)
    c=runtime.tick(2.)
    assert c['valid'] and c['mode']=='hover' and c['vx']==c['vy']==0
    assert c['height']<1.3


def test_first_fault_reason_survives_later_disconnect():
    ref,cfg=fixture();runtime=TrialRuntime(ref,cfg)
    runtime.error='original_fault';runtime.transition('FAULT',1.)
    runtime.telemetry(dict(event='connection_lost'))
    c=runtime.tick(2.)
    assert c['reason']=='original_fault'
    assert c['current_state_error']=='connection_lost'


def test_near_floor_cutoff_ignores_xy_drift_but_checks_vertical_motion():
    from cf_mission1.trial import LandingEvidence
    from cf_mission1.telemetry import HostEstimator,State
    ref,cfg=fixture();t=cfg['trial']
    t.update(landing_velocity_mode='vertical',landing_vertical_speed_max_mps=.08,
             landing_tof_max_m=.03,landing_settle_s=.3)
    def exercise(range_mm=20,vz=.02,z=.02,health=None):
        e=HostEstimator(cfg);evidence=LandingEvidence();answers=[]
        for now in (1.,1.1,1.2,1.3,1.4):
            override={'E':{'range.zrange':range_mm}}
            if health is not None:override['E']['ddHealth.tofHealth']=health
            for row in telemetry_rows(now,[0,0,z],[.75,.3,vz],0,overrides=override):e.ingest(row)
            state=State(now,np.zeros(3),np.array([2.5,2.5,.04]),np.array([.75,.3,vz]),np.eye(3),z,.1,0)
            answers.append(evidence.update(now,e,state,0.,.02,t))
        return answers,evidence
    answers,evidence=exercise()
    assert not answers[0] and answers[-1] and evidence.checks['speed_low']
    for kwargs in [dict(range_mm=40),dict(vz=.2),dict(z=.5),dict(health=0)]:
        assert not any(exercise(**kwargs)[0])


def test_transmitter_accepts_sustained_near_floor_stop_despite_xy_drift():
    ref,cfg=fixture();cfg['trial'].update(landing_velocity_mode='vertical',
        landing_vertical_speed_max_mps=.08,landing_tof_max_m=.03,landing_settle_s=.3)
    guard=FlightGuard(cfg)
    def feed(now,vx):
        for row in telemetry_rows(now,[0,0,.02],[vx,.1 if vx else 0,.02 if vx else 0],0,
                overrides={'E':{'range.zrange':20},'G':{'ddSafety.flags':1,'supervisor.info':9}}):
            guard.estimator.ingest(row)
    feed(1.,0.)
    command=dict(valid=True,stamp=1.,valid_until=1.15,action='arm',phase='ARMING',source_epoch=0,run_id='landing-test')
    assert guard.accept(command,1.)
    answers=[]
    for now in (1.1,1.2,1.3,1.4,1.5):
        feed(now,.75)
        command.update(stamp=now,valid_until=now+.15,action='stop',phase='STOPPING',
                       mode='hover',vx=0.,vy=0.,vz=0.,yaw_rate=0.,height=0.)
        answers.append(guard.accept(command,now))
    assert not answers[0] and any(answers[3:]) and guard.finished


def test_low_range_spike_and_duplicate_sample_cannot_complete_cutoff():
    from cf_mission1.trial import LandingEvidence
    from cf_mission1.telemetry import HostEstimator,State
    ref,cfg=fixture();t=cfg['trial']
    t.update(landing_velocity_mode='vertical',landing_tof_max_m=.03,landing_settle_s=.3)
    e=HostEstimator(cfg);evidence=LandingEvidence()
    state=State(1.,np.zeros(3),np.array([2.5,2.5,.04]),np.zeros(3),np.eye(3),.02,.1,0)
    for row in telemetry_rows(1.,[0,0,.02],[0,0,0],0,overrides={'E':{'range.zrange':20}}):e.ingest(row)
    assert not evidence.update(1.,e,state,0.,.02,t)
    assert not evidence.update(1.2,e,state,0.,.02,t)
    for row in telemetry_rows(1.25,[0,0,.02],[0,0,0],0,overrides={'E':{'range.zrange':100}}):e.ingest(row)
    assert not evidence.update(1.25,e,state,0.,.02,t)
    assert evidence.since is None
