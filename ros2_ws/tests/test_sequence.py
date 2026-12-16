import copy
import json
import math
from pathlib import Path
import sys
import numpy as np
import pytest
from cf_mission1.reference import Reference,load_settings
from cf_mission1.sequence import prepare
from cf_mission1.trial import TrialRuntime
from cf_mission1.safety import clearance
from .fixtures.trial_simulation import run

ROOT=Path(__file__).resolve().parents[1]
BASE=ROOT/'scenarios/marker0_approach/replanned_20261117'
PLANNER=ROOT/'drone_arena'


def export_fixture(tmp_path):
    sys.path.insert(0,str(PLANNER))
    from arena_planner.trajectory import generate
    d=json.loads((BASE/'reference.json').read_text())['configuration']
    d=copy.deepcopy(d)
    d['bounds']=[[0,0,-1],[12,10,4]]
    first=next(o for o in d['objects'] if o['kind']=='marker')
    second=copy.deepcopy(first)
    second.update(id='second',marker_id=19,position=[5.5,3.,1.3])
    d['objects'].append(second)
    d['sequence'].append(dict(mission='M1',object='second'))
    # Rotated R3 ceiling with sag; must survive preparation as collision boxes.
    d['objects'].append(dict(id='ceiling',kind='structure',position=[9.,8.,3.7],
        size=[1.,1.,.1],yaw=.3,sag=.1,measured=False))
    source=tmp_path/'export.json'
    source.write_text(json.dumps(generate(d)))
    policy=tmp_path/'policy.json'
    policy.write_text(json.dumps(dict(defaults=dict(standoff_m=1.,hold_s=1.),
                                     markers={'19':dict(standoff_m=.8,hold_s=1.5)})))
    return source,policy


def prepared(tmp_path):
    source,policy=export_fixture(tmp_path)
    return prepare(source,BASE/'settings.field.json',policy,PLANNER)


@pytest.mark.parametrize('rendered',[False,True])
def test_multi_marker_ground_to_disarm(tmp_path,rendered):
    data,cfg,report=prepared(tmp_path)
    assert report['marker_count']==2
    assert cfg['vision_age_checks'] is False
    assert not any(o['kind']=='structure' for o in data['configuration']['objects'])
    assert any(o['id']=='ceiling:sag' for o in data['configuration']['objects'])
    ref=Reference(data,mode='marker_sequence')
    assert ref.markers[1]['standoff']==.8
    np.testing.assert_allclose(ref.points[-1]['position'],[4.7,3.,1.3])
    result=run(tmp_path/'flight.jsonl',rendered=rendered,prepared=(ref,cfg))
    assert result['disarmed'] and result['completed']==['marker0','second']
    events=result['events']
    completed=[e for e in events if e['phase']=='MARKER_COMPLETE']
    assert [e['marker_id'] for e in completed]==[0,19]
    assert all(e['completion']=='visual_proximity_trigger' and e['held_s']==0 for e in completed)
    phases=[e['phase'] for e in events]
    assert phases.count('TAKEOFF')==1 and phases.count('LAND')==1
    assert 'HOLD' not in phases
    assert phases[-2:]==['STOPPING','DONE']


def test_export_validation_and_no_marker(tmp_path):
    source,policy=export_fixture(tmp_path)
    d=json.loads(source.read_text());d['configuration']['objects'][0]['position'][0]+=1
    source.write_text(json.dumps(d))
    with pytest.raises(ValueError,match='hash mismatch'):
        prepare(source,BASE/'settings.field.json',policy,PLANNER)


def test_unknown_override_and_duplicate_id(tmp_path):
    source,policy=export_fixture(tmp_path)
    policy.write_text('{"defaults":{"standoff_m":1,"hold_s":1},"markers":{"49":{}}}')
    with pytest.raises(ValueError,match='absent'):
        prepare(source,BASE/'settings.field.json',policy,PLANNER)
    from arena_planner.trajectory import config_hash
    d=json.loads(source.read_text())
    for o in d['configuration']['objects']:
        if o['kind']=='marker':o['marker_id']=0
    d['config_sha256']=config_hash(d['configuration']);source.write_text(json.dumps(d))
    with pytest.raises(ValueError,match='unique'):
        prepare(source,BASE/'settings.field.json',policy,PLANNER)


def test_rotated_collision_box():
    o=dict(position=[0,0,0],kind='no_fly',size=[4,.2,2],yaw=math.pi/2)
    assert clearance(np.array([0,1,0]),o)<0
    assert clearance(np.array([1,0,0]),o)>.8


def test_sequence_rejects_gate_and_wrong_ids(tmp_path):
    data,cfg,_=prepared(tmp_path)
    d=copy.deepcopy(data);d['path']['points'][-1]['event_type']='CROSS_GATE'
    with pytest.raises(ValueError,match='end at a marker or gate exit'):
        Reference(d,mode='marker_sequence')
    ref=Reference(data,mode='marker_sequence')
    ref.markers[1]['marker_id']=0
    with pytest.raises(ValueError,match='unique'):
        TrialRuntime(ref,cfg)


def test_missing_second_marker_lands_incomplete(tmp_path,monkeypatch):
    data,cfg,_=prepared(tmp_path)
    cfg['trial']['phase_timeout_s']=100.
    from cf_mission1.trial import MarkerApproach
    original=MarkerApproach.observe
    def only_first(self,obs,state,now):
        return False if obs.object_id=='second' else original(self,obs,state,now)
    monkeypatch.setattr(MarkerApproach,'observe',only_first)
    result=run(tmp_path/'missing.jsonl',prepared=(Reference(data,mode='marker_sequence'),cfg),expect_success=False)
    assert result['disarmed']
    assert 'HOLD' not in [e['phase'] for e in result['events']]
    rows=[json.loads(line) for line in (tmp_path/'missing.jsonl').read_text().splitlines()]
    assert rows[-1]['phase']=='DONE'
    assert rows[-1]['completed']==['marker0']
    assert not rows[-1]['mission_success']
    assert 'marker_not_visually_confirmed:19' in result['abort_reason']
    assert any(r['action']=='stop' and r['tx_accepted'] for r in rows)


def test_transit_waypoint_not_skipped_by_vision(tmp_path):
    from cf_mission1.perception import Observation
    from cf_mission1.telemetry import State
    data,cfg,_=prepared(tmp_path)
    waypoint=copy.deepcopy(data['path']['points'][1])
    waypoint.update(event_type='TRANSIT',position=[2.8,3.,1.])
    data['path']['points'].insert(1,waypoint)
    r=TrialRuntime(Reference(data,mode='marker_sequence'),cfg)
    state=State(5.,np.zeros(3),np.array([2.5,2.5,1.]),np.zeros(3),np.eye(3),1.,.1,0)
    for i in range(3):
        obs=Observation('marker','marker0',i,4.,0,np.array([2.,0,.3]),np.array([-1.,0,0]),.1)
        assert r.mission.observe(obs,state,5.)  # age limit disabled
    c=r.mission.command(5.,state)
    assert r.mission.index==1 and c['phase']=='TRANSIT' and c['vy']>0
    r.mission.advance()
    assert r.mission.count==0 and r.mission.observation is None


def test_r3_collision_boxes_match_planner():
    sys.path.insert(0,str(PLANNER))
    from arena_planner.facility import boxes
    from arena_planner.geometry import distance
    generated=PLANNER/'outputs/r3_demo_reference.json'
    # The generated reference is not tracked in git; its structures come from configs/r3_demo.json.
    data=(json.loads(generated.read_text())['configuration'] if generated.exists()
          else json.loads((PLANNER/'configs/r3_demo.json').read_text()))
    count=0
    for obj in data['objects']:
        if obj['kind']!='structure':continue
        for box in boxes(obj):
            center=np.array(box['position'])
            for delta in ([0,0,0],[.3,.7,.2],[-.8,.1,-.4]):
                p=center+delta
                assert clearance(p,box)==pytest.approx(distance(p,box))
            count+=1
    assert count>0


def test_yaml_export_and_missing_m1(tmp_path):
    import yaml
    from arena_planner.trajectory import config_hash
    source,policy=export_fixture(tmp_path)
    data=json.loads(source.read_text())
    source=tmp_path/'export.yaml';source.write_text(yaml.safe_dump(data))
    _,_,report=prepare(source,BASE/'settings.field.json',policy,PLANNER)
    assert report['marker_count']==2
    for task in data['configuration']['sequence']:task['mission']='M2'
    data['config_sha256']=config_hash(data['configuration'])
    source.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError,match='no M1'):
        prepare(source,BASE/'settings.field.json',policy,PLANNER)


def test_takeoff_handoff_has_no_boundary_margin(tmp_path):
    from arena_planner.trajectory import config_hash
    source,policy=export_fixture(tmp_path)
    data=json.loads(source.read_text())
    data['configuration']['bounds'][0][2]=0.
    data['config_sha256']=config_hash(data['configuration'])
    source.write_text(json.dumps(data))
    _,cfg,report=prepare(source,BASE/'settings.field.json',policy,PLANNER)
    assert cfg['trial']['takeoff_height_m']==1.0
    assert report['boundary_margin_m']==0.0


def test_bundle_integrity(tmp_path,monkeypatch,capsys):
    from cf_mission1.sequence import main,check_bundle
    source,policy=export_fixture(tmp_path)
    bundle=tmp_path/'bundle'
    monkeypatch.setattr(sys,'argv',['prepare',str(source),'--policy',str(policy),
        '--settings',str(BASE/'settings.field.json'),'--output-dir',str(bundle),'--planner',str(PLANNER)])
    main()
    assert len(check_bundle(bundle).reference.markers)==2
    settings=json.loads((bundle/'settings.json').read_text())
    settings['trial']['hold_s']=.1
    (bundle/'settings.json').write_text(json.dumps(settings))
    with pytest.raises(ValueError,match='bundle changed'):
        check_bundle(bundle)


def test_modified_standoff_requires_replan(tmp_path):
    data,_,_=prepared(tmp_path)
    for o in data['configuration']['objects']:
        if o['kind']=='marker':o['standoff']=.5
    with pytest.raises(ValueError,match='without replanning'):
        Reference(data,mode='marker_sequence')


def test_source_start_height_and_standoff_are_defaults(tmp_path):
    source,policy=export_fixture(tmp_path)
    from arena_planner.trajectory import generate
    data=json.loads(source.read_text())['configuration']
    for obj in data['objects']:
        if obj['kind']=='start':obj['position'][2]=1.2
        if obj['kind']=='marker':obj['standoff']=.65
    source.write_text(json.dumps(generate(data)))
    policy.write_text('{"defaults":{"standoff_m":null,"hold_s":1.0},"markers":{}}')
    result,cfg,report=prepare(source,BASE/'settings.field.json',policy,PLANNER)
    assert cfg['trial']['takeoff_height_m']==1.2
    assert result['path']['points'][0]['position'][2]==1.2
    assert cfg['registration']['arena_start'][2]==cfg['trial']['ground_body_z']==.04
    assert all(m['standoff_m']==.65 for m in report['markers'])
    assert report['start']['takeoff_position'][2]==1.2


@pytest.mark.parametrize('sizes',[{},dict(code_size=.06,code_width=.01,code_height=.99,print_size=.02)])
def test_imported_marker_sizes_are_ignored(tmp_path,sizes):
    source,policy=export_fixture(tmp_path)
    from arena_planner.trajectory import config_hash
    data=json.loads(source.read_text())
    for obj in data['configuration']['objects']:
        if obj['kind']=='marker':
            for key in ('code_size','code_width','code_height','print_size'):obj.pop(key,None)
            obj.update(sizes)
    data['config_sha256']=config_hash(data['configuration'])
    source.write_text(json.dumps(data))
    result,cfg,report=prepare(source,BASE/'settings.field.json',policy,PLANNER)
    ref=Reference(result,mode='marker_sequence')
    assert all(m['code_width']==.21 and m['code_height']==.20 for m in ref.markers)
    assert all(m['code_width_m']==.21 and m['code_height_m']==.20 for m in report['markers'])
    assert json.loads(source.read_text())==data  # Never rewrite user's export.


def test_planner_raw_bounds_and_obstacles_remain(tmp_path):
    source,_=export_fixture(tmp_path)
    from arena_planner import planner,trajectory
    from cf_mission1.planner_adapter import generate
    data=json.loads(source.read_text())['configuration']
    start=next(o for o in data['objects'] if o['kind']=='start')
    start['position']=[11.9,2.5,1.0]
    original_planner=planner.CollisionWorld
    original_trajectory=trajectory.CollisionWorld
    result=generate(data)
    assert result['path']['points'][0]['position']==start['position']
    assert result['configuration']['bounds']==data['bounds']
    assert planner.CollisionWorld is original_planner
    assert trajectory.CollisionWorld is original_trajectory
    data['objects'].append(dict(id='near_start',kind='no_fly',position=[11.5,2.5,1.],size=[.1,.1,.1],measured=True))
    assert generate(data)  # 0.35m to surface: extra buffers are ignored.
    data['objects'][-1]['position']=[11.8,2.5,1.]
    with pytest.raises(ValueError,match='near_start'):
        generate(data)
    assert planner.CollisionWorld is original_planner
    assert trajectory.CollisionWorld is original_trajectory


def test_runtime_raw_bounds_keep_obstacle_clearance():
    from .fixtures.simulation import fixture
    from cf_mission1.telemetry import State
    from cf_mission1.safety import corridor_reason
    ref,cfg=fixture()
    state=State(1.,np.zeros(3),np.array([.05,4.,1.5]),np.zeros(3),np.eye(3),1.5,.1,0)
    assert corridor_reason(ref,cfg,state,np.zeros(3)) is None
    ref.config['objects'].append(dict(id='near_boundary_object',kind='no_fly',position=[.3,4.,1.5],size=[.1,.1,.1]))
    cfg['margin']=10.;state.sigma=10.
    ref.config['objects'][-1]['clearance']=10.
    assert corridor_reason(ref,cfg,state,np.zeros(3)) is None
    ref.config['objects'][-1]['position'][0]=.15
    assert corridor_reason(ref,cfg,state,np.zeros(3))=='map_obstacle:near_boundary_object'
    state.position[0]=-.01
    assert corridor_reason(ref,cfg,state,np.zeros(3))=='map_boundary_exceeded'


def test_vertical_column_uses_body_only():
    from types import SimpleNamespace
    from cf_mission1.safety import column_obstacle
    obj=dict(id='wall',kind='no_fly',position=[.3,0,.5],size=[.1,.1,1.],clearance=10.)
    ref=SimpleNamespace(config={'objects':[obj]})
    cfg=dict(body_radius=.12,margin=10.,initial_sigma_m=10.)
    assert column_obstacle(ref,cfg,np.array([0.,0.,1.]),.04) is None
    obj['position'][0]=.1
    assert column_obstacle(ref,cfg,np.array([0.,0.,1.]),.04)=='wall'


@pytest.mark.parametrize('stalled_observation',[False,True])
def test_moving_marker_trigger_and_next_yaw(tmp_path,stalled_observation):
    from .test_trial import ingest
    from cf_mission1.telemetry import State
    from cf_mission1.perception import Observation
    data,cfg,_=prepared(tmp_path)
    second=next(o for o in data['configuration']['objects'] if o['id']=='second')
    second['normal']=[0.,-1.,0.]
    data['path']['points'][-1].update(position=(np.array(second['position'])+np.array(second['normal'])*second['standoff']).tolist(),yaw=math.pi/2)
    r=TrialRuntime(Reference(data,mode='marker_sequence'),cfg)
    ingest(r,50.,z=1.3,armed=True)
    pos=np.array(r.reference.points[1]['position'])+np.array([.05,0,0])
    state=State(50.,np.zeros(3),pos,np.array([.2,0,0]),np.eye(3),1.3,.1,0)
    r.state=state;r.update_state=lambda now:(state,None)
    r.phase='APPROACH';r.phase_since=49.;r.height=1.3;r.floor_local=.04
    for frame in range(3):
        obs=Observation('marker','marker0',frame,49.8+frame*.05,0,
            np.asarray(r.mission.target['position'])-pos,np.array([-1.,0.,0.]),.1)
        assert r.mission.observe(obs,state,49.8+frame*.05)
    if stalled_observation:
        r.mission.sequence.received=1.
    c=r.tick(50.)
    if stalled_observation:
        assert c['completed']==[] and not c['tracking']['qualified']
        return
    assert c['phase']=='APPROACH' and c['completed']==['marker0']
    assert c['last_marker_completion']['completion']=='visual_proximity_trigger'
    assert c['last_marker_completion']['tracking']['speed_mps']>.15
    assert not any(e['phase']=='HOLD' for e in r.events)
    # The next heading is +Y: rotate toward it without a hold requirement.
    c=r.mission.command(50.05,state)
    assert 0 < c['yaw_rate'] <= cfg['yaw_rate']
    assert r.mission.target['id']=='second'


def test_no_marker_detections_search_then_land_incomplete(tmp_path,monkeypatch):
    data,cfg,_=prepared(tmp_path)
    from cf_mission1.trial import MarkerApproach
    monkeypatch.setattr(MarkerApproach,'observe',lambda *args:False)
    result=run(tmp_path/'no_detection.jsonl',prepared=(Reference(data,mode='marker_sequence'),cfg),expect_success=False)
    assert result['completed']==[] and result['disarmed']
    assert 'marker_not_visually_confirmed:0' in result['abort_reason']
    assert 'HOLD' not in [e['phase'] for e in result['events']]
