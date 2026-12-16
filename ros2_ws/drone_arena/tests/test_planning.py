import copy
import csv
import math
from pathlib import Path
import numpy as np
import pytest
from arena_planner.model import load,save,validate,calibrate,project,local_to_arena,PlanningError
from arena_planner.geometry import CollisionWorld,envelope
from arena_planner.planner import plan,route
from arena_planner.rover import predict
from arena_planner.trajectory import generate,export,verify

ROOT=Path(__file__).resolve().parents[1]

def base():
    d=load(ROOT/'configs/sample_mission.yaml')
    d['bounds']=[[0,0,0],[6,6,4]];d['regions']=[];d['limits']['map_error']=0.;d['limits']['grid']=.4
    d['objects']=[dict(id='start',kind='start',position=[1,1,1.5],yaw=0.,measured=True),dict(id='goal',kind='waypoint',position=[5,1,1.5],yaw=0.,measured=True)]
    d['sequence']=[dict(mission='M1',object='goal')]
    return d

def obstacle(d,**kw):d['objects'].append(dict(measured=True,**kw));return d

def test_01_straight_path_and_motion_limits():
    d=base();p=plan(d);assert len(p['points'])==2
    t=generate(d);assert verify(d,t['samples'])
    rows=t['samples'];assert rows[0]['object_id']=='start'
    assert rows[0]['vx']==rows[-1]['vx']==0
    assert rows[0]['ax']==rows[-1]['ax']==0
    assert np.allclose([rows[-1][k] for k in ('x','y','z')],[5,1,1.5])
    for a,b in zip(rows,rows[1:]):
        dt=b['timestamp']-a['timestamp']
        assert np.linalg.norm(np.array([b[k]-a[k] for k in ('vx','vy','vz')]))<=d['limits']['acceleration']*dt+1e-6
        assert abs(b['yaw_rate']-a['yaw_rate'])<=d['limits']['yaw_acceleration']*dt+1e-6

def test_02_three_marker_order_and_standoff():
    d=base();d['objects']=d['objects'][:1];d['sequence']=[]
    for i in range(3):
        obstacle(d,id=f'm{i}',kind='marker',position=[2+i,2,1.5],normal=[0,-1,0],marker_id=i,code_size=.16,print_size=.2,standoff=.7)
        d['sequence'].append(dict(mission='M1',object=f'm{i}'))
    p=plan(d);obs=[x for x in p['points'] if x['event_type']=='OBSERVE_MARKER']
    assert [x['object_id'] for x in obs]==['m0','m1','m2']
    assert all(abs(x['position'][1]-1.3)<1e-9 for x in obs)
    assert all(abs(x['yaw']-math.pi/2)<1e-9 for x in obs)

def ring_map(normal=(1,0,0),height=1.5):
    d=base();d['objects'][0]['position']=[1,3,1.5]
    obstacle(d,id='r',kind='ring',position=[3,3,height],normal=list(normal),inner_diameter=1.2,outer_diameter=1.5,thickness=.1,approach=.7)
    d['sequence']=[dict(mission='M2',object='r')];return d

def test_03_ring_passage():
    p=plan(ring_map());assert [x['event_type'] for x in p['points']][-3:]==['APPROACH','CROSS_RING','EXIT']
    assert np.allclose(p['points'][-2]['position'],[3,3,1.5])

@pytest.mark.parametrize('normal,height',[([0,1,0],2.),([0,0,1],2.2),([1,1,.5],2.)])
def test_04_ring_orientation_and_height(normal,height):
    d=ring_map(normal,height);p=plan(d);cross=p['points'][-2]['position'];assert cross[2]==height
    world=CollisionWorld(d);assert all(world.clear(a['position'],b['position']) for a,b in zip(p['points'],p['points'][1:]))

def test_05_pillar_detour_deterministic():
    d=base();obstacle(d,id='pillar',kind='pillar',position=[3,1,0],radius=.5,height=4.)
    a=plan(d);b=plan(d);assert a==b;assert len(a['points'])>2
    world=CollisionWorld(d);assert all(world.clear(x['position'],y['position']) for x,y in zip(a['points'],a['points'][1:]))

def test_06_wall_detour_and_solid_boundary():
    d=base();obstacle(d,id='wall',kind='wall',position=[3,0,0],end=[3,2],height=4.,thickness=.1)
    p=plan(d);assert any(x['position'][1]>2.1 for x in p['points'])
    d['objects'][-1]['end']=[3,6]
    with pytest.raises(PlanningError,match='No collision-free'):plan(d)

def test_07_impossible_gate_no_fallback():
    d=base();obstacle(d,id='small',kind='gate',position=[3,1,1.5],normal=[1,0,0],width=.2,height=1.,frame=.1,thickness=.1,approach=.7)
    d['sequence']=[dict(mission='M2',object='small')]
    with pytest.raises(PlanningError,match='aperture'):plan(d)

def test_08_full_missions_export(tmp_path):
    d=load(ROOT/'configs/sample_mission.yaml');t=export(d,tmp_path/'reference.csv');rows=list(csv.DictReader((tmp_path/'reference.csv').open()))
    assert len(rows)==len(t['samples'])==2401
    assert {r['mission_id'] for r in rows}=={'M1','M2','M3'}
    assert rows[-1]['event_type']=='HANDOFF_ONLINE_TRACKING'
    assert rows[-1]['flight_authorized']=='False';assert float(rows[-1]['timestamp'])==120.
    assert all(r['status']=='REFERENCE_ONLY' for r in rows)

def rover():
    o=copy.deepcopy(load(ROOT/'configs/sample_mission.yaml')['objects'][-1]);o.update(position=[1,1,0],route=[[1,1],[3,1],[3,3]],speeds=[1.,2.],dwell=[0.,0.,0.],start_time=2.,pattern='once');return o

def test_09_rover_straight_start_stop():
    o=rover();assert np.allclose(predict(o,1)[0][:2],[1,1]);assert np.allclose(predict(o,3)[0][:2],[2,1]);assert np.allclose(predict(o,100)[0][:2],[3,3])

def test_10_rover_polyline_curve_and_repeats():
    o=rover();assert np.allclose(predict(o,4.5)[0][:2],[3,2]);assert predict(o,4.5)[1]==math.pi/2
    o['pattern']='pingpong';assert np.allclose(predict(o,5.5)[0][:2],[3,2])
    o.update(pattern='loop',route=[[1,1],[3,1],[1,1]],speeds=[1,1]);assert np.allclose(predict(o,7)[0][:2],[2,1])

def test_11_rover_speeds_and_dwell():
    o=rover();o['dwell'][1]=2.;assert np.allclose(predict(o,5)[0][:2],[3,1]);assert np.allclose(predict(o,6.5)[0][:2],[3,2])
    o['speeds'][0]=.5;assert np.allclose(predict(o,3)[0][:2],[1.5,1])

@pytest.mark.parametrize('change',[
    lambda d:d['objects'][0].update(position=[float('nan'),1,1]),
    lambda d:d['limits'].update(speed=-1),lambda d:d['limits'].update(map_error=-.3),
    lambda d:d['objects'][1].update(id='start'),lambda d:d.update(bounds=[[1,1,1],[0,0,0]]),
    lambda d:d['sequence'][0].update(object='missing'),lambda d:d['objects'][1].update(kind='unknown'),
])
def test_12_invalid_input(change):
    d=base();change(d)
    with pytest.raises((PlanningError,ValueError)):validate(d)

def test_13_coordinate_transform_and_epoch():
    pixels=[[10,20],[210,20],[210,120],[10,120],[110,70]];meters=[[0,4],[8,4],[8,0],[0,0],[4,2]]
    h=calibrate(pixels,meters);assert h['rms_m']<1e-8
    assert np.allclose(project(h['matrix'],[[60,45]]),[[2,3]])
    assert np.allclose(project(np.linalg.inv(h['matrix']),[[2,3]]),[[60,45]])
    with pytest.raises(PlanningError):calibrate([[0,0],[1,0],[2,0],[3,0]],[[0,0],[1,0],[2,0],[3,0]])
    reg=dict(local_origin=[1,2,0],arena_origin=[4,5,1],yaw=math.pi/2,epoch=3)
    p=local_to_arena([2,2,0],reg,3);assert np.allclose(p,[4,6,1]);assert np.allclose(local_to_arena(p,reg,3,True),[2,2,0])
    with pytest.raises(PlanningError):local_to_arena([1,2,3],reg,4)

@pytest.mark.parametrize('suffix',['.json','.yaml'])
def test_14_save_load_roundtrip(tmp_path,suffix):
    d=load(ROOT/'configs/sample_mission.yaml');p=tmp_path/('arena'+suffix);save(d,p);assert load(p)==d

def test_15_invalid_export_and_stale_plan(tmp_path):
    d=base();p=plan(d);d['objects'][1]['position']=[5,2,1.5]
    with pytest.raises(PlanningError,match='Stale'):generate(d,p)
    d['objects'][1]['position']=[9,9,9];target=tmp_path/'bad.csv'
    with pytest.raises(PlanningError):export(d,target)
    assert not target.exists()

def test_uncertainty_blocks_previously_feasible_ring():
    d=ring_map();plan(d);d['limits']['map_error']=.3
    with pytest.raises(PlanningError,match='aperture'):plan(d)
    assert envelope(d)>.68

def test_thin_wall_swept_collision_not_tunneling():
    d=base();obstacle(d,id='thin',kind='wall',position=[2.031,0,0],end=[2.031,6],thickness=.001,height=4)
    assert not CollisionWorld(d).clear([1,1,1.5],[5,1,1.5])

def test_vertical_clearance_and_no_fly_zone():
    d=base();obstacle(d,id='short',kind='pillar',position=[3,1,0],radius=.5,height=.4)
    assert len(plan(d)['points'])==2
    obstacle(d,id='nfz',kind='no_fly',position=[3,1,1.5],size=[.5,.5,.5]);assert len(plan(d)['points'])>2

def test_gate_mandatory_crossing_cannot_detour_around_blocker():
    d=base();obstacle(d,id='gate',kind='gate',position=[3,1,1.5],normal=[1,0,0],width=2.,height=2.,frame=.1,thickness=.1,approach=.8)
    obstacle(d,id='inside',kind='pillar',position=[3,1,0],radius=.1,height=3)
    d['sequence']=[dict(mission='M2',object='gate')]
    with pytest.raises(PlanningError,match='mandatory passage'):plan(d)

def test_dynamic_rover_collision_and_deadline():
    d=base();o=rover();o.update(id='rover',position=[3,1,0],route=[[3,1],[3,1.1]],speeds=[.01],dwell=[100.,0.],start_time=0.)
    d['objects'].append(o);d['objects'][0]['position'][2]=.6;d['objects'][1]['position'][2]=.6
    # Increase clearance so the predicted rover body/mast must reject this path.
    d['limits']['margin']=.3
    with pytest.raises(PlanningError,match='dynamic collision|mast'):generate(d)
    d=load(ROOT/'configs/sample_mission.yaml');d['objects'][-1]['handoff_time']=1
    with pytest.raises(PlanningError,match='deadline'):generate(d)

def test_unknowns_remain_unverified_and_yaw_wrap():
    d=base();d['objects'][0]['yaw']=math.pi-.1;d['objects'][1]['yaw']=-math.pi+.1
    t=generate(d);assert abs(t['samples'][-1]['yaw']-t['samples'][0]['yaw']-.2)<1e-8
    assert not t['flight_authorized'];assert t['warnings']

def test_camera_range_and_obstructed_view():
    d=ring_map();d['objects'][-1]=dict(id='m',kind='marker',position=[3,3,1.5],normal=[1,0,0],marker_id=0,code_size=.16,print_size=.2,standoff=1.,measured=True)
    d['sequence']=[dict(mission='M1',object='m')];d['camera'].update(verified=True,max_range=.5,min_range=.1)
    with pytest.raises(PlanningError,match='range/FOV'):plan(d)

@pytest.mark.parametrize('kind',['marker','rover','ring','pillar','wall'])
@pytest.mark.parametrize('value',[-1,50,1.5,True])
def test_marker_id_validation(kind,value):
    d=load(ROOT/'configs/sample_mission.yaml');obj=next(o for o in d['objects'] if o['kind']==kind);obj['marker_id']=value
    with pytest.raises(PlanningError,match='marker ID'):validate(d)

def test_unknown_and_assigned_marker_ids_roundtrip_and_export(tmp_path):
    d=load(ROOT/'configs/sample_mission.yaml')
    for o in d['objects']:
        if o['kind'] in ('marker','rover','pillar','wall'):o['marker_id']=None
        if o['kind']=='ring':o['marker_id']=42
    save(d,tmp_path/'markers.yaml');assert load(tmp_path/'markers.yaml')==d
    result=export(d,tmp_path/'markers.csv');rows=result['samples']
    cross=next(r for r in rows if r['event_type']=='CROSS_RING');assert cross['target_marker_id']==42;assert cross['target_marker_state']=='assigned'
    obs=next(r for r in rows if r['event_type']=='OBSERVE_MARKER');assert obs['target_marker_id'] is None;assert obs['target_marker_state']=='unassigned'
    assert rows[-1]['target_marker_state']=='unassigned'
    assert result['configuration']==d
    assert any('marker ID unassigned' in w for w in result['warnings'])
