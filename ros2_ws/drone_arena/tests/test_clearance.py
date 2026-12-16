import copy
from pathlib import Path
import pytest
from arena_planner.model import load,validate,save,PlanningError
from arena_planner.geometry import CollisionWorld,envelope
from arena_planner.trajectory import generate
ROOT=Path(__file__).resolve().parents[1]

def scene():
    d=load(ROOT/'configs/r3_arena.json',False)
    d['objects']=[dict(id='start',kind='start',position=[.325,1,1],yaw=0,measured=False),dict(id='wall',kind='wall',position=[0,0,0],end=[0,4],height=3,thickness=.02,measured=False),dict(id='end',kind='waypoint',position=[.325,2,1],yaw=0,measured=False)]
    d['sequence']=[dict(mission='M1',object='end')];d.pop('road_network');return d

def test_near_wall_start_and_parallel_path():
    d=scene();w=CollisionWorld(d)
    assert envelope(d)==.3 and d['limits']['map_error']==.3
    assert w.clear([.325,1,1],[.325,2,1])
    assert w.reason([.30,1,1],[.30,1,1])=='wall'
    r=generate(d)
    assert r['samples'][0]['planning_clearance_m']==.3
    assert not r['samples'][0]['map_uncertainty_covered']
    assert r['samples'][0]['clearance_mode']=='fixed' and not r['flight_authorized']

def test_conservative_mode_and_additional_clearance():
    d=scene();d['limits']['clearance_mode']='uncertainty'
    assert envelope(d)>.68
    assert not CollisionWorld(d).clear([.325,1,1],[.325,2,1])
    d['limits']['clearance_mode']='fixed';d['objects'][1]['clearance']=.1
    assert not CollisionWorld(d).clear([.325,1,1],[.325,2,1])

@pytest.mark.parametrize('radius',[.1,-1,float('nan')])
def test_invalid_fixed_radius(radius):
    d=scene();d['limits']['clearance_radius']=radius
    with pytest.raises(PlanningError,match='Fixed clearance'):validate(d)

def test_fixed_mode_roundtrip(tmp_path):
    d=scene();p=tmp_path/'near.yaml';save(d,p);assert load(p)==d
