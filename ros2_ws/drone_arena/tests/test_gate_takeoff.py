from pathlib import Path
import pytest
import numpy as np
from arena_planner.model import load,validate,PlanningError
from arena_planner.geometry import CollisionWorld
from arena_planner.trajectory import generate
ROOT=Path(__file__).resolve().parents[1]

@pytest.fixture
def gate_map():return load(ROOT/'configs/gate.yaml')

def test_gate_takeoff_path_and_export_flags(gate_map):
    r=generate(gate_map);p=r['path']['points']
    assert [x['event_type'] for x in p]==['START','TAKEOFF','APPROACH','CROSS_GATE','EXIT']
    assert np.allclose(p[0]['position'],[2,1,.12])
    assert np.allclose(p[1]['position'],[2,1,1])
    assert np.allclose(p[3]['position'],[2,5,.85])
    assert r['samples'][-1]['timestamp']==pytest.approx(22.5)
    assert all(not s['map_uncertainty_covered'] and not s['flight_authorized'] for s in r['samples'])
    assert r['samples'][-1]['passage_clearance_m']==.2

def test_passage_override_does_not_disable_other_obstacles(gate_map):
    gate_map['objects'].append(dict(id='intruder',kind='no_fly',position=[2.28,5,.85],size=[.02,.02,.02],measured=False))
    assert CollisionWorld(gate_map).reason([2,5,.85],[2,5,.85])=='intruder'

def test_center_corridor_and_frame_collision(gate_map):
    w=CollisionWorld(gate_map)
    assert w.clear([2,4,.85],[2,6,.85])
    assert w.reason([2.07,4,.85],[2.07,6,.85]) is not None
    assert w.reason([.5,4,.85],[.5,6,.85]) is not None

def test_takeoff_floor_exception_is_vertical_and_local(gate_map):
    w=CollisionWorld(gate_map)
    assert w.clear([2,1,.12],[2,1,1])
    assert not w.clear([2,1,.12],[2,1.1,.12])
    assert not w.clear([2,1,1],[2,1,.12])
    assert not w.clear([2.1,1,.12],[2.1,1,1])

def test_normal_30cm_mode_still_blocks_50cm_gate(gate_map):
    gate=next(o for o in gate_map['objects'] if o.get('opening'));gate.pop('passage_radius')
    with pytest.raises(PlanningError,match='aperture'):generate(gate_map)

def test_override_cannot_shrink_body(gate_map):
    gate_map['limits']['body_radius']=.22
    gate_map['objects'][0]['position'][2]=.22
    with pytest.raises(PlanningError,match='passage clearance'):validate(gate_map)

def test_gate_too_small_still_rejected(gate_map):
    next(o for o in gate_map['objects'] if o.get('opening'))['opening']['width']=.35
    with pytest.raises(PlanningError,match='aperture'):generate(gate_map)

def test_ground_body_intersection_rejected(gate_map):
    gate_map['objects'][0]['position'][2]=0
    with pytest.raises(PlanningError,match='takeoff'):validate(gate_map)
