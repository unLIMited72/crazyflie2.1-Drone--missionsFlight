import copy
from pathlib import Path
import pytest
from arena_planner.model import load, save, validate, PlanningError
from arena_planner.mission_rules import mission_sequence, R3_GATE
from arena_planner.editor_forms import default_object
from arena_planner.trajectory import generate, export
ROOT=Path(__file__).resolve().parents[1]

def markers_map():
    d=load(ROOT/'configs/gate.yaml')
    d['sequence']=[]
    for i,y in enumerate((1.5,2.5,3.5)):
        o=default_object('marker',1.,y)
        o.update(id=f'm1_target_{i}',position=[1.,y,1.],yaw=0.,normal=[1,0,0],standoff=.7)
        d['objects'].append(o)
        d['sequence'].append(dict(mission='M1',object=o['id']))
    return d

def test_markers_then_gate_and_csv(tmp_path):
    d=markers_map();before=copy.deepcopy(d)
    result=export(d,tmp_path/'m1.csv')
    events=[p['event_type'] for p in result['path']['points']]
    assert events.count('OBSERVE_MARKER')==3
    assert events[-3:]==['APPROACH','CROSS_GATE','EXIT']
    assert result['path']['points'][-1]['position'][1]>5
    assert d==before
    assert 'CROSS_GATE' in (tmp_path/'m1.csv').read_text()
    assert not result['flight_authorized']

def test_early_gate_reordered_without_duplicate():
    d=markers_map();d['sequence'].insert(0,dict(mission='M1',object=R3_GATE))
    seq=mission_sequence(d)
    assert [s['object'] for s in seq]==[f'm1_target_{i}' for i in range(3)]+[R3_GATE]

def test_m2_only_and_empty_unchanged():
    for path in ('r3_demo.json','r3_arena.json'):
        d=load(ROOT/'configs'/path,False)
        assert not any(s['object']==R3_GATE for s in mission_sequence(d))

def test_load_save_migrates_and_retains_fixed_aperture(tmp_path):
    import yaml
    d=markers_map();g=next(o for o in d['objects'] if o['id']==R3_GATE)
    g['opening']['width']=.8
    f=tmp_path/'old.yaml';f.write_text(yaml.safe_dump(d))
    d=load(f);assert d['sequence'][-1]['object']==R3_GATE
    g=next(o for o in d['objects'] if o['id']==R3_GATE)
    assert g['opening']['width']==g['opening']['height']==.5
    save(d,f);assert load(f)==d
    g['opening']['height']=.53
    validate(d);save(d,f)
    assert next(o for o in load(f)['objects'] if o['id']==R3_GATE)['opening']['height']==.53
    g['opening']['width']=.6
    with pytest.raises(PlanningError,match='fixed'):validate(d)

def test_editor_new_markers_precede_existing_gate():
    from arena_planner.editor import Editor,W
    app=W.QApplication.instance() or W.QApplication([])
    w=Editor(load(ROOT/'configs/gate.yaml'));w.confirm_discard=lambda:True
    for y in (1.5,2.5,3.5):w.add('marker',1.,y)
    assert [s['object'] for s in w.data['sequence']][-1]==R3_GATE
    assert len(w.data['sequence'])==4
    w.close();app.processEvents()
