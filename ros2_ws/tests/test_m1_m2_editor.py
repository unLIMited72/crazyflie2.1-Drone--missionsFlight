"""Offscreen properties and actual planner JSON export, with no flight components."""
import json
import os
from pathlib import Path
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from PyQt5.QtWidgets import QApplication
from arena_planner.editor_forms import PropertyPanel,default_object
from arena_planner.model import load
from arena_planner.trajectory import export
from cf_mission2.rings import load_rings

ROOT=Path(__file__).resolve().parents[1]

def test_rectangular_ring_properties_and_export(tmp_path):
    app=QApplication.instance() or QApplication([])
    panel=PropertyPanel();o=default_object('gate',2.,8.)
    assert o['width']==o['height']==.5
    o.update(id='test_ring',marker_id=7)
    panel.show_object(o)
    panel.fields['height'].setValue(.2);panel.fields['position.2'].setValue(1.3)
    panel.fields['marker_side'].setCurrentIndex(panel.fields['marker_side'].findData(-1))
    panel.fields['marker_center_offset_m'].setValue(.24)
    edited=panel.read()
    assert edited['height']==.2 and edited['width']==.5 and edited['position'][2]==1.3
    assert edited['marker_offset_local']==[0.,0.,-.24] and edited['marker_id']==7
    data=load(ROOT/'drone_arena/configs/m1_m2_five_rings.json')
    next(o for o in data['objects'] if o['id']=='m2_ring_5').update(height=edited['height'],marker_offset_local=edited['marker_offset_local'],marker_id=7)
    file=tmp_path/'route.json';export(data,file)
    saved=json.loads(file.read_text());rings=load_rings(saved)
    assert [r['marker_id'] for r in rings]==[1,2,3,0,7]
    assert rings[-1]['height']==.2 and rings[-1]['marker_offset_local'][2]<0
    panel.close()


def test_marker_free_m1_opening_inserted_before_m2(tmp_path):
    from arena_planner.mission_rules import mission_sequence
    data=load(ROOT/'drone_arena/configs/m1_m2_no_markers.json')
    assert [r['bounds'] for r in data['regions']]==[[[0,0],[4,5]],[[0,5],[4,10]],[[0,10],[4,17]]]
    assert data['bounds'][1][:2]==[4,17]
    assert not any(o['kind']=='marker' for o in data['objects'])
    # Removing the M1 visit list must not bypass the physical M1→M2 opening.
    data['sequence']=[s for s in data['sequence'] if s['mission']=='M2']
    data['sequence']=mission_sequence(data)
    assert data['sequence'][0]==dict(mission='M1',object='m1_m2_opening')
    file=tmp_path/'no_markers.json';export(data,file)
    route=json.loads(file.read_text())
    m1=[p['event_type'] for p in route['path']['points'] if p.get('mission_id')=='M1']
    assert 'CROSS_GATE' in m1 and 'OBSERVE_MARKER' not in m1
    assert len(load_rings(route))==5


def test_m3_restoration_preserves_roads_buildings_and_user_ring_positions():
    from arena_planner.mission_arena import restore_m3
    data=load(ROOT/'config/mission_reference_11_19_02.json')
    old=json.loads(json.dumps(data));full=restore_m3(data)
    original=load(ROOT/'drone_arena/configs/r3_arena.json',require_mission=False)
    assert full['road_network']==original['road_network']
    assert [o for o in full['objects'] if o.get('layer')=='city']==[o for o in original['objects'] if o.get('layer')=='city']
    assert full['objects'][:len(old['objects'])]==old['objects']
    assert full['sequence']==old['sequence'] and data==old
    assert restore_m3(full)==full


def test_boundary_placement_and_route_at_mission_border(tmp_path):
    import copy
    from arena_planner.geometry import CollisionWorld
    from arena_planner.model import validate
    data=load(ROOT/'drone_arena/configs/m1_m2_no_markers.json')
    start=next(o for o in data['objects'] if o['kind']=='start')
    marker=dict(id='wall_marker',kind='marker',position=[0.,5.,1.1],normal=[1.,0.,0.],code_size=.21,print_size=.25,marker_id=12,standoff=.7)
    data['objects']=[start,marker];data['sequence']=[dict(mission='M1',object='wall_marker')]
    validate(data);file=tmp_path/'boundary.json';export(data,file)
    # Ring centered on the outer wall line, crossing parallel to it across the M1/M2 border.
    ring=dict(id='edge_ring',kind='gate',position=[0.,5.,1.1],normal=[0.,1.,0.],width=.5,height=.5,thickness=.04,frame=.025,approach=.3,exit_m=.2,marker_id=2,marker_offset_local=[0,0,.38])
    start['position']=[0.,4.,1.1];data['objects']=[start,ring];data['sequence']=[dict(mission='M2',object='edge_ring')]
    export(data,tmp_path/'edge_ring.json')
    assert CollisionWorld(data).lo[0]==0
    legacy=copy.deepcopy(data);legacy['limits'].pop('boundary_margin_xy_m')
    assert CollisionWorld(legacy).lo[0]>0
