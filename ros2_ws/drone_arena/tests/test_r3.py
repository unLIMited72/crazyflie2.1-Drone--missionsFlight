import copy
import json
import math
import os
from pathlib import Path
import numpy as np
import pytest
from arena_planner.model import load,save,validate,PlanningError
from arena_planner.r3_import import convert
from arena_planner.facility import boxes,opening_pose,readiness
from arena_planner.geometry import distance,CollisionWorld
from arena_planner.road_network import clearance,triangles,area,inside,validate_network,world
from arena_planner.rover import validate_routes,predict
from arena_planner.trajectory import generate,export
ROOT=Path(__file__).resolve().parents[1]

@pytest.fixture
def reference():return load(ROOT/'configs/r3_arena.json',False)

# The original R3 source maps (derived from venue photos/drawings) are not published.
needs_source=pytest.mark.skipif(not (ROOT/'references/r3/maps').is_dir(),reason='R3 source maps not included in the public repository')

@needs_source
def test_r3_source_matches_all_imported_structures(reference):
    src=json.loads((ROOT/'references/r3/maps/real-arena-R3.scene.json').read_text())
    imported=[b for o in reference['objects'] if o['kind']=='structure' for b in boxes(o)]
    original=[g for g in src['geometries'] if g['shape']=='box']
    def key(center,size,yaw):return tuple(round(x,8) for x in [*center,*size,yaw])
    assert len(imported)==len(original)==103
    assert sorted(key(b['position'],b['size'],math.degrees(b['yaw'])) for b in imported)==sorted(key(g['center_xyz_m'],g['size_flu_m'],g['yaw_deg']) for g in original)
    assert len([o for o in reference['objects'] if o['id'].startswith('city_B')])==12

def test_import_has_no_invented_mission_or_rover(reference):
    assert reference['sequence']==[]
    assert not any(o['kind'] in ('marker','ring','rover') for o in reference['objects'])
    assert reference['objects'][0]['measured'] is False
    assert reference['limits']['map_error']==.3
    with pytest.raises(PlanningError,match='Empty mission'):generate(reference)

@needs_source
def test_project_and_scene_import_equivalent():
    root=ROOT/'references/r3/maps'
    a=load(root/'real-arena-R3.project.json',False);b=load(root/'real-arena-R3.scene.json',False)
    assert a['objects']==b['objects'] and a['road_network']==b['road_network']

def test_unknown_source_content_not_silently_dropped(reference):
    p=reference['reference_source']['project'];p['objects'][0]['kind']='unrecognized'
    with pytest.raises(PlanningError,match='unsupported object'):convert(p)

def test_native_edited_source_geometry_is_used(reference):
    p=reference['reference_source']['project'];building=next(o for o in p['objects'] if o['id']=='city_B04');building['x_m']+=.1
    d=convert(p);assert next(o for o in d['objects'] if o['id']=='city_B04')['position'][0]==pytest.approx(2.08)

def test_partition_hole_sill_and_surround_net(reference):
    gate=next(o for o in reference['objects'] if o.get('opening'))
    center,normal=opening_pose(gate);assert np.allclose(center,[2,5,1.15]);assert np.allclose(normal,[0,1,0])
    assert distance(center,gate)==pytest.approx(.25)
    assert distance([2,5,.5],gate)<0
    assert distance([.5,5,1],gate)<0  # cannot bypass through surrounding net
    reference['sequence']=[dict(mission='M1',object=gate['id'])]
    assert generate(reference)['path']['points'][-1]['event_type']=='EXIT'
    gate.pop('passage_radius')
    with pytest.raises(PlanningError,match='aperture 0.500m'):generate(reference)
    assert any('0.60' in s and '통과 불가' in s for s in readiness(reference))

def test_partition_resize_and_rotation_preserves_derived_opening(reference):
    gate=next(o for o in reference['objects'] if o.get('opening'));gate['yaw']=0
    center,n=opening_pose(gate);assert np.allclose(n,[1,0,0]);assert distance(center,gate)==pytest.approx(.25)
    gate['opening']['width']=2.1
    with pytest.raises(PlanningError,match='partition opening'):validate(reference,False)

def test_m2_m3_open_and_ceiling_sag_collide(reference):
    w=CollisionWorld(reference)
    assert w.clear([2,9.8,1.4],[2,10.3,1.4])
    assert 'sag' in w.reason([2,1,2.5],[2,1,2.5])
    assert not any('gate23'==o['id'] for o in reference['objects'])

def test_roads_preserved_and_holes_excluded(reference):
    n=reference['road_network'];assert n==reference['reference_source']['project']['facility']['road_network']
    assert clearance(n,[1.1583,11.15])>.4
    assert clearance(n,[2,13])<0
    surface=n['road_surfaces'][0];ts=triangles(surface['outer_xy_m'],surface['holes_xy_m'])
    expected=abs(area(surface['outer_xy_m']))-sum(abs(area(h)) for h in surface['holes_xy_m'])
    assert sum(abs(area(t)) for t in ts)==pytest.approx(expected,abs=1e-8)
    assert not any(inside(np.mean(t,axis=0),h) for t in ts for h in surface['holes_xy_m'])

@pytest.mark.parametrize('bad', ['cross','nan','hole'])
def test_invalid_road_geometry_rejected(reference,bad):
    n=reference['road_network'];s=n['road_surfaces'][0]
    if bad=='cross':s['outer_xy_m']=[[.2,.2],[3.8,6.8],[.2,6.8],[3.8,.2]]
    elif bad=='nan':s['outer_xy_m'][0][0]=float('nan')
    else:s['holes_xy_m'][0][0]=[0,0]
    with pytest.raises(PlanningError):validate_network(n,reference['bounds'])

def test_r3_save_roundtrip_and_original_untouched(reference,tmp_path):
    reference['road_network']['grass_insets'][0]['polygon_xy_m'][0][0]+=.001
    for suffix in ('yaml','json'):
        f=tmp_path/f'map.{suffix}';save(reference,f,False);assert load(f,False)==reference
    assert reference['reference_source']['project']['facility']['road_network']!=reference['road_network']

def test_rover_hole_shortcut_rejected():
    d=load(ROOT/'configs/r3_demo.json');r=next(o for o in d['objects'] if o['kind']=='rover');r['route'][1]=[2,13]
    with pytest.raises(PlanningError,match='rover route'):validate_routes(d)

def test_r3_demo_export_and_failed_export_preserves_file(reference,tmp_path):
    d=load(ROOT/'configs/r3_demo.json');f=tmp_path/'reference.csv';r=export(d,f)
    assert r['status']=='REFERENCE_ONLY' and not r['flight_authorized']
    assert r['samples'][-1]['event_type']=='HANDOFF_ONLINE_TRACKING'
    previous=f.read_bytes()
    reference['sequence']=[dict(mission='M1',object='opaque_partition_provisional')]
    next(o for o in reference['objects'] if o.get('opening')).pop('passage_radius')
    with pytest.raises(PlanningError,match='aperture'):export(reference,f)
    assert f.read_bytes()==previous

@pytest.fixture(scope='session')
def app():
    os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
    from arena_planner.qt_compat import W
    return W.QApplication.instance() or W.QApplication([])

def test_editor_layers_do_not_remove_collision_geometry(reference,app):
    from arena_planner.editor import Editor,Node
    w=Editor(reference);w.confirm_discard=lambda:True
    before=copy.deepcopy(w.data)
    assert not any(isinstance(i,Node) and i.obj.get('layer')=='roof' for i in w.view.scene().items())
    w.roof_box.setChecked(True)
    assert any(isinstance(i,Node) and i.obj.get('layer')=='roof' for i in w.view.scene().items())
    assert w.data==before
    w.facility_box.setChecked(False);assert w.data==before
    w.close()

def test_partition_inspector_and_visit_order(reference,app):
    from arena_planner.editor import Editor
    w=Editor(reference);w.confirm_discard=lambda:True;gate=next(o for o in w.data['objects'] if o.get('opening'));w.select(gate)
    assert w.inspector.fields['opening_bottom_world'].value()==pytest.approx(.9)
    assert not w.inspector.fields['opening.width'].isEnabled()
    assert w.inspector.fields['opening.height'].isEnabled()
    w.mission_choice.setCurrentText('M1');w.add_to_sequence();assert w.data['sequence'][0]['object']==gate['id']
    w.undo();assert next(o for o in w.data['objects'] if o.get('opening'))['opening']['width']==.5
    w.close()

def test_road_dialog_transaction_and_invalid_numbers(reference,app):
    from arena_planner.road_editor import RoadEditor
    from arena_planner.qt_compat import W
    original=copy.deepcopy(reference['road_network']);dialog=RoadEditor(original,reference['bounds'])
    p=world(original,original['road_surfaces'][0]['outer_xy_m'])[0]
    dialog.change_point(0,[p[0]+.001,p[1]]);assert original==reference['road_network']
    dialog.table.item(0,0).setText('nan');dialog.apply();assert dialog.result()!=W.QDialog.Accepted
    dialog.table.item(0,0).setText(str(p[0]+.001));dialog.apply();assert dialog.result()==W.QDialog.Accepted
    assert dialog.network!=original
    dialog.close()

def test_rover_preview_without_drone_trajectory(app):
    from arena_planner.rover_preview import RoverPreview
    d=load(ROOT/'configs/r3_demo.json');r=next(o for o in d['objects'] if o['kind']=='rover');dialog=RoverPreview(d)
    dialog.seek(20);expected,_=predict(r,1)
    from arena_planner.editor_canvas import world_point
    assert np.allclose(world_point(dialog.dots[0].pos()),expected[:2]);dialog.close()

def test_road_handle_actual_mouse_drag(reference,app):
    from arena_planner.road_editor import RoadEditor
    from arena_planner.qt_compat import C,G
    from arena_planner.qt_compat import T
    QTest=T.QTest
    dialog=RoadEditor(reference['road_network'],reference['bounds']);dialog.show();app.processEvents();dialog.refresh();app.processEvents()
    handle=next(i for i in dialog.view.scene().items() if i.data(0)=='road_vertex' and i.data(1)==0)
    before=copy.deepcopy(dialog.network['road_surfaces'][0]['outer_xy_m'][0]);start=dialog.view.mapFromScene(handle.pos());end=start+C.QPoint(3,2)
    QTest.mousePress(dialog.view.viewport(),C.Qt.LeftButton,C.Qt.NoModifier,start)
    event=G.QMouseEvent(C.QEvent.MouseMove,C.QPointF(end),C.QPointF(end),C.QPointF(dialog.view.viewport().mapToGlobal(end)),C.Qt.NoButton,C.Qt.LeftButton,C.Qt.NoModifier)
    app.sendEvent(dialog.view.viewport(),event);QTest.mouseRelease(dialog.view.viewport(),C.Qt.LeftButton,C.Qt.NoModifier,end);app.processEvents()
    assert dialog.network['road_surfaces'][0]['outer_xy_m'][0]!=before
    assert reference['road_network']['road_surfaces'][0]['outer_xy_m'][0]==before
    dialog.close()
