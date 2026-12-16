import copy
import math
import os
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from pathlib import Path
import numpy as np
import pytest
from arena_planner.editor import Editor,W,C,G,Node
from arena_planner.editor_canvas import scene_point,SCALE
from arena_planner.editor_forms import SettingsDialog,CalibrationDialog,PropertyPanel
from arena_planner.model import load,validate
from arena_planner.trajectory import generate
from arena_planner.qt_compat import T
QTest=T.QTest
ROOT=Path(__file__).resolve().parents[1]

@pytest.fixture
def editor():
    app=W.QApplication.instance() or W.QApplication([])
    window=Editor(load(ROOT/'configs/sample_mission.yaml'))
    window.confirm_discard=lambda:True
    window.show();app.processEvents()
    yield window,app
    if window.job and window.job.isRunning():window.job.wait(20000);app.processEvents()
    window.close();app.processEvents()

def click(window,app,x,y):
    pos=window.view.mapFromScene(scene_point(x,y))
    QTest.mouseClick(window.view.viewport(),C.Qt.LeftButton,C.Qt.NoModifier,pos);app.processEvents()

def select(window,name):
    obj=next(o for o in window.data['objects'] if o['id']==name);window.select(obj);return obj

def test_click_draw_rover_route(editor):
    window,app=editor;select(window,'rover1');window.begin_route()
    for x,y in [(1,12),(2,13),(3,14)]:click(window,app,x,y)
    window.finish_route();rover=next(o for o in window.data['objects'] if o['id']=='rover1')
    assert len(rover['route'])==3;assert rover['speeds']==[1.,1.]
    assert abs(rover['route'][0][0]-1)<.04;assert abs(rover['route'][-1][1]-14)<.04

def test_click_place_and_automatic_mission(editor):
    window,app=editor;before=len(window.data['sequence']);window.set_tool('marker');click(window,app,1,2.5)
    o=next(o for o in window.data['objects'] if o['id']==window.selected)
    assert o['kind']=='marker';assert o['marker_id'] is None
    assert len(window.data['sequence'])==before+1
    assert next(s for s in window.data['sequence'] if s['object']==o['id'])['mission']=='M1'
    assert window.active_tool is None

def test_wall_two_clicks_and_undo(editor):
    window,app=editor;count=len(window.data['objects']);window.set_tool('wall');click(window,app,1,12);assert len(window.data['objects'])==count
    click(window,app,3,12);assert len(window.data['objects'])==count+1
    wall=window.data['objects'][-1];assert wall['kind']=='wall';assert abs(wall['end'][0]-3)<.04
    window.undo();assert len(window.data['objects'])==count
    window.redo();assert len(window.data['objects'])==count+1

def test_real_mouse_drag_on_map(editor):
    window,app=editor;select(window,'start');app.processEvents()
    node=next(i for i in window.view.scene().items() if isinstance(i,Node) and i.obj['id']=='start')
    original=node.obj['position'][:];start=window.view.mapFromScene(node.scenePos());end=start+C.QPoint(15,8)
    QTest.mousePress(window.view.viewport(),C.Qt.LeftButton,C.Qt.NoModifier,start)
    event=G.QMouseEvent(C.QEvent.MouseMove,C.QPointF(end),C.QPointF(end),C.QPointF(window.view.viewport().mapToGlobal(end)),C.Qt.NoButton,C.Qt.LeftButton,C.Qt.NoModifier)
    app.sendEvent(window.view.viewport(),event);QTest.mouseRelease(window.view.viewport(),C.Qt.LeftButton,C.Qt.NoModifier,end);app.processEvents()
    updated=next(o for o in window.data['objects'] if o['id']=='start')['position']
    assert updated[0]>original[0];assert updated[1]>original[1]
    window.undo();assert next(o for o in window.data['objects'] if o['id']=='start')['position']==original

def test_drop_tool_onto_map(editor):
    window,app=editor;mime=C.QMimeData();mime.setData('application/x-arena-object',b'pillar')
    pos=window.view.mapFromScene(scene_point(2,12));n=len(window.data['objects'])
    event=G.QDropEvent(C.QPointF(pos),C.Qt.CopyAction,mime,C.Qt.LeftButton,C.Qt.NoModifier)
    window.view.dropEvent(event);assert len(window.data['objects'])==n+1;assert window.data['objects'][-1]['kind']=='pillar'

def test_all_angle_fields_use_degrees(editor):
    window,app=editor;select(window,'ring1');p=window.inspector
    assert p.fields['yaw_deg'].value()==pytest.approx(90)
    p.fields['yaw_deg'].setValue(180);p.fields['tilt_deg'].setValue(30);window.apply_properties()
    ring=next(o for o in window.data['objects'] if o['id']=='ring1')
    assert np.allclose(ring['normal'],[-math.sqrt(3)/2,0,.5]);assert ring['yaw']==pytest.approx(math.pi)
    select(window,'start');window.inspector.fields['yaw_deg'].setValue(270);window.apply_properties()
    assert window.data['objects'][0]['yaw']==pytest.approx(1.5*math.pi)

def test_unedited_precision_is_preserved(editor):
    window,app=editor;obj=select(window,'start');original=obj['yaw'];window.inspector.fields['position.0'].setValue(2.1);window.apply_properties()
    assert window.data['objects'][0]['yaw']==original

def test_reorder_and_reject_cross_mission(editor):
    window,app=editor;window.set_step(1);select(window,'marker0');window.reorder(1)
    assert [s['object'] for s in window.data['sequence']][:2]==['marker1','marker0']
    select(window,'gate12');before=copy.deepcopy(window.data);window.reorder(1);assert window.data==before
    assert 'M1' in window.banner.text()

def test_invalid_properties_not_committed(editor):
    window,app=editor;select(window,'ring1');before=copy.deepcopy(window.data)
    window.inspector.fields['inner_diameter'].setValue(4)
    QTest.mouseClick(window.inspector.apply_button,C.Qt.LeftButton);app.processEvents()
    assert window.data==before;assert window.inspector.dirty;assert '외경' in window.banner.text()

def test_invalid_rover_table_handled_without_callback_exception(editor):
    window,app=editor;select(window,'rover1');before=copy.deepcopy(window.data)
    window.inspector.route_table.item(0,2).setText('잘못된 숫자')
    QTest.mouseClick(window.inspector.apply_button,C.Qt.LeftButton);app.processEvents()
    assert window.data==before;assert '숫자' in window.banner.text()

def test_rover_speed_table_and_direction_degrees(editor):
    window,app=editor;select(window,'rover1');window.inspector.route_table.item(0,2).setText('0.6');window.inspector.route_table.item(1,3).setText('2.5');window.inspector.fields['marker_yaw_deg'].setValue(90);window.apply_properties()
    rover=next(o for o in window.data['objects'] if o['kind']=='rover')
    assert rover['speeds'][0]==.6;assert rover['dwell'][1]==2.5;assert rover['marker_yaw']==pytest.approx(math.pi/2)

def test_route_cancel_keeps_original(editor):
    window,app=editor;before=copy.deepcopy(window.data);window.begin_route();click(window,app,2,13);click(window,app,3,14);window.pop_route_point();assert len(window.route_points)==1
    window.cancel_route();assert window.data==before

def test_new_draft_save_reopen_then_plan_refused(editor,tmp_path):
    window,app=editor;window.new_map();assert window.data['sequence']==[]
    filename=tmp_path/'draft.yaml';assert window.save_to(filename)
    restored=load(filename,require_mission=False);assert restored==window.data
    with pytest.raises(ValueError,match='Empty mission'):generate(restored)
    assert not window.export_button.isEnabled()

def test_result_playback_and_stale_export_gate(editor):
    window,app=editor;result=generate(window.data);window.accept_trajectory(result);assert window.export_button.isEnabled()
    window.replay();window.tick();window.timer.stop();assert window.slider.value()==1
    window.slider.setValue(100);assert '°' in window.coordinate_label.text()
    window.move_object('marker0',.9,2);assert window.trajectory is None;assert not window.export_button.isEnabled()

def test_async_calculation(editor):
    window,app=editor;window.make_trajectory()
    assert window.busy
    assert window.job.wait(20000);app.processEvents()
    assert not window.busy;assert window.trajectory is not None;assert window.export_button.isEnabled()

def test_settings_angles_preserve_and_convert(editor):
    window,app=editor;dialog=SettingsDialog(window.data);original=copy.deepcopy(window.data['limits']);dialog.accept_values();assert dialog.data['limits']==original
    dialog=SettingsDialog(window.data);dialog.fields['yaw_rate'].setValue(90);dialog.fields['registration_yaw'].setValue(180);dialog.accept_values()
    assert dialog.data['limits']['yaw_rate']==pytest.approx(math.pi/2);assert dialog.data['registration']['yaw']==pytest.approx(math.pi)

def test_click_calibration(editor,tmp_path):
    image=G.QImage(160,560,G.QImage.Format_RGB32);image.fill(G.QColor('white'));path=tmp_path/'blank_drawing.png';assert image.save(str(path))
    window,app=editor;dialog=CalibrationDialog(str(path),window.data);dialog.show();app.processEvents()
    for p in [(18,522),(136,522),(136,19),(18,19)]:
        pos=dialog.view.mapFromScene(C.QPointF(*p));QTest.mouseClick(dialog.view.viewport(),C.Qt.LeftButton,C.Qt.NoModifier,pos)
    assert len(dialog.pixels)==4;dialog.apply_points();assert dialog.calibration is not None;assert dialog.calibration['rms_m']<1e-7
    dialog.close()

@pytest.mark.parametrize('name',['ring1','pillar1','boundary12_left'])
def test_attached_marker_assignment_unknown_and_remove(editor,name):
    window,app=editor;select(window,name);p=window.inspector
    assert not p.fields['marker_attached'].isChecked()
    p.fields['marker_attached'].setChecked(True);window.apply_properties();obj=next(o for o in window.data['objects'] if o['id']==name);assert obj['marker_id'] is None
    p=window.inspector;p.fields['marker_id_known'].setChecked(True);p.fields['marker_id'].setValue(42);window.apply_properties()
    obj=next(o for o in window.data['objects'] if o['id']==name);assert obj['marker_id']==42
    window.move_object(name,obj['position'][0]+.01,obj['position'][1]);assert next(o for o in window.data['objects'] if o['id']==name)['marker_id']==42
    window.inspector.fields['marker_attached'].setChecked(False);window.apply_properties();assert 'marker_id' not in next(o for o in window.data['objects'] if o['id']==name)

@pytest.mark.parametrize('name',['marker0','rover1'])
def test_name_and_visit_number_independent_of_marker_id(editor,name):
    window,app=editor;select(window,name);p=window.inspector;p.fields['marker_id_known'].setChecked(True);p.fields['marker_id'].setValue(37);window.apply_properties()
    obj=next(o for o in window.data['objects'] if o['id']==name);assert obj['marker_id']==37;assert obj['id']==name
    p=window.inspector;p.fields['marker_id_known'].setChecked(False);window.apply_properties();assert next(o for o in window.data['objects'] if o['id']==name)['marker_id'] is None
    assert any('marker ID unassigned' in w for w in validate(window.data))

def test_rename_marker_keeps_independent_physical_id(editor):
    window,app=editor;select(window,'marker0');p=window.inspector
    p.fields['id'].setText('마커 1');p.fields['marker_id_known'].setChecked(True);p.fields['marker_id'].setValue(37);window.apply_properties()
    obj=next(o for o in window.data['objects'] if o['id']=='마커 1')
    assert obj['marker_id']==37;assert window.data['sequence'][0]['object']=='마커 1'

def test_obstacle_duplicate_keeps_marker_metadata(editor):
    window,app=editor;select(window,'pillar1');p=window.inspector
    p.fields['marker_attached'].setChecked(True);p.fields['marker_id_known'].setChecked(True);p.fields['marker_id'].setValue(23);window.apply_properties();window.duplicate()
    clone=next(o for o in window.data['objects'] if o['id']==window.selected)
    assert clone['id']!='pillar1';assert clone['marker_id']==23

def test_unknown_id_is_visibly_unassigned_and_palette_fits(editor):
    window,app=editor;window.replace_project(load(ROOT/'configs/beginner_arena.yaml'));select(window,'ring1');app.processEvents()
    field=window.inspector.fields['marker_id'];assert not field.isEnabled();assert field.text()=='미정'
    assert window.inspector.scroll.horizontalScrollBar().maximum()==0
    assert window.toolbox.verticalScrollBar().maximum()==0

@pytest.mark.parametrize('x,y',[(1.234567,12.345678),(2.123456,16.99987)])
def test_delete_then_replace_rover_fractional_coordinates(editor,tmp_path,x,y):
    window,app=editor;select(window,'rover1');window.delete()
    assert not any(o['kind']=='rover' for o in window.data['objects'])
    window.add('rover',x,y)
    rover=next(o for o in window.data['objects'] if o['kind']=='rover')
    assert rover['route'][0]==rover['position'][:2]
    assert rover['marker_id'] is None
    assert window.data['sequence'][-1]=={'mission':'M3','object':rover['id']}
    validate(window.data)
    assert window.save_to(tmp_path/'replacement.yaml')
    assert load(tmp_path/'replacement.yaml')==window.data

@pytest.mark.parametrize('placement',['click','drop'])
def test_delete_recreate_and_draw_rover_route(editor,placement):
    window,app=editor;select(window,'rover1');window.delete()
    if placement=='click':
        window.set_tool('rover');click(window,app,1.234567,12.345678)
    else:
        mime=C.QMimeData();mime.setData('application/x-arena-object',b'rover')
        pos=window.view.mapFromScene(scene_point(1.234567,12.345678))
        event=G.QDropEvent(C.QPointF(pos),C.Qt.CopyAction,mime,C.Qt.LeftButton,C.Qt.NoModifier)
        window.view.dropEvent(event);app.processEvents()
    rover=next(o for o in window.data['objects'] if o['kind']=='rover')
    assert rover['position'][:2]==rover['route'][0]
    window.begin_route()
    for x,y in [(2,13),(2,14),(2,15)]:click(window,app,x,y)
    window.finish_route();validate(window.data)
    rover=next(o for o in window.data['objects'] if o['kind']=='rover')
    assert len(rover['route'])==3;assert rover['position'][:2]==rover['route'][0]
    assert len([s for s in window.data['sequence'] if s['object']==rover['id']])==1
