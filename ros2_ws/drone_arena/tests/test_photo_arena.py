import copy
from pathlib import Path
import numpy as np
import pytest
from arena_planner.model import load,save,validate,PlanningError
from arena_planner.geometry import CollisionWorld
from arena_planner.rover import validate_routes
from arena_planner.trajectory import generate

ROOT=Path(__file__).resolve().parents[1]

@pytest.fixture
def scene():return load(ROOT/'configs/photo_arena.yaml')

def test_open_connection_and_curb_collision(scene):
    ids={o['id'] for o in scene['objects']}
    assert not ids.intersection({'gate23','boundary23_left','boundary23_right'})
    world=CollisionWorld(scene)
    assert world.clear([2,9.8,1.5],[2,10.3,1.5])
    assert world.reason([2,9.8,.71],[2,10.3,.71])=='m2_m3_curb'

def test_road_surface_is_not_drone_obstacle(scene):
    world=CollisionWorld(scene)
    assert not any(o['kind']=='road' for o in world.objects)
    assert validate_routes(scene)

def test_building_blocks_rover_route(scene):
    building=next(o for o in scene['objects'] if o['id']=='building_A')
    building['position'][:2]=[3.1,12.4]
    with pytest.raises(PlanningError,match='rover route blocked by building_A'):validate_routes(scene)

def test_rover_shortcut_across_block_is_rejected(scene):
    rover=next(o for o in scene['objects'] if o['kind']=='rover')
    rover['route'][2]=[2,14.8]
    with pytest.raises(PlanningError,match='rover route'):generate(scene)

def test_road_footprint_not_only_center_checked(scene):
    road=next(o for o in scene['objects'] if o['kind']=='road')
    road['position'][0]=.1
    with pytest.raises(PlanningError,match='road outside bounds'):validate(scene)

def test_scene_round_trip(scene,tmp_path):
    for suffix in ('yaml','json'):
        filename=tmp_path/f'scene.{suffix}';save(scene,filename)
        assert load(filename)==scene

def test_full_photo_trajectory(scene):
    result=generate(scene)
    assert result['status']=='REFERENCE_ONLY' and not result['flight_authorized']
    assert result['samples'][-1]['event_type']=='HANDOFF_ONLINE_TRACKING'
    assert result['samples'][-1]['timestamp']==pytest.approx(140)
    assert all(p['object_id']!='gate23' for p in result['path']['points'])
    assert any(p['object_id']=='m3_entry' for p in result['path']['points'])
    assert max(np.linalg.norm([s['vx'],s['vy'],s['vz']]) for s in result['samples'])<=scene['limits']['speed']+1e-6

def test_photo_gui_road_and_building_edit(scene):
    import os
    os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
    from arena_planner.editor import Editor,W
    from arena_planner.editor_canvas import Node
    app=W.QApplication.instance() or W.QApplication([])
    window=Editor(scene);window.confirm_discard=lambda:True
    road=next(o for o in window.data['objects'] if o['kind']=='road')
    window.select(road)
    window.inspector.fields['size.0'].setValue(1.0);window.apply_properties()
    assert next(o for o in window.data['objects'] if o['id']==road['id'])['size'][0]==1.0
    window.undo()
    building=next(o for o in window.data['objects'] if o['id']=='building_A')
    window.move_object(building['id'],1.7,12.4)
    assert next(o for o in window.data['objects'] if o['id']==building['id'])['position'][:2]==[1.7,12.4]
    assert any(isinstance(i,Node) and i.obj['kind']=='road' for i in window.view.scene().items())
    window.close();app.processEvents()
