import copy
import json
import numpy as np
import pytest
from cf_mission1.safety import visual_gate_reference,corridor_reason,clearance
from cf_mission1.telemetry import State
from cf_mission1.geometry import rz
from cf_mission1.trial import TrialRuntime
from .test_gate_sequence import prepared_gate,gate_aligned
from .fixtures.trial_simulation import run,render_gate


def failure_state():
    # Failure snapshot: m1_sequence_dtZcBQ, commands.jsonl line 622.
    row={'stamp':231634.8,'tracking':{'gate_center_odom':[.41448468577,3.68498074754,.13503333467]}}
    p=np.array([2.41168379372,4.39050092774,1.09786920534])
    o=np.array([.41168379372,3.39050092774,.14221520638])
    return row,State(row['stamp'],o,p,np.array([0.,.35,0.]),rz(np.pi/2),1.0888,.15,0)


def test_recorded_collision_uses_observed_gate_pose():
    ref,cfg,_=prepared_gate();row,state=failure_state()
    center=np.array(row['tracking']['gate_center_odom']);normal=np.array([0.,1.,0.])
    original=copy.deepcopy(ref.config)
    assert 'opaque_partition_provisional:left' in corridor_reason(ref,cfg,state,state.velocity)
    scene=visual_gate_reference(ref,ref.gate,center,normal,state)
    assert corridor_reason(scene,cfg,state,state.velocity) is None
    assert ref.config==original
    # It remains a real frame: lateral motion toward its post is still rejected.
    state.position=np.array([2.65,4.68,1.1]);state.odom=state.position-np.array([2.,1.,.95565])
    assert corridor_reason(scene,cfg,state,np.array([0.,.35,0.])) is not None


def test_unrelated_obstacle_is_not_moved_or_ignored():
    ref,cfg,_=prepared_gate();row,state=failure_state()
    obstacle=dict(id='independent_wall',kind='no_fly',position=(state.position+[0,.25,0]).tolist(),size=[.2,.1,.4])
    ref.config['objects'].append(obstacle)
    scene=visual_gate_reference(ref,ref.gate,np.array(row['tracking']['gate_center_odom']),np.array([0.,1.,0.]),state)
    assert scene.config['objects'][-1] is obstacle
    assert corridor_reason(scene,cfg,state,state.velocity)=='map_obstacle:independent_wall'


def test_rotated_gate_assembly_preserves_geometry():
    ref,cfg,_=prepared_gate();_,state=failure_state();angle=.2;rotation=rz(angle)
    center=np.array([.4,3.7,.14]);normal=rotation@np.asarray(ref.gate['normal'])
    scene=visual_gate_reference(ref,ref.gate,center,normal,state)
    old={o['id']:o for o in ref.config['objects']};new={o['id']:o for o in scene.config['objects']}
    for key,obj in old.items():
        if obj.get('parent_id')!=ref.gate['id']:continue
        expected=center+state.position-state.odom+rotation@(np.asarray(obj['position'])-ref.gate['position'])
        np.testing.assert_allclose(new[key]['position'],expected)
        assert new[key]['size']==obj['size']


def test_local_pose_frozen_through_crossing_and_retained_after_pause():
    m,state=gate_aligned();g=m.gate_guidance;center=g.local_center.copy()
    g.resume_after_gap(.2)
    np.testing.assert_array_equal(g.local_center,center)
    assert g.local_epoch==state.epoch
    assert g.collision_reference(m.ref,state) is not m.ref


@pytest.mark.parametrize("angle",[0.,.15])
def test_shifted_visual_gate_runs_to_stop_and_disarm(tmp_path,angle):
    ref,cfg,_=prepared_gate();runtime=TrialRuntime(ref,cfg)
    actual=copy.deepcopy(ref.gate);actual['position']=[2.414,4.685,1.1]
    actual['normal']=(rz(angle)@np.asarray(actual['normal'])).tolist()
    result=run(tmp_path/'shifted.jsonl',rendered=True,prepared=(ref,cfg),
               render_target_transform=lambda target:actual if target['kind']=='gate' else target)
    assert result['disarmed'] and result['completed']==[ref.gate['id']]


def test_commit_rejects_unrelated_obstacle_in_exit_corridor():
    m,state=gate_aligned();g=m.gate_guidance
    g.cross_started=None;g.previous=None
    m.ref.config['objects'].append(dict(id='exit_block',kind='no_fly',position=[2.,5.3,1.1],size=[.2,.1,.4]))
    g.guide(m,state,10.25)
    assert g.cross_started is None and not g.done
    assert g.local_rejection=='map_obstacle:exit_block'
