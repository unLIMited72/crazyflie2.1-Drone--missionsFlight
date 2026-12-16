"""Recorded gray-panel aperture, competing background rings, and blank-image rejection."""
import copy
import json
from pathlib import Path
import cv2
import numpy as np
import pytest
from cf_mission1.reference import load_settings
from cf_mission1.perception import Perception
from cf_mission1.telemetry import State

ROOT=Path(__file__).resolve().parents[1]
FIX=ROOT/'tests/fixtures/gate_panel'
CASES=json.loads((FIX/'cases.json').read_text())['cases']
TARGET=dict(id='m1_m2_opening',kind='gate',position=[2.,5.,1.1],normal=[0.,1.,0.],width=.5,height=.5)

def configured(clip=0.):
    cfg=load_settings(ROOT/'scenarios/marker0_approach/replanned_20261117/settings.field.json')
    cfg['gate_guidance']=dict(normal_tolerance_rad=.35,map_association_m=1.5)
    cfg['gate_perception']=dict(mode='panel_opening',min_score=36.,ambiguity_score_gap=6.,clahe_clip_limit=clip)
    return cfg

def state(case):
    arrays=('position','odom','velocity','R_arena_body')
    return State(**{k:np.array(v) if k in arrays else v for k,v in case['state'].items()})

@pytest.mark.parametrize('case',CASES,ids=[c['file'] for c in CASES])
def test_real_panel_selects_opening_not_nested_white_ring(case):
    image=cv2.imread(str(FIX/case['file']),0);before=image.copy();per=Perception(configured());s=state(case)
    found=per.detect(image,TARGET,1,s.time,s.epoch,gate_context=dict(state=s))
    assert len(found)==1,per.diagnostics
    assert np.array_equal(image,before)
    selected=np.array(per.diagnostics['selected_gate_corners'])
    assert np.max(np.linalg.norm(selected-np.array(case['expected_aperture_corners']),axis=1))<4.
    assert found[0].relative_body[0]>0

@pytest.mark.parametrize('value',[0,80,255])
def test_no_aperture_in_uniform_image(value):
    per=Perception(configured());s=state(CASES[0])
    assert not per.detect(np.full((160,160),value,np.uint8),TARGET,1,s.time,s.epoch,gate_context=dict(state=s))


def test_wrong_map_plane_is_not_accepted_as_same_opening():
    per=Perception(configured());s=state(CASES[-1]);wrong=copy.deepcopy(TARGET);wrong['position']=[-5.,5.,1.1]
    assert not per.detect(cv2.imread(str(FIX/CASES[-1]['file']),0),wrong,1,s.time,s.epoch,gate_context=dict(state=s))


def test_clahe_does_not_modify_input_pixels():
    per=Perception(configured(2.));s=state(CASES[-1]);im=cv2.imread(str(FIX/CASES[-1]['file']),0);before=im.copy()
    per.detect(im,TARGET,1,s.time,s.epoch,gate_context=dict(state=s))
    assert np.array_equal(im,before)


def test_invalid_detector_configuration():
    cfg=configured();cfg['gate_perception']['clahe_clip_limit']=float('nan')
    with pytest.raises(ValueError,match='gate perception'):Perception(cfg)


def test_runtime_passes_shared_navigation_to_panel_detector():
    from tests.test_gate_sequence import prepared_gate
    from cf_mission1.m1_runtime import M1Runtime
    ref,cfg,_=prepared_gate();cfg['gate_perception']=configured()['gate_perception']
    runtime=M1Runtime(ref,cfg);case=CASES[-1];s=state(case)
    runtime.phase='APPROACH';runtime.navigation_origin={'stamp':s.time-1}
    runtime.estimator.link_policy['enabled']=False
    runtime.estimator.at=lambda stamp,check_age=True:s
    result=runtime.image(cv2.imread(str(FIX/case['file']),0),s.time)
    assert result==1,runtime.vision_diagnostics
    assert runtime.vision_diagnostics['perception']['gate_detector_method']=='panel_lines'
    assert runtime.mission.gate_guidance.count==1


def test_confirmed_plane_does_not_switch_to_background_ring():
    case=json.loads((FIX/'nested_ring_case.json').read_text());s=state(case);per=Perception(configured())
    result=per.detect(cv2.imread(str(FIX/case['file']),0),TARGET,2,s.time,s.epoch,
        gate_context=dict(state=s,tracked_center_odom=np.array(case['tracked_center_odom'])))
    assert not result,per.diagnostics
    assert per.diagnostics['gate_prior']=='confirmed_visual_odometry'

@pytest.mark.parametrize('height',[.2,.5,.8])
def test_known_width_translation_preserves_non_square_height(height):
    per=Perception(configured());s=state(CASES[0]);target=dict(TARGET,height=height)
    normal=np.asarray(target['normal']);side=np.cross([0.,0.,1.],normal);up=np.array([0.,0.,1.])
    offsets=np.array([side*.25+up*height/2,-side*.25+up*height/2,
                      -side*.25-up*height/2,side*.25-up*height/2])
    offsets=(per.Rbc.T@s.R_arena_body.T@offsets.T).T
    t=np.array([0.,0.,1.5]);pixels,_=cv2.projectPoints(offsets+t,np.zeros(3),np.zeros(3),per.K,per.D)
    pose=per.solve_known_opening(pixels,target,s)
    assert pose is not None
    assert np.linalg.norm(pose[0]-(per.tbc+per.Rbc@t))<1e-5
    assert target['height']==height


def test_m2_missing_rim_retains_marker_measurement():
    from cf_mission2.perception import refine_ring
    per=Perception(configured());s=state(CASES[0]);ring=dict(TARGET,marker_offset_local=[0,0,.3])
    relative=np.array([1.,.1,.2])
    result,refined=refine_ring(per,np.full((160,160),80,np.uint8),ring,relative,s)
    assert not refined
    assert np.array_equal(result,relative)

@pytest.mark.parametrize('case',CASES,ids=[c['file'] for c in CASES])
def test_known_geometry_mode_on_recorded_apertures(case):
    cfg=configured();cfg['gate_perception']['known_width_pose']=True
    per=Perception(cfg);s=state(case)
    result=per.detect(cv2.imread(str(FIX/case['file']),0),TARGET,1,s.time,s.epoch,gate_context=dict(state=s))
    if result:
        selected=np.array(per.diagnostics['selected_gate_corners'])
        assert np.max(np.linalg.norm(selected-np.array(case['expected_aperture_corners']),axis=1))<4.


def test_m2_width_refines_visible_short_ring_without_changing_marker_offset():
    from cf_mission2.perception import refine_ring
    from cf_mission2.rings import axes
    per=Perception(configured());s=state(CASES[0]);s.R_arena_body=np.array([[0,-1,0],[1,0,0],[0,0,1.]])
    ring=dict(TARGET,height=.2,marker_offset_local=[0,0,.3])
    # Render a front-facing inner aperture with a thin bright rim.
    im=np.full((160,160),40,np.uint8);cv2.rectangle(im,(53,66),(107,94),220,-1);cv2.rectangle(im,(58,71),(102,89),40,-1)
    corners=np.array([[58,71],[102,71],[102,89],[58,89]],float)
    pose=per.solve_known_opening(corners,ring,s);assert pose is not None
    offset=s.R_arena_body.T@axes(ring)@np.array(ring['marker_offset_local'])
    marker=pose[0]+offset+np.array([.06,0,0])
    refined,used=refine_ring(per,im,ring,marker,s)
    assert used
    assert np.linalg.norm(refined-offset-pose[0])<.06


def test_m2_rejects_square_hole_in_irregular_background_blob():
    from cf_mission2.perception import framed_quad
    im=np.zeros((160,160),np.uint8)
    cv2.fillPoly(im,[np.array([[30,30],[120,30],[120,65],[140,65],[140,120],[30,120]],np.int32)],255)
    cv2.rectangle(im,(50,50),(100,100),0,-1)
    contours,hierarchy=cv2.findContours(im,cv2.RETR_TREE,cv2.CHAIN_APPROX_SIMPLE)
    holes=[i for i in range(len(contours)) if hierarchy[0,i,3]>=0]
    assert holes
    assert all(framed_quad(contours,hierarchy,i) is None for i in holes)
