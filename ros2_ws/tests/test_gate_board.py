import json
from types import SimpleNamespace
import cv2
import numpy as np
from cf_mission1.gate_board import detect
from cf_mission1.perception import Perception
from cf_mission1.geometry import rz
from tests.test_gate_panel_perception import configured,TARGET,state,CASES,ROOT


def scene(ids):
    per=Perception(configured());s=state(CASES[0]);s.R_arena_body=rz(np.pi/2)
    rules=json.loads((ROOT/'config/m1_m2_sequence.json').read_text())['gate_perception']
    board=rules['marker_board'];t=np.array([0.,0.,1.5])
    target=dict(TARGET,position=(s.position+s.R_arena_body@(per.tbc+per.Rbc@t)).tolist())
    corners=[]
    for mid in ids:
        e=next(e for e in board['markers'] if e['id']==mid);x,y=e['right_m'],-e['up_m'];w,h=.105,.1
        obj=np.array([[x-w,y-h,0],[x+w,y-h,0],[x+w,y+h,0],[x-w,y+h,0]])
        q,_=cv2.projectPoints(obj,np.zeros(3),t,per.K,per.D);corners.append(q.reshape(1,4,2))
    per.detector=SimpleNamespace(detectMarkers=lambda image:(corners,np.array(ids).reshape(-1,1),[]))
    return per,s,rules,target,t,corners


def test_board_center_and_normal_from_three_offsets():
    per,s,rules,target,t,_=scene([1,2,3]);pose,report=detect(per,np.zeros((160,160),np.uint8),target,s,None,rules)
    assert pose is not None,report
    assert np.linalg.norm(pose[0]-(per.tbc+per.Rbc@t))<1e-6
    assert report['ids']==[1,2,3]


def test_single_shared_id_requires_confirmed_gate_plane():
    per,s,rules,target,t,_=scene([3]);image=np.zeros((160,160),np.uint8)
    assert detect(per,image,target,s,None,rules)[0] is None
    prior=s.odom+s.R_arena_body@(per.tbc+per.Rbc@t)
    assert detect(per,image,target,s,prior,rules)[0] is not None
    assert detect(per,image,target,s,prior+np.array([1.,0.,0.]),rules)[0] is None


def test_wrong_relative_layout_not_accepted_as_board():
    per,s,rules,target,t,corners=scene([1,2,3]);corners[1][:,:,0]+=18
    assert detect(per,np.zeros((160,160),np.uint8),target,s,None,rules)[0] is None


def test_board_is_used_when_panel_edges_are_missing():
    per,s,rules,target,t,_=scene([1,2,3]);per.cfg['gate_perception']=rules
    result=per.detect(np.zeros((160,160),np.uint8),target,10,1.,s.epoch,gate_context={'state':s})
    assert len(result)==1 and result[0].kind=='gate'
    assert per.diagnostics['gate_detector_method']=='aruco_board'
    assert np.linalg.norm(result[0].relative_body-(per.tbc+per.Rbc@t))<1e-6


def test_duplicate_visible_id_does_not_create_fake_pair():
    per,s,rules,target,t,_=scene([1,1,2])
    pose,report=detect(per,np.zeros((160,160),np.uint8),target,s,None,rules)
    assert pose is None and report['ids']==[2]


def test_measured_layout_top_one_top_right_two_right_three():
    rules=json.loads((ROOT/'config/m1_m2_sequence.json').read_text())['gate_perception']
    offsets={e['id']:(e['right_m'],e['up_m']) for e in rules['marker_board']['markers']}
    assert offsets=={1:(0.,.55),2:(.65,.55),3:(.65,0.)}
    assert np.isclose(np.linalg.norm(np.subtract(offsets[1],offsets[2])),.65)
    assert np.isclose(np.linalg.norm(np.subtract(offsets[2],offsets[3])),.55)
    assert np.isclose(np.linalg.norm(offsets[3]),.65)


def test_corrected_board_pairs_locate_same_opening():
    for ids in ([1,2],[1,3],[2,3]):
        per,s,rules,target,t,_=scene(ids)
        pose,report=detect(per,np.zeros((160,160),np.uint8),target,s,None,rules)
        assert pose is not None,report
        assert np.linalg.norm(pose[0]-(per.tbc+per.Rbc@t))<1e-6


def test_chain_keeps_aligned_forward_speed_but_not_lateral_drift():
    from cf_mission1.gate_guidance import entry_velocity_aligned,settings
    cfg=settings({'gate_guidance':{'speed_mps':.5}});n=np.array([0.,1.,0.])
    assert entry_velocity_aligned([0,.4,0],n,cfg,True)
    assert not entry_velocity_aligned([0,.4,0],n,cfg,False)
    assert not entry_velocity_aligned([.2,.4,0],n,cfg,True)
    assert not entry_velocity_aligned([0,-.1,0],n,cfg,True)
    assert not entry_velocity_aligned([0,.6,0],n,cfg,True)


def test_valid_panel_wins_even_when_board_differs_over_15cm(monkeypatch):
    per,s,rules,target,t,_=scene([1,2,3]);per.cfg['gate_perception']=rules
    panel=[SimpleNamespace(relative_body=per.tbc+per.Rbc@t+np.array([.3,0.,0.]))]
    def detect_panel(*args):
        per.diagnostics.update(reason='gate_pose_valid',gate_detector_method='panel_lines')
        return panel
    monkeypatch.setattr(per,'detect_panel',detect_panel)
    result=per.detect(np.zeros((160,160),np.uint8),target,10,1.,s.epoch,gate_context={'state':s})
    assert result is panel
    assert per.diagnostics['reason']=='gate_pose_valid'
    assert per.diagnostics['gate_detector_method']=='panel_lines'
    assert np.isclose(per.diagnostics['board_panel_distance_m'],.3)
    assert per.diagnostics['pose_selection']=='panel_priority'
