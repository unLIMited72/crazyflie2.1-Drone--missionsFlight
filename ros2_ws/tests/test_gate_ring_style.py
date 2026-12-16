import math
import json
from pathlib import Path
import numpy as np
from cf_mission1.trial import TrialRuntime
from cf_mission1.telemetry import State
from cf_mission1.geometry import rz
from cf_mission1.perception import Observation
from tests.test_gate_sequence import prepared_gate


def setup():
    ref,cfg,_=prepared_gate()
    cfg['gate_guidance']=json.loads((Path(__file__).resolve().parents[1]/'config/m1_m2_sequence.json').read_text())['gate_guidance']
    cfg['mission_chain']={'enabled':True}
    m=TrialRuntime(ref,cfg).mission
    p=np.array(m.point['position']);p[0]+=.07;p[2]+=.06
    s=State(10.,p.copy(),p.copy(),np.zeros(3),rz(math.pi/2+.18),p[2],.1,0)
    return m,s


def observe(m,s,frame,now,delta=None):
    center=np.array(m.target['position'])+(np.zeros(3) if delta is None else delta)
    n=np.array(m.target['normal'])
    obs=Observation('gate',m.target['id'],frame,now,s.epoch,s.R_arena_body.T@(center-s.odom),s.R_arena_body.T@(-n),.1)
    return m.observe(obs,s,now)


def test_two_observations_allow_wider_alignment_and_forward_motion():
    m,s=setup();s.velocity=np.array([0.,.3,0.])
    observe(m,s,1,10.);m.gate_guidance.guide(m,s,10.)
    assert m.gate_guidance.cross_started is None
    observe(m,s,2,10.5);m.gate_guidance.guide(m,s,10.5)
    assert m.gate_guidance.phase=='GATE_CROSS'


def test_confirmed_center_survives_video_loss_without_search():
    m,s=setup();s.odom[0]+=.2;s.position[0]+=.2
    observe(m,s,1,10.);observe(m,s,2,10.5)
    m.gate_guidance.guide(m,s,10.5)
    m.gate_guidance.guide(m,s,45.)
    assert m.gate_guidance.phase=='GATE_ALIGN'
    assert m.gate_guidance.search_cycles==0
    assert m.gate_guidance.cross_started is None
    s.odom[0]-=.2;s.position[0]-=.2
    m.gate_guidance.guide(m,s,46.)
    assert m.gate_guidance.phase=='GATE_CROSS'


def test_confirmed_update_is_bounded_and_duplicate_frames_do_not_count():
    m,s=setup();g=m.gate_guidance
    assert observe(m,s,1,10.)
    assert not observe(m,s,1,10.1)
    assert g.confirmed_center is None
    observe(m,s,2,10.2);before=g.confirmed_center.copy()
    observe(m,s,3,10.3,np.array([.15,0.,0.]))
    assert 0<np.linalg.norm(g.confirmed_center-before)<=.02000001
    g.resume_after_gap(.6)
    assert g.confirmed_center is None


def test_lateral_drift_outside_aperture_does_not_commit():
    m,s=setup();s.velocity=np.array([.4,.3,0.])
    observe(m,s,1,10.);observe(m,s,2,10.2)
    m.gate_guidance.guide(m,s,10.2)
    assert m.gate_guidance.cross_started is None
