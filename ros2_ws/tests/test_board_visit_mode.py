import copy
import json
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
from cf_mission2.prepare import marker_visit_route
from cf_mission1.m1_runtime import M1Runtime

ROOT=Path(__file__).resolve().parents[1]

def test_saved_route_geometry_and_terminal_gate_unchanged():
    route=json.loads((ROOT/'config/drone.json').read_text())
    before=copy.deepcopy(route)
    policy=json.loads((ROOT/'config/m1_m2_sequence.json').read_text())
    result=marker_visit_route(route,policy)
    assert route==before
    points=[p for p in result['path']['points'] if p['event_type']=='OBSERVE_MARKER' and p['mission_id']=='M1']
    assert [p['object_id'] for p in points]==['m1_board_visit_1','m1_board_visit_2','m1_board_visit_3']
    assert np.allclose([p['position'] for p in points],[[2,4.2,1.65],[2.65,4.2,1.65],[2.65,4.2,1.1]])
    assert np.allclose([p['yaw'] for p in points],np.pi/2)
    old=next(o for o in route['configuration']['objects'] if o['id']=='m1_m2_opening')
    new=next(o for o in result['configuration']['objects'] if o['id']==old['id'])
    assert new==old
    assert result['configuration']['sequence'][3:]==route['configuration']['sequence']

def runtime():
    r=M1Runtime.__new__(M1Runtime)
    r.mission=NS(target={'alignment_hold_s':1.},observation=NS(stamp=10.),sequence=NS(cfg={'observation_gap_s':.75}))
    r.tracking={'reception_gap_s':0.};r.hold_since=None;r.held_s=0.
    return r

def test_dwell_needs_full_second_and_new_observation():
    r=runtime()
    assert not r.marker_dwell_ready(True,10.)
    r.mission.observation.stamp=10.9
    assert not r.marker_dwell_ready(True,10.9)
    assert not r.marker_dwell_ready(True,11.1)
    r.mission.observation.stamp=11.1
    assert r.marker_dwell_ready(True,11.1)

def test_dwell_resets_on_misalignment_or_missing_video():
    r=runtime();r.marker_dwell_ready(True,10.)
    assert not r.marker_dwell_ready(False,10.5)
    assert r.hold_since is None
    r.marker_dwell_ready(True,10.6)
    r.tracking['reception_gap_s']=1.
    assert not r.marker_dwell_ready(True,12.)
    assert r.held_s==0.

def test_existing_targets_do_not_gain_hold():
    r=runtime();r.mission.target={}
    assert r.marker_dwell_ready(True,10.)
