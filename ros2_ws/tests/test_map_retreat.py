import math
from types import SimpleNamespace as NS
import numpy as np
import pytest
from cf_mission1.m1_runtime import M1Runtime
from cf_mission1.geometry import rz
from tests.test_m2_chain import route,state
from cf_mission2.guidance import RingGuidance


def runtime():
    r=M1Runtime.__new__(M1Runtime);r.cfg={'speed':.4};r.events=[]
    r.mission=NS(gate_guidance=None,sequence=NS(reset=lambda:None),last_velocity=np.zeros(3))
    s=state(1,[2,4,1]);r.start_map_retreat(s,1,'map_obstacle:test',None)
    return r,s


def test_map_intrusion_returns_backward_live_hover_then_retries(monkeypatch):
    import cf_mission1.safety as safety
    monkeypatch.setattr(safety,'segment_reason',lambda *a:None)
    r,s=runtime();cmd=r.map_retreat_command(s,1.1)
    assert cmd['valid'] and cmd['action']=='hover' and cmd['vx']<0
    assert cmd['height']==1 and r.map_retreat is not None
    s.position[1]-=.35
    cmd=r.map_retreat_command(s,2)
    assert cmd['valid'] and r.map_retreat is None
    assert r.events[-1]['phase']=='MAP_RETRY'
    assert r.mission.phase=='TRANSIT'


def test_blocked_retreat_stays_live_and_scans(monkeypatch):
    import cf_mission1.safety as safety
    monkeypatch.setattr(safety,'segment_reason',lambda *a:'map_obstacle:blocked')
    r,s=runtime();cmd=r.map_retreat_command(s,2)
    assert cmd['valid'] and cmd['action']=='hover'
    assert cmd['vx']==cmd['vy']==0 and r.map_retreat is not None
    assert cmd['yaw_rate']!=0


def test_ring_retry_moves_back_without_advancing_or_completing():
    g=RingGuidance(route(),{'retry_perception':True});ring=g.rings[0]
    s=state(1,np.array(ring['position'])+[.3,.01,0]);g.activate(s,1)
    g.recovery_reason='plane_crossing_not_confirmed';g.recovery_target=s.odom-np.array([0,.35,0])
    cmd=g.command(s,1.05)
    assert cmd['vx']<0 and g.phase=='RETREAT_RETRY'
    assert g.index==0 and not g.done and not g.completed
