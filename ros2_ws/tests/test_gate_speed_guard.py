"""The faster passage exception must not relax ordinary flight commands."""
from types import SimpleNamespace
from unittest.mock import Mock
import pytest
from cf_mission1.flight_guard import FlightGuard
from .test_gate_sequence import prepared_gate,gate_aligned


def setup_guard():
    _,cfg,_=prepared_gate()
    guard=FlightGuard(cfg)
    guard.owner='test';guard.epoch=0;guard.floor_local=.04;guard.horizontal_ready=True
    state=SimpleNamespace(flow_valid=True)
    guard.estimator=Mock(epoch=0,tof_degraded=False,
        blocks={'G':(0,0,{'ddSafety.flags':1,'supervisor.info':8})})
    guard.estimator.update.return_value=(state,None)
    command=dict(valid=True,action='hover',phase='APPROACH',mode='gate_cross',task=cfg['gate_object_id'],
        stamp=10.,valid_until=10.15,source_epoch=0,run_id='test',vx=.5,vy=0.,vz=0.,height=1.,yaw_rate=0.,
        tracking=dict(frozen_height_m=1.,guidance_phase='GATE_CROSS',gate_pose_frozen=True,collision_frame='visual_gate_local',
                      local_path_rejection=None,observation_count=5))
    return guard,command,state


@pytest.mark.parametrize('change',[
    {'mode':'ordinary'},{'task':'marker0'},{'vx':.501},
    {'tracking':{'guidance_phase':'GATE_CROSS'}},
    {'mode':'gate_brake','tracking':dict(guidance_phase='GATE_BRAKE',gate_pose_frozen=True,
      collision_frame='visual_gate_local',local_path_rejection=None,observation_count=5)},
])
def test_fast_exception_requires_gate_commit(change):
    guard,command,_=setup_guard();command.update(change)
    assert not guard.accept(command,10.)


def test_cross_brake_cannot_restart_burst_or_increase_fast_speed():
    guard,command,_=setup_guard();assert guard.accept(command,10.)
    command.update(stamp=10.05,valid_until=10.20,mode='gate_brake',vx=.475)
    command['tracking']['guidance_phase']='GATE_BRAKE'
    assert guard.accept(command,10.05)
    command.update(stamp=10.1,valid_until=10.25,vx=.49)
    assert not guard.accept(command,10.1)
    command.update(mode='gate_cross',vx=.5);command['tracking']['guidance_phase']='GATE_CROSS'
    assert not guard.accept(command,10.1)


def test_independent_flow_invalid_allows_committed_crossing():
    guard,command,state=setup_guard();state.flow_valid=False
    assert guard.accept(command,10.)


def test_braking_latched_across_backward_estimate_and_recovery():
    mission,state=gate_aligned();gate=mission.gate_guidance
    state.velocity[1]=.15
    state.odom[1]=5.3;gate.guide(mission,state,10.25)
    assert gate.phase=='GATE_BRAKE'
    gate.resume_after_gap(.1)
    state.odom[1]=5.25;gate.guide(mission,state,10.4)
    assert gate.phase=='GATE_BRAKE'
