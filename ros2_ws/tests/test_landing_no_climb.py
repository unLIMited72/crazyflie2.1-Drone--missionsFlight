import pytest
import numpy as np
from cf_mission1.flight_guard import FlightGuard
from cf_mission1.trial import TrialRuntime
from .fixtures.simulation import telemetry_rows
from .test_gate_sequence import prepared_gate


def make_guard(z,height):
    ref,cfg,_=prepared_gate();guard=FlightGuard(cfg)
    guard.owner='test';guard.epoch=0;guard.floor_local=.0183078367;guard.horizontal_ready=True
    rows=list(telemetry_rows(10.,[0,0,z],[0,0,0],0,
        overrides={'E':{'range.zrange':3},'G':{'ddSafety.flags':1,'supervisor.info':27}}))
    for row in rows:guard.estimator.ingest(row)
    cmd=dict(valid=True,action='hover',phase='LAND',mode='hover',stamp=10.,valid_until=10.15,
             source_epoch=0,run_id='test',height=height,vx=0.,vy=0.,vz=0.,yaw_rate=0.)
    return ref,cfg,guard,cmd,rows


def test_guard_independently_blocks_recorded_climb():
    _,_,guard,cmd,_=make_guard(-.63580203056,-.01169216327)
    assert not guard.accept(cmd,10.01)
    assert guard.last_rejection=='landing_ekf_height_out_of_bounds'
    cmd.update(action='stop',phase='STOPPING')
    assert not guard.accept(cmd,10.01)  # Low ToF alone cannot authorize disarm.


@pytest.mark.parametrize('z,height,reason',[(.04,.08,'positive'),(.4,.1,'negative')])
def test_guard_checks_final_height_error_both_directions(z,height,reason):
    _,_,guard,cmd,_=make_guard(z,height)
    assert not guard.accept(cmd,10.01)
    assert guard.last_rejection=='landing_'+reason+'_height_error'


def test_runtime_never_emits_bad_height_after_estimator_floor_failure():
    ref,cfg,_,_,rows=make_guard(-.63580203056,-.01169216327)
    rt=TrialRuntime(ref,cfg)
    for row in rows:rt.telemetry(row)
    rt.phase='LAND';rt.phase_since=10.;rt.floor_local=.0183078367
    rt.height=-.01169216327;rt.horizontal_ready=True;rt.landing_xy=np.zeros(2)
    cmd=rt.tick(10.05)
    assert cmd['phase']=='FAULT' and not cmd['valid'] and cmd['action']=='none'
    assert cmd['height'] is None
    assert cmd['reason']=='landing_ekf_height_out_of_bounds'
    assert not cmd['mission_success']


@pytest.mark.parametrize('error,accepted',[(-.0673941946,True),(-.081,False)])
def test_guard_only_tolerates_small_negative_sampling_difference(error,accepted):
    _,_,guard,cmd,_=make_guard(.9706948996,.9706948996+error)
    assert guard.accept(cmd,10.01) is accepted
