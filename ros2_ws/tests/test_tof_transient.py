import json
import numpy as np
import pytest
from .test_gate_sequence import prepared_gate
from .fixtures.trial_simulation import run
from cf_mission1.telemetry import HostEstimator


def test_baseline_v2_required_for_grace():
    _,cfg,_=prepared_gate();cfg['firmware_profile']='unknown'
    with pytest.raises(ValueError,match='baseline_v2'):HostEstimator(cfg)


@pytest.mark.parametrize('phase',['APPROACH','LAND'])
def test_invalid_tof_freezes_height_and_resumes(tmp_path,phase):
    ref,cfg,_=prepared_gate();begin=[None]
    def invalid(now,current):
        if current==phase and begin[0] is None:begin[0]=now+.5
        return begin[0] is not None and begin[0]<=now<begin[0]+.15
    log=tmp_path/'flight.jsonl';result=run(log,rendered=True,prepared=(ref,cfg),tof_invalid=invalid)
    rows=[json.loads(l) for l in log.read_text().splitlines()];holds=[r for r in rows if r.get('mode')=='link_hold']
    assert holds and all(r['tx_accepted'] for r in holds)
    assert all(r['vx']==r['vy']==r['yaw_rate']==0 for r in holds)
    assert len({r['height'] for r in holds})==1
    assert result['disarmed'] and rows[-1]['mission_success']


def test_persistent_invalid_tof_never_certifies_success(tmp_path):
    ref,cfg,_=prepared_gate();log=tmp_path/'persistent.jsonl'
    with pytest.raises(AssertionError,match='invalid_tofHealth'):
        run(log,rendered=True,prepared=(ref,cfg),tof_invalid=lambda now,phase:now>=12.)
    rows=[json.loads(l) for l in log.read_text().splitlines()]
    assert any(r.get('mode')=='link_hold' for r in rows)
    assert not rows[-1]['mission_success'] and not any(r['action']=='stop' for r in rows)


def test_transmitter_rejects_motion_during_tof_grace(tmp_path):
    from .test_bearing_and_link import guard_setup
    guard,command=guard_setup(tmp_path)
    guard.estimator.tof_grace=.3
    stamp,firmware,data=guard.estimator.blocks['E']
    data=dict(data);data['ddHealth.tofHealth']=(1<<25)|(1<<27)|(7<<16)|50
    guard.estimator.blocks['E']=(10.1,firmware,data)
    command.update(stamp=10.1,valid_until=10.25,mode='hover',vx=.1)
    assert not guard.accept(command,10.1)
    command.update(mode='link_hold',vx=0.)
    assert guard.accept(command,10.1)
    command.update(stamp=10.5,valid_until=10.65)
    assert not guard.accept(command,10.5)
