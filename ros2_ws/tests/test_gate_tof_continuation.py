import json
import math
from types import SimpleNamespace
import numpy as np
import pytest
from cf_mission1.link_recovery import gate_tof_continuation_allowed
from .test_gate_sequence import prepared_gate
from .fixtures.trial_simulation import run


def estimator():
    return SimpleNamespace(cfg={'firmware_profile':'baseline_v2'},tof_degraded=True,
        fault=None,connected=True,last_valid_tof=10.,tof_grace=.3,
        last_state=SimpleNamespace(ekf_z=1.,velocity=np.zeros(3),R_arena_body=np.eye(3)),
        blocks={k:(10.1,0,{}) for k in 'ABEFG'})


def test_grace_requires_fresh_stable_independent_state():
    e=estimator();assert gate_tof_continuation_allowed(e,10.15,1.)
    assert not gate_tof_continuation_allowed(e,10.31,1.)
    e.blocks['A']=(9.9,0,{})
    assert not gate_tof_continuation_allowed(e,10.15,1.)
    e=estimator();e.last_state.ekf_z=1.2
    assert not gate_tof_continuation_allowed(e,10.15,1.)
    e=estimator();e.last_state.velocity[2]=.4
    assert not gate_tof_continuation_allowed(e,10.15,1.)
    e=estimator();e.last_state.R_arena_body[2,2]=.9
    assert not gate_tof_continuation_allowed(e,10.15,1.)


@pytest.mark.parametrize('during_brake',[False,True])
def test_short_tof_glitch_does_not_reset_crossing_velocity(tmp_path,monkeypatch,during_brake):
    from cf_mission1.trial import TrialRuntime
    original=TrialRuntime.tick;start=[None]
    def tick(self,now):
        c=original(self,now)
        trigger=(c.get('mode')=='gate_brake') if during_brake else (c.get('mode')=='gate_cross' and math.hypot(c['vx'],c['vy'])>.4)
        if trigger and start[0] is None:
            start[0]=now+.1
        return c
    monkeypatch.setattr(TrialRuntime,'tick',tick)
    ref,cfg,_=prepared_gate();log=tmp_path/'flight.jsonl'
    result=run(log,rendered=True,prepared=(ref,cfg),
        tof_invalid=lambda now,phase:start[0] is not None and start[0]<=now<start[0]+.15)
    rows=[json.loads(l) for l in log.read_text().splitlines()]
    grace=[r for r in rows if r.get('link_recovery',{}).get('state')=='gate_tof_grace_continue']
    assert grace and all(r['tx_accepted'] and r['mode'] in ('gate_cross','gate_brake') for r in grace)
    if not during_brake:assert min(math.hypot(r['vx'],r['vy']) for r in grace)>.35
    assert result['disarmed'] and result['completed']==[ref.gate['id']]


def test_persistent_tof_failure_still_fails_after_grace(tmp_path,monkeypatch):
    from cf_mission1.trial import TrialRuntime
    original=TrialRuntime.tick;start=[None]
    def tick(self,now):
        c=original(self,now)
        if c.get('mode')=='gate_cross' and start[0] is None:start[0]=now+.5
        return c
    monkeypatch.setattr(TrialRuntime,'tick',tick)
    ref,cfg,_=prepared_gate()
    with pytest.raises(AssertionError,match='invalid_tofHealth'):
        run(tmp_path/'persistent.jsonl',rendered=True,prepared=(ref,cfg),
            tof_invalid=lambda now,phase:start[0] is not None and now>=start[0])
