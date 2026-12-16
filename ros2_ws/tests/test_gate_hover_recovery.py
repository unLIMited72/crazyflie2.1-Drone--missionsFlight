"""Regression for both real gate failures and predictive-risk recovery."""
import json
import math
import numpy as np
import pytest
from cf_mission1.safety import corridor_reason,hover_prediction_reason,visual_gate_reference
from cf_mission1.telemetry import State
from cf_mission1.geometry import rz
from .test_gate_sequence import prepared_gate,gate_aligned
from .test_gate_speed_guard import setup_guard
from .fixtures.trial_simulation import run


@pytest.mark.parametrize('p,o,c,n,v,z,a',[
 ([1.876434,4.181253,1.057828],[-.123566,3.181253,.088158],[-.107039,3.115698,.107917],[-.027983,.999608,0],[-.002719,.112753,-.222645],1.006,.2),
 ([2.661515,5.078895,1.059527],[.661515,4.078895,.086526],[.637481,3.789744,.122441],[.014591,.999894,0],[.006626,-.237495,-.158037],1.042,.5),
])
def test_recorded_failures_use_bounded_hover_prediction(p,o,c,n,v,z,a):
    ref,cfg,_=prepared_gate()
    state=State(10.,np.array(o),np.array(p),np.array(v),rz(math.pi/2),z,.1,0)
    scene=visual_gate_reference(ref,ref.gate,np.array(c),np.array(n),state)
    assert corridor_reason(scene,cfg,state,state.velocity).endswith(':sill')
    assert hover_prediction_reason(scene,cfg,state,state.velocity,1.078,a) is None
    # A larger real downward velocity still predicts the lower panel.
    state.velocity[2]=-.7
    assert hover_prediction_reason(scene,cfg,state,state.velocity,1.078,a) is not None


def test_height_target_frozen_despite_ekf_height_changes():
    mission,state=gate_aligned();gate=mission.gate_guidance
    mission.height=gate.frozen_height
    mission.last_tick=10.2
    state.ekf_z-=.12
    command=mission.command(10.25,state)
    assert command['valid'] and command['height']==pytest.approx(gate.frozen_height)
    assert command['vz']==0.


def test_brake_command_decreases_even_with_distant_exit_goal():
    mission,state=gate_aligned();gate=mission.gate_guidance
    mission.height=gate.frozen_height;mission.last_tick=10.2
    mission.last_velocity=np.array([0.,.12,0.])
    state.odom[1]=5.3;state.position[1]=5.3;state.velocity[1]=.12
    speeds=[]
    for t in np.arange(10.25,10.6,.05):
        cmd=mission.command(float(t),state);speeds.append(math.hypot(cmd['vx'],cmd['vy']))
    assert speeds[0]<.12 and speeds[-1]==pytest.approx(0.)
    assert all(b<=a+1e-8 for a,b in zip(speeds,speeds[1:]))


def test_guard_recovery_only_accepts_zero_motion_and_frozen_height():
    guard,cmd,_=setup_guard();assert guard.accept(cmd,10.)
    cmd.update(stamp=10.05,valid_until=10.2,mode='gate_recover',vx=0.)
    cmd['tracking']['guidance_phase']='GATE_RECOVER'
    cmd['height']=1.1
    assert not guard.accept(cmd,10.05)
    cmd['height']=1.;cmd['vx']=.01
    assert not guard.accept(cmd,10.05)
    cmd['vx']=0.;assert guard.accept(cmd,10.05)


def test_prediction_risk_hovers_then_resumes_without_watchdog(tmp_path,monkeypatch):
    import cf_mission1.safety as safety
    original=safety.hover_prediction_reason
    count=[0]
    def transient(scene,cfg,state,velocity,height,acceleration,*args):
        if 4.25<state.position[1]<4.5 and count[0]<8:
            count[0]+=1
            return 'map_obstacle:synthetic_prediction'
        return original(scene,cfg,state,velocity,height,acceleration,*args)
    monkeypatch.setattr(safety,'hover_prediction_reason',transient)
    ref,cfg,_=prepared_gate();log=tmp_path/'recovery.jsonl'
    result=run(log,rendered=True,prepared=(ref,cfg))
    rows=[json.loads(l) for l in log.read_text().splitlines()]
    holds=[r for r in rows if r.get('mode')=='gate_recover']
    assert holds and all(r['valid'] and r['vx']==r['vy']==r['vz']==0 for r in holds)
    assert result['disarmed'] and result['completed']==[ref.gate['id']]
    assert any(r.get('mode')=='gate_cross' and r['stamp']>holds[-1]['stamp'] for r in rows)
