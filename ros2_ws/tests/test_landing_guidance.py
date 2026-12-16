from types import SimpleNamespace
import numpy as np
import pytest
from cf_mission1.landing_guidance import LandingDescent,LandingControlError,settings,height_command_reason

TRIAL=dict(landing_speed=.12,max_local_height_m=2.)


def sample(controller,t,z,distance,previous,vz=-.1):
    state=SimpleNamespace(ekf_z=z,velocity=np.array([0.,0.,vz]))
    estimator=SimpleNamespace(blocks={'E':(t,0,{'range.zrange':distance*1000})})
    return controller.target(t,state,estimator,previous,.02,TRIAL,.05)


def test_large_error_never_raises_target_to_chase_ekf():
    c=LandingDescent({})
    with pytest.raises(LandingControlError,match='negative_height_error'):
        sample(c,1.,1.,1.,.4)
    assert c.diagnostics['target_height_m']<=.4


def test_paused_target_is_frozen_not_recomputed_from_ekf():
    c=LandingDescent({});sample(c,1.,1.,1.2,1.,0.)
    for t,z in [(1.1,1.),(1.2,1.01),(1.3,1.015)]:
        assert sample(c,t,z,.7,1.,0.)==1.
    assert c.paused
    assert c.diagnostics['hold_target_m']==1.


def test_recovery_requires_stable_evidence():
    c=LandingDescent({});sample(c,1.,1.,1.2,1.,0.)
    sample(c,1.1,1.,.7,1.,0.)
    baseline=c.baseline
    for t in np.arange(1.2,2.3,.05):sample(c,float(t),1.,1.2,1.,0.)
    assert c.baseline==baseline and not c.paused


def test_range_derivative_and_vertical_speed_can_each_pause():
    c=LandingDescent({});sample(c,1.,1.,1.,1.)
    sample(c,1.2,1.,.9,1.,-.1)
    assert c.diagnostics['reason']=='range_rate_excessive'
    c=LandingDescent({});h=sample(c,1.,1.,1.,1.,-.5)
    assert h==1. and c.diagnostics['reason']=='vertical_speed_excessive'


def test_slow_near_floor_and_reach_ground_target():
    c=LandingDescent({});h=sample(c,1.,.2,.2,.2,-.03)
    assert h==pytest.approx(.1975)
    z=.2
    for i in range(250):
        vz=float(np.clip(2*(h-z),-.12,.12));z=max(.02,z+vz*.05)
        h=sample(c,1.05+i*.05,z,z,h,vz if z>.02 else 0.)
    assert h==pytest.approx(-.01)


@pytest.mark.parametrize('cfg',[{'unknown':1},{'max_height_lead_m':float('nan')},{'recovery_s':0}])
def test_invalid_landing_settings_rejected(cfg):
    with pytest.raises(ValueError):settings({'landing_guidance':cfg})


def test_absolute_agreement_can_recover_old_gate_offset():
    c=LandingDescent({});sample(c,1.,1.,1.22,1.,0.)
    sample(c,1.1,1.,1.4,1.,0.)
    assert c.paused
    for t in np.arange(1.2,2.5,.05):sample(c,float(t),1.,1.,1.,0.)
    assert not c.paused and abs(c.baseline)<.01


def test_recorded_negative_ekf_cannot_generate_62cm_climb():
    c=LandingDescent({})
    with pytest.raises(LandingControlError,match='ekf_height_out_of_bounds'):
        sample(c,51.60,-.63580203056,.003,-.01169216327,0.)
    assert c.diagnostics['state']=='CONTROL_INVALID'
    assert not c.diagnostics['cutoff_authorized']
    # Once coordinates fail, later apparently good telemetry cannot revive it.
    with pytest.raises(LandingControlError):sample(c,52.,.1,.1,.1,0.)


def test_final_floor_clamp_cannot_exceed_positive_error_cap():
    cfg=settings({})
    assert height_command_reason(-.01,-.035,.02,TRIAL,cfg)=='landing_ekf_height_out_of_bounds'
    c=LandingDescent({})
    assert sample(c,1.,.04,.04,.10,0.)==pytest.approx(.06)


def test_persistent_disagreement_does_not_track_ekf_indefinitely():
    c=LandingDescent({});sample(c,1.,1.,1.,1.,0.)
    sample(c,1.1,1.,.6,1.,0.)
    with pytest.raises(LandingControlError,match='recovery_timeout'):
        sample(c,3.2,1.,.6,1.,0.)


def test_recorded_674mm_negative_error_is_corrected_without_climb_error():
    c=LandingDescent({})
    z=.970694899559021;previous=.9033007049560546
    h=sample(c,40.8,z,1.295,previous,-.12259417)
    assert h==pytest.approx(z-.06)
    assert h-z<0 and c.diagnostics['control_fault'] is None
    assert c.diagnostics['negative_error_correction_m']==pytest.approx(.0073941946)


def test_negative_corrections_cannot_accumulate_unbounded():
    c=LandingDescent({});h=.9
    for i in range(2):h=sample(c,1.+i*.05,h+.069,1.3,h,0.)
    with pytest.raises(LandingControlError,match='negative_height_error'):
        sample(c,1.1,h+.069,1.3,h,0.)
