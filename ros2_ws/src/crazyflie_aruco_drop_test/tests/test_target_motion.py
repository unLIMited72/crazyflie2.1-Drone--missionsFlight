import math
import numpy as np
import pytest
from test_experiment import c,state
from test_lower_predictive_approach import observed,flight_setup
from crazyflie_aruco_drop_test.prediction_guidance import PredictionGuidance
from crazyflie_aruco_drop_test.pad_observation import body_rotation
from crazyflie_aruco_drop_test.safety_guard import validate_config


def tracking(c,target_speed=.2):
    c['mode']='MARKER_STOP_TEST';p=PredictionGuidance(c)
    for i in range(6):
        t=i*.05
        s=dict(state(t,.5),x=.3*t,vx=.3,yaw=.2*t,control_time=t)
        relative=body_rotation(s).T@np.array([1+(target_speed-.3)*t,0.,.5])
        p.advance(t,s,dict(vx=.3*math.cos(s['yaw']),vy=-.3*math.sin(s['yaw'])))
        p.observe(observed(t,relative,fid=i),s)
    return p,s


def test_world_target_velocity_removes_ego_translation_and_rotation(c):
    p,s=tracking(c)
    assert p.target_motion.at(.25)==pytest.approx([.2,0.])
    out=dict(vx=.3,vy=0.)
    report=p.target_motion.apply(out,.25,s)
    assert report['target_velocity_valid']
    assert out['vx']==pytest.approx(.3+.2*math.cos(s['yaw']))
    assert out['vy']==pytest.approx(-.2*math.sin(s['yaw']))


def test_stationary_target_no_ff(c):
    p,s=tracking(c,0.)
    assert p.target_motion.at(.25)==pytest.approx([0.,0.],abs=1e-12)


def test_prediction_moves_target_only_until_velocity_expiry(c):
    p,s=tracking(c)
    start=p.relative_world.copy()
    p.advance(.35,dict(s,stamp=.35),{})
    assert p.relative_world[0]==pytest.approx(start[0]-.01)
    p.advance(1.,dict(s,stamp=1.),{})
    assert p.relative_world[0]==pytest.approx(start[0]+.2*.5-.3*.75)
    assert p.target_motion.at(1.)==pytest.approx([0.,0.])


def test_stale_telemetry_does_not_refresh_target_motion(c):
    p,s=tracking(c)
    p.target_motion.observe(observed(.3,[1,0,.5],fid=7),dict(s,stamp=-10.,control_time=.3,flow_valid=False),[1,0,1])
    assert not p.target_motion.valid
    assert p.target_motion.at(.3)==pytest.approx([0.,0.])


def test_outlier_rejected_and_duplicate_frame_cannot_refresh(c):
    p,s=tracking(c)
    p.target_motion.observe(observed(.3,[9,0,.5],fid=7),dict(s,stamp=.3,control_time=.3),[9,0,1])
    assert not p.target_motion.valid
    p.target_motion.observe(observed(.4,[9,0,.5],fid=7),dict(s,stamp=.4,control_time=.4),[9,0,1])
    assert not p.target_motion.samples


def test_vector_cap_and_rover_too_fast_diagnostic(c):
    p,s=tracking(c,1.)
    out=dict(vx=.3,vy=.3)
    report=p.target_motion.apply(out,.25,s)
    assert math.hypot(out['vx'],out['vy'])<=c['target_ff_max_command_mps']+1e-12
    assert report['feed_forward_saturated'] and report['target_speed_exceeds_command_limit']


def test_fsm_applies_ff_before_acceleration_limit(c):
    f,tracker=flight_setup(c)
    for i in range(21):
        t=i*.05;s=dict(state(t,.7),x=.3*t,vx=.3)
        tracker.update(observed(t,[1.5-.1*t,0.,.3],fid=i))
        out=f.step(t,s,tracker,.05)
    assert f.prediction_status['target_velocity_world_mps']==pytest.approx([.2,0.])
    assert .3<out['vx']<=c['target_ff_max_command_mps']
    assert out['height']==.7


@pytest.mark.parametrize('key,value',[('target_ff_max_command_mps',.8),('target_ff_timeout_s',float('nan')),('target_ff_min_span_s',1.)])
def test_ff_config_bounds(c,key,value):
    c[key]=value
    with pytest.raises(ValueError):validate_config(c)

@pytest.mark.parametrize('condition',['expired','telemetry_stale'])
def test_ff_not_used_without_current_motion_evidence(c,condition):
    p,s=tracking(c);now=.25
    if condition=='expired':now=1.;s['stamp']=now
    if condition=='flow_invalid':s['flow_valid']=False
    if condition=='telemetry_stale':s['stamp']=-10.
    out=dict(vx=.3,vy=0.)
    report=p.target_motion.apply(out,now,s)
    assert out==dict(vx=.3,vy=0.)
    assert not report['target_velocity_valid']


def test_non_stop_modes_do_not_apply_ff(c):
    p,s=tracking(c);c['mode']='DRY_RUN';out=dict(vx=.3,vy=0.)
    assert p.target_motion.apply(out,.25,s)=={}
    assert out==dict(vx=.3,vy=0.)


def test_flow_invalid_keeps_existing_ff(c):
    p,s=tracking(c)
    a=dict(vx=.4,vy=.05);b=dict(a)
    p.target_motion.apply(a,.25,s)
    report=p.target_motion.apply(b,.25,dict(s,flow_valid=False))
    assert a==b and report['target_velocity_valid']


def test_flow_loss_command_model_estimates_moving_target_despite_ekf_jump(c):
    c['mode']='MARKER_STOP_TEST';p=PredictionGuidance(c)
    for i in range(21):
        t=i*.05;s=dict(state(t,.65),x=1000.*i,vx=40.,flow_valid=False,control_time=t,yaw=0.)
        # Synthetic aircraft moves at commanded .4; target at .2. EKF XY is deliberately unusable.
        p.advance(t,s,dict(vx=.4,vy=0.))
        p.observe(observed(t,[1.5-.2*t,0.,.35],fid=i),s)
    assert p.target_motion.at(1.)==pytest.approx([.2,0.])
    out=dict(vx=.4,vy=0.);report=p.target_motion.apply(out,1.,s)
    assert out['vx']==pytest.approx(.6)
    assert report['target_velocity_source']=='command_model_not_measured'
    before=p.relative_world[0]
    p.advance(1.1,dict(s,stamp=1.1),dict(vx=.4,vy=0.))
    assert p.relative_world[0]==pytest.approx(before-.02)


def test_marker_stop_flow_loss_does_not_lower_xy_command(c):
    from crazyflie_aruco_drop_test.safety_guard import constrain_flow_command
    c['mode']='MARKER_STOP_TEST'
    cmd=dict(action='hover',vx=.7,vy=.1,yaw_rate=.3,height=.65)
    assert constrain_flow_command(c,dict(state(0.),flow_valid=False),cmd)==cmd
