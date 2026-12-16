import math
import numpy as np
import pytest
from test_experiment import c,state,observation
from crazyflie_aruco_drop_test.prediction_guidance import PredictionGuidance,rotation
from crazyflie_aruco_drop_test.pad_observation import body_rotation
from crazyflie_aruco_drop_test.marker_tracker import MarkerTracker
from crazyflie_aruco_drop_test.experiment_fsm import ExperimentFSM


def flight_setup(c):
    c.update(mode='MARKER_STOP_TEST',tof_jump_stop_enabled=True,air_stop_launch_approved=True)
    f=ExperimentFSM(c,lambda *a:None);f.started=0.;f.entered=0.;f.state='MARKER_APPROACH'
    f.height=.7;f.takeoff_local_target=.7;f.ground=.04;f.airborne=True
    return f,MarkerTracker(c)


def observed(t,pos,yaw=0.,fid=1):
    d=observation(t,fid);d.update(position_body_m=list(pos),normal_camera=[-math.sin(yaw),0.,math.cos(yaw)],yaw_error_rad=yaw)
    return d


def test_full_attitude_preserves_marker_geometry(c):
    p=PredictionGuidance(c);s=dict(state(0.,.7),roll=12.,pitch=-15.,yaw=.3)
    world=np.array([1.,.2,.3]);body=body_rotation(s).T@world
    p.observe(observed(0.,body),s)
    s2=dict(state(.1,.7),roll=-10.,pitch=5.,yaw=-.2)
    d,r=p.geometry(.1,s2)
    assert r['marker_horizontal_distance_m']==pytest.approx(math.hypot(1.,.2))
    assert r['marker_vertical_difference_m']==pytest.approx(.3)
    assert r['marker_slant_distance_m']==pytest.approx(np.linalg.norm(world))
    assert np.allclose(d['position_body_m'],body_rotation(s2).T@world)


def test_one_observation_then_predict_arms_by_slant_not_horizontal(c):
    f,t=flight_setup(c);t.update(observed(0.,[.6,0.,.3]))
    f.check_tof_trigger(0.,dict(state(0.,.7),tof=.7),t)
    assert f.tof_stop.armed_at is None
    # Measured flow velocity brings horizontal range to .40 while Z stays .30.
    f.check_tof_trigger(1.,dict(state(1.,.7),vx=.2,tof=.7),MarkerTracker(c))
    assert f.tof_stop.armed_source=='predicted_marker'
    assert f.tof_stop.armed_distance==pytest.approx(.5)
    assert f.tof_triggered_at is None
    assert f.step(1.02,dict(state(1.02,.7),vx=.2,tof=.62),MarkerTracker(c),.02)=={'action':'tof_stop'}


def test_short_horizontal_range_is_not_short_slant(c):
    f,t=flight_setup(c);t.update(observed(0.,[.5,0.,.3]))
    f.check_tof_trigger(0.,state(0.,.7),t)
    assert f.tof_stop.armed_at is None
    assert f.prediction_geometry['marker_slant_distance_m']>c['tof_marker_arm_distance_m']


def test_predicted_observation_cannot_create_or_refresh_real_anchor(c):
    p=PredictionGuidance(c);d=observed(0.,[1.,0.,.3]);d['predicted']=True
    p.observe(d,state(0.,.7));assert p.anchor is None
    d['predicted']=False;p.observe(d,state(0.,.7))
    projected,_=p.geometry(2.,state(2.,.7));projected.update(valid=True,frame_id=999,received=2.)
    p.observe(projected,state(2.,.7))
    assert p.frame_id==1 and p.observed_at==0.


def test_no_anchor_or_invalid_state_cannot_arm_by_prediction(c):
    f,t=flight_setup(c)
    assert not f.check_tof_trigger(0.,state(0.,.7),t)
    assert f.tof_stop.armed_at is None
    t.update(observed(.1,[.6,0.,.3]));f.check_tof_trigger(.1,state(.1,.7),t)
    assert not f.check_tof_trigger(1.1,dict(state(1.1,.7),vx=1.,estimator_valid=False),MarkerTracker(c))
    assert f.tof_stop.armed_at is None


def test_command_fallback_integrates_without_reusing_stale_pixels(c):
    p=PredictionGuidance(c);p.observe(observed(0.,[1.,.2,.3]),state(0.,.7))
    p.advance(1.,dict(state(1.,.7),flow_valid=False),dict(vx=.3,vy=.1))
    d,r=p.geometry(1.,state(1.,.7))
    assert d['position_body_m']==pytest.approx([.7,.1,.3])
    assert r['motion_source']=='command_model_not_measured'
    assert d['received']==0. and d['predicted'] and not d['valid']


def test_prediction_standoff_stops_forward_but_corrects_yaw_and_lateral(c):
    p=PredictionGuidance(c);c['mode']='MARKER_STOP_TEST'
    p.observe(observed(0.,[c['prediction_min_distance_m']-.01,.2,.3],yaw=.2),state(0.,.7))
    out,r=p.predict(1.,state(1.,.7),.7,.02)
    assert out['vx']==0 and out['vy']>0 and out['yaw_rate']>0 and out['height']==.7


@pytest.mark.parametrize('height',[.7,.5])
def test_single_frame_ideal_approach_reaches_tof_stop(c,height):
    f,t=flight_setup(c);f.height=height;f.takeoff_local_target=height
    target=np.array([2.,.25,1.]);position=np.array([0.,0.,height]);yaw=.2;velocity=np.zeros(3)
    saw_prediction=False;saw_advance=False
    for i in range(1500):
        now=i*.02;s=dict(state(now,float(position[2])),x=float(position[0]),y=float(position[1]),
            vx=float(velocity[0]),vy=float(velocity[1]),yaw=yaw,tof=height)
        relative=rotation(yaw).T@(target-position)
        if i==0:t.update(observed(now,relative,yaw=-yaw))
        if f.tof_stop.armed_at is not None and now-f.tof_stop.armed_at>=.04:s['tof']=height-.09
        out=f.step(now,s,t,.02)
        if out and out['action']=='tof_stop':break
        if out:
            assert out['height']==height
            saw_advance|=out['vx']>0
            saw_prediction|=f.alignment.status.get('reason')=='predicted_alignment_advance'
            velocity=rotation(yaw)@np.array([out['vx'],out['vy'],0.])
            position+=velocity*.02;yaw+=out['yaw_rate']*.02;f.last_sent_command=out
    else:pytest.fail('single-frame predicted approach did not reach stop')
    assert saw_prediction and saw_advance and f.tof_stop.armed_source=='predicted_marker'
    assert f.predictor.frame_id==1 and f.predictor.observed_at==0.
    assert abs(position[1]-target[1])<=.11 and abs(yaw)<math.radians(10)

@pytest.mark.parametrize('phase',['MARKER_APPROACH','MARKER_ALIGNMENT'])
def test_loss_during_navigation_keeps_forward_and_alignment(c,phase):
    f,t=flight_setup(c);f.state=phase
    t.update(observed(0.,[1.5,.2,.35],yaw=.2,fid=1))
    f.step(0.,state(0.,.7),t,.02)
    # Explicit missed frame, then a long gap; no new actual marker pose.
    missed=observed(.1,[1.5,.2,.35],fid=2);missed['valid']=False;t.update(missed)
    f.state=phase
    for now in (.1,1.,4.):
        out=f.step(now,state(now,.7),t,.02)
        assert out['vx']>0 and out['vy']>0 and out['yaw_rate']>0
        assert f.predictor.frame_id==1
    assert f.state=='MARKER_LOST'
    assert f.alignment.status['reason']=='predicted_alignment_advance'
