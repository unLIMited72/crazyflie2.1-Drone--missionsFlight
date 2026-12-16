import math
from pathlib import Path
import yaml
import pytest
from crazyflie_aruco_drop_test.visual_alignment import VisualAlignment,wrap
from crazyflie_aruco_drop_test.approach_controller import command
from crazyflie_aruco_drop_test.experiment_fsm import ExperimentFSM
from crazyflie_aruco_drop_test.marker_tracker import MarkerTracker
from test_experiment import observation,state,tof_sequence

@pytest.fixture
def cfg():
    c=yaml.safe_load((Path(__file__).parents[1]/'config/test_params.yaml').read_text())
    c.update(mode='MARKER_STOP_TEST',camera_K=[[92.7,0,80],[0,92.7,80],[0,0,1]])
    return c

def detection(t,i,x=0.,yaw=0.,depth=1.):
    d=observation(t,i);d.update(error=[x,0.],yaw_error_rad=yaw,depth_m=depth,
        position_body_m=[depth, -x*depth*80/92.7,0.],normal_camera=[-math.sin(yaw),0.,math.cos(yaw)])
    return d

@pytest.mark.parametrize('depth',[.39,.55,1.,2.])
@pytest.mark.parametrize('lateral',[.09,.10,-.10,.20,-.20,.60])
def test_metric_deadband_with_simultaneous_forward(cfg,depth,lateral):
    d=detection(0,1,yaw=.3,depth=depth);d['position_body_m'][1]=lateral
    cmd=command(cfg,d,1.,.05)
    assert cmd['vx']>0 and cmd['yaw_rate']>0
    if abs(lateral)<=.1:assert cmd['vy']==0
    else:assert cmd['vy']*lateral>0
    assert cmd['height']==1.


def test_no_alignment_dwell_and_stale_frames_cannot_drive(cfg):
    a=VisualAlignment(cfg);d=detection(0.,1,x=.5,yaw=.3)
    a.update(0.,d,0.)
    assert a.ready
    out=a.constrain(dict(vx=.3,vy=-.1,yaw_rate=.3),.05)
    assert out['vx']==pytest.approx(.015) and out['vy']==-.1 and out['yaw_rate']==.3
    a.update(.2,d,0.)
    assert not a.ready
    assert a.constrain(dict(vx=.3,vy=-.1,yaw_rate=.3),.05)==dict(vx=0.,vy=0.,yaw_rate=0.)


def test_world_normal_filter_ignores_one_pnp_outlier_without_yaw_gate(cfg):
    a=VisualAlignment(cfg)
    for i in range(10):a.update(i*.05,detection(i*.05,i),0.)
    d=a.update(.5,detection(.5,10,yaw=.7),0.)
    assert abs(d['yaw_error_rad'])<.05 and a.ready
    d=a.update(.55,detection(.55,11,yaw=-.1),.1)
    assert d['yaw_error_rad']==pytest.approx(-.1,abs=.01)


def test_yaw_filter_wraparound(cfg):
    a=VisualAlignment(cfg)
    a.update(0.,detection(0.,0,yaw=.01),math.pi-.005)
    d=a.update(.05,detection(.05,1,yaw=.01),-math.pi+.005)
    assert abs(d['yaw_error_rad'])<.03


def test_marker_loss_holds_and_fresh_reacquisition_can_advance(cfg):
    a=VisualAlignment(cfg)
    for i in range(10):a.update(i*.05,detection(i*.05,i),0.)
    assert a.ready
    a.update(.8,None,0.)
    assert a.constrain(dict(vx=.3,vy=-.1,yaw_rate=.2),.05)==dict(vx=0.,vy=0.,yaw_rate=0.)
    a.update(.9,detection(.9,20),0.)
    assert a.ready


def test_fsm_lost_marker_continues_from_observed_anchor(cfg):
    f=ExperimentFSM(cfg,lambda *a:None);f.started=0.;f.entered=0.;f.state='MARKER_APPROACH'
    f.airborne=True;f.height=1.;f.takeoff_local_target=1.;f.ground=.04
    t=MarkerTracker(cfg)
    for i in range(10):
        now=.1+i*.05;t.update(detection(now,i));s=state(now,1.)
        out=f.step(now,s,t,.05);f.last_sent_command=out
    assert out['vx']>0
    out=f.step(1.,state(1.,1.),t,.05)
    assert f.state=='MARKER_LOST' and out['vx']>0
    assert f.alignment.status['reason']=='predicted_alignment_advance'
    assert f.predictor.frame_id==9


def test_tof_stop_wins_while_alignment_is_bad_or_visual_lost(cfg):
    f,t,_=tof_sequence(cfg)
    t.update(detection(.2,99,x=.6,yaw=.8))
    assert f.step(.2,dict(state(.2,1.),tof=.75),t,.05)=={'action':'tof_stop'}
    f,t,_=tof_sequence(cfg);t=MarkerTracker(cfg);f.state='MARKER_LOST'
    assert f.step(.2,dict(state(.2,1.),tof=.75),t,.05)=={'action':'tof_stop'}


def test_planar_ideal_motion_corrects_while_advancing(cfg):
    # Ideal kinematics only: exercises error signs, yaw compensation and gate;
    # it does not model radio/camera latency, thrust or ground effect.
    a=VisualAlignment(cfg);x,y,yaw=2.,-.6,.3;first_forward=None
    for i in range(1200):
        t=i*.05;bx=math.cos(yaw)*x+math.sin(yaw)*y;by=-math.sin(yaw)*x+math.cos(yaw)*y
        error=-92.7*by/bx/80
        d=detection(t,i,error,-yaw,bx)
        filtered=a.update(t,d,yaw);out=a.constrain(command(cfg,filtered,1.,.05),.05)
        if out['vx']>0 and first_forward is None:
            first_forward=t
            assert abs(error)>.1 # advance begins while correcting
        x-=(math.cos(yaw)*out['vx']-math.sin(yaw)*out['vy'])*.05
        y-=(math.sin(yaw)*out['vx']+math.cos(yaw)*out['vy'])*.05
        yaw=wrap(yaw+out['yaw_rate']*.05)
        if x<.55:break
    assert first_forward is not None and x<.55
    assert abs(y)<.13 and abs(yaw)<math.radians(10)


def test_visual_alignment_gains_and_caps_doubled_only_in_marker_mode(cfg):
    from copy import deepcopy
    old=deepcopy(cfg);old['alignment_speed_scale']=1.
    for x,yaw in [(.2,.1),(2.,2.)]:
        d=detection(0.,0,x=x,yaw=yaw)
        before=command(old,d,1.,.05);after=command(cfg,d,1.,.05)
        assert after['vy']==pytest.approx(2*before['vy'])
        assert after['yaw_rate']==pytest.approx(2*before['yaw_rate'])
        assert after['height']==before['height'] and after['vx']==before['vx']
    cfg['mode']=old['mode']='DRY_RUN'
    assert command(cfg,d,1.,.05)==command(old,d,1.,.05)


def test_yaw_does_not_gate_forward_even_outside_old_tolerance(cfg):
    a=VisualAlignment(cfg);d=detection(0.,0,yaw=.6)
    d['position_body_m']=[1.,.05,0.]
    filtered=a.update(0.,d,0.)
    out=a.constrain(command(cfg,filtered,1.,.02),.02)
    assert out['vx']>0 and out['yaw_rate']>0 and out['vy']==0


def test_missing_metric_pose_blocks_forward(cfg):
    d=detection(0.,0);d['position_body_m']=[float('nan'),0.,0.]
    a=VisualAlignment(cfg);filtered=a.update(0.,d,0.)
    out=a.constrain(command(cfg,filtered,1.,.02),.02)
    assert out['vx']==out['vy']==out['yaw_rate']==0
