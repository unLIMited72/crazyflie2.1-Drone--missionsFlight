import pytest
from test_experiment import c,state,tof_sequence
from crazyflie_aruco_drop_test.motor_stop_interface import MotorStopInterface
from crazyflie_aruco_drop_test.safety_guard import validate_config

@pytest.mark.parametrize('failure',[None]+[f'forward_{i}_{fault}' for i in range(1,4) for fault in ('send','wait','interrupt')]+['level_send','level_wait','level_interrupt'])
def test_three_forward_then_one_level_then_stop(c,failure):
    f,t,_=tof_sequence(c);s=state(.2,1.);s['tof']=.75
    assert f.step(.2,s,t,.05)=={'action':'tof_stop'}
    calls=[];stage='forward_1';forward_count=0
    class Radio:
        def send(self,command,phase):
            nonlocal stage,forward_count
            if command['mode']=='tof_stop_pulse':forward_count+=1
            assert command['mode'] in ('tof_stop_pulse','level_height') and 'pitch_up_deg' not in command
            stage='level' if command['mode']=='level_height' else 'forward_'+str(forward_count)
            calls.append((stage,command,phase))
            if failure==stage+'_send':raise OSError('failed send')
        def stop(self):calls.append(('stop',))
    def sleep(duration):
        calls.append(('wait',duration))
        if failure==stage+'_wait':raise RuntimeError('failed wait')
        if failure==stage+'_interrupt':raise KeyboardInterrupt()
    stopper=MotorStopInterface(c,lambda *a:None,sleep=sleep)
    def execute():stopper.execute(Radio(),s,.2,f.approved_at,tof_triggered_at=f.tof_triggered_at,stop_height=1.)
    if failure and failure.endswith('interrupt'):
        with pytest.raises(KeyboardInterrupt):execute()
    else:execute()
    assert calls[0]==('forward_1',dict(action='hover',mode='tof_stop_pulse',vx=1.,vy=0.,yaw_rate=0.,height=1.),'TOF_STOP_PULSE')
    assert calls[-1]==('stop',) and sum(x[0].startswith('forward_') for x in calls)==(int(failure.split('_')[1]) if failure and failure.startswith('forward_') else 3)
    if failure is None:
        assert [x[0] for x in calls]==['forward_1','wait','forward_2','wait','forward_3','wait','level','wait','stop']
        assert all(calls[i]==('wait',.05) for i in (1,3,5,7))
        assert calls[6]==('level',dict(action='hover',mode='level_height',vx=0.,vy=0.,yaw_rate=0.,height=1.),'TOF_STOP_LEVEL')
        assert calls[2][1]==calls[0][1]
    assert stopper.latched
    with pytest.raises(RuntimeError):execute()

@pytest.mark.parametrize('fault',['unapproved','invalid_height','stale','motor_disabled','tilted','disabled'])
def test_pulse_does_not_delay_stop_when_unavailable(c,fault):
    f,t,_=tof_sequence(c);s=state(.2,1.);s['tof']=.75;f.check_tof_trigger(.2,s,t)
    height=1.;calls=[]
    if fault=='unapproved':c['air_stop_launch_approved']=False
    if fault=='invalid_height':height=None
    if fault=='stale':s['stamp']=-10.
    if fault=='motor_disabled':s['motor_allowed']=False
    if fault=='tilted':s['roll']=30.
    if fault=='disabled':c['tof_stop_pulse_enabled']=False
    radio=type('Radio',(),dict(send=lambda *a:calls.append('pulse'),stop=lambda *a:calls.append('stop')))()
    stopper=MotorStopInterface(c,lambda *a:None,sleep=lambda *a:calls.append('wait'))
    if fault=='unapproved':
        with pytest.raises(ValueError):stopper.execute(radio,s,.2,f.approved_at,tof_triggered_at=f.tof_triggered_at,stop_height=height)
        assert calls==[]
    else:
        stopper.execute(radio,s,.2,f.approved_at,tof_triggered_at=f.tof_triggered_at,stop_height=height)
        assert calls==['stop']

@pytest.mark.parametrize('key,value',[('tof_stop_pulse_speed_mps',1.01),('tof_stop_pulse_duration_s',.11),('tof_stop_pulse_speed_mps',float('nan'))])
def test_pulse_config_limits(c,key,value):
    c[key]=value
    with pytest.raises(ValueError):validate_config(c)


@pytest.mark.parametrize('key,value',[('alignment_speed_scale',2.6),('tof_stop_pulse_count',0),('tof_stop_pulse_count',5),('tof_stop_pulse_count',2.5),('tof_log_period_ms',25),('alignment_correction_forward_fraction',0.)])
def test_continuous_approach_and_fast_tof_config(c,key,value):
    c[key]=value
    with pytest.raises(ValueError):validate_config(c)


def test_level_command_transmits_zero_roll_pitch_and_existing_height(c):
    from types import SimpleNamespace
    from crazyflie_aruco_drop_test.radio_transport import Radio
    calls=[];r=Radio.__new__(Radio)
    r.cf=SimpleNamespace(commander=SimpleNamespace(send_zdistance_setpoint=lambda *a:calls.append(a)))
    cmd=dict(valid=True,stamp=1.,valid_until=1.1,action='hover',mode='level_height',vx=0.,vy=0.,yaw_rate=0.,height=.475)
    r.send(cmd,1.01)
    assert calls==[(0.,0.,0.,.475)]
    cmd['vx']=1.
    with pytest.raises(ValueError):r.send(cmd,1.02)
    assert len(calls)==1


@pytest.mark.parametrize('duration',[0.,.051,float('nan')])
def test_level_duration_bounds(c,duration):
    c['tof_stop_level_duration_s']=duration
    with pytest.raises(ValueError):validate_config(c)
