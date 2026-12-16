import threading
from types import SimpleNamespace as N
import pytest
from test_experiment import c,state,tof_sequence
from crazyflie_aruco_drop_test.motor_power_ramp import ratio_at,run_ramp,write_confirmed
from crazyflie_aruco_drop_test.motor_stop_interface import MotorStopInterface
from crazyflie_aruco_drop_test.radio_bridge import RadioBridge


def test_curve_half_monotonic_zero():
    values=[ratio_at(i*.005) for i in range(102)]
    assert values[0]==.5 and values[100]==values[101]==0
    assert all(a>=b for a,b in zip(values,values[1:]))
    assert values[0]-values[10]>values[80]-values[90]

@pytest.mark.parametrize('latency',[0.,.003,.04])
def test_timed_ramp_half_each_motor_no_backlog(latency):
    now=[0.];calls=[];initial=[40000,42000,38000,39000]
    def sleep(dt):now[0]+=dt
    def write(name,value):calls.append((now[0],name,value));now[0]+=latency
    run_ramp(write,initial,lambda *a:None,clock=lambda:now[0],sleep=sleep)
    assert [v for _,_,v in calls[:4]]==[20000,21000,19000,19500]
    assert calls[4][1:] == ('motorPowerSet.enable',1)
    for i in range(4):
        values=[v for _,n,v in calls if n=='motorPowerSet.m'+str(i+1)]
        assert values[-1]==0 and all(a>=b for a,b in zip(values,values[1:]))
    assert now[0]>=.5

@pytest.mark.parametrize('failure',[False,True])
def test_stop_sequence_includes_ramp_and_always_cleanup(c,failure):
    c.update(landing_backend='host_pwm',motor_power_ramp_enabled=True);f,t,_=tof_sequence(c);s=state(.2,1.);s['tof']=.75
    f.check_tof_trigger(.2,s,t);calls=[]
    def ramp():
        calls.append('ramp')
        if failure:raise KeyboardInterrupt()
    r=N(send=lambda cmd,*a:calls.append(cmd['mode']),motor_power_ramp=ramp,stop=lambda:calls.append('stop'))
    stop=MotorStopInterface(c,lambda *a:None,sleep=lambda *a:None)
    def execute():stop.execute(r,s,.2,f.approved_at,tof_triggered_at=f.tof_triggered_at,stop_height=1.)
    if failure:
        with pytest.raises(KeyboardInterrupt):execute()
    else:execute()
    assert calls==['tof_stop_pulse']*c['tof_stop_pulse_count']+['level_height','ramp','stop']

@pytest.mark.parametrize('failure',[None,'m2','interrupt','stop'])
def test_cleanup_attempts_stop_disarm_and_release(monkeypatch,failure):
    calls=[]
    def write(cf,name,value):
        calls.append(name)
        if name.endswith('.m2') and failure=='m2':raise TimeoutError()
        if name.endswith('.m2') and failure=='interrupt':raise KeyboardInterrupt()
    def stop():
        calls.append('stop')
        if failure=='stop':raise OSError()
    monkeypatch.setattr('crazyflie_aruco_drop_test.radio_bridge.write_confirmed',write)
    r=RadioBridge.__new__(RadioBridge);r.seq=0;r.ramp_override_attempted=True
    r.log=N(event=lambda *a:None,log=lambda *a:None)
    r.transport=N(cf=N(commander=N(send_stop_setpoint=stop)),arm=lambda v:calls.append('disarm'))
    if failure in ('interrupt','stop'):
        with pytest.raises(KeyboardInterrupt if failure=='interrupt' else OSError):r.stop()
    else:r.stop()
    assert calls[-3:]==['stop','disarm','motorPowerSet.enable']


def test_stale_motor_sample_skips_override():
    r=RadioBridge.__new__(RadioBridge);r.lock=threading.Lock();r.times={};r.data={};r.connected=True
    calls=[];r.log=N(event=lambda *a:calls.append(a))
    r.motor_power_ramp()
    assert calls[0][0]=='MOTOR_RAMP_SKIPPED'
    assert not getattr(r,'ramp_override_attempted',False)
    assert not r.motor_ramp_completed

@pytest.mark.parametrize('echo',[True,False])
def test_echo_required_and_callback_removed(echo):
    callbacks=[]
    param=N(add_update_callback=lambda **k:callbacks.append(k['cb']),remove_update_callback=lambda **k:callbacks.remove(k['cb']))
    param.set_value=lambda name,value:callbacks[0](name,value) if echo else None
    cf=N(param=param)
    if echo:write_confirmed(cf,'motorPowerSet.m1',20000,timeout=.001)
    else:
        with pytest.raises(TimeoutError):write_confirmed(cf,'motorPowerSet.m1',20000,timeout=.001)
    assert not callbacks


def test_bridge_uses_fresh_individual_motor_outputs(monkeypatch):
    calls=[];r=RadioBridge.__new__(RadioBridge)
    r.lock=threading.Lock();r.times={'I':10.};r.connected=True;r.stopped=False
    r.data={'motor.m'+str(i):30000+i*1000 for i in range(1,5)}
    r.transport=N(cf=object());r.log=N(event=lambda *a:None)
    monkeypatch.setattr('crazyflie_aruco_drop_test.radio_bridge.time.monotonic',lambda:10.01)
    monkeypatch.setattr('crazyflie_aruco_drop_test.radio_bridge.run_ramp',lambda write,initial,event:calls.append(initial))
    r.motor_power_ramp()
    assert calls==[[31000,32000,33000,34000]]
    assert r.stopped and r.ramp_override_attempted and r.motor_ramp_completed


def test_failed_forward_sequence_never_enables_ramp(c):
    c.update(landing_backend='host_pwm',motor_power_ramp_enabled=True);f,t,_=tof_sequence(c);s=state(.2,1.);s['tof']=.75
    f.check_tof_trigger(.2,s,t);calls=[]
    def send(*a):raise OSError()
    radio=N(send=send,motor_power_ramp=lambda:calls.append('ramp'),stop=lambda:calls.append('stop'))
    MotorStopInterface(c,lambda *a:None,sleep=lambda *a:None).execute(radio,s,.2,f.approved_at,tof_triggered_at=f.tof_triggered_at,stop_height=1.)
    assert calls==['stop']
