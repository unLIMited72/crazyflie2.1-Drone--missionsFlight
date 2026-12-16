"""Host-paced raw PWM cutoff. Radio loss can leave overrides active on stock firmware."""
import math
import threading
import time


def ratio_at(elapsed,duration=.5):
    u=max(0.,min(1.,elapsed/duration))
    return max(0.,.5*(1.-math.log1p(9.*u)/math.log(10.)))


def write_confirmed(cf,name,value,timeout=.1):
    """Wait for parameter echo, not motor-output confirmation; one write at a time."""
    group,key=name.split('.');done=threading.Event()
    def updated(full_name,received):
        if full_name==name and int(received)==value:done.set()
    cf.param.add_update_callback(group=group,name=key,cb=updated)
    try:
        cf.param.set_value(name,str(value))
        if not done.wait(timeout):raise TimeoutError('parameter echo timeout: '+name)
    finally:cf.param.remove_update_callback(group=group,name=key,cb=updated)


def run_ramp(write,initial,event,clock=time.monotonic,sleep=time.sleep):
    # Preload while override is OFF, then activate once all four values are echoed.
    for i,value in enumerate(initial,1):write('motorPowerSet.m'+str(i),int(value*.5))
    write('motorPowerSet.enable',1)
    start=clock();last=[int(v*.5) for v in initial]
    event('MOTOR_RAMP_STARTED',dict(initial_pwm=list(initial),duration_s=.5,initial_fraction=.5,atomic=False))
    while clock()-start<.5:
        sleep(min(.02,max(0.,.5-(clock()-start))))
        for i,value in enumerate(initial):
            # Recompute after each echo so slow radio does not replay a backlog.
            target=min(last[i],int(value*ratio_at(clock()-start)))
            if target!=last[i]:write('motorPowerSet.m'+str(i+1),target);last[i]=target
    for i in range(4):
        if last[i]!=0:write('motorPowerSet.m'+str(i+1),0)
    event('MOTOR_RAMP_ZERO_WRITTEN',dict(elapsed_s=clock()-start,motor_output_confirmed=False))
