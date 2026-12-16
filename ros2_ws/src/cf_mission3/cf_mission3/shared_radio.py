"""Reuse existing telemetry/stop implementation without opening a second radio."""
from collections import deque
import threading
from crazyflie_aruco_drop_test.radio_bridge import RadioBridge


def adapter(config,event,transport=None):
    class Logger:
        def event(self,name,data):event(name,data)
        def log(self,name,data):
            if name!='telemetry_raw':event(name,data)
    obj=RadioBridge.__new__(RadioBridge)
    obj.c=config;obj.log=Logger();obj.lock=threading.Lock();obj.data={};obj.times={}
    obj.connected=True;obj.seq=0;obj.stopped=False;obj.tof_samples=deque(maxlen=128)
    obj.ramp_override_attempted=False;obj.transport=transport
    return obj


def terminal_result(radio):
    backend=radio.c['landing_backend']
    done=bool(radio.firmware_landing.completed if backend=='firmware_a' else getattr(radio,'motor_ramp_completed',False))
    error=None if done else backend+' sequence did not complete'
    return dict(landing_backend=backend,landing_done=done,landing_error=error,
                landing_a_done=done if backend=='firmware_a' else False,
                landing_a_error=error if backend=='firmware_a' else None,
                delivery_confirmed=False)
