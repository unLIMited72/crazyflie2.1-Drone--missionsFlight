"""Minimal baseline-v2 transport adaptation, independent of M1 runtime/mission code."""
from collections import deque
import math
import threading
import time
from .radio_transport import Radio
from .motor_power_ramp import run_ramp,write_confirmed
from .safety_guard import telemetry_age_checks

class RadioBridge:
    def __init__(self,c,logger):
        self.ramp_override_attempted=False
        self.c=c; self.log=logger; self.lock=threading.Lock(); self.data={}; self.times={}; self.connected=False; self.seq=0; self.stopped=False
        self.tof_samples=deque(maxlen=64)
        self.transport=Radio(c['radio_uri'],self.receive,
            reset_before_logging=bool(c.get('enable_flight') and c['mode']!='BENCH_TEST' and c.get('reset_estimator_before_logging')),
            log_periods={'C':200,'D':100,'E':c['tof_log_period_ms'],'H':500},
            motor_power_log=bool(c.get('motor_power_ramp_enabled') and c['mode']=='MARKER_STOP_TEST'))
        self.connected=True
        self.firmware_landing=None
        if c.get('landing_backend')=='firmware_a' and c['mode']=='MARKER_STOP_TEST':
            from .firmware_landing import FirmwareLanding
            try:self.firmware_landing=FirmwareLanding(self.transport.cf,self.log.event)
            except BaseException:self.transport.close();raise
        cf=self.transport.cf
        toc={g+'.'+n:e.ctype for g,items in cf.log.toc.toc.items() for n,e in items.items()}
        self.log.event('CONNECTED',dict(log_toc=toc,param_toc={g:list(items) for g,items in cf.param.toc.toc.items()},live_firmware_identity_verified=False))
    def receive(self,row):
        self.log.log('telemetry_raw',row)
        with self.lock:
            if row['event']=='sample':
                if row['block']=='G':
                    stamp=row['host_monotonic_ns']/1e9;previous=self.times.get('G')
                    if previous is not None and stamp<=previous:return
                    tick=row.get('firmware_timestamp_ms24');old_tick=getattr(self,'battery_firmware_tick',None)
                    if tick is not None:
                        tick=int(tick)&0xffffff
                        if old_tick is not None and not 0<((tick-old_tick)&0xffffff)<0x800000:return
                        self.battery_firmware_tick=tick
                    if row['data']['pm.vbat']>self.c['min_battery_v']:self.battery_low_since=None
                    elif getattr(self,'battery_low_since',None) is None or previous is None or stamp-previous>1.:
                        self.battery_low_since=stamp
                self.data.update(row['data']); self.times[row['block']]=row['host_monotonic_ns']/1e9
                if row['block']=='E': self.tof_samples.append(dict(stamp=self.times['E'],range_m=row['data']['range.zrange']/1000))
            elif row['event']=='connection_lost': self.connected=False
    def snapshot(self,now,consume_tof=True):
        with self.lock:
            d=dict(self.data); times=dict(self.times); connected=self.connected
            since=getattr(self,'battery_low_since',None)
            samples=list(getattr(self,'tof_samples',[]))
            if consume_tof and hasattr(self,'tof_samples'): self.tof_samples.clear()
        def health(name,block):
            w=int(d.get(name,0)); age=(w&65535)/1000+now-times.get(block,-1e9)
            return bool(w&(1<<24) and w&(1<<25) and w&(1<<27) and not w&(1<<26) and (not telemetry_age_checks(self.c) or age<=self.c['slow_telemetry_timeout_s']))
        out=dict(battery_low_duration_s=0. if since is None else max(0.,times.get('G',since)-since),tof_samples=samples,connected=connected,block_times=times,block_ages_s={b:now-t for b,t in times.items()},telemetry_age_checks=telemetry_age_checks(self.c),stamp=times.get('A',0))
        for key in ('x','y','z','vx','vy','vz'): out[key]=d.get('stateEstimate.'+key,float('nan'))
        x,y,z,w=[d.get('stateEstimate.q'+k,float('nan')) for k in 'xyzw']
        out.update(roll=math.degrees(math.atan2(2*(w*x+y*z),1-2*(x*x+y*y))),pitch=math.degrees(math.asin(max(-1,min(1,2*(w*y-z*x))))),yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))
        norm=x*x+y*y+z*z+w*w
        if not math.isfinite(norm) or abs(norm-1)>.1: out['roll']=float('nan')
        info=int(d.get('supervisor.info',0))
        out.update(position_variances=[d.get('kalman.var'+axis,float('nan')) for axis in 'XYZ'],safety_flags=int(d.get('ddSafety.flags',0)),battery_state=d.get('pm.state'),tof=d.get('range.zrange',float('nan'))/1000,battery=d.get('pm.vbat',float('nan')),tof_valid=health('ddHealth.tofHealth','E'),flow_valid=health('ddHealth.flowHealth','D'),
                   estimator_valid=d.get('ddHealth.estimator')==2 and d.get('ddHealth.ekfBounds')==1 and not info&((1<<5)|(1<<6)|(1<<7)|(1<<11)),can_arm=bool(info&1),armed=bool(info&2),flying=bool(info&(1<<4)),motor_allowed=bool(int(d.get('ddSafety.flags',0))&1 and info&(1<<3)),supervisor_info=info,reset_count=d.get('ddHealth.ekfResetCnt'))
        return out
    def send(self,command,state):
        if self.stopped: raise RuntimeError('commands prohibited after motor stop')
        self.seq+=1; now=time.monotonic(); row=dict(sequence_id=self.seq,requested_at=now,source='experiment_fsm',state=state,**command)
        try:
            if command['action']=='arm': self.transport.arm(True)
            else: self.transport.send(dict(command,valid=True,stamp=now,valid_until=now+.1),now)
            row.update(api_returned_at=time.monotonic(),api_success=True,delivery_confirmed=False)
        except Exception as exc: row.update(api_success=False,error=repr(exc)); raise
        finally: self.log.log('commands',row)
    def motor_power_ramp(self):
        self.motor_ramp_completed=False
        now=time.monotonic()
        with self.lock:
            stamp=self.times.get('I',-math.inf)
            initial=[self.data.get('motor.m'+str(i)) for i in range(1,5)]
        if not self.connected or not 0<=now-stamp<=.1 or any(type(v) is not int or not 0<=v<=65535 for v in initial):
            self.log.event('MOTOR_RAMP_SKIPPED',dict(reason='fresh_motor_output_unavailable'))
            return
        self.stopped=True  # No further hover/attitude setpoints after entering the ramp.
        self.ramp_override_attempted=True
        def write(name,value):
            if not self.connected:raise ConnectionError('radio lost during motor ramp')
            write_confirmed(self.transport.cf,name,value)
            self.log.event('MOTOR_POWER_PARAMETER_ECHO',dict(name=name,value=value,motor_output_confirmed=False))
        try:
            run_ramp(write,initial,self.log.event)
            self.motor_ramp_completed=True
        except Exception as exc:
            self.log.event('MOTOR_RAMP_FAILED',dict(error=repr(exc),cleanup_required=True))

    def stop(self):
        self.stopped=True; row=dict(sequence_id=self.seq+1,action='stop_and_disarm',requested_at=time.monotonic())
        try:
            try:
                if getattr(self,'ramp_override_attempted',False):
                    for name in ['m1','m2','m3','m4']:
                        try:write_confirmed(self.transport.cf,'motorPowerSet.'+name,0)
                        except Exception as exc:self.log.event('MOTOR_OVERRIDE_CLEANUP_FAILED',dict(name=name,error=repr(exc)))
            finally:
                try:
                    try:self.transport.cf.commander.send_stop_setpoint()
                    finally:self.transport.arm(False)
                finally:
                    # Release override only after attempting STOP/disarm to avoid restoring hover thrust.
                    if getattr(self,'ramp_override_attempted',False):
                        try:write_confirmed(self.transport.cf,'motorPowerSet.enable',0)
                        except Exception as exc:self.log.event('MOTOR_OVERRIDE_CLEANUP_FAILED',dict(name='enable',error=repr(exc)))
            row.update(api_success=True,api_returned_at=time.monotonic(),delivery_confirmed=False)
        except Exception as exc: row.update(api_success=False,error=repr(exc)); raise
        finally: self.log.log('commands',row)
    def close(self):
        if getattr(self,'firmware_landing',None):self.firmware_landing.close()
        self.transport.close()
