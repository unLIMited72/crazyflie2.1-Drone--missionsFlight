"""One radio owner for A-H logs and optional hover commands. No takeoff/reset."""
import math
import time


def fields(group, names, kind='float'):
    return [(group+'.'+n, kind) for n in names.split()]


BLOCKS = [
    ('A',50,fields('stateEstimate','x y z vx vy vz')),
    ('B',50,fields('stateEstimate','qx qy qz qw')),
    ('C',50,fields('gyro','x y z')+fields('kalman','statePX statePY statePZ')),
    ('D',100,fields('motion','deltaX deltaY','int16_t')+fields('motion','squal outlierCount','uint8_t')+
     fields('ddHealth','flowHealth flowReadCnt flowRejectCnt flowProcCnt','uint32_t')),
    ('E',100,fields('range','zrange','uint16_t')+fields('ddHealth','tofHealth tofProcCnt','uint32_t')),
    ('F',100,fields('kalman','varX varY varZ')+fields('ddHealth','ekfBounds estimator','uint8_t')+
     fields('ddHealth','ekfResetCnt','uint32_t')),
    ('G',200,fields('pm','vbat')+fields('pm','batteryLevel','uint8_t')+fields('pm','state','int8_t')+
     fields('supervisor','info','uint16_t')+fields('ddSafety','flags','uint8_t')),
    ('H',200,fields('ddHealth','uptimeMs','uint32_t')+fields('estimator','rtApnd rtRej'))]


class Radio:
    def __init__(self, uri, on_row, reset_before_logging=False, log_periods=None, motor_power_log=False):
        import importlib.util
        if importlib.util.find_spec('cflib') is None:
            # Reuse the existing radio environment without replacing system numpy/OpenCV.
            import sys
            from pathlib import Path
            import os
            site=Path(os.environ.get('CFLIB_SITE_PACKAGES',''))
            if os.environ.get('CFLIB_SITE_PACKAGES') and site.is_dir():
                sys.path.append(str(site))
        import cflib.crtp
        from cflib.crazyflie import Crazyflie
        from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
        from cflib.crazyflie.log import LogConfig
        cflib.crtp.init_drivers()
        self.cf = Crazyflie()
        self.link = SyncCrazyflie(uri, cf=self.cf)
        self.logs = []
        self.on_row = on_row
        self.cf.connection_lost.add_callback(lambda *args: on_row(dict(event='connection_lost',host_monotonic_ns=time.monotonic_ns())))
        self.last_quality_time=-math.inf
        quality=getattr(self.cf,'link_quality_updated',None)
        if quality is not None:quality.add_callback(self.link_quality)
        self.link.open_link()
        try:
            toc = {g+'.'+n:e.ctype for g,items in self.cf.log.toc.toc.items() for n,e in items.items()}
            blocks=list(BLOCKS)
            if motor_power_log:
                required={'enable','m1','m2','m3','m4'}
                if not required.issubset(self.cf.param.toc.toc.get('motorPowerSet',{})):
                    raise ValueError('motorPowerSet parameters missing; cannot use host ramp')
                # Before flight, wait for initialization and verify overrides are OFF.
                if int(self.cf.param.get_value('motorPowerSet.enable',timeout=5))!=0:
                    raise ValueError('motorPowerSet override already active; flight refused')
                blocks.append(('I',20,fields('motor','m1 m2 m3 m4','uint16_t')))
            for block, period, variables in blocks:
                for name, kind in variables:
                    if toc.get(name) != kind:
                        raise ValueError(f'required telemetry TOC mismatch: {name} expected {kind}')
                log = LogConfig(block, (log_periods or {}).get(block,period))
                for name, kind in variables:
                    log.add_variable(name, kind)
                self.cf.log.add_config(log)
                log.data_received_cb.add_callback(self.received)
                log.error_cb.add_callback(lambda *args: on_row(dict(event='log_error')))
                self.logs.append(log)
            if reset_before_logging:
                self.reset_position_estimator()
            import uuid
            on_row(dict(event='configuration', session_id=str(uuid.uuid4())))
            for log in self.logs:
                log.start()
        except BaseException:
            self.close()
            raise

    def link_quality(self, value):
        if not isinstance(value,(int,float)) or not math.isfinite(value):return
        now=time.monotonic()
        if now-self.last_quality_time>=1.:
            self.last_quality_time=now
            self.on_row(dict(event='radio_link_quality',value=float(value),host_monotonic_ns=time.monotonic_ns()))

    def reset_position_estimator(self):
        # Same sequence as cflib MotionCommander._reset_position_estimator.
        # Run before starting logs/host registration, never during flight.
        self.cf.param.set_value('kalman.resetEstimation','1')
        time.sleep(.1)
        self.cf.param.set_value('kalman.resetEstimation','0')
        time.sleep(2.)

    def received(self, stamp, data, config):
        self.on_row(dict(event='sample', block=config.name, data=data, accepted=True,
                         firmware_timestamp_ms24=stamp, host_monotonic_ns=time.monotonic_ns()))

    def send(self, command, now):
        if (not command['valid'] or not command['stamp'] <= now < command['valid_until']
                or command['height'] is None):
            raise ValueError('invalid/expired setpoint: transmission refused')
        values = [command[k] for k in ('vx','vy','height','yaw_rate')]
        if not all(math.isfinite(v) for v in values):
            raise ValueError('nonfinite setpoint')
        # cflib hover: vx/vy body m/s, yawrate deg/s, Z local m.
        if command.get('mode')=='level_height':
            if any(abs(command[k])>1e-9 for k in ('vx','vy','yaw_rate')):
                raise ValueError('level-height mode requires zero XY/yaw commands')
            self.cf.commander.send_zdistance_setpoint(0.,0.,0.,command['height'])
            return
        self.cf.commander.send_hover_setpoint(command['vx'], command['vy'],
                                             math.degrees(command['yaw_rate']), command['height'])

    def arm(self, enabled):
        supervisor = getattr(self.cf, 'supervisor', None)
        if supervisor is None:
            supervisor = self.cf.platform
        supervisor.send_arming_request(enabled)

    def stop_on_ground(self):
        self.cf.commander.send_stop_setpoint()
        self.arm(False)

    def close(self):
        for log in self.logs:
            try:
                log.stop()
            except Exception:
                pass
        self.link.close_link()
