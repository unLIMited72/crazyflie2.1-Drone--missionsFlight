"""Per-block samples; snapshots never assert simultaneous sensor acquisition."""
from dataclasses import dataclass, field
import math
import uuid
from dd_telemetry_health import normalize, world_to_body, sensor_health, supervisor_flags, counter_delta

@dataclass
class TelemetrySnapshot:
    host_receive_time_ns: int
    session_id: str
    boot_id: object = None  # Firmware has no reliable boot identifier.
    values: dict = field(default_factory=dict)
    source_timestamp_by_block: dict = field(default_factory=dict)
    valid_by_block: dict = field(default_factory=dict)
    age_by_block: dict = field(default_factory=dict)
    diagnostics: dict = field(default_factory=dict)

class Store:
    def __init__(self, blocks):
        self.blocks = {b.name:b for b in blocks}
        self.samples = {}
        self.last_timestamp = {}
        self.unwrapped = {}
        self.stats = {b.name:dict(duplicates=0, reordered=0, estimated_missing=0) for b in blocks}
        self.session = str(uuid.uuid4())
        self.connected = False
        self.last_reset = self.last_uptime = None
        self.reset_events = self.reboot_suspicions = 0

    def ingest(self, name, timestamp, data, now):
        timestamp &= 0xffffff
        old = self.last_timestamp.get(name)
        if old is not None:
            delta = counter_delta(timestamp, old, 24)
            if delta == 0:
                self.stats[name]['duplicates'] += 1
                return False
            if delta > 0x800000:
                # Ambiguous reboot/reordering; never silently mix epochs.
                self.stats[name]['reordered'] += 1
                if name != 'H': return False
        uptime = data.get('ddHealth.uptimeMs')
        if uptime is not None and self.last_uptime is not None:
            d = counter_delta(uptime, self.last_uptime)
            if d > 0x80000000:
                self.reboot_suspicions += 1
                self.session = str(uuid.uuid4())
                self.samples.clear(); self.last_timestamp.clear(); self.unwrapped.clear()
                self.last_reset = None
                old = None
        if old is not None and counter_delta(timestamp, old, 24) > 0x800000:
            return False
        if uptime is not None: self.last_uptime = uptime
        reset = data.get('ddHealth.ekfResetCnt')
        if reset is not None:
            if self.last_reset is not None and reset != self.last_reset:
                self.reset_events += counter_delta(reset, self.last_reset)
                # Invalidate all state collected before observing reset.
                for k in ('A','B','C','I','J','K','L','M','N'): self.samples.pop(k, None)
            self.last_reset = reset
        if old is not None and counter_delta(timestamp, old, 24) < 0x800000:
            delta = counter_delta(timestamp, old, 24)
            self.stats[name]['estimated_missing'] += max(0, round(delta/self.blocks[name].period_ms)-1)
        self.unwrapped[name] = timestamp if old is None else self.unwrapped[name] + counter_delta(timestamp, old, 24)
        self.last_timestamp[name] = timestamp
        self.samples[name] = (timestamp, now, dict(data))
        return True

    def snapshot(self, now):
        out = TelemetrySnapshot(now, self.session)
        raw = {}
        for name,b in self.blocks.items():
            sample = self.samples.get(name)
            age = None if sample is None else (now-sample[1])/1e6
            out.age_by_block[name] = age
            out.valid_by_block[name] = bool(self.connected and age is not None and age <= 3*b.period_ms)
            if sample:
                out.source_timestamp_by_block[name] = {'firmware_log_ms24':sample[0], 'firmware_log_unwrapped_ms':self.unwrapped[name], 'host_monotonic_ns':sample[1]}
                raw.update(sample[2])
        def vector(prefix, keys):
            a = [raw.get(prefix+'.'+k) for k in keys.split()]
            return tuple(a) if all(v is not None and math.isfinite(v) for v in a) else None
        v = out.values
        v['position_world_m'] = vector('stateEstimate','x y z')
        v['velocity_world_mps'] = vector('stateEstimate','vx vy vz')
        v['kalman_velocity_body_mps'] = vector('kalman','statePX statePY statePZ')
        v['quaternion_xyzw'] = None
        q = vector('stateEstimate','qx qy qz qw')
        if q:
            try: v['quaternion_xyzw'] = normalize(q)
            except ValueError: pass
        v['velocity_body_mps'] = None
        if v['velocity_world_mps'] and v['quaternion_xyzw'] and all(out.valid_by_block.get(k) for k in ('A','B')):
            ta,tb = (self.samples[k][0] for k in ('A','B'))
            skew = min(counter_delta(ta,tb,24),counter_delta(tb,ta,24))
            if skew <= 50: v['velocity_body_mps'] = world_to_body(v['velocity_world_mps'],v['quaternion_xyzw'])
        gyro = vector('gyro','x y z')
        v['angular_velocity_body_radps'] = None if gyro is None else tuple(math.radians(x) for x in gyro)
        v['tof_range_m'] = raw.get('range.zrange')/1000 if 'range.zrange' in raw else None
        for sensor,block in (('flow','D'),('tof','E')):
            h = sensor_health(raw.get('ddHealth.'+sensor+'Health'), out.age_by_block.get(block) or 0)
            if not self.connected and h['state'] != 'UNAVAILABLE': h['state']='STALE'
            v[sensor+'_health'] = h
        for key,source in {'flow_dx':'motion.deltaX','flow_dy':'motion.deltaY','flow_squal':'motion.squal',
                           'battery_voltage':'pm.vbat','battery_level':'pm.batteryLevel','battery_state':'pm.state',
                           'ekf_reset_counter':'ddHealth.ekfResetCnt','ekf_bounds':'ddHealth.ekfBounds',
                           'estimator':'ddHealth.estimator'}.items(): v[key]=raw.get(source)
        safety = raw.get('ddSafety.flags')
        v['motors_allowed'] = None if safety is None else bool(safety & 1)
        v['emergency_stop'] = None if safety is None else bool(safety & 2)
        v['ekf_variance'] = vector('kalman','varX varY varZ')
        v['ekf_health'] = 'UNKNOWN' # Bounds/variance cannot establish overall estimator health.
        v['supervisor_state'] = supervisor_flags(raw.get('supervisor.info'))
        v['arm_state'] = None if v['supervisor_state'] is None else v['supervisor_state']['armed']
        # Optional diagnostic fields remain unavailable on old firmware or when off.
        def label(value, names):
            return names.get(value, 'UNAVAILABLE' if value is None else 'UNKNOWN')
        v['a4'] = {
            'tof_raw_m': raw.get('tofSurface.raw'),
            'tof_corrected_m': raw.get('tofSurface.corrected'),
            'raw_innovation_m': raw.get('tofSurface.innovation'),
            'corrected_innovation_m': raw.get('tofSurface.corrInnov'),
            'inferred_surface_height_m': raw.get('tofSurface.inferredH'),
            'surface': label(raw.get('tofSurface.surface'), {0:'GROUND',1:'TRANSITION',2:'PAD',3:'UNKNOWN'}),
            'model_eligible': raw.get('tofSurface.accepted'),
            'tof_update_completed': raw.get('tofSurface.updated'),
            'events': raw.get('tofSurface.events'),
            'execution': label(raw.get('tofSurface.run'),{0:'LEGACY',1:'SHADOW',2:'ACTIVE'}),
            'flow_mode': label(raw.get('ddFlowGuard.mode'),{0:'NORMAL',1:'ISOLATED'}),
            'isolated_age_ms': raw.get('ddFlowGuard.isolatedMs'),
            'last_flow_update_age_ms': None if raw.get('ddFlowGuard.updateAgeMs') == 0xffffffff else raw.get('ddFlowGuard.updateAgeMs'),
            'flow_guard_rejects': raw.get('ddFlowGuard.rejectCnt'),
            'recovery_count': raw.get('ddFlowGuard.recoverCnt'),
            'reason': raw.get('ddFlowGuard.reason'),
            'fresh_by_block': {b:out.valid_by_block.get(b,False) for b in ('I','J','K','L')},
        }
        v['readiness'] = {
            'availability': 'AVAILABLE' if 'ddReady.flags' in raw else 'UNAVAILABLE',
            'facts': {k:raw.get('ddReady.'+k) for k in
                      ('flags','ekfGen','relHeight','bootCount','groundAge','blocked','velVar','minHeight','hyst','policy')},
            'fresh_by_block': {b:out.valid_by_block.get(b,False) for b in ('M','N')},
        }
        v['raw'] = raw
        out.diagnostics = {'connected': self.connected, 'blocks':self.stats,
                           'reset_events':self.reset_events,'reboot_suspicions':self.reboot_suspicions}
        return out
