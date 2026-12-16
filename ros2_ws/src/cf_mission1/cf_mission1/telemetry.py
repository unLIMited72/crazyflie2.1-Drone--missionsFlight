"""Independent block freshness/epoch guard and continuous host dead reckoning."""
from collections import deque
from dataclasses import dataclass
import math
import numpy as np
from .geometry import vec, quat, rz

PERIODS = dict(A=.05, B=.05, C=.05, D=.1, E=.1, F=.1, G=.2, H=.2)


def health_ok(word, elapsed, max_age=.3):
    w = int(word)
    return (bool(w & (1 << 24)) and bool(w & (1 << 25))
            and bool(w & (1 << 27)) and not w & (1 << 26)
            and (w & 65535) / 1000. + elapsed <= max_age)


def decode_health(word,elapsed):
    w=int(word)
    return dict(last_sample_valid=bool(w&(1<<24)),ever_valid=bool(w&(1<<25)),
                api_error=bool(w&(1<<26)),ever_seen=bool(w&(1<<27)),
                sensor_status=(w>>16)&255,effective_age_s=(w&65535)/1000.+elapsed,
                ekf_fusion_confirmed=False)


@dataclass
class State:
    time: float
    odom: np.ndarray
    position: np.ndarray
    velocity: np.ndarray
    R_arena_body: np.ndarray
    ekf_z: float
    sigma: float
    epoch: int
    flow_valid: bool = False


class HostEstimator:
    """Velocity integration is NOT independent of the onboard EKF.

    odom never jumps from raw XYZ/reset. Arena correction is a separate offset.
    Reset, reboot and integration gaps latch invalid until explicit registration.
    """
    def __init__(self, cfg):
        self.cfg = cfg
        self.tof_degraded=False
        self.last_valid_tof=None
        self.tof_grace=cfg.get('tof_health_grace_s',0.)
        if type(self.tof_grace) not in (int,float) or not 0<=self.tof_grace<=.3:
            raise ValueError('ToF grace must be within 0..0.3s')
        if self.tof_grace and cfg.get('firmware_profile')!='baseline_v2':
            raise ValueError('ToF grace requires explicit baseline_v2 profile')
        from .link_recovery import settings
        self.link_policy=settings(cfg)
        self.link_pause_active=False
        self.delay_multiplier=cfg.get('telemetry_delay_multiplier',1.)
        if (type(self.delay_multiplier) not in (int,float) or
                not math.isfinite(self.delay_multiplier) or self.delay_multiplier<=0):
            raise ValueError('telemetry_delay_multiplier must be positive and finite')
        self.periods=dict(PERIODS)
        for block,ms in cfg.get('radio_log_period_ms',{}).items():
            if block not in PERIODS or type(ms) is not int or ms%10 or not 50<=ms<=1000:
                raise ValueError('invalid radio_log_period_ms')
            if block in ('A','B','E','F','G') and ms>int(PERIODS[block]*1000):
                raise ValueError('critical telemetry rate may not be reduced')
            self.periods[block]=ms/1000.
        self.blocks = {}
        self.battery_low_since=None
        hold=cfg.get('battery_low_hold_s',0.)
        if type(hold) not in (int,float) or not math.isfinite(hold) or hold<0:raise ValueError('invalid battery_low_hold_s')
        self.ground_samples=deque(maxlen=32)
        self.reset_count = None
        self.uptime = None
        self.session = None
        self.radio_quality = None
        self.connected = True
        self.epoch = 0
        self.fault = None
        self.odom = np.zeros(3)
        self.offset = vec(cfg['registration']['arena_start']).copy()
        self.R = rz(cfg['registration']['yaw'])
        self.sigma2 = cfg['initial_sigma_m'] ** 2
        self.last_integration = None
        self.previous_velocity = None
        self.history = deque(maxlen=100)
        self.last_state = None
        self.last_anchor = {}
        self.initial_heading_aligned=False
        self.vertical_only=False
        self.allow_ground_tof_invalid=False
        self._last_vertical=None
        self._vertical_z_origin=None
        self._vertical_odom_z=0.
        self.history_min_stamp=-math.inf

    def invalidate(self, reason):
        self.fault = reason
        self.epoch += 1
        self.history.clear()
        self.last_state = None
        self.last_integration = None
        self.previous_velocity = None

    def ingest(self, row):
        event = row.get('event')
        if event=='radio_link_quality':
            value=row.get('value');stamp=row.get('host_monotonic_ns')
            if type(value) in (int,float) and math.isfinite(value) and type(stamp) is int:
                self.radio_quality=dict(value=value,received_s=stamp/1e9)
            return
        if event == 'configuration':
            session = row.get('session_id')
            if self.session is not None and self.session != session:
                self.invalidate('radio_session_changed')
                self.blocks.clear()
            self.session = session
            self.connected = True
            return
        if event in ('connection_lost', 'log_error'):
            self.connected = False
            self.invalidate(event)
            return
        if event != 'sample' or not row.get('accepted', True):
            return
        b = row['block']
        if b not in PERIODS:
            return
        t = float(row['host_monotonic_ns']) / 1e9
        tick = int(row['firmware_timestamp_ms24']) & 0xffffff
        data = row['data']
        if not math.isfinite(t) or not all(isinstance(v, (float, int)) and math.isfinite(v)
                                         for v in data.values()):
            self.invalidate('nonfinite_telemetry')
            return
        old = self.blocks.get(b)
        if old:
            delta = (tick - old[1]) & 0xffffff
            if t <= old[0] or not 0 < delta < 0x800000:
                return  # duplicate/reordered samples do not refresh freshness
        if b == 'F':
            reset = int(data['ddHealth.ekfResetCnt'])
            if self.reset_count is not None and reset != self.reset_count:
                self.invalidate('ekf_reset_requires_registration')
                self.blocks.clear()
            self.reset_count = reset
        if b == 'H':
            uptime = int(data['ddHealth.uptimeMs'])
            if self.uptime is not None and ((uptime-self.uptime) & 0xffffffff) >= 0x80000000:
                self.invalidate('reboot_requires_registration')
                self.blocks.clear()
            self.uptime = uptime
        self.blocks[b] = (t, tick, data)
        if b=='G':
            low=data['pm.vbat']<=self.cfg['min_battery_v']
            if not low:self.battery_low_since=None
            elif self.battery_low_since is None or old is None or t-old[0]>1.:
                self.battery_low_since=t
        if b=='A':self.ground_samples.append((t,data['stateEstimate.z'],self.epoch))

    def battery_low(self):
        g=self.blocks.get('G')
        if g is None:return False
        hold=self.cfg.get('battery_low_hold_s',0.)
        if hold==0:return g[2]['pm.vbat']<self.cfg['min_battery_v']
        return self.battery_low_since is not None and g[0]-self.battery_low_since>=hold-1e-9

    def experimental_flag(self, name):
        experiment=self.cfg.get('experimental',{})
        return experiment.get('enabled') is True and experiment.get(name) is True

    def diagnostics(self, now):
        d=self.blocks.get('D');f=self.blocks.get('F')
        g=self.blocks.get('G');e=self.blocks.get('E');a=self.blocks.get('A')
        flow_valid=bool(d and 0 <= now-d[0] <= .3*self.delay_multiplier and
                        health_ok(d[2]['ddHealth.flowHealth'],now-d[0],.3*self.delay_multiplier))
        return dict(flow_valid=flow_valid,radio_link_quality=self.radio_quality,
                    telemetry_delay_multiplier=self.delay_multiplier,
                    telemetry_age_s={b:now-row[0] for b,row in self.blocks.items()},
                    telemetry_timeout_s={b:period*3*self.delay_multiplier for b,period in self.periods.items()},
                    battery_v=None if not g else g[2]['pm.vbat'],
                    battery_low_confirmed=self.battery_low(),battery_low_hold_s=self.cfg.get('battery_low_hold_s',0.),
                    battery_low_duration_s=0. if self.battery_low_since is None or g is None else g[0]-self.battery_low_since,
                    power_state=None if not g else g[2]['pm.state'],
                    supervisor_info=None if not g else int(g[2]['supervisor.info']),
                    safety_flags=None if not g else int(g[2]['ddSafety.flags']),
                    tof_range_m=None if not e else e[2]['range.zrange']/1000,
                    firmware_profile=self.cfg.get('firmware_profile','unspecified'),
                    tof_status=None if not e else decode_health(e[2]['ddHealth.tofHealth'],now-e[0]),
                    tof_degraded=self.tof_degraded,tof_health_grace_s=self.tof_grace,
                    tof_health=None if not e else int(e[2]['ddHealth.tofHealth']),
                    onboard_z=None if not a else a[2]['stateEstimate.z'],
                    flow_guard_enforced=not (self.vertical_only or self.experimental_flag('continue_without_valid_flow')),
                    xy_position_variance_guard_enforced=not (self.vertical_only or self.experimental_flag('xy_position_variance_diagnostic_only')),
                    ekf_position_variance=None if not f else {a:f[2]['kalman.var'+a] for a in 'XYZ'},
                    navigation_quality=('VERTICAL_ONLY_XY_UNOBSERVED' if self.vertical_only else
                        'FLOW_AIDED_UNVERIFIED' if flow_valid else 'DEGRADED_DEAD_RECKONING'),
                    initial_heading_aligned=self.initial_heading_aligned,
                    horizontal_velocity_used=not self.vertical_only,
                    ground_tof_exception=self.vertical_only and self.allow_ground_tof_invalid,
                    reported_velocity_local=None if 'A' not in self.blocks else
                    [self.blocks['A'][2]['stateEstimate.v'+a] for a in 'xyz'])

    def reason(self, now):
        self.tof_degraded=False
        if self.fault:
            return self.fault
        if not self.connected:
            return 'radio_disconnected'
        for b, period in self.periods.items():
            if b not in self.blocks or not 0 <= now-self.blocks[b][0] <= period*3*self.delay_multiplier:
                return 'stale_' + b
        d = lambda b: self.blocks[b][2]
        for b, field in [('D', 'flowHealth'), ('E', 'tofHealth')]:
            if field == 'flowHealth' and (self.vertical_only or self.experimental_flag('continue_without_valid_flow')):
                continue
            if field == 'tofHealth' and self.vertical_only and self.allow_ground_tof_invalid:
                continue
            word=int(d(b)['ddHealth.'+field])
            healthy=health_ok(word,now-self.blocks[b][0],.3*self.delay_multiplier)
            if field=='tofHealth' and healthy:self.last_valid_tof=self.blocks[b][0]-(word&65535)/1000.
            if not healthy:
                if (field=='tofHealth' and self.tof_grace and self.last_state is not None
                        and self.last_valid_tof is not None and 0<=now-self.last_valid_tof<=self.tof_grace
                        and int(d('G')['ddSafety.flags'])&1
                        and word&(1<<25) and word&(1<<27) and not word&(1<<26)):
                    self.tof_degraded=True
                    continue
                return 'invalid_' + field
        f, g = d('F'), d('G')
        if f['ddHealth.estimator'] != 2 or f['ddHealth.ekfBounds'] != 1:
            return 'estimator_not_ready'
        axes = 'Z' if self.vertical_only or self.experimental_flag('xy_position_variance_diagnostic_only') else 'XYZ'
        if any(f['kalman.var'+axis] < 0 for axis in 'XYZ') or any(not 0 <= f['kalman.var'+axis] <= self.cfg['max_ekf_variance'] for axis in axes):
            return 'ekf_variance_excessive'
        flags, supervisor = int(g['ddSafety.flags']), int(g['supervisor.info'])
        if flags & 2 or supervisor & ((1<<5)|(1<<6)|(1<<7)|(1<<11)):
            return 'supervisor_fault'
        if self.cfg.get('require_motor_permission', True) and (not flags & 1 or not supervisor & (1<<3)):
            return 'motors_not_allowed'
        if self.battery_low() or (g['pm.state']==4 or (g['pm.state']==3 and not self.cfg.get('battery_low_by_voltage',False))):
            return 'battery_low'
        a, b = self.blocks['A'], self.blocks['B']
        skew = abs(((a[1]-b[1]+0x800000) & 0xffffff)-0x800000)/1000
        if skew > .05*self.delay_multiplier or abs(a[0]-b[0]) > .075*self.delay_multiplier:
            return 'attitude_velocity_skew'
        try:
            quat([d('B')['stateEstimate.q'+axis] for axis in 'xyzw'])
        except ValueError:
            return 'invalid_attitude'
        return None

    def update(self, now):
        reason = self.reason(now)
        if reason:
            return None, reason
        a = self.blocks['A']
        if self.last_state is not None and a[0] == self.last_integration and self._last_vertical == self.vertical_only:
            return self.last_state, None
        if not self.initial_heading_aligned:
            if self.cfg['registration'].get('align_initial_body_forward',False):
                local_rotation=quat([self.blocks['B'][2]['stateEstimate.q'+axis] for axis in 'xyzw'])
                local_yaw=math.atan2(local_rotation[1,0],local_rotation[0,0])
                self.R=rz(self.cfg['registration']['yaw']-local_yaw)
            self.initial_heading_aligned=True
        v = self.R @ vec([a[2]['stateEstimate.v'+axis] for axis in 'xyz'])
        if self.vertical_only:
            v[:2]=0.  # Deliberately unknown XY, not a claim of zero actual drift.
        if np.linalg.norm(v) > 2.:
            self.invalidate('implausible_velocity')
            return None, self.fault
        rb = self.R @ quat([self.blocks['B'][2]['stateEstimate.q'+axis] for axis in 'xyzw'])
        if self.last_integration is not None and a[0] != self.last_integration:
            dt = a[0]-self.last_integration
            gap_recovery=(self.link_policy['enabled'] and self.link_pause_active and
                          self.link_policy['soft_age_s']<dt<=self.link_policy['max_gap_s'] and
                          self.last_state is not None)
            if not gap_recovery and not 0 < dt <= .15*self.delay_multiplier:
                self.invalidate('integration_gap_requires_registration')
                return None, self.fault
            if gap_recovery:
                # No extrapolated XY travel across missing radio data. Resume with
                # added uncertainty and newly received onboard altitude.
                self.odom[2]+=a[2]['stateEstimate.z']-self.last_state.ekf_z
                self.sigma2+=(self.link_policy['unknown_speed_mps']*dt)**2
                self.history.clear()
                self.history_min_stamp=a[0]
            else:
                self.odom += .5 * (v+self.previous_velocity) * dt
            self.link_pause_active=False
            # Explicit conservative heuristic, not a calibrated Kalman covariance.
            self.sigma2 += (self.cfg['velocity_noise_mps']*dt)**2 + self.cfg['drift_mps']**2*dt
        if self.vertical_only:
            if self._vertical_z_origin is None:
                self._vertical_z_origin=a[2]['stateEstimate.z']
                self._vertical_odom_z=self.odom[2]
            self.odom[2]=self._vertical_odom_z+a[2]['stateEstimate.z']-self._vertical_z_origin
            if rb[2,2] < math.cos(math.radians(20)):
                return None,'vertical_mode_excessive_tilt'
        self._last_vertical=self.vertical_only
        self.last_integration = a[0]
        self.previous_velocity = v
        state = State(a[0], self.odom.copy(), self.odom+self.offset, v, rb,
                      a[2]['stateEstimate.z'], math.sqrt(self.sigma2), self.epoch,
                      self.diagnostics(now)['flow_valid'])
        self.last_state = state
        self.history.append(state)
        if state.sigma > self.cfg['max_odom_sigma']:
            return None, 'host_uncertainty_excessive'
        return state, None

    def rebase_navigation(self, arena_origin, now):
        """Change host origin only; never reset the airborne firmware EKF.

        Retain uncertainty, radio epoch and fault state. Zeroing coordinates
        does not establish a measured global position or cure velocity bias.
        """
        if self.reason(now) or self.last_state is None:
            raise ValueError('healthy state required for navigation origin')
        self.odom[:]=0.
        self.offset=vec(arena_origin).copy()
        self.last_integration=None
        self.previous_velocity=None
        self.last_state=None
        self.history.clear()
        self.last_anchor.clear()
        self.history_min_stamp=now
        self._vertical_z_origin=None
        self._vertical_odom_z=0.
        self.vertical_only=False
        self.allow_ground_tof_invalid=False
        return self.update(now)

    def at(self, stamp, check_age=True):
        if not self.history or stamp < self.history_min_stamp:
            return None
        state = min(self.history, key=lambda s: abs(s.time-stamp))
        return state if (not check_age or abs(state.time-stamp) <= .075) and state.epoch == self.epoch else None

    def align_route(self, marker, landmark_odom, frame_id, max_step):
        """Bounded XY map-to-odometry alignment from a stable known-ID track.

        Approximate marker coordinates align route hints; they are not a surveyed
        localization fix. Odom, altitude and uncertainty are never reset here.
        """
        if self.last_anchor.get(marker['id'])==frame_id:
            return False
        desired=vec(marker['position'])-landmark_odom
        delta=desired-self.offset
        delta[2]=0.
        size=float(np.linalg.norm(delta))
        step=delta*min(1.,max_step/max(size,1e-12))
        self.offset+=step
        self.last_anchor[marker['id']]=frame_id
        self.route_alignment=dict(marker_id=marker.get('marker_id'),frame=frame_id,
            source='surveyed_marker' if marker.get('measured') else 'approximate_marker_route_alignment',
            innovation_xy_m=size,step_xy_m=step[:2].tolist(),offset=self.offset.tolist(),
            absolute_position_verified=False)
        return True

    def correct_anchor(self, marker, relative_body, state, frame_id):
        # Approximate map objects MUST NOT be interpreted as exact absolute fixes.
        if not marker.get('measured') or self.last_anchor.get(marker['id']) == frame_id:
            return False
        self.last_anchor[marker['id']] = frame_id
        innovation = vec(marker['position']) - (state.position + state.R_arena_body @ relative_body)
        if np.linalg.norm(innovation) > self.cfg['map_innovation_limit']:
            return False
        self.offset += .15 * innovation
        # Do not shrink uncertainty from repeated correlated views of one anchor.
        return True
