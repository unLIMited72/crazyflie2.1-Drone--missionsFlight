"""Read-only startup assessment. Never imports a radio/commander or writes parameters.

An external startup owner must do its final reset, observe its generation, and
register it here. MotionCommander.take_off() performs another reset and is NOT
compatible with reusing this assessment. No automatic low-height ascent policy
is supplied. Unknown/missing information never grants flight readiness.
"""
import math

class StartupReadiness:
    def __init__(self, stationary_speed_limit=0.10, stable_seconds=1.0):
        if not (math.isfinite(stationary_speed_limit) and 0 < stationary_speed_limit <= 0.2):
            raise ValueError('stationary speed limit must be finite in (0, .2]')
        if not math.isfinite(stable_seconds) or stable_seconds < 1:
            raise ValueError('at least one second stable observation required')
        self.speed_limit = stationary_speed_limit
        self.stable_ns = int(stable_seconds*1e9)
        self.registered = self.observed = self.since = None

    def register_final_reset(self, session_id, generation, model_reset_counter):
        """Records an already OBSERVED reset; does not issue any reset or command."""
        self.registered = (session_id, generation, model_reset_counter)
        self.observed = self.since = None

    def evaluate(self, snapshot, independent_ground_reference_verified=False):
        v, raw = snapshot.values, snapshot.values.get('raw', {})
        flags = raw.get('ddReady.flags', 0)
        epoch = (snapshot.session_id, raw.get('ddReady.ekfGen'), raw.get('tofSurface.resets'))
        if epoch != self.observed:
            self.observed, self.since = epoch, snapshot.host_receive_time_ns
        if self.registered is not None and epoch != self.registered:
            # Re-registration is required after reset/reconnect/config changes.
            self.registered = None
        def fresh(*blocks):
            return all(snapshot.valid_by_block.get(b,False) for b in blocks)
        def finite(x):
            return isinstance(x,(float,int)) and math.isfinite(x)
        def bit(n): return bool(flags & (1 << n))
        diag = fresh('I','J','K','L','M','N') and all(x is not None for x in epoch)
        stable = (diag and self.registered == epoch and bit(7)
                  and snapshot.host_receive_time_ns-self.since >= self.stable_ns
                  and raw.get('ddHealth.ekfResetCnt') == epoch[1])
        a4 = diag and bit(0) and raw.get('tofSurface.run') == 2
        ground = a4 and bit(1) and bit(2) and bit(8) and raw.get('tofSurface.surface') == 0
        age = raw.get('ddFlowGuard.updateAgeMs')
        flow = (ground and bit(4) and bit(9) and bit(10)
                and raw.get('ddFlowGuard.mode') == 0 and finite(age) and age <= 100)
        velocity = v.get('velocity_world_mps')
        stationary = (velocity is not None and all(finite(x) for x in velocity)
                      and sum(x*x for x in velocity)**0.5 <= self.speed_limit)
        cov = raw.get('ddReady.velVar')
        estimator = (stable and fresh('A','B','C','D','E','F','N') and stationary
                     and v.get('quaternion_xyzw') is not None
                     and v.get('velocity_body_mps') is not None
                     and v.get('ekf_bounds') == 1 and v.get('estimator') == 2
                     and finite(cov) and 0 <= cov <= .25
                     and v.get('tof_health',{}).get('state') == 'VALID'
                     and v.get('flow_health',{}).get('state') == 'VALID')
        # Battery threshold is an initial operational candidate, not proof of health.
        batt = v.get('battery_voltage')
        sup = v.get('supervisor_state') or {}
        operational = (fresh('G') and finite(batt) and batt >= 3.7
                       and v.get('emergency_stop') is False and sup.get('can_arm') is True
                       and sup.get('armed') is False and not sup.get('crashed', True)
                       and not sup.get('deck_fault',True))
        checks = dict(A4_READY=bool(a4), GROUND_READY=bool(ground), FLOW_READY=bool(flow),
                      EKF_RESET_STABLE=bool(stable), ESTIMATOR_READY=bool(estimator),
                      OPERATIONAL_CHECK=bool(operational),
                      INDEPENDENT_GROUND_REFERENCE=bool(independent_ground_reference_verified))
        checks['FLIGHT_READY'] = all(checks.values())
        return {'checks':checks, 'blocked_by':[k for k,x in checks.items() if not x and k!='FLIGHT_READY'],
                'epoch':epoch, 'scope':'STARTUP ONLY; not a flight authorization or airborne safety controller'}
