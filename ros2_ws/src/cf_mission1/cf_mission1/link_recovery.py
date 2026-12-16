"""Bounded telemetry-gap policy; never authorizes blind motion or airborne disarm."""
import math

DEFAULTS=dict(enabled=False,soft_age_s=.25,max_gap_s=1.5,unknown_speed_mps=.3)

def settings(cfg):
    p=dict(DEFAULTS,**cfg.get('link_recovery',{}))
    if set(p)!=set(DEFAULTS) or type(p['enabled']) is not bool:
        raise ValueError('invalid link_recovery settings')
    for key in ('soft_age_s','max_gap_s','unknown_speed_mps'):
        if type(p[key]) not in (int,float) or not math.isfinite(p[key]) or p[key]<=0:
            raise ValueError('invalid link_recovery '+key)
    if not p['soft_age_s']<p['max_gap_s']<=2.:
        raise ValueError('link recovery requires soft_age_s < max_gap_s <= 2 seconds')
    return p


def critical_age(estimator,now):
    return max((now-estimator.blocks[b][0] if b in estimator.blocks else math.inf) for b in ('A','B','E'))


def recoverable(reason):
    return reason is None or reason=='' or reason.startswith('stale_') or reason=='attitude_velocity_skew'


def hold_allowed(estimator,now,since):
    p=estimator.link_policy
    if not (p['enabled'] and estimator.connected and estimator.fault is None
            and estimator.last_state is not None and 0<=now-since<=p['max_gap_s']
            and all(b in estimator.blocks and 0<=now-estimator.blocks[b][0]<=p['max_gap_s'] for b in ('A','B','E'))
            and recoverable(estimator.reason(now))):
        return False
    # A stale block must not hide a separately received battery/supervisor fault.
    try:
        g=estimator.blocks['G'][2];f=estimator.blocks['F'][2];e=estimator.blocks['E'][2]
        flags=int(g['ddSafety.flags']);info=int(g['supervisor.info']);health=int(e['ddHealth.tofHealth'])
        return (bool(flags&1) and bool(info&(1<<3)) and not flags&2 and not info&((1<<5)|(1<<6)|(1<<7)|(1<<11))
                and not estimator.battery_low() and g['pm.state']!=4 and (g['pm.state']!=3 or estimator.cfg.get('battery_low_by_voltage',False))
                and f['ddHealth.estimator']==2 and f['ddHealth.ekfBounds']==1
                and all(f['kalman.var'+axis]>=0 for axis in 'XYZ')
                and f['kalman.varZ']<=estimator.cfg['max_ekf_variance']
                and ((health&(1<<24) and health&(1<<25) and health&(1<<27) and not health&(1<<26))
                     or estimator.tof_degraded))
    except KeyError:
        return False


def gate_tof_continuation_allowed(estimator,now,frozen_height):
    """Only bridge existing baseline_v2 ToF grace with fresh stable EKF/attitude.

    Caller must independently establish an already committed gate passage/braking.
    Never permits continued motion through a telemetry outage or extended grace.
    """
    try:
        state=estimator.last_state
        return bool(estimator.cfg.get('firmware_profile')=='baseline_v2'
            and estimator.tof_degraded and estimator.fault is None and estimator.connected
            and state is not None and estimator.last_valid_tof is not None
            and 0<=now-estimator.last_valid_tof<=min(.3,estimator.tof_grace)
            and all(b in estimator.blocks and 0<=now-estimator.blocks[b][0]<=age
                    for b,age in [('A',.15),('B',.15),('E',.2),('F',.3),('G',.3)])
            and math.isfinite(frozen_height) and abs(state.ekf_z-frozen_height)<=.08
            and abs(state.velocity[2])<=.3 and state.R_arena_body[2,2]>=math.cos(math.radians(15)))
    except (KeyError,TypeError,AttributeError):
        return False
