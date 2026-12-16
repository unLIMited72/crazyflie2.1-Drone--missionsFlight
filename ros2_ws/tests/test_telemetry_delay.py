import copy
import pytest
from cf_mission1.telemetry import HostEstimator
from .fixtures.simulation import fixture,telemetry_rows
from .test_pipeline import feed


def estimator(multiplier):
    _,cfg=fixture();cfg['telemetry_delay_multiplier']=multiplier
    return HostEstimator(cfg)


def test_fivefold_age_and_gap_limits():
    e=estimator(5);feed(e,1.)
    assert e.update(1.7)[0] is not None
    assert e.update(1.751)[1]=='stale_A'
    e=estimator(5);feed(e,1.)
    assert feed(e,1.7)[0] is not None
    e=estimator(5);feed(e,1.)
    assert feed(e,1.751)[1]=='integration_gap_requires_registration'


def test_recorded_c_delay_no_longer_faults():
    # Recorded failure: A/B age ~112ms, C age 162.5ms, other blocks ~210ms.
    for multiplier,expected in [(1,'stale_C'),(5,None)]:
        e=estimator(multiplier)
        rows=list(telemetry_rows(10.,[0,0,1.3],[.2,0,0],0))
        ages={'A':.1126,'B':.1102,'C':.1625,'D':.2161,'E':.2125,'F':.2100,'G':.2091,'H':.2069}
        for row in rows:
            row['host_monotonic_ns']=round((10.-ages[row['block']])*1e9)
            e.ingest(row)
        assert e.reason(10.)==expected
        assert e.diagnostics(10.)['telemetry_timeout_s']['C']==pytest.approx(.15*multiplier)


def test_skew_tolerance_and_invalid_state_still_rejected():
    e=estimator(5);feed(e,1.)
    row=list(telemetry_rows(1.2,[0,0,1.3],[0,0,0],0))[0]
    e.ingest(row)
    assert e.reason(1.2) is None
    row=copy.deepcopy(row);row['host_monotonic_ns']=1_300_000_000;row['firmware_timestamp_ms24']=1300
    e.ingest(row)
    assert e.reason(1.3)=='attitude_velocity_skew'
    e=estimator(5)
    assert feed(e,overrides={'G':{'pm.vbat':3.0}})[1]=='battery_low'
    e=estimator(5)
    assert feed(e,overrides={'B':{'stateEstimate.qw':0}})[1]=='invalid_attitude'


@pytest.mark.parametrize('value',[0,-1,float('nan'),float('inf'),True,'5'])
def test_invalid_multiplier_rejected(value):
    with pytest.raises(ValueError,match='telemetry_delay_multiplier'):
        estimator(value)


def test_watchdog_grace_does_not_extend_command_validity():
    from cf_mission1.flight_guard import FlightGuard
    _,cfg=fixture();cfg.update(command_watchdog_s=.75,telemetry_delay_multiplier=5.)
    cfg['trial']={'vertical_takeoff':False}
    guard=FlightGuard(cfg)
    assert not guard.watchdog_expired(None,10.)
    assert not guard.watchdog_expired(1.,1.7)
    assert guard.watchdog_expired(1.,1.751)
    for row in telemetry_rows(1.2,[0,0,1.],[0,0,0],0):guard.estimator.ingest(row)
    command=dict(valid=True,stamp=1.,valid_until=1.15,action='hover',mode='hover')
    assert not guard.accept(command,1.2)  # Still expired; never replayed during grace.
    command['valid_until']=1.75
    assert not guard.accept(command,1.2)  # Broad TTL is also rejected.
    guard.finished=True
    assert not guard.watchdog_expired(1.,10.)


@pytest.mark.parametrize('value',[0,-1,float('nan'),float('inf'),True,'0.75'])
def test_invalid_watchdog_rejected(value):
    from cf_mission1.flight_guard import FlightGuard
    _,cfg=fixture();cfg['command_watchdog_s']=value
    with pytest.raises(ValueError,match='command_watchdog_s'):
        FlightGuard(cfg)
