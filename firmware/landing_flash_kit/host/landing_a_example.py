"""Integration example only. Importing/running this file does not connect or fly.
Existing mission code owns cf and keeps its normal commander/watchdog timer alive.
Replace the old motorPowerSet reduction block; never run both reduction methods.
"""
from landing_client import LandingClient

def prepare_landing_a(existing_cf):
    client=LandingClient(existing_cf)
    try:
        capability=client.capability()
        if capability.profile!=1 or capability.phase!=0 or capability.reason:
            raise RuntimeError('A firmware profile1 in IDLE required')
        return client
    except Exception:
        client.close()
        raise

def trigger_landing_a(client):
    """Run on a worker at the existing landing trigger, not the command timer.
    Failure after START invokes existing STOP/disarm through LandingClient.
    DONE is firmware status, not independent physical contact verification.
    """
    client.start(1)
    return client.wait_done(timeout=1.0)
