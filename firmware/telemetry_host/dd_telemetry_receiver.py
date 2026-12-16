#!/usr/bin/env python3
"""Read-only CRTP logging receiver. Importing this module never opens radio."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import threading
import time
from dd_telemetry_config import select_blocks
from dd_telemetry_types import Store

def clean_json(value):
    import math
    if isinstance(value, float) and not math.isfinite(value): return None
    if isinstance(value, dict): return {k:clean_json(v) for k,v in value.items()}
    if isinstance(value, (list,tuple)): return [clean_json(v) for v in value]
    return value

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--uri', default='radio://0/80/2M')
    parser.add_argument('--seconds', type=float, default=30)
    parser.add_argument('--output', type=Path, default=Path('dd_telemetry.jsonl'))
    parser.add_argument('--flight-readiness', action='store_true', help='Add I-N diagnostic facts; no flight or parameter commands')
    parser.add_argument('--a4-diagnostics', action='store_true', help='Add optional I-L blocks; no firmware parameter writes')
    args = parser.parse_args()
    if args.seconds <= 0: parser.error('--seconds must be positive')
    # Exclusive creation preserves previous captures. No radio is opened on failure.
    with args.output.open('x') as output:
        import cflib.crtp
        from cflib.crazyflie import Crazyflie
        from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
        from cflib.crazyflie.log import LogConfig
        cflib.crtp.init_drivers()
        lock = threading.RLock()
        stop = threading.Event()
        state = {'store':None}
        def emit(row):
            output.write(json.dumps(clean_json(row), allow_nan=False)+'\n')
        def lost(uri, message='disconnected'):
            with lock:
                if state['store']: state['store'].connected = False
                emit({'event':'connection_lost','message':message,'host_monotonic_ns':time.monotonic_ns()})
            stop.set()
        cf = Crazyflie()
        cf.connection_lost.add_callback(lost)
        cf.disconnected.add_callback(lost)
        with SyncCrazyflie(args.uri, cf=cf) as scf:
            toc = {f'{group}.{name}':element.ctype for group,items in cf.log.toc.toc.items() for name,element in items.items()}
            blocks,missing = select_blocks(toc, a4_diagnostics=args.a4_diagnostics, flight_readiness=args.flight_readiness)
            if not blocks: raise RuntimeError('No supported telemetry logs')
            store = state['store'] = Store(blocks)
            store.connected = True
            emit({'event':'configuration','missing':missing,'compatibility_mode':bool(missing),
                  'blocks':[asdict(b) for b in blocks], 'session_id':store.session})
            print('Compatibility mode' if missing else 'Extended telemetry', 'missing:',missing)
            configs = []
            def received(timestamp, data, config):
                with lock:
                    now = time.monotonic_ns()
                    accepted = store.ingest(config.name,timestamp,data,now)
                    emit({'event':'sample','block':config.name,'firmware_timestamp_ms24':timestamp,
                          'host_monotonic_ns':now,'accepted':accepted,'data':data})
            def error(config, message):
                with lock: emit({'event':'log_error','block':config.name,'message':message})
                stop.set()
            try:
                for b in blocks:
                    config = LogConfig(b.name,b.period_ms)
                    for name,kind in b.variables: config.add_variable(name,kind)
                    cf.log.add_config(config)
                    config.data_received_cb.add_callback(received)
                    config.error_cb.add_callback(error)
                    configs.append(config)
                    config.start()
                deadline = time.monotonic()+args.seconds
                while time.monotonic() < deadline and not stop.wait(0.05):
                    with lock:
                        emit({'event':'snapshot', **asdict(store.snapshot(time.monotonic_ns()))})
                        output.flush()
            finally:
                with lock:
                    store.connected = False
                    emit({'event':'snapshot', **asdict(store.snapshot(time.monotonic_ns()))})
                for config in configs:
                    try: config.stop(); config.delete()
                    except Exception as exc:
                        with lock: emit({'event':'cleanup_error','message':str(exc)})
if __name__ == '__main__': main()
