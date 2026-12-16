import argparse
import json
from pathlib import Path
import queue
import threading
import time
from .reference import Reference, load_settings
from .runtime import Runtime
from .calibration import RawCalibration


def main():
    p = argparse.ArgumentParser(description='Crazyflie Mission1 host pipeline (default: no commands)')
    p.add_argument('action', choices=['inspect','replay','live'])
    p.add_argument('--reference', default='drone_arena/outputs/mission_reference.json')
    p.add_argument('--settings', default='config/mission1.json')
    p.add_argument('--input', help='telemetry JSONL for replay')
    p.add_argument('--output', default='mission1_output.jsonl')
    p.add_argument('--camera-host', default='aideck.local')
    p.add_argument('--uri', default='radio://0/82/2M/E7E7E7E777')
    p.add_argument('--seconds', type=float, default=30.)
    p.add_argument('--send-hover', action='store_true', help='explicit airborne takeover; emits real radio commands')
    a = p.parse_args()
    if a.seconds <= 0:
        p.error('--seconds must be positive')
    ref, cfg = Reference.load(a.reference), load_settings(a.settings)
    if a.action == 'inspect':
        camera = RawCalibration(cfg['camera_file'])
        print(json.dumps(dict(markers=[dict(object=o['id'], marker_id=o.get('marker_id')) for o in ref.markers],
                              gate=ref.gate['id'], readiness_issues=ref.readiness(cfg),
                              calibration=camera.summary(),
                              gate_view=camera.gate_view(ref.gate['width'],ref.gate['height'],ref.gate.get('approach',1.)),
                              command='body vx, vy [m/s], yaw_rate [rad/s], onboard local height [m]',
                              flight_authorized=False), indent=2, ensure_ascii=False))
        return
    runtime = Runtime(ref,cfg)
    with Path(a.output).open('x') as output:
        emit = lambda row: output.write(json.dumps(row, allow_nan=False)+'\n')
        if a.action == 'replay':
            if not a.input:
                p.error('replay requires --input')
            next_tick = None
            with open(a.input) as source:
                for line in source:
                    row = json.loads(line)
                    t = row.get('host_monotonic_ns')
                    if t is not None:
                        t /= 1e9
                        if next_tick is None:
                            next_tick = t
                        while next_tick < t:
                            emit(runtime.tick(next_tick))
                            next_tick += .05
                    if row.get('event') == 'image':
                        import cv2
                        image = cv2.imread(str(Path(a.input).parent/row['path']), cv2.IMREAD_GRAYSCALE)
                        if image is None:
                            raise ValueError('cannot read replay image')
                        runtime.image(image, t)
                    else:
                        runtime.telemetry(row)
            if next_tick is not None:
                emit(runtime.tick(next_tick))
            return
        live(runtime,a,emit)


def live(runtime, args, emit):
    from .camera import NanoCamera
    from .radio import Radio
    # Radio events must never be silently dropped. Camera queue is latest-frame only.
    telemetry = queue.Queue(maxsize=1000)
    images = queue.Queue(maxsize=1)
    stop = threading.Event()
    faults = queue.Queue()
    def on_row(row):
        try:
            telemetry.put_nowait(row)
        except queue.Full:
            faults.put('telemetry_queue_overflow')
    def camera_loop():
        camera = None
        try:
            camera = NanoCamera(args.camera_host)
            while not stop.is_set():
                frame = camera.receive()
                try:
                    images.get_nowait()
                except queue.Empty:
                    pass
                images.put_nowait(frame)
        except Exception as exc:
            faults.put('camera:' + str(exc))
        finally:
            if camera:
                camera.close()
    worker = threading.Thread(target=camera_loop, daemon=True)
    radio = Radio(args.uri, on_row)
    started_send = False
    healthy_since = None
    worker.start()
    deadline = time.monotonic()+args.seconds
    tick = time.monotonic()
    try:
        while time.monotonic() < deadline:
            while not telemetry.empty():
                runtime.telemetry(telemetry.get_nowait())
            if not faults.empty():
                runtime.estimator.invalidate(faults.get_nowait())
            now = time.monotonic()
            if now >= tick:
                command = runtime.tick(now)
                while not images.empty():
                    image, stamp = images.get_nowait()
                    if now-stamp < .2:
                        runtime.image(image,stamp)
                if args.send_hover:
                    g = runtime.estimator.blocks.get('G')
                    airborne = g is not None and bool(int(g[2]['supervisor.info']) & (1<<4))
                    ready = command['valid'] and airborne and now-runtime.last_image_stamp < .35
                    if not started_send:
                        if ready:
                            healthy_since = now if healthy_since is None else healthy_since
                            if now-healthy_since >= 2.:
                                started_send = True
                        else:
                            healthy_since = None
                    if started_send:
                        if not command['valid'] or not airborne:
                            raise RuntimeError('flight command stream invalidated; operator takeover required')
                        radio.send(command,time.monotonic())
                emit(command)
                tick = now+.05
            stop.wait(.005)
    finally:
        stop.set()
        radio.close()
        worker.join(timeout=1.)
        # No motor-stop packet in midair. Closing ends offboard setpoints;
        # onboard watchdog response MUST be verified before any real takeover.
