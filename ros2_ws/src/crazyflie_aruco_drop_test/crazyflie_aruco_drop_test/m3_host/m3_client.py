"""Observation-only client sharing the existing cflib Crazyflie connection.
Use start/end on a worker thread; never block the existing hover-command loop.
Input coordinates MUST use the EKF local-world axes, at capture time.
"""
import math
import secrets
import threading
import time
from .m3_protocol import Config, Kind, Reason, Status, PadObservation, RoverMotion, header, decode_status

class M3Error(RuntimeError): pass

class M3Client:
    def __init__(self, cf, *, clock=time.monotonic):
        self.cf=cf; self.clock=clock; self.session=secrets.randbelow(0xffffffff)+1
        self._seq=0; self._condition=threading.Condition(); self._request_lock=threading.Lock()
        self._publish_lock=threading.Lock(); self._replies={}; self._pending=set()
        self._offset=None; self._sync_time=0; self._uncertainty=0
        self._stop=threading.Event(); self._thread=None; self._active=False; self._closed=False
        self.config=None; self.status=None; self.status_received_at=None; self.last_error=None
        self._last_pad_time=None; self._last_motion_time=None
        self.cf.appchannel.packet_received.add_callback(self._receive)
    def _next(self):
        with self._condition:
            value=self._seq; self._seq=(self._seq+1)%65535; return value
    def _receive(self,data):
        try: status=decode_status(data)
        except (ValueError,TypeError): return
        if status.session_echo!=self.session: return
        with self._condition:
            # Delayed/reordered reports may acknowledge a pending request, but
            # must not replace newer mission state or refresh its receipt age.
            delta = 0 if self.status is None else (status.firmware_ms-self.status.firmware_ms)&0xffffffff
            if self.status is None or delta < 0x80000000:
                self.status=status; self.status_received_at=self.clock()
            if status.sequence_echo in self._pending: self._replies[status.sequence_echo]=status
            self._condition.notify_all()
    def _request(self,packet,seq,timeout=.4):
        # No CRTP expected_reply retry: retries below preserve session and original capture stamp.
        with self._request_lock:
            with self._condition: self._pending.add(seq)
            try:
                for _ in range(3):
                    self.cf.appchannel.send_packet(packet)
                    with self._condition:
                        if not self._condition.wait_for(lambda:seq in self._replies,timeout): continue
                        status=self._replies.pop(seq)
                    if status.reason!=Reason.OK: raise M3Error(f'firmware rejected request: {status.reason.name}')
                    return status
                raise M3Error('M3 response timeout; do not assume request was accepted')
            finally:
                with self._condition:
                    self._pending.discard(seq);self._replies.pop(seq,None)
    def sync(self):
        seq=self._next(); start=self.clock()
        status=self._request(header(Kind.SYNC,self.session,seq),seq)
        end=self.clock();rtt=end-start
        # A retry makes this bound conservative; reject rather than invent a small uncertainty.
        uncertainty=math.ceil(rtt*500)+2
        if uncertainty>25: raise M3Error(f'clock RTT too large ({rtt*1000:.1f}ms)')
        with self._condition:
            self._offset=status.firmware_ms-(start+end)*500
            self._sync_time=end;self._uncertainty=uncertainty
        return status
    def _stamp(self,captured):
        now=self.clock()
        if not math.isfinite(captured) or captured>now or now-captured>.10:
            raise M3Error('capture timestamp is future/stale or not host monotonic time')
        with self._condition:
            if self._offset is None or now-self._sync_time>2: raise M3Error('clock mapping expired')
            uncertainty=self._uncertainty+math.ceil(max(0,now-self._sync_time))
            if uncertainty>25: raise M3Error('clock uncertainty too large')
            return round(captured*1000+self._offset)&0xffffffff,uncertainty
    def start(self,config:Config):
        if self._closed or self._active: raise M3Error('client closed/already started')
        # Challenge + clock mapping; START never silently steals another active session.
        self.sync();time.sleep(.02)
        seq=self._next();stamp,_=self._stamp(self.clock())
        status=self._request(config.encode(self.session,seq,stamp),seq)
        if not status.active: raise M3Error('START response is not active')
        self.config=config;self._active=True;self._stop.clear()
        self._thread=threading.Thread(target=self._maintain,name='m3-clock',daemon=True)
        self._thread.start();return status
    def _maintain(self):
        while not self._stop.wait(.8):
            try: self.sync(); self.last_error=None
            except Exception as exc:
                self.last_error=str(exc)
                # Observations are refused when sync expires. Never change commander output here.
    def send_observation(self,pad:PadObservation,motion:RoverMotion,capture_uncertainty_s=0.):
        with self._publish_lock:
            if not self._active: raise M3Error('M3 is not active')
            status=self.latest_status()
            if status is None or not status.active:
                raise M3Error('firmware status missing/stale or session inactive')
            if self.config.target_id!=pad.target_id or pad.target_id!=motion.target_id:
                raise M3Error('target ID mismatch')
            if abs(pad.captured_monotonic_s-motion.captured_monotonic_s)>.05:
                raise M3Error('pad/motion capture times differ by more than 50ms')
            if self.config.stationary and any(abs(v)>.01 for v in motion.velocity_world_mps):
                raise M3Error('nonzero motion in stationary session')
            for name,stamp,last in (('pad',pad.captured_monotonic_s,self._last_pad_time),
                                    ('motion',motion.captured_monotonic_s,self._last_motion_time)):
                if last is not None and stamp<=last: raise M3Error(f'{name} capture timestamp did not advance')
            ps,pu=self._stamp(pad.captured_monotonic_s);ms,mu=self._stamp(motion.captured_monotonic_s)
            if not math.isfinite(capture_uncertainty_s) or capture_uncertainty_s<0: raise M3Error('invalid capture uncertainty')
            camera_uncertainty=math.ceil(capture_uncertainty_s*1000)
            pu+=camera_uncertainty;mu+=camera_uncertainty
            if max(pu,mu)>25: raise M3Error('combined camera/radio time uncertainty exceeds 25ms')
            pseq,mseq=self._next(),self._next()
            # Validate BOTH before sending either; two frames are paired by time and target, not arrival order.
            pp=pad.encode(self.session,pseq,ps,pu);mp=motion.encode(self.session,mseq,ms,mu)
            self.cf.appchannel.send_packet(pp);self.cf.appchannel.send_packet(mp)
            self._last_pad_time=pad.captured_monotonic_s;self._last_motion_time=motion.captured_monotonic_s
            return pseq,mseq
    def latest_status(self,max_age=.25):
        with self._condition:
            if self.status_received_at is None or self.clock()-self.status_received_at>max_age: return None
            return self.status
    def end(self):
        self._stop.set()
        if self._thread and self._thread is not threading.current_thread(): self._thread.join(timeout=1.5)
        if not self._active: return self.latest_status()
        stamp,_=self._stamp(self.clock());seq=self._next()
        try: return self._request(header(Kind.END,self.session,seq,stamp),seq)
        finally: self._active=False
    def close(self):
        try: self.end()
        finally:
            self._closed=True;self._stop.set()
            self.cf.appchannel.packet_received.remove_callback(self._receive)
    def __enter__(self): return self
    def __exit__(self,*args): self.close()
