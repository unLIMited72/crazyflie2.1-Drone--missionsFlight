"""Shared cflib connection. Use worker thread; keep existing watchdog commands alive.
A START failure or wait_done failure sends existing STOP/disarm, never a raw override.
"""
from dataclasses import dataclass
import math,secrets,struct,threading,time
MAGIC=0xD4
HEADER=struct.Struct('<BBBBII')
START=struct.Struct('<BBBBIIfHHHHHH')
STATUS=struct.Struct('<BBBBIIBBHfffH')
class LandingError(RuntimeError):pass
@dataclass(frozen=True)
class Status:
    profile:int
    sequence:int
    firmware_ms:int
    phase:int
    reason:int
    flags:int
    entry:float
    target:float
    applied:float
    elapsed_ms:int

def decode(data):
    data=bytes(data)
    if len(data)!=30:raise ValueError('status length')
    magic,version,kind,*values=STATUS.unpack(data)
    if (magic,version,kind)!=(MAGIC,1,128):raise ValueError('not landing status')
    return Status(*values)

def encode_start(profile,sequence,stamp,*,mass_g=None,contact_mm=15,brake_ratio=1.3,calibrated=False,timeout_ms=3000):
    if profile not in (1,2):raise ValueError('profile must be 1(A) or 2(B)')
    if profile==1:mass=contact=brake=flags=0;timeout_ms=500
    else:
        if mass_g is None or not math.isfinite(mass_g) or int(mass_g)!=mass_g or not 20<=mass_g<=50:
            raise ValueError('B requires measured mass_g: whole grams, 20..50')
        if not math.isfinite(contact_mm) or int(contact_mm)!=contact_mm or not 5<=contact_mm<=60:raise ValueError('integer contact_mm 5..60')
        if not math.isfinite(brake_ratio) or not 1.3<=brake_ratio<=1.5:raise ValueError('brake_ratio 1.3..1.5')
        if calibrated is not True:raise ValueError('confirm mass, contact geometry, matching motor/propeller thrust model before B')
        if int(timeout_ms)!=timeout_ms or not 500<=timeout_ms<=4000:raise ValueError('timeout_ms 500..4000')
        mass,contact,brake,flags=int(mass_g),int(contact_mm),round(brake_ratio*1000),1
    return START.pack(MAGIC,1,2,profile,sequence,stamp,.5,500,mass,contact,brake,int(timeout_ms),flags)

class LandingClient:
    def __init__(self,cf):
        self.cf=cf;self._cv=threading.Condition();self._lock=threading.Lock()
        self._pending=False;self._reply=None;self.status=None;self.received_at=0
        self._attempted=False;self._sequence=secrets.randbelow(0xffffffff)+1
        cf.appchannel.packet_received.add_callback(self._receive)
    def _receive(self,data):
        try:s=decode(data)
        except (ValueError,TypeError):return
        if s.sequence!=self._sequence:return
        with self._cv:
            if self.status is None or ((s.firmware_ms-self.status.firmware_ms)&0xffffffff)<0x80000000:
                self.status=s;self.received_at=time.monotonic()
            if self._pending:self._reply=s
            self._cv.notify_all()
    def _request(self,packet):
        with self._cv:self._pending=True;self._reply=None
        try:
            for _ in range(3):
                self.cf.appchannel.send_packet(packet)
                with self._cv:
                    if self._cv.wait_for(lambda:self._reply is not None,.07):return self._reply
            raise LandingError('landing response timeout')
        finally:
            with self._cv:self._pending=False
    def capability(self):
        with self._lock:return self._request(HEADER.pack(MAGIC,1,1,0,self._sequence,0))
    def safe_stop(self):
        """Existing interfaces. This may immediately cut thrust in flight."""
        try:self.cf.commander.send_stop_setpoint()
        finally:self.cf.platform.send_arming_request(False)
    def start(self,profile,**config):
        encode_start(profile,self._sequence,0,**config)
        with self._lock:
            if self._attempted:raise LandingError('one START attempt per client; no new sequence retry')
            before=time.monotonic();cap=self._request(HEADER.pack(MAGIC,1,1,0,self._sequence,0))
            if time.monotonic()-before>.04:raise LandingError('query RTT too high')
            if cap.reason or cap.profile!=profile or cap.phase!=0:raise LandingError('unsupported profile or landing latch active')
            if profile==2 and not (cap.flags&16):raise LandingError('B range continuity not ready; no START sent')
            packet=encode_start(profile,self._sequence,cap.firmware_ms,**config);self._attempted=True
            try:
                result=self._request(packet)
                if result.reason or result.phase not in (1,2,3,4,5,6):raise LandingError(f'START rejected/fault: phase={result.phase}, reason={result.reason}')
                return result
            except Exception:
                self.safe_stop();raise
    def latest_status(self,max_age=.25):
        with self._cv:return self.status if time.monotonic()-self.received_at<=max_age else None
    def wait_done(self,timeout=4.3):
        if not self._attempted:raise LandingError('no START attempted')
        deadline=time.monotonic()+timeout
        try:
            while time.monotonic()<deadline:
                with self._cv:
                    s=self.latest_status()
                    if s is None:raise LandingError('landing status lost')
                    if s.phase==7:raise LandingError(f'landing FAULT reason={s.reason}')
                    if s.phase==6:return s
                    self._cv.wait(.05)
            raise LandingError('completion timeout')
        except Exception:
            self.safe_stop();raise
    def close(self):self.cf.appchannel.packet_received.remove_callback(self._receive)
