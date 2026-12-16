"""M3 v1, CRTP app channel 13:2. Fixed world axes, SI public API, LE wire units.
This module never sends commander, arm, motor or parameter packets.
"""
from dataclasses import dataclass
from enum import IntEnum
import math
import struct

MAGIC, VERSION = 0xD3, 1
HEADER = struct.Struct('<BBBBIHI')
class Kind(IntEnum):
    SYNC=1; START=2; PAD=3; MOTION=4; END=5; QUERY=6; STATUS=128
class Reason(IntEnum):
    OK=0; BAD_PACKET=1; BAD_SESSION=2; OLD=3; BAD_VALUE=4
    BUSY=5; EXPIRED=6; OVERFLOW=7; RESET=8; UNSUPPORTED=9
class Surface(IntEnum):
    BASE=0; WAIT=1; PAD=2; TRANSITION=3; EXIT=4; LOCKED=5

def finite(value, low, high, name):
    value=float(value)
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f'{name} must be finite in [{low}, {high}]')
    return value

def mm(value, low, high, name):
    return round(finite(value, low, high, name)*1000)

def integer(value, low, high, name):
    if isinstance(value,bool) or int(value)!=value or not low <= value <= high:
        raise ValueError(f'invalid {name}')
    return int(value)

def header(kind, session, sequence, stamp_ms=0, flags=0):
    return HEADER.pack(MAGIC, VERSION, int(kind), flags,
        integer(session,1,0xffffffff,'session'), integer(sequence,0,65534,'sequence'),
        integer(stamp_ms,0,0xffffffff,'timestamp'))

@dataclass(frozen=True)
class Config:
    stationary: bool
    pad_height_m: float=.26
    pad_width_m: float=.30
    pad_length_m: float=.30
    height_sigma_m: float=.01
    target_id: int=1
    sensor_z_body_m: float=0.0
    edge_margin_m: float=.02
    def encode(self,session,seq,stamp):
        return header(Kind.START,session,seq,stamp,int(self.stationary))+struct.pack('<fHHHHhH',
            finite(self.pad_height_m,.05,1,'height'),mm(self.pad_width_m,.15,1,'width'),
            mm(self.pad_length_m,.15,1,'length'),mm(self.height_sigma_m,.005,.05,'height sigma'),
            integer(self.target_id,1,65535,'target id'),mm(self.sensor_z_body_m,-.05,.05,'sensor Z'),
            mm(self.edge_margin_m,.02,.08,'edge margin'))

@dataclass(frozen=True)
class PadObservation:
    captured_monotonic_s: float
    relative_world_m: tuple
    position_sigma_m: float
    yaw_world_rad: float=0.0
    tilt_rad: float=0.0
    target_id: int=1
    valid: bool=True
    def encode(self,session,seq,stamp,uncertainty):
        if len(self.relative_world_m)!=3: raise ValueError('relative position requires XYZ')
        x,y,z=self.relative_world_m
        return header(Kind.PAD,session,seq,stamp,int(self.valid))+struct.pack('<hhhHhHHH',
            mm(x,-5,5,'relative X'),mm(y,-5,5,'relative Y'),mm(z,-3,3,'relative Z'),
            mm(self.position_sigma_m,.001,.1,'position sigma'),mm(self.yaw_world_rad,-3.142,3.142,'pad yaw'),
            mm(self.tilt_rad,0,1.571,'pad tilt'),integer(self.target_id,1,65535,'target id'),
            integer(uncertainty,0,25,'time uncertainty'))

@dataclass(frozen=True)
class RoverMotion:
    captured_monotonic_s: float
    velocity_world_mps: tuple
    velocity_sigma_mps: float
    yaw_rate_radps: float=0.0
    target_id: int=1
    valid: bool=True
    def encode(self,session,seq,stamp,uncertainty):
        if len(self.velocity_world_mps)!=3: raise ValueError('velocity requires XYZ')
        x,y,z=self.velocity_world_mps
        return header(Kind.MOTION,session,seq,stamp,int(self.valid))+struct.pack('<hhhhHHHH',
            mm(x,-2,2,'velocity X'),mm(y,-2,2,'velocity Y'),mm(z,-.03,.03,'velocity Z'),
            mm(self.yaw_rate_radps,-.01,.01,'yaw rate'),mm(self.velocity_sigma_mps,.005,.5,'velocity sigma'),
            integer(self.target_id,1,65535,'target id'),integer(uncertainty,0,25,'time uncertainty'),0)

@dataclass(frozen=True)
class Status:
    reason: Reason
    session_echo: int
    sequence_echo: int
    firmware_ms: int
    surface: Surface
    flags: int
    pad_sequence: int
    motion_sequence: int
    tof_age_ms: int
    flow_age_ms: int
    tof_count: int
    flow_count: int
    rejected: int
    @property
    def active(self): return bool(self.flags&1)
    @property
    def transition_pending(self): return bool(self.flags&2)
    @property
    def observations_ready(self):
        # Fusion availability only; NOT permission to descend, touch down or disarm.
        return (self.active and bool(self.flags&4) and bool(self.flags&8)
                and bool(self.flags&(16|32)) and not bool(self.flags&64))

def decode_status(data):
    data=bytes(data)
    if len(data)!=30: raise ValueError('status length must be 30')
    magic,version,kind,reason,sid,seq,stamp=HEADER.unpack_from(data)
    if (magic,version,kind)!=(MAGIC,VERSION,Kind.STATUS): raise ValueError('not an M3 status')
    surface,flags,*values=struct.unpack_from('<BBHHHHHHH',data,14)
    return Status(Reason(reason),sid,seq,stamp,Surface(surface),flags,*values)
