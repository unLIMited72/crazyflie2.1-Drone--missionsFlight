import copy
import io
import math
import struct
import numpy as np
import pytest
import cv2
from tests.fixtures.simulation import fixture, telemetry_rows, run
from cf_mission1.telemetry import HostEstimator, health_ok
from cf_mission1.runtime import Runtime
from cf_mission1.perception import Perception, Observation
from cf_mission1.camera import decode_frame, exact, packet, ProtocolError
from cf_mission1.geometry import quat
from cf_mission1.radio import Radio, BLOCKS
from cf_mission1.safety import corridor_reason


def feed(e,t=1.,reset=2,overrides=None):
    for row in telemetry_rows(t,[99,88,1.5],[.1,0,0],0,reset,overrides):
        e.ingest(row)
    return e.update(t)


def test_closed_loop(tmp_path):
    result = run(tmp_path/'closed_loop.jsonl')
    assert result['completed'] == ['m0','m1','gate12']
    assert 'VERIFY' in result['phases'] and 'GATE_CROSS' in result['phases']


def test_raw_xyz_ignored_and_reset_latched():
    _,cfg=fixture(); e=HostEstimator(cfg)
    state,reason=feed(e)
    np.testing.assert_allclose(state.position,[2,4,1.5])
    state,_=feed(e,1.05)
    assert state.position[0] == pytest.approx(2.005)
    old=e.odom.copy()
    state,reason=feed(e,1.1,reset=3)
    assert state is None and 'reset' in reason
    np.testing.assert_allclose(e.odom,old)
    assert feed(e,1.15,reset=3)[0] is None


def test_stale_bad_flow_and_variance():
    _,cfg=fixture(); e=HostEstimator(cfg); feed(e)
    assert e.update(1.2)[0] is None
    e=HostEstimator(cfg)
    assert feed(e,overrides={'D':{'ddHealth.flowHealth':0}})[1]=='invalid_flowHealth'
    e=HostEstimator(cfg)
    assert feed(e,overrides={'F':{'kalman.varX':100.}})[1]=='ekf_variance_excessive'
    assert not health_ok((1<<24)|(1<<25)|(1<<27)|250,.1)


def test_reorder_does_not_refresh_and_wrap_allowed():
    _,cfg=fixture(); e=HostEstimator(cfg); feed(e)
    row=list(telemetry_rows(1.1,[0,0,1],[0,0,0],0))[0]
    row['firmware_timestamp_ms24']=900
    e.ingest(row)
    assert e.blocks['A'][0]==1.
    e.blocks['A']=(1.,0xfffff0,e.blocks['A'][2])
    row['firmware_timestamp_ms24']=10
    e.ingest(row)
    assert e.blocks['A'][1]==10


def test_gap_and_reboot():
    _,cfg=fixture(); e=HostEstimator(cfg); feed(e)
    assert feed(e,1.3)[1]=='integration_gap_requires_registration'
    e=HostEstimator(cfg); feed(e)
    assert feed(e,1.05,overrides={'H':{'ddHealth.uptimeMs':1}})[1]=='reboot_requires_registration'


def test_bad_attitude():
    _,cfg=fixture(); e=HostEstimator(cfg)
    assert feed(e,overrides={'B':{'stateEstimate.qw':0}})[1]=='invalid_attitude'


def test_epoch_stale_duplicate_and_wrong_target():
    ref,cfg=fixture(); r=Runtime(ref,cfg); state,_=feed(r.estimator)
    m=r.mission
    o=Observation('marker','m0',1,1.,0,np.array([2.,0,0]),np.array([-1.,0,0]),.2)
    assert m.observe(o,state,1.)
    assert not m.observe(o,state,1.)
    o.frame=2; o.stamp=.1
    assert not m.observe(o,state,1.)
    o.stamp=1.; o.epoch=1
    assert not m.observe(o,state,1.)
    o.epoch=0; o.object_id='m1'
    assert not m.observe(o,state,1.)


def test_approximate_map_not_absolute_anchor():
    ref,cfg=fixture(); e=HostEstimator(cfg); state,_=feed(e)
    before=e.offset.copy()
    assert not e.correct_anchor(ref.markers[0],np.array([1.9,0,0]),state,1)
    np.testing.assert_allclose(before,e.offset)


def test_missing_extrinsics_rejected():
    ref,cfg=fixture(); cfg['camera']['R_body_camera']=None
    with pytest.raises(ValueError,match='extrinsics'):
        Runtime(ref,cfg)


def test_pnp_raw_distortion_and_real_aruco_detection():
    ref,cfg=fixture(); p=Perception(cfg)
    h=.12
    obj=np.array([[-h,h,0],[h,h,0],[h,-h,0],[-h,-h,0]],float)
    corners,_=cv2.projectPoints(obj,np.array([math.pi,0,0]),np.array([0.,0.,1.]),p.K,p.D)
    relative,normal,error=p.solve(corners,.24,.24)
    np.testing.assert_allclose(relative,[1,0,0],atol=.01)
    assert normal[0]<-.9 and error<.1
    image=np.full((160,160),255,np.uint8)
    marker=(cv2.aruco.generateImageMarker(p.dictionary,7,48) if hasattr(cv2.aruco,'generateImageMarker')
            else cv2.aruco.drawMarker(p.dictionary,7,48))
    image[58:106,58:106]=marker
    observations=p.detect(image,ref.markers[0],1,1.,0)
    assert len(observations)==1 and observations[0].relative_body[0]>.3
    assert p.detect(np.full((160,160),255,np.uint8),ref.markers[0],2,1.1,0)==[]
    with pytest.raises(ValueError):
        p.detect(np.zeros((324,244),np.uint8),ref.markers[0],1,1.,0)


def test_gate_contour_candidate():
    ref,cfg=fixture(); p=Perception(cfg)
    image=np.full((160,160),255,np.uint8)
    cv2.rectangle(image,(40,40),(124,124),0,6)
    obs=p.detect(image,ref.gate,1,1.,0)
    assert obs and all(o.kind=='gate' for o in obs)


def test_camera_schema_and_fragmented_reads():
    data=bytearray(148+25600)
    struct.pack_into('<BHHBBBI',data,0,10,160,160,1,0,9,100)
    image,seq,tick=decode_frame(data)
    assert image.shape==(160,160) and seq==9 and tick==100
    with pytest.raises(ProtocolError):
        decode_frame(data[:-1])
    class Fragment:
        def __init__(self,b): self.b=io.BytesIO(b)
        def recv(self,n): return self.b.read(min(n,3))
    assert exact(Fragment(b'abcdef'),6)==b'abcdef'
    with pytest.raises(EOFError): exact(Fragment(b'a'),2)
    assert packet(Fragment(struct.pack('<HBB',3,0x63,6)+b'abc'))[2]==b'abc'


def test_hover_units_and_ttl():
    class Commander:
        def send_hover_setpoint(self,*args): self.values=args
    class CF: commander=Commander()
    radio=Radio.__new__(Radio); radio.cf=CF()
    command=dict(valid=True,stamp=1.,valid_until=1.15,vx=.1,vy=-.2,height=1.2,yaw_rate=math.pi/2)
    radio.send(command,1.05)
    assert radio.cf.commander.values==pytest.approx((.1,-.2,90.,1.2))
    with pytest.raises(ValueError): radio.send(command,1.2)


def test_crtp_payload_limits():
    sizes={'float':4,'uint32_t':4,'uint16_t':2,'int16_t':2,'uint8_t':1,'int8_t':1}
    assert all(sum(sizes[t] for _,t in v)<=26 for _,_,v in BLOCKS)


def test_camera_loss_invalidates_motion():
    ref,cfg=fixture(); r=Runtime(ref,cfg)
    feed(r.estimator)
    assert r.tick(1.)['reason']=='camera_stale_or_missing'
    r.last_image_stamp=1.
    assert r.tick(1.05)['valid']
    feed(r.estimator,1.1)
    r.last_image_stamp=0.
    c=r.tick(1.1)
    assert not c['valid'] and c['phase']=='ABORT_HOLD'


def test_no_reference_gate_shortcut_and_corridor_check():
    ref,cfg=fixture(); r=Runtime(ref,cfg); state,_=feed(r.estimator)
    r.mission.index=4
    c=r.mission.command(1.,state)
    assert not c['valid'] and 'reference_event' in c['reason']
    state.position=np.array([.05,4,1.5])
    assert corridor_reason(ref,cfg,state,np.zeros(3)) is None
    state.position[0]=-.01
    assert corridor_reason(ref,cfg,state,np.zeros(3))=='map_boundary_exceeded'


@pytest.mark.parametrize('prefix_kind',['none','orphan','partial'])
def test_nano_full_buffer_assembly_and_crc(prefix_kind):
    from cf_mission1.camera import NanoCamera
    import zlib
    data=bytearray(148+25600)
    struct.pack_into('<BHHBBBI',data,0,10,160,160,1,0,9,100)
    chunks=[bytes([0x10])+struct.pack('<BII2x',1,len(data),zlib.crc32(data))+data[:1000]]
    chunks += [b'\x11\0\0\0'+data[i:i+1000] for i in range(1000,len(data),1000)]
    prefix=[]
    if prefix_kind=='orphan':prefix=[b'\x11\0\0\0'+b'partial frame']*3
    if prefix_kind=='partial':prefix=[chunks[0],chunks[1]]
    wire=b''.join(struct.pack('<HBB',len(c),0x63,6)+c for c in prefix+chunks)
    class Socket:
        def __init__(self,b): self.b=io.BytesIO(b)
        def recv(self,n): return self.b.read(min(n,17))
    camera=NanoCamera.__new__(NanoCamera)
    camera.sock=Socket(wire); camera.previous_tick=None; camera.previous_host=None
    image,stamp=camera.receive()
    assert image.shape==(160,160)
    corrupt=bytearray(wire); corrupt[-1]^=1
    camera.sock=Socket(corrupt); camera.previous_tick=None
    with pytest.raises(ProtocolError,match='CRC'):
        camera.receive()


def test_camera_arrival_jitter_does_not_disconnect_viewer_compatible_stream(monkeypatch):
    from cf_mission1 import camera as module
    import zlib
    def frame(tick):
        data=bytearray(148+25600)
        struct.pack_into('<BHHBBBI',data,0,10,160,160,1,0,9,tick)
        chunks=[b'\x10'+struct.pack('<BII2x',1,len(data),zlib.crc32(data))+data[:1000]]
        chunks += [b'\x11\0\0\0'+data[i:i+1000] for i in range(1000,len(data),1000)]
        return b''.join(struct.pack('<HBB',len(c),0x63,6)+c for c in chunks)
    class Socket:
        def __init__(self):self.b=io.BytesIO(frame(100)+frame(100100)+frame(100100))
        def recv(self,n):
            clock[0]+=.03  # Fragmented frame assembly takes more than 1s.
            return self.b.read(n)
    clock=[1.]
    monkeypatch.setattr(module.time,'monotonic',lambda:clock[0])
    camera=module.NanoCamera.__new__(module.NanoCamera)
    camera.sock=Socket();camera.previous_tick=None;camera.previous_host=None
    assert camera.receive()[0].shape==(160,160)
    clock[0]+=1.4
    assert camera.receive()[0].shape==(160,160)
    # Viewer receiver does not reject frames by capture timestamp either.
    assert camera.receive()[0].shape==(160,160)


def test_camera_uses_viewer_blocking_receive(monkeypatch):
    from cf_mission1 import camera as module
    class Socket:
        def setsockopt(self,*args):pass
        def settimeout(self,value):self.timeout=value
    sock=Socket()
    monkeypatch.setattr(module.socket,'create_connection',lambda *args,**kwargs:sock)
    module.NanoCamera('test-host')
    assert sock.timeout is None
