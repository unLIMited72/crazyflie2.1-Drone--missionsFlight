"""NanoCockpit metadata-v10 TCP reader, without embedded-state fusion.

Wire layout audited from the user's NanoCockpit lib/streamer.h and tcp.py.
TCP uint16 length counts PAYLOAD ONLY (unlike the legacy wifi-img-streamer).
"""
import socket
import struct
import time
import zlib
import numpy as np


class ProtocolError(ValueError):
    pass


def exact(sock, size):
    out = bytearray()
    while len(out) < size:
        chunk = sock.recv(size-len(out))
        if not chunk:
            raise EOFError('camera disconnected mid-frame')
        out.extend(chunk)
    return bytes(out)


def packet(sock):
    length, route, function = struct.unpack('<HBB', exact(sock, 4))
    if not 1 <= length <= 4088 or route & 128 or function >> 6:
        raise ProtocolError('invalid NanoCockpit CPX header')
    return route, function & 63, exact(sock, length)


def decode_frame(data):
    if len(data) != 148+25600:
        raise ProtocolError('metadata-v10 + 160x160 image size required')
    version, w, h, bpp, fmt, seq, tick = struct.unpack_from('<BHHBBBI', data)
    if (version,w,h,bpp,fmt) != (10,160,160,1,0):
        raise ProtocolError('unsupported camera format; no implicit resize/flip')
    return np.frombuffer(data[148:], np.uint8).reshape(160,160).copy(), seq, tick


class NanoCamera:
    def __init__(self, host, port=5000):
        self.sock = socket.create_connection((host,port), timeout=2.)
        self.sock.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
        self.sock.setsockopt(socket.SOL_SOCKET,socket.SO_KEEPALIVE,1)
        self.sock.settimeout(None)  # Viewer: wait for bytes without receive deadline.

    def close(self):
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.sock.close()

    def receive(self):
        buf = None
        size = checksum = None
        while True:
            route, function, data = packet(self.sock)
            if function != 6:
                continue
            if route & 7 != 3 or (route >> 3) & 7 != 4:
                raise ProtocolError('unexpected camera route')
            if data[0] == 0x10:
                if len(data) < 12:
                    raise ProtocolError('short BUFFER_BEGIN')
                kind, size, checksum = struct.unpack_from('<BII', data, 1)
                if kind != 1 or size != 148+25600:
                    raise ProtocolError('unsupported buffer type/size')
                buf = bytearray(data[12:])
            elif data[0] == 0x11:
                if len(data) < 4:
                    raise ProtocolError('short BUFFER_DATA')
                if buf is None:
                    # TCP may attach while the device is sending a frame.
                    # Discard orphan fragments until the next BUFFER_BEGIN.
                    continue
                buf.extend(data[4:])
            else:
                raise ProtocolError(f'unknown streamer command 0x{data[0]:02x}')
            if len(buf) > size:
                raise ProtocolError('buffer overflow')
            if len(buf) == size:
                if checksum and (zlib.crc32(buf) or 0xffffffff) != checksum:
                    raise ProtocolError('camera CRC mismatch')
                image, seq, tick = decode_frame(buf)
                now = time.monotonic()
                self.sequence=seq
                self.device_tick=tick
                self.timing=dict(observation_time_valid=True,observation_monotonic_s=now,
                    time_uncertainty_s=0.001,timing_source='host_receive',exposure_time_known=False,
                    image_transport_delay_s=None)
                return image, now
