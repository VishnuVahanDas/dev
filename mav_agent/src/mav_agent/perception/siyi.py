"""Read-only SIYI gimbal SDK client: is the camera pointing where the tracker assumes?

follow uses it at start to check the A8's pitch against --camera-pitch (a tilted-camera
distance law flown with a level camera would back off indefinitely). It never moves the
gimbal; scripts/siyi_gimbal.py does that (stdlib-only, runs outside the venv, so the
protocol bits are repeated there).
"""

from __future__ import annotations

import socket
import struct
import time

DEFAULT_SIYI_PORT = 37260
CMD_CONFIG = 0x0A  # byte 4 motion mode, byte 5 mount (2 = upside-down)
CMD_ATTITUDE = 0x0D


def _crc16(data: bytes) -> int:
    """CRC16-CCITT/XMODEM as used by the SIYI SDK."""
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def _packet(cmd: int, seq: int) -> bytes:
    head = b"\x55\x66\x01" + struct.pack("<HH", 0, seq) + bytes([cmd])
    return head + struct.pack("<H", _crc16(head))


def _parse(pkt: bytes) -> tuple[int, bytes] | None:
    if len(pkt) < 10 or pkt[:2] != b"\x55\x66":
        return None
    (dlen,) = struct.unpack_from("<H", pkt, 3)
    if len(pkt) < 10 + dlen:
        return None
    (crc,) = struct.unpack_from("<H", pkt, 8 + dlen)
    if _crc16(pkt[: 8 + dlen]) != crc:
        return None
    return pkt[7], pkt[8 : 8 + dlen]


def _request(sock: socket.socket, addr: tuple[str, int], cmd: int, timeout: float) -> bytes | None:
    for seq in (1, 2, 3):
        sock.sendto(_packet(cmd, seq), addr)
        deadline = time.time() + timeout
        while time.time() < deadline:
            try:
                raw, _ = sock.recvfrom(1024)
            except TimeoutError:
                break
            parsed = _parse(raw)
            if parsed and parsed[0] == cmd:
                return parsed[1]
    return None


def read_gimbal_pitch(
    ip: str, port: int = DEFAULT_SIYI_PORT, timeout: float = 0.5
) -> tuple[float, bool] | None:
    """(reported pitch in deg, mount inverted) or None if the gimbal does not answer."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(timeout)
    try:
        att = _request(sock, (ip, port), CMD_ATTITUDE, timeout)
        if not att or len(att) < 6:
            return None
        _yaw, pitch, _roll = struct.unpack_from("<hhh", att)
        cfg = _request(sock, (ip, port), CMD_CONFIG, timeout)
        inverted = bool(cfg) and len(cfg) > 5 and cfg[5] == 2
        return pitch / 10.0, inverted
    except OSError:
        return None
    finally:
        sock.close()


def _wrap(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def pitch_error(reported: float, target: float, inverted: bool) -> float:
    """|reported - target| in deg; an upside-down mount reports pitch mirrored (180 - p)."""
    cands = [target] + ([180.0 - target, -180.0 - target] if inverted else [])
    return min(abs(_wrap(reported - c)) for c in cands)
