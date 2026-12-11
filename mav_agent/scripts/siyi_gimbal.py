#!/usr/bin/env python3
"""SIYI A8 mini helper: make the gimbal behave like a hard-mounted camera for mav-agent.

mav-agent's visual servoing (tracker.py) assumes a camera rigidly fixed to the airframe,
looking forward: horizontal image error -> body yaw rate, vertical error -> climb rate.
On a gimbal that means: FPV mode (gimbal follows body roll/pitch/yaw) + centered (0, 0).

The same A8 is switched per mission: ngps_flight needs it nadir instead (pitch -90 deg, yaw
following the airframe so image-up tracks heading) -> follow mode + pitch -90 (`look-down`).

mav-agent can also fly with the camera tilted down (`tilt`, default -45): follow mode, so pitch
is stabilized (it doesn't swing when the drone tilts to fly forward) and yaw follows the nose.
Start mav-agent with the same --camera-pitch so follow uses the feet-row distance law.

Talks the SIYI gimbal SDK over UDP (camera default 192.168.144.25:37260). Stdlib only.

    python scripts/siyi_gimbal.py info          # firmware, mode, attitude, stream codec
    python scripts/siyi_gimbal.py lock-forward  # FPV mode + center + verify  (default; mav-agent)
    python scripts/siyi_gimbal.py look-down     # follow mode + pitch -90 + verify  (ngps_flight)
    python scripts/siyi_gimbal.py tilt --pitch -45  # follow mode + pitch -45 + verify  (mav-agent, tilted)
    python scripts/siyi_gimbal.py center
    python scripts/siyi_gimbal.py mode {lock,follow,fpv}

--yaw-offset DEG (or env SIYI_YAW_OFFSET_DEG): the yaw the gimbal REPORTS when the camera physically
points along the nose. Some A8s report a constant offset after calibration (e.g. -8.0 while visibly
straight). Yaw targets and the +/-3 deg check are taken relative to it. Default 0.
"""

from __future__ import annotations

import argparse
import os
import socket
import struct
import sys
import time

DEFAULT_IP = "192.168.144.25"
DEFAULT_PORT = 37260

CMD_FIRMWARE = 0x01
CMD_CENTER = 0x08
CMD_PHOTO_VIDEO = 0x0C  # data: 3=lock mode, 4=follow mode, 5=FPV mode
CMD_ATTITUDE = 0x0D
CMD_SET_ANGLES = 0x0E
CMD_CONFIG = 0x0A  # gimbal config info (includes motion mode)
CMD_ENCODE_PARAMS = 0x20

MODES = {"lock": 3, "follow": 4, "fpv": 5}
MOTION_MODE_NAMES = {0: "lock", 1: "follow", 2: "fpv"}
ENC_NAMES = {1: "H.264", 2: "H.265"}


def crc16(data: bytes) -> int:
    """CRC16-CCITT/XMODEM (poly 0x1021, init 0) as used by the SIYI SDK."""
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def build_packet(cmd: int, data: bytes = b"", seq: int = 0) -> bytes:
    head = b"\x55\x66" + bytes([1]) + struct.pack("<HH", len(data), seq) + bytes([cmd]) + data
    return head + struct.pack("<H", crc16(head))


def parse_packet(pkt: bytes) -> tuple[int, bytes] | None:
    if len(pkt) < 10 or pkt[:2] != b"\x55\x66":
        return None
    (dlen,) = struct.unpack_from("<H", pkt, 3)
    if len(pkt) < 8 + dlen + 2:
        return None
    body = pkt[: 8 + dlen]
    (crc,) = struct.unpack_from("<H", pkt, 8 + dlen)
    if crc16(body) != crc:
        return None
    return pkt[7], pkt[8 : 8 + dlen]


class Siyi:
    def __init__(self, ip: str, port: int, timeout: float = 1.0) -> None:
        self.addr = (ip, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(timeout)
        self.seq = 0

    def request(self, cmd: int, data: bytes = b"", retries: int = 3) -> bytes | None:
        for _ in range(retries):
            self.seq = (self.seq + 1) & 0xFFFF
            self.sock.sendto(build_packet(cmd, data, self.seq), self.addr)
            deadline = time.time() + self.sock.gettimeout()
            while time.time() < deadline:
                try:
                    raw, _ = self.sock.recvfrom(1024)
                except TimeoutError:
                    break
                parsed = parse_packet(raw)
                if parsed and parsed[0] == cmd:
                    return parsed[1]
        return None

    def firmware(self) -> str | None:
        d = self.request(CMD_FIRMWARE)
        if not d or len(d) < 8:
            return None
        cam, gim = struct.unpack_from("<II", d)
        v = lambda x: f"{(x >> 16) & 0xFF}.{(x >> 8) & 0xFF}.{x & 0xFF}"
        return f"camera {v(cam)}, gimbal {v(gim)}"

    def attitude(self) -> tuple[float, float, float] | None:
        d = self.request(CMD_ATTITUDE)
        if not d or len(d) < 6:
            return None
        yaw, pitch, roll = struct.unpack_from("<hhh", d)
        return yaw / 10.0, pitch / 10.0, roll / 10.0

    def motion_mode(self) -> str | None:
        d = self.request(CMD_CONFIG)
        if not d or len(d) < 5:
            return None
        return MOTION_MODE_NAMES.get(d[4], f"unknown({d[4]})")

    def mount_inverted(self) -> bool:
        """True if the camera is configured for an upside-down mount (0x0A byte 5 == 2).

        Inverted A8s flip the image themselves but report a level gimbal as pitch ~ +/-180.
        """
        d = self.request(CMD_CONFIG)
        return bool(d) and len(d) > 5 and d[5] == 2

    def encode_params(self, stream: int = 1) -> str | None:
        d = self.request(CMD_ENCODE_PARAMS, bytes([stream]))
        if not d or len(d) < 8:
            return None
        _, enc, w, h, kbps = struct.unpack_from("<BBHHH", d)
        fps = f" @{d[8]}fps" if len(d) > 8 else ""  # frame rate only on newer firmware
        return f"{ENC_NAMES.get(enc, enc)} {w}x{h} {kbps}kbps{fps}"

    def set_mode(self, name: str) -> bool:
        self.request(CMD_PHOTO_VIDEO, bytes([MODES[name]]))
        time.sleep(0.5)
        return self.motion_mode() in (None, name)  # None: firmware lacks 0x0A, can't verify

    def center(self) -> bool:
        d = self.request(CMD_CENTER, b"\x01")
        return bool(d) and d[0] == 1

    def set_angles(self, yaw_deg: float, pitch_deg: float) -> None:
        self.request(CMD_SET_ANGLES, struct.pack("<hh", int(yaw_deg * 10), int(pitch_deg * 10)))


def _wrap(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def pitch_error(reported: float, target: float, inverted: bool) -> float:
    """|reported - target| in degrees; on inverted mounts the reported pitch is mirrored (180 - p)."""
    cands = [target] + ([180.0 - target, -180.0 - target] if inverted else [])
    return min(abs(_wrap(reported - c)) for c in cands)


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("action", nargs="?", default="lock-forward",
                   choices=("info", "lock-forward", "look-down", "tilt", "center", "mode"))
    p.add_argument("mode", nargs="?", choices=tuple(MODES))
    p.add_argument("--ip", default=DEFAULT_IP)
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--pitch", type=float, default=-45.0,
                   help="tilt: camera pitch in deg, negative = down (default -45)")
    p.add_argument("--yaw-offset", type=float, default=float(os.environ.get("SIYI_YAW_OFFSET_DEG", "0")),
                   help="reported yaw (deg) when the camera points straight ahead (env SIYI_YAW_OFFSET_DEG)")
    a = p.parse_args()
    yaw0 = a.yaw_offset

    g = Siyi(a.ip, a.port)
    fw = g.firmware()
    if fw is None:
        print(f"No reply from SIYI SDK at {a.ip}:{a.port} (camera powered? ethernet link up?)",
              file=sys.stderr)
        return 1
    print(f"Firmware: {fw}")
    if yaw0:
        print(f"Yaw offset: {yaw0:+.1f} deg (reported yaw when pointing straight ahead)")
    inverted = g.mount_inverted()
    if inverted:
        print("Mount: upside-down (pitch readings are mirrored; image is flipped by the camera)")

    if a.action == "mode":
        if not a.mode:
            p.error("mode requires one of: " + ", ".join(MODES))
        print(f"Set mode {a.mode}: {'ok' if g.set_mode(a.mode) else 'NOT CONFIRMED'}")
    elif a.action == "center":
        print(f"Center: {'ok' if g.center() else 'no ack'}")
    elif a.action in ("look-down", "tilt"):
        pitch = -90.0 if a.action == "look-down" else a.pitch
        if not -90.0 <= pitch <= 0.0:
            p.error("--pitch must be between -90 and 0 (negative = down)")
        ok_mode = g.set_mode("follow")
        g.set_angles(yaw0, pitch)
        time.sleep(2.0)
        att = g.attitude()
        print(f"Follow mode: {'ok' if ok_mode else 'NOT CONFIRMED'}  target pitch {pitch:.1f}")
        if att:
            print(f"Attitude yaw={att[0]:.1f} (vs straight {_wrap(att[0] - yaw0):+.1f}) "
                  f"pitch={att[1]:.1f} roll={att[2]:.1f} deg")
        if not ok_mode or (att and (abs(_wrap(att[0] - yaw0)) > 3 or pitch_error(att[1], pitch, inverted) > 3)):
            what = ("nadir/follow; ngps_flight assumes a straight-down camera" if a.action == "look-down"
                    else f"at {pitch:.0f} deg/follow; mav-agent --camera-pitch {pitch:.0f} assumes it")
            print(f"WARNING: gimbal not confirmed {what}.", file=sys.stderr)
            return 2
    elif a.action == "lock-forward":
        ok_mode = g.set_mode("fpv")
        g.center()
        g.set_angles(yaw0, 0.0)
        time.sleep(2.5)  # 1.5 s was not enough coming back from a -45 tilt (read -4.2, then -1.7)
        att = g.attitude()
        print(f"FPV mode: {'ok' if ok_mode else 'NOT CONFIRMED'}")
        if att:
            print(f"Attitude yaw={att[0]:.1f} (vs straight {_wrap(att[0] - yaw0):+.1f}) "
                  f"pitch={att[1]:.1f} roll={att[2]:.1f} deg")
        if not ok_mode or (att and (abs(_wrap(att[0] - yaw0)) > 3 or pitch_error(att[1], 0.0, inverted) > 3)):
            print("WARNING: gimbal not confirmed centered/FPV; follow assumes a fixed forward camera.",
                  file=sys.stderr)
            return 2

    print(f"Mode: {g.motion_mode() or 'unknown'}  Attitude: {g.attitude()}")
    print(f"Main stream: {g.encode_params(1) or 'unknown'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
