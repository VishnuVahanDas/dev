#!/usr/bin/env python3
"""READ-ONLY: log RC ch5-ch16 changes, FC flight-mode changes and FC STATUSTEXT messages.

For checking Herelink buttons (A=ch6 GPS/ngps switch, B=ch7, C=ch8 GUIDED, D=ch10) and the
EKF source switch / srcfs_gps_fallback.lua messages. Uses mavlink-router's tools endpoint.

    .venv/bin/python ~/Documents/dev/fc_backups/watch_rc_modes.py [seconds]
"""
import sys
import time

from pymavlink import mavutil

MODES = {0: "STABILIZE", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL", 9: "LAND",
         15: "AUTOTUNE", 16: "POSHOLD", 17: "BRAKE", 21: "SMART_RTL"}
DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 180
m = mavutil.mavlink_connection("udpin:127.0.0.1:14552", source_system=250)
hb = None
while hb is None or hb.get_srcComponent() != 1 or hb.type == mavutil.mavlink.MAV_TYPE_GCS:
    hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=10)
    if hb is None:
        sys.exit("no vehicle heartbeat")
sysid = hb.get_srcSystem()
m.mav.request_data_stream_send(sysid, 1, mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS, 10, 1)
last_rc, last_mode, t0 = None, None, time.time()
print(f"watching {DUR:.0f}s", flush=True)
while time.time() - t0 < DUR:
    msg = m.recv_match(type=["RC_CHANNELS", "HEARTBEAT", "STATUSTEXT"], blocking=True, timeout=1)
    if msg is None:
        continue
    ts = time.strftime("%H:%M:%S")
    kind = msg.get_type()
    if kind == "STATUSTEXT":
        if "DDS" not in msg.text:
            print(f"{ts} FC says: {msg.text}", flush=True)
    elif kind == "HEARTBEAT":
        if msg.get_srcSystem() == sysid and msg.get_srcComponent() == 1:
            mode = MODES.get(msg.custom_mode, msg.custom_mode)
            if mode != last_mode:
                print(f"{ts} MODE -> {mode}", flush=True)
                last_mode = mode
    else:
        rc = tuple(getattr(msg, f"chan{i}_raw") for i in range(5, 17))
        if last_rc is None or any(abs(a - b) > 40 for a, b in zip(rc, last_rc)):
            print(f"{ts} " + " ".join(f"ch{i}={v}" for i, v in zip(range(5, 17), rc)), flush=True)
            last_rc = rc
print("done", flush=True)
