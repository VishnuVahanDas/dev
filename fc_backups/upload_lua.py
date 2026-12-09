#!/usr/bin/env python3
"""Upload a Lua script to the FC's APM/scripts over MAVFTP (via mavlink-router's tools port).

    .venv/bin/python ~/Documents/dev/fc_backups/upload_lua.py [path.lua]   # default: srcfs_gps_fallback.lua

The FC loads scripts at boot: reboot it afterwards (fc_profile.py gps|ngps does). Refuses if armed.
"""
import os
import sys
import time

from pymavlink import mavftp, mavutil

LUA = sys.argv[1] if len(sys.argv) > 1 else \
    "/home/vyom/Documents/dev/ngps_flight/lua_scripts/srcfs_gps_fallback.lua"
m = mavutil.mavlink_connection("udpin:127.0.0.1:14552", source_system=250)
hb, end = None, time.time() + 30
while time.time() < end:
    hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
    if hb and hb.get_srcComponent() == 1 and hb.type != mavutil.mavlink.MAV_TYPE_GCS:
        break
else:
    sys.exit("no vehicle heartbeat")
if hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
    sys.exit("vehicle is ARMED - refusing")
m.target_system, m.target_component = hb.get_srcSystem(), 1
ftp = mavftp.MAVFTP(m, m.target_system, m.target_component)
remote = "APM/scripts/" + os.path.basename(LUA)
ftp.cmd_put([LUA, remote])
ret = ftp.process_ftp_reply("CreateFile", timeout=20)
print(f"upload {LUA} -> {remote}: {getattr(ret, 'error_code', ret)} ({os.path.getsize(LUA)} bytes)")
ftp.cmd_list(["APM/scripts"])
ftp.process_ftp_reply("ListDirectory", timeout=5)
