#!/usr/bin/env python3
"""Apply ngps_flight's FC configuration to drone 2 (CubeOrange+ 2D0045), user-approved 2026-12-09.

Differences from apply_ngps_params.py (old drone 40001D):
- goes through mavlink-router's tools endpoint (udpin:127.0.0.1:14552, source sysid 250);
  the router owns the FC USB port
- EKF source-set switch on RC6 = Herelink button A (ch8 is button C = GUIDED on this drone).
  A is a 2-position toggle: low -> source set 1 (GPS), high -> set 3, so set 3 mirrors set 2
  (ExtNav). The fallback Lua treats any set other than 1 as "vision".
- ATC_INPUT_TC / EK3_SRC_OPTIONS left as they are (0.10 / 0 on this drone since delivery)
- SCR_ENABLE 0 -> 1 (scripting was off on this drone)

Phase 1, then Lua upload, FC reboot, phase 2 (VISO_* sub-params exist only after VISO_TYPE + reboot).
A full parameter backup is written first. Refuses to run if the vehicle is armed.
"""
import sys
import time

from pymavlink import mavftp, mavutil

URL = "udpin:127.0.0.1:14552"
LUA = "/home/vyom/Documents/dev/ngps_flight/lua_scripts/srcfs_gps_fallback.lua"
BACKUP = "/home/vyom/Documents/dev/fc_backups/drone2_before_ngps_" + time.strftime("%Y%m%d_%H%M%S") + ".param"
PHASE1 = {
    "SERIAL6_PROTOCOL": 45,  # USB if02: SLCAN(22, unused) -> DDS for ngps
    "VISO_TYPE": 1,          # external nav (ngps publishes /ap/tf over DDS)
    "EK3_SRC2_POSXY": 6,     # set 2 = ExternalNav horizontal position
    "EK3_SRC2_YAW": 1,       # compass
    "EK3_SRC3_POSXY": 6,     # set 3 = same as set 2 (button A high)
    "EK3_SRC3_YAW": 1,
    "RC6_OPTION": 90,        # EKF source set switch on button A (ch6)
    "SCR_ENABLE": 1,         # Lua scripting for srcfs_gps_fallback.lua
}
PHASE2 = {"VISO_DELAY_MS": 250}


def connect(timeout=30):
    m = mavutil.mavlink_connection(URL, source_system=250)
    end = time.time() + timeout
    while time.time() < end:
        hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
        if hb and hb.get_srcComponent() == 1 and hb.type != mavutil.mavlink.MAV_TYPE_GCS:
            m.target_system, m.target_component = hb.get_srcSystem(), 1
            if hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                sys.exit("FC is ARMED - refusing")
            return m
    return None


def backup(m):
    m.mav.param_request_list_send(m.target_system, 1)
    params, total, last = {}, None, time.time()
    while time.time() - last < 5:
        p = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
        if p is None:
            continue
        last = time.time()
        params[p.param_id] = p.param_value
        total = p.param_count
        if total and len(params) >= total:
            break
    if not total or len(params) < total:
        sys.exit(f"incomplete backup ({len(params)}/{total}) - nothing changed")
    with open(BACKUP, "w") as f:
        for k in sorted(params):
            f.write(f"{k},{params[k]:.6g}\n")
    print(f"backup {len(params)}/{total} -> {BACKUP}")


def set_param(m, name, value, tries=3):
    for _ in range(tries):
        m.mav.param_set_send(m.target_system, 1, name.encode(), float(value),
                             mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        end = time.time() + 2
        while time.time() < end:
            p = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if p and p.param_id == name:
                ok = abs(p.param_value - float(value)) <= 1e-4 * max(1.0, abs(float(value)))
                print(f"  {name:18s} = {p.param_value:g}  {'OK' if ok else 'MISMATCH'}")
                if ok:
                    return True
                break
    print(f"  {name:18s} FAILED")
    return False


def upload_lua(m):
    ftp = mavftp.MAVFTP(m, m.target_system, m.target_component)
    ftp.cmd_mkdir(["APM/scripts"])
    ftp.process_ftp_reply("CreateDirectory", timeout=5)  # error if it exists: fine
    ftp.cmd_put([LUA, "APM/scripts/srcfs_gps_fallback.lua"])
    ret = ftp.process_ftp_reply("CreateFile", timeout=20)
    print("  lua upload:", getattr(ret, "error_code", ret))
    ftp.cmd_list(["APM/scripts"])
    ret = ftp.process_ftp_reply("ListDirectory", timeout=5)
    print("  APM/scripts:", [d.name for d in getattr(ftp, "list_result", [])] or ret)


def reboot(m):
    m.mav.command_long_send(m.target_system, 1, mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
                            0, 1, 0, 0, 0, 0, 0, 0)
    m.close()
    print("rebooting FC; waiting for it (router reconnects USB)...")
    time.sleep(15)
    for _ in range(20):
        m2 = connect(timeout=10)
        if m2:
            return m2
    sys.exit("FC did not come back after reboot")


if __name__ == "__main__":
    m = connect()
    if m is None:
        sys.exit("no vehicle heartbeat on " + URL)
    print(f"connected to sysid {m.target_system}")
    backup(m)
    print("phase 1")
    ok1 = all([set_param(m, k, v) for k, v in PHASE1.items()])
    if not ok1:
        sys.exit("phase 1 incomplete - not rebooting; check and rerun")
    upload_lua(m)
    m = reboot(m)
    print("phase 2")
    ok2 = all([set_param(m, k, v) for k, v in PHASE2.items()])
    texts, end = [], time.time() + 10
    while time.time() < end:
        st = m.recv_match(type="STATUSTEXT", blocking=True, timeout=1)
        if st:
            texts.append(st.text)
    print("statustext:", texts)
    print("RESULT:", "ALL OK" if ok1 and ok2 else "SOME FAILED")
