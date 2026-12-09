#!/usr/bin/env python3
"""Apply ngps_flight's FC configuration to the CubeOrange+ (user-approved 2026-11-21).

Phase 1 (before reboot): DDS on USB if02 (SERIAL6), vision as EKF source set 2, RC8 = source-set
switch, restore two values that 4.8's new defaults changed, upload srcfs_gps_fallback.lua.
Reboot. Phase 2: VISO_* sub-parameters (they only exist after VISO_TYPE is set and the FC reboots).
Each set is confirmed by the FC's PARAM_VALUE echo. Rollback: load the pre-flash backup file in a GCS.
"""
import sys
import time

from pymavlink import mavftp, mavutil

DEV = "/dev/serial/by-id/usb-CubePilot_CubeOrange+_40001D000E51333338373339-if00"
LUA = "/home/vyom/Documents/dev/ngps_flight/lua_scripts/srcfs_gps_fallback.lua"

PHASE1 = {
    "SERIAL6_PROTOCOL": 45,   # USB if02 (OTG2): SLCAN(22) -> DDS. CAN_SLCAN_CPORT=0, so SLCAN was unused
    "VISO_TYPE": 1,           # MAVLink/DDS external nav (ngps publishes /ap/tf)
    "EK3_SRC2_POSXY": 6,      # source set 2 = ExternalNav horizontal position
    "EK3_SRC2_VELXY": 0,
    "EK3_SRC2_POSZ": 1,       # baro
    "EK3_SRC2_VELZ": 0,
    "EK3_SRC2_YAW": 1,        # compass (was 0 = none; set 2 needs a yaw source)
    "RC8_OPTION": 90,         # EKF source set switch (first free channel 7-16; RC7=RTL)
    "SCR_ENABLE": 1,          # already 1
    "ATC_INPUT_TC": 0.15,     # 4.8 default is 0.10; keep pre-flash behaviour
    "EK3_SRC_OPTIONS": 1,     # 4.8 default is 0; keep pre-flash behaviour
}
PHASE2 = {"VISO_DELAY_MS": 250, "VISO_QUAL_MIN": 0}


def connect():
    m = mavutil.mavlink_connection(DEV, baud=115200)
    hb = m.wait_heartbeat(timeout=20)
    if hb is None:
        sys.exit("no heartbeat")
    if hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
        sys.exit("FC is ARMED - refusing")
    return m


def set_param(m, name, value, tries=3):
    for _ in range(tries):
        m.param_set_send(name, float(value))
        end = time.time() + 2
        while time.time() < end:
            msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if msg is None:
                continue
            pid = msg.param_id if isinstance(msg.param_id, str) else msg.param_id.decode()
            if pid.rstrip("\x00") == name:
                ok = abs(msg.param_value - float(value)) <= 1e-4 * max(1.0, abs(float(value)))
                print(f"  {name:18s} = {msg.param_value:g}  {'OK' if ok else 'MISMATCH'}")
                if ok:
                    return True
                break
    print(f"  {name:18s} FAILED")
    return False


def apply(m, params):
    return all([set_param(m, k, v) for k, v in params.items()])


def upload_lua(m):
    ftp = mavftp.MAVFTP(m, m.target_system, m.target_component)
    ftp.cmd_mkdir(["APM/scripts"])  # fine if it exists
    ret = ftp.cmd_put([LUA, "APM/scripts/srcfs_gps_fallback.lua"])
    ret = ftp.process_ftp_reply("CreateFile", timeout=20)
    print("  lua upload:", ret.return_code if hasattr(ret, "return_code") else ret)
    ftp.cmd_list(["APM/scripts"])
    ftp.process_ftp_reply("ListDirectory", timeout=5)


def reboot(m):
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 0, 1, 0, 0, 0, 0, 0, 0)
    m.close()
    time.sleep(12)
    for _ in range(30):
        try:
            return connect()
        except Exception:
            time.sleep(2)
    sys.exit("FC did not come back after reboot")


if __name__ == "__main__":
    m = connect()
    print(f"connected sysid {m.target_system}; phase 1")
    ok1 = apply(m, PHASE1)
    upload_lua(m)
    print("rebooting FC")
    m = reboot(m)
    print("phase 2")
    ok2 = apply(m, PHASE2)
    texts, end = [], time.time() + 8
    while time.time() < end:  # catch boot STATUSTEXT, e.g. "SRCFS: GPS fallback loaded"
        st = m.recv_match(type="STATUSTEXT", blocking=True, timeout=1)
        if st:
            texts.append(st.text)
    print("statustext:", [t for t in texts if "SRCFS" in t or "DDS" in t or "Lua" in t or "Scripting" in t])
    print("RESULT:", "ALL OK" if ok1 and ok2 else "SOME FAILED")
