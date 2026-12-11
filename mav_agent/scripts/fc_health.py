#!/usr/bin/env python3
"""Pre-flight FC health: GPS, battery, EKF and the FC's own pre-arm reasons. Read only.

`vehicle_state` shows position and mode but not GPS fix or battery; this fills that gap.
Listens on mavlink-router's `tools` endpoint, so mav-agent and the GCS are not disturbed.
Asks the FC to run its pre-arm checks (MAV_CMD_RUN_PREARM_CHECKS): that only reports, it
changes nothing.

    .venv/bin/python scripts/fc_health.py            # exit 0 = ready to arm, 1 = not, 2 = no FC
    .venv/bin/python scripts/fc_health.py --connection udpin:127.0.0.1:14552
"""

from __future__ import annotations

import argparse
import sys
import time

from pymavlink import mavutil

FIX = {0: "no GPS", 1: "no fix", 2: "2D", 3: "3D", 4: "DGPS", 5: "RTK float", 6: "RTK fixed"}
SENSOR_PREARM = 0x10000000  # MAV_SYS_STATUS_PREARM_CHECK
MSG_IDS = (24, 1, 193)  # GPS_RAW_INT, SYS_STATUS, EKF_STATUS_REPORT
EKF_NEEDED = 0x1 | 0x2 | 0x4 | 0x8 | 0x10 | 0x20  # attitude, vel H/V, pos H rel/abs, pos V


def read_param(m, sysid: int, name: str) -> float | None:
    m.mav.param_request_read_send(sysid, 1, name.encode(), -1)
    end = time.time() + 3
    while time.time() < end:
        r = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
        if r and r.param_id == name:
            return r.param_value
    return None


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--connection", default="udpin:127.0.0.1:14552", help="router 'tools' endpoint")
    a = p.parse_args()

    m = mavutil.mavlink_connection(a.connection, source_system=250, source_component=192)
    hb = None
    end = time.time() + 10
    while time.time() < end:  # the vehicle's autopilot, not a GCS / gimbal / ADS-B heartbeat
        hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if hb and hb.get_srcComponent() == 1 and hb.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
            break
        hb = None
    if hb is None:
        print(f"No FC heartbeat on {a.connection} (router running? FC powered?)", file=sys.stderr)
        return 2
    sysid = hb.get_srcSystem()

    for msgid in MSG_IDS:
        m.mav.command_long_send(sysid, 1, 512, 0, msgid, 0, 0, 0, 0, 0, 0)  # REQUEST_MESSAGE
    m.mav.command_long_send(sysid, 1, 401, 0, 0, 0, 0, 0, 0, 0, 0)  # RUN_PREARM_CHECKS
    got: dict[str, object] = {}
    texts: list[str] = []
    end = time.time() + 6
    while time.time() < end:
        msg = m.recv_match(blocking=True, timeout=1)
        if not msg or msg.get_srcSystem() != sysid or msg.get_srcComponent() != 1:
            continue
        t = msg.get_type()
        if t == "STATUSTEXT":
            texts.append(msg.text)
        elif t in ("GPS_RAW_INT", "SYS_STATUS", "EKF_STATUS_REPORT", "HEARTBEAT"):
            got[t] = msg
    hb = got.get("HEARTBEAT", hb)

    ok = True
    armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
    print(f"FC sysid {sysid}: {mavutil.mode_string_v10(hb)}, {'ARMED' if armed else 'disarmed'}")

    g = got.get("GPS_RAW_INT")
    if g is None:
        print("GPS      : no GPS_RAW_INT received  <-- check")
        ok = False
    else:
        good = g.fix_type >= 3 and g.satellites_visible >= 10 and g.eph < 150
        print(f"GPS      : fix {FIX.get(g.fix_type, g.fix_type)}, {g.satellites_visible} sats, "
              f"HDOP {g.eph / 100:.2f}" + ("" if good else "  <-- need 3D, 10+ sats, HDOP < 1.5"))
        ok &= good

    s = got.get("SYS_STATUS")
    arm_v = read_param(m, sysid, "BATT_ARM_VOLT")
    low_v = read_param(m, sysid, "BATT_LOW_VOLT")
    if s is None:
        print("Battery  : no SYS_STATUS received  <-- check")
        ok = False
    else:
        v = s.voltage_battery / 1000
        need = arm_v or 0.0
        print(f"Battery  : {v:.2f} V (arm needs {need:.1f} V, RTL at {low_v or 0:.1f} V, full 6S ~25.2 V)"
              + ("" if v >= need else "  <-- below arming voltage"))
        ok &= v >= need

    e = got.get("EKF_STATUS_REPORT")
    if e is None:
        print("EKF      : no EKF_STATUS_REPORT received  <-- check")
        ok = False
    else:
        good = (e.flags & EKF_NEEDED) == EKF_NEEDED and max(
            e.velocity_variance, e.pos_horiz_variance, e.pos_vert_variance, e.compass_variance) < 0.5
        print(f"EKF      : flags {e.flags:#x}, variances vel {e.velocity_variance:.2f} "
              f"posH {e.pos_horiz_variance:.2f} posV {e.pos_vert_variance:.2f} "
              f"compass {e.compass_variance:.2f}" + ("" if good else "  <-- not healthy"))
        ok &= good

    prearm = [t for t in dict.fromkeys(texts) if t.startswith("PreArm")]
    if s is not None and not s.onboard_control_sensors_health & SENSOR_PREARM and not prearm:
        prearm = ["PreArm: failing (no reason received; see the GCS messages)"]
    for t in prearm:
        print(f"Pre-arm  : {t}")
    if not prearm:
        print("Pre-arm  : passed")
    ok &= not prearm

    print("READY TO ARM" if ok else "NOT READY")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
