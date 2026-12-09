#!/usr/bin/env python3
"""Switch drone 2's FC between the GPS profile (mav-agent flights) and the ngps profile.

    .venv/bin/python ~/Documents/dev/fc_backups/fc_profile.py show
    .venv/bin/python ~/Documents/dev/fc_backups/fc_profile.py gps     # backup, set, reboot, verify
    .venv/bin/python ~/Documents/dev/fc_backups/fc_profile.py ngps
    .venv/bin/python ~/Documents/dev/fc_backups/fc_profile.py prearm  # list current PreArm failures

gps : VISO_TYPE=0 (no vision input, no "VisOdom not healthy" pre-arm), RC6_OPTION=0 (button A
      does nothing). The FC behaves as before the ngps setup.
ngps: VISO_TYPE=1, then VISO_DELAY_MS=250 after the reboot (VISO_* sub-params exist only with
      VISO_TYPE set). GPS/ngps is selected with the Herelink WHEEL (ch11, spring-centred) through
      srcfs_gps_fallback.lua (SRCFS_SW_CH=11): flick up = ngps (only if vision is healthy),
      flick down = GPS. Button A stays STABILIZE (RC6_OPTION=0 in both profiles): A could not be
      set as a ch6 toggle on this Herelink.
Unchanged in both: DDS on USB if02 (SERIAL6_PROTOCOL=45), EK3_SRC2/3 (ExtNav), SCR_ENABLE=1 and
srcfs_gps_fallback.lua (idle while source set 1 is active).

Profiles agreed with the user 2026-12-09. A full param backup is written before any change;
refuses if the vehicle is armed. Goes through mavlink-router's tools port (udpin 14552).
"""
import sys
import time

from pymavlink import mavutil

URL = "udpin:127.0.0.1:14552"
BACKUP_DIR = "/home/vyom/Documents/dev/fc_backups/"
PROFILES = {
    "gps": ({"VISO_TYPE": 0, "RC6_OPTION": 0}, {"SRCFS_SW_CH": 11}),
    "ngps": ({"VISO_TYPE": 1, "RC6_OPTION": 0}, {"VISO_DELAY_MS": 250, "SRCFS_SW_CH": 11}),
}
SHOW = ["VISO_TYPE", "VISO_DELAY_MS", "RC6_OPTION", "RC11_OPTION", "SRCFS_SW_CH", "SERIAL6_PROTOCOL", "EK3_SRC1_POSXY",
        "EK3_SRC2_POSXY", "EK3_SRC3_POSXY", "SCR_ENABLE", "SRCFS_ENABLE"]


def connect(timeout=30):
    m = mavutil.mavlink_connection(URL, source_system=250)
    end = time.time() + timeout
    while time.time() < end:
        hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
        if hb and hb.get_srcComponent() == 1 and hb.type != mavutil.mavlink.MAV_TYPE_GCS:
            m.target_system, m.target_component = hb.get_srcSystem(), 1
            m.armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            return m
    return None


def get(m, name):
    for _ in range(3):
        m.mav.param_request_read_send(m.target_system, 1, name.encode(), -1)
        end = time.time() + 1.5
        while time.time() < end:
            p = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if p and p.param_id == name:
                return p.param_value
    return None


def set_param(m, name, value):
    for _ in range(3):
        m.mav.param_set_send(m.target_system, 1, name.encode(), float(value),
                             mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        end = time.time() + 2
        while time.time() < end:
            p = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if p and p.param_id == name:
                ok = abs(p.param_value - float(value)) < 1e-3
                print(f"  {name:16s} = {p.param_value:g}  {'OK' if ok else 'MISMATCH'}")
                if ok:
                    return True
                break
    print(f"  {name:16s} FAILED")
    return False


def backup(m, tag):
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
    path = f"{BACKUP_DIR}drone2_before_profile_{tag}_{time.strftime('%Y%m%d_%H%M%S')}.param"
    with open(path, "w") as f:
        for k in sorted(params):
            f.write(f"{k},{params[k]:.6g}\n")
    print(f"backup {len(params)}/{total} -> {path}")


def prearm(m):
    m.mav.command_long_send(m.target_system, 1, mavutil.mavlink.MAV_CMD_RUN_PREARM_CHECKS,
                            0, 0, 0, 0, 0, 0, 0, 0)
    seen, end = [], time.time() + 6
    while time.time() < end:
        st = m.recv_match(type="STATUSTEXT", blocking=True, timeout=1)
        if st and st.text.startswith("PreArm") and st.text not in seen:
            seen.append(st.text)
    return seen


def show(m):
    for n in SHOW:
        v = get(m, n)
        print(f"  {n:16s} = {'absent' if v is None else f'{v:g}'}")


def reboot(m):
    m.mav.command_long_send(m.target_system, 1, mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
                            0, 1, 0, 0, 0, 0, 0, 0)
    m.close()
    print("rebooting FC...")
    time.sleep(15)
    for _ in range(20):
        m2 = connect(10)
        if m2:
            return m2
    sys.exit("FC did not come back after reboot")


if __name__ == "__main__":
    if len(sys.argv) != 2 or sys.argv[1] not in ("show", "prearm", *PROFILES):
        sys.exit(__doc__)
    want = sys.argv[1]
    m = connect()
    if m is None:
        sys.exit("no vehicle heartbeat on " + URL)
    if want == "show":
        show(m)
        sys.exit(0)
    if want == "prearm":
        print("pre-arm:", prearm(m) or "no PreArm failures reported")
        sys.exit(0)
    if m.armed:
        sys.exit("vehicle is ARMED - refusing")
    before, after = PROFILES[want]
    backup(m, want)
    print(f"profile {want}: before reboot")
    if not all([set_param(m, k, v) for k, v in before.items()]):
        sys.exit("not all params set - not rebooting")
    m = reboot(m)
    if after:
        print("after reboot")
        if not all([set_param(m, k, v) for k, v in after.items()]):
            sys.exit("post-reboot params failed")
    show(m)
    fails = prearm(m)
    print("pre-arm:", fails or "no PreArm failures reported")
