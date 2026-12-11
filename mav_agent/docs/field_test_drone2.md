# Field test checklist: drone 2 (mav-agent + Herelink)

First outdoor flight of mav-agent on drone 2 (CubeOrange+ `2D0045`, Orin NX, SIYI A8, Herelink).
Prepared 2026-12-09. The geofence stays **off** for this flight (team decision).

## Roles

- **Pilot:** holds the Herelink the whole time and can take over at any moment.
- **Operator:** on the GCS laptop (Windows, through the Herelink ground unit):
  - a terminal with `ssh vyom@192.168.144.30` for the mav-agent commands (`scripts/mav.sh ...`);
  - **Mission Planner** for telemetry: mode, altitude, battery, GPS and the FC's messages.
  - Every command in this checklist is typed in the SSH session, on the Orin.

## Taking over (pilot)

| Button | Mode | Use |
|---|---|---|
| **D** | LOITER | Holds position. **First reaction to any problem.** |
| **Home** | RTL | Climbs to 15 m and flies back to the take-off point |
| **B** | ALT_HOLD | Manual, holds altitude only (no GPS needed) |
| **A** | STABILIZE | Full manual |
| **Wheel** (ch11) | *GPS / ngps switch* | Not used in this test (GPS profile: the FC ignores it and says "wheel up ignored: gps profile") |
| **C** (hold ½ s) | GUIDED | Gives control **back** to mav-agent |

- Pressing A, B, D or Home **locks mav-agent out at once**: it refuses all commands until C is pressed.
- After C the drone just hovers until mav-agent sends a new command. It does not resume an old move or follow.
- The FC starts up in **GUIDED**. Stick arming is refused in GUIDED, so **press D (or B) before a manual take-off**.

## Automatic safety (FC)

- RC link lost: RTL.
- **Ground station lost (5 s): RTL** while in GUIDED (mav-agent) or AUTO. In LOITER / ALT_HOLD / STABILIZE the
  drone carries on (`FS_GCS_ENABLE=1`, `FS_GCS_TIMEOUT=5`, `FS_OPTIONS=16`). So during mav-agent flights:
  **don't close Mission Planner, and don't let the laptop sleep** (plug it in, turn sleep off).
- **If the SSH session drops, mav-agent keeps going.** A running `follow` or `move_velocity` runs on the Orin and
  does not need the laptop. The pilot presses **D** to stop it. Then reconnect SSH and run `scripts/mav.sh stop`.
- Battery 21.0 V: RTL. Battery 19.8 V: LAND.
- In GUIDED, if mav-agent stops sending commands for 3 s, the drone stops.
- RTL climbs to **15 m**: fly where nothing nearby is taller.
- **No geofence**: keep moves small (2 m or less) and stay in line of sight.

---

## 0. Before leaving (at the bench)

1. **The laptop must reach the Orin through the Herelink.** Connect the laptop to the Herelink ground unit, then check:
   ```
   ping 192.168.144.30
   ssh vyom@192.168.144.30
   ```
   **Do not go to the field until this works.** Without it no mav-agent command can be sent.
   Then open Mission Planner on the laptop: it must show the drone (mode, GPS, battery) through the Herelink.
   The Orin sends GCS MAVLink to **192.168.144.40** (`config/mavlink-router/orin.conf`). If the laptop gets a
   different IP through the Herelink (`ipconfig`), Mission Planner may not get the Orin's stream: fix that
   address (or the laptop's IP) before going out.
2. Batteries charged (6S, about 25 V; the FC refuses to arm below **22.8 V**, `BATT_ARM_VOLT`). Props and tools packed. Herelink charged.
3. On the Herelink, the follow video is set to `rtsp://192.168.144.30:8555/follow`.
4. **The FC is in the GPS profile** (no ngps input, button A does nothing). On the Orin:
   ```
   cd ~/Documents/dev/mav_agent
   .venv/bin/python ~/Documents/dev/fc_backups/fc_profile.py show     # VISO_TYPE = 0 (gps profile)
   .venv/bin/python ~/Documents/dev/fc_backups/fc_profile.py gps      # only if not: backup + FC reboot
   ```

## 1. Power-up checks at the field

Put the drone in an open area. **Props on, Herelink on, pilot ready.** Laptop plugged in, sleep off,
Mission Planner connected. On the laptop, SSH into the Orin and run:

```bash
cd ~/Documents/dev/mav_agent
systemctl is-active mav-agent-router qwen-vl mav-agent-mcp   # all three: "active"
scripts/mav.sh connect
scripts/mav.sh status            # "Connected: True", shows the flight mode
.venv/bin/python scripts/fc_health.py   # GPS, battery, EKF, FC pre-arm: must end "READY TO ARM"
python3 scripts/siyi_gimbal.py tilt --pitch -45   # camera 45 deg down, must end OK
```

`fc_health.py` is read only (`vehicle_state` does not show GPS or battery). It needs a 3D fix with
10+ satellites, the battery at or above 22.8 V, a healthy EKF and no "PreArm:" reasons from the FC.
Common reasons: "RC not found" = the Herelink controller is off or not linked (turn it on; without RC
the RC-loss failsafe can't protect the flight), "Battery 1 below minimum arming voltage" = swap the pack.
"DDS: No ping response" is normal in the GPS profile.

The camera is tilted 45° down (service `CAMERA_PITCH=-45`). With `keep_distance`, follow then holds the
person's **feet on the middle row** of the image, which at a held altitude means a ground distance about
equal to the altitude (4 m up = about 4 m away). `follow` checks the gimbal and refuses with
"Gimbal pitch is ..." if it is not at -45; run the `tilt` line again then.
For the old forward camera: `lock-forward` here and `CAMERA_PITCH=0` in the service.

The Herelink must show the camera with "mav-agent: idle" in the corner, looking down at the ground ahead.
Before arming, `status` may show a relative altitude far from 0 (home was set at boot and has drifted);
arming resets it.

## 2. Manual check flight (pilot only)

1. Press **D** (LOITER), arm with the sticks, take off to about 3 m. Hover 30 s and check that it holds position.
2. Press **Home** (RTL): it climbs to 15 m and returns over the take-off point. Press **D** to stop the RTL.
3. Land with the sticks and disarm.

## 3. mav-agent flight (operator; pilot's thumb near D)

```bash
scripts/mav.sh arm_takeoff altitude=3                 # GUIDED, arm, climb to 3 m
scripts/mav.sh status                                 # Altitude (rel) about 3 m: if not, land (press D) and check
scripts/mav.sh move_to_position x=2 y=0 z=0           # 2 m forward
scripts/mav.sh move_to_position x=-2 y=0 z=0          # 2 m back
scripts/mav.sh move_to_position x=0 y=2 z=0           # 2 m right
scripts/mav.sh set_yaw_rate yaw_rate=0.3 duration=3   # slow turn right
scripts/mav.sh status
```

`x` = forward, `y` = right, `z` = down (metres, body frame). `z=0` keeps the altitude.

## 4. Override test (most important)

```bash
scripts/mav.sh move_velocity vx=0.5 duration=6        # slow forward
```

1. **While it moves, the pilot presses D.** Expected: the drone stops and holds in LOITER.
2. `scripts/mav.sh move_to_position x=1 y=0 z=0`. Expected: **refused** ("Pilot/GCS has control").
3. **The pilot holds C** (GUIDED).
4. `scripts/mav.sh move_to_position x=1 y=0 z=0`. Expected: **works**.

## 5. Vision

```bash
scripts/mav.sh describe
scripts/mav.sh describe prompt="Is there a person in view? Where?"
```

## 6. Follow: yaw only (at the 3 m from step 3; person about 3-5 m in front)

At 3 m with the camera at -45 the ground in view is about 1 m to 8 m ahead. The person must be in the
image before `follow`: check the Herelink.

```bash
scripts/mav.sh follow query="person in <colour> shirt"
```

1. Herelink shows a **yellow blinking box** with "CONFIRM TARGET" and a countdown. The drone does **not** move yet.
   The bottom line shows the **estimated target position**: "target 3.1 m, brg 131  26.72..., 78.81..." (distance
   from the drone, compass bearing, lat/lon). It is an estimate from the camera angle and altitude, for display
   only. Pace out the real distance once and note both (the camera's field of view is not yet calibrated).
2. **Right person?** Run `scripts/mav.sh follow_confirm`. The box turns **green**, and the person walks slowly left and right. Expected: the drone **turns** to keep them centred. No forward motion, no height change.
3. **Wrong person?** Run `scripts/mav.sh stop` and try a more specific description.
4. Not confirmed within 20 s: it cancels by itself and nothing is sent.
5. To end: `scripts/mav.sh stop`.

## 7. Follow with distance keeping (only if step 6 went well)

```bash
scripts/mav.sh follow query="person in <colour> shirt" keep_distance=true
scripts/mav.sh follow_confirm
```

The person walks slowly toward and away from the drone. Expected: the drone settles with the person's
feet near the middle of the image (about 3 m away at 3 m height), backs off and follows at 0.5 m/s
at most, at constant height. The overlay shows "keep distance, cam -45 deg". `target_size` is not used
with the tilted camera. To follow from farther away, fly higher (at -45 the distance is about the altitude).
If the person walks right under the drone (feet cut off at the bottom of the image) it backs off at 0.5 m/s.

```bash
scripts/mav.sh stop
```

## 8. Land

```bash
scripts/mav.sh land          # or: scripts/mav.sh rtl
```

After the flight, copy the FC log (SD card, or download it in Mission Planner) and note anything unexpected, with the time.

---

## Quick abort

- **Pilot:** press **D** (or **Home** for RTL).
- **Operator:** `scripts/mav.sh stop`, then `scripts/mav.sh land`.
- **SSH or laptop link lost:** the pilot presses **D** right away (mav-agent keeps running on the Orin; after 5 s
  without the GCS the FC goes to RTL by itself if it is still in GUIDED).

## Reference

- On the Orin, `scripts/mav.sh list` shows all commands and their arguments. Arguments are `key=value`; quote values with spaces.
- Follow video on the Herelink shows:
  - **yellow**: waiting for confirmation;
  - **green**: following, with the speed and yaw being sent;
  - bottom line: estimated target distance, bearing and lat/lon (white ring = the feet point it is measured from;
    no line below 1.5 m altitude). Also in `scripts/mav.sh status`;
  - **red**: follow ended, with the reason.
- Video URL: `rtsp://192.168.144.30:8555/follow`. It can also be opened on the laptop (e.g. VLC) as a second view.
- Setup details are in `mav_agent/agent.md`.
