# agent.md: mav-agent on the Orin NX + SIYI A8

Working notes for agents and developers on this repo. Covers what the code does, how it is
set up on this vehicle (Jetson Orin NX + SIYI A8 mini over Ethernet), how to run and test it,
and where the README and the code disagree. Last verified 2026-12-07 (router + A8 stream).

## 1. What this is

`mav-agent` exposes an ArduPilot Copter as a set of **skills** (connect, arm_takeoff,
move_to_position, follow, ...). The same skill registry is served three ways:

| Front end | Command | Needs |
|---|---|---|
| MCP HTTP server (external agents: Claude Code, Cursor, ...) | `mav-cli --mcp` | nothing extra |
| LangGraph TUI (natural language) | `mav-cli` | `OPENAI_API_KEY` (even for `!direct` commands) |
| Python API | `DroneSession(...).dispatch_skill(name, args)` | - |

Vision skills (`describe`, `follow`) call **Qwen-VL** through an OpenAI-compatible API
(local vLLM, or Alibaba DashScope with `--qwen-api remote` + `ALIBABA_API_KEY`).

**Camera: forward or tilted down (`--camera-pitch`, since 2026-12-11).** `tracker.py` maps horizontal
pixel error to body yaw rate and holds altitude. For `keep_distance` it holds the box height with a forward
camera (`--camera-pitch 0`: A8 in FPV, centred, `scripts/siyi_gimbal.py lock-forward`), or the target's
feet row with a tilted one (`--camera-pitch -45`: A8 in follow mode at -45, `siyi_gimbal.py tilt --pitch -45`).
See "Tilted camera" in section 9.

## 2. Code map (`src/mav_agent/`)

| Path | Role |
|---|---|
| `cli/humancli.py` | `mav-cli` entry point: argparse, Textual TUI, `--mcp` switch |
| `defaults.py` | All defaults (connection, ports, Qwen URL/model, OpenAI model, timeouts) |
| `session.py` | `DroneSession`: owns backend, frame source, FollowController; global dispatch lock |
| `skills/registry.py` | `register_skill`, pydantic arg models, `dispatch` (capability check) |
| `skills/{flight,vision,meta}.py` | Built-in skills. Third-party skills: entry point group `mav_agent.skills` |
| `control/mavlink_backend.py` | pymavlink backend: GUIDED, arm, takeoff, SET_POSITION_TARGET_LOCAL_NED, params, telemetry |
| `control/ros2_backend.py` | ArduPilot DDS backend: **stub, incomplete** per README |
| `perception/{udp,rtsp,source}.py` | Frame sources: UDP RTP/H264 via `gst-launch` (scaled 640x360), RTSP via GStreamer hardware decode (OpenCV/FFmpeg fallback), ROS topic |
| `tracker.py` | `FollowController`: Qwen bbox -> CSRT -> ~30 Hz velocity + yaw-rate setpoints |
| `geo.py` | Target's estimated ground position (distance, bearing, lat/lon) from the box; display only |
| `qwen_bbox.py` | Qwen-VL calls (bbox JSON parse, scene description) |
| `agent_langchain.py` | LangGraph ReAct agent over the skill registry (system prompt lives here) |
| `config/mavlink-router/{orin,sitl}.conf` | mavlink-router layouts: FC (or SITL) -> mav-agent udp 14551 + GCS udp 14550 |
| `scripts/run_router.sh` | Starts mavlink-router (`orin` default, or `sitl`); `orin` runs via systemd `mav-agent-router` |
| `mcp/{server,protocol}.py` | FastAPI: `POST /mcp` (JSON-RPC: initialize, ping, tools/list, tools/call), `GET /health` |

Skill args are always strings at dispatch time. Empty or omitted args mean "use the default".

## 3. Machine setup (done)

- Host: Jetson Orin NX 16 GB, L4T R39.2.1, Ubuntu 24.04, Python 3.12.
- Repo: `/home/vyom/Documents/dev/mav_agent`, isolated venv at `.venv/`
  (`/usr/bin/python3 -m venv .venv && .venv/bin/pip install -e ".[dev]"`).
  The shell's default `python3` is `~/venv-ardupilot` (MAVProxy etc.). Don't install mav-agent there.
- System GStreamer has everything the UDP path needs (`avdec_h264`, `rtph264depay`, `h264parse`,
  plus Jetson `nvv4l2decoder`, used for the RTSP camera). The pip OpenCV (5.1, contrib, headless) has FFmpeg (RTSP fallback) and CSRT.
- Claude Code MCP: the repo's `.mcp.json` registers `mav-agent` at `http://127.0.0.1:8765/mcp`.
  `.claude/settings.local.json` (git-excluded) pre-approves it. On first `claude` run in this
  folder you still accept the folder-trust prompt once, then `/mcp` should show it connected.
  Headless check: `claude -p "call mav-agent status" --mcp-config .mcp.json --strict-mcp-config --allowedTools mcp__mav-agent__status`.

## 4. Hardware on this vehicle

**Network (NetworkManager):** both wired ports `enP8p1s0` and `enx00e04c680223` are bridged
into `br0` = `192.168.144.30/24`, the SIYI subnet. Don't change this.

**SIYI A8 mini** (defaults, verify on the device):
- IP `192.168.144.25`. RTSP main stream `rtsp://192.168.144.25:8554/main.264`.
- Gimbal SDK on UDP `37260`. `scripts/siyi_gimbal.py info` prints firmware, motion mode,
  attitude and main-stream codec/resolution. The stream may be H.265; OpenCV decodes it in software.
- **The A8 is switched per mission** (user decision 2026-11-21). It is never used by both stacks at once:
  - mav-agent, tilted (default in the service since 2026-12-11, `CAMERA_PITCH=-45`): `scripts/siyi_gimbal.py tilt --pitch -45`
    sets follow mode (pitch stabilised, yaw follows the nose) and pitch -45, verifying within 3 deg.
  - mav-agent, forward (`CAMERA_PITCH=0`): `scripts/siyi_gimbal.py lock-forward` sets FPV mode and centers the gimbal, verifying |yaw|,|pitch| <= 3 deg.
  - `run_mcp_a8.sh` runs the matching one unless `SKIP_GIMBAL=1` (the service sets that; run it by hand before a mission).
  - ngps_flight: `scripts/siyi_gimbal.py look-down` sets follow mode (yaw tracks the airframe) and pitch -90.
    ngps calibration (HFOV, yaw/nadir offsets, latency) must be measured on the A8; see ngps_flight's report.
- RTSP frames are scaled to 640x360 in `perception/rtsp.py`. The follow gains are in pixels and
  were tuned on the 640x360 UDP path, so native 1080p would triple the yaw/climb commands.

**Drone swapped 2026-12-08.** Current FC: CubeOrange+ serial `2D0045001451323039383833`, sysid 2.
Came with stock ArduCopter 4.7.3 (d9c5097c); reflashed (user request) to the same 4.8.0-dev @91deccf6 + DDS.
Backup: `fc_backups/drone2_cubeorangeplus_2D0045_sysid2_ac473_20261208_131406.param` (1190/1190); post-flash
`drone2_after_flash_480dev_91deccf6.param`. `orin.conf` now points at this serial. Differences from the old drone:
FC has its own Ethernet (`NET_ENABLE=1`, 192.168.144.99) and **drives the A8 itself** (`MNT1_TYPE=8`, NET_P1 ->
.25:37260); MAVLink UDP servers on 14550/14560 (14570 lost: the 4.8 build has 5 MAVLink channels, 4.7.3 had 6);
`SERIAL6_PROTOCOL=22` (SLCAN), `RC8_OPTION=4` (RTL), `FS_THR/GCS_ENABLE=1`, `BATT_LOW/CRT 18.6/18.0`,
`BATT_CAPACITY=5200`, DShot600 motors. ngps params (`apply_ngps_params.py`) NOT applied yet.
2026-12-08 changes (user-approved): `GPS1_CAN_OVRIDE` 125 -> 0 (DroneCAN GPS is node 122; the override to 125
hid it, so EKF never started; now 3D fix + EKF OK), `ARMING_SKIPCHK` -1 -> 0 (was skipping ALL arming checks),
`FLTMODE3` 0 -> 4 (GUIDED on the mode switch), `BATT_MONITOR` 4 -> 21 (INA2xx), `BATT_I2C_BUS` 0 -> 1.
**Battery not measurable:** Holybro PM02D (digital I2C) is plugged into the ADS-B carrier's POWER1, which is
an analog port: the PM02D's SCL/SDA land on the analog current/voltage pins (hence 3.3 V full-scale = fake
50 V / 145 A). INA2xx finds nothing on I2C bus 0 or 1. Needs an analog module (Cube power brick / PM02 analog)
or the PM02D's I2C wired to the carrier's I2C port.
**Fixed 2026-12-08:** cables swapped: EDU450 PDB (analog sense) -> POWER1, PM02D -> POWER2 (power only).
`BATT_MONITOR=3` (voltage only, pin 14), `BATT_VOLT_MULT=12.02` (default, not yet multimeter-checked),
`BATT2_MONITOR=0`. Reads 24.43 V = multimeter (mult verified). Pack: **6S LiPo 16000 mAh**; `BATT_LOW_VOLT=21.0`,
`BATT_CRT_VOLT=19.8` (3.5/3.3 V/cell), `BATT_CAPACITY=16000`. PDB current sense is unusable (≈1.41 V at 0 A -> 56 A),
so no mAh failsafes and no sag compensation (`BATT_FS_VOLTSRC=0`). `BATT_ARM_VOLT=22.8` (3.8 V/cell).
RC (2026-12-08): receiver detected, 16 ch; sticks ch1-4 1102..1927, throttle rests at ~1515; ch5 875 and ch6-10
static (ch8 1906 with `RC8_OPTION=4` RTL). User confirmed this channel setup is intended; left as is.
**Herelink buttons (2026-12-09, user-approved, superseding the ch8 RTL setup):**
- B (ch7), D (ch10) and Home send flight-mode commands over MAVLink: B = ALT_HOLD, D = LOITER, Home = RTL. Their RC channels have no FC function.
- **A (ch6) = STABILIZE** (a Herelink flight-mode button). It could not be set as an RC toggle on this Herelink; `RC6_OPTION=0`.
- **GPS / ngps source switch = the Herelink WHEEL (ch11, spring-centred: rests at 1515, up 1927, down about 1100)** since 2026-12-09.
  - It is handled in `srcfs_gps_fallback.lua` (`SRCFS_SW_CH=11`, `SW_HI=1800`, `SW_LO=1250`), not by an RCx_OPTION, because a spring-centred input cannot latch an RC switch option.
  - **Flick up**: ngps (EKF source set 2), only in the ngps profile and only if vision is healthy, otherwise "wheel up ignored: ...".
  - **Flick down**: GPS. It latches, and the FC boots on GPS.
  - The automatic GPS fallback is unchanged.
  - Bench-tested 2026-12-09 in the ngps profile: wheel down gives "already on GPS", wheel up gives "ignored: vision unhealthy". The switch to ngps itself was checked in a Lua simulation with mocked bindings.
- C (ch8) changes ch8 (1048 / 1906). It is made into GUIDED by `FLTMODE_CH` 5 -> 8 with `FLTMODE1` = `FLTMODE6` = 4 (GUIDED): both ch8 positions select GUIDED, so every press works. Hold it about 0.5 s; ArduPilot debounces the mode switch.
- `RC8_OPTION` 4 -> 0 (no more RTL on ch8). The ch5 slots are not used now (FLTMODE2 ALT_HOLD, 3 GUIDED, 4 LOITER, 5 RTL).
- The FC now starts up in GUIDED. Stick arming is refused in GUIDED, so press D (or B) before a manual take-off.
- Backups: `fc_backups/drone2_before_herelink_buttons_20261209_153602.param` and `drone2_before_button_c_ch8_20261209_154529.param`.
- `RC9_OPTION=17` (AutoTune) is unchanged; which button drives ch9 is not yet known.
- Failsafes on drone 2 (read 2026-12-09):
  - `FS_THR_ENABLE=1` (RC loss -> RTL), `FS_GCS_ENABLE=1`, `FS_EKF_ACTION=1`;
  - `BATT_FS_LOW_ACT=2` (RTL at 21.0 V), `BATT_FS_CRT_ACT=1` (LAND at 19.8 V);
  - `RTL_ALT_M=15`, `GUID_TIMEOUT=3`.
  - **Fence off** (`FENCE_ENABLE=0`, preset `TYPE=7` / `RADIUS=300` / `ALT_MAX=100`). The user chose to keep it off for the first field flight.
- Field test checklist: commands go through `scripts/mav.sh <skill> key=value` over SSH on the Orin (calls the local MCP server).
  Pre-flight FC health (read only): `.venv/bin/python scripts/fc_health.py` (GPS, battery vs `BATT_ARM_VOLT` 22.8, EKF, FC pre-arm reasons).
- **ngps on drone 2: bench, 2026-12-09.**
  - **FC:** `fc_backups/apply_ngps_params_drone2.py` (user-approved).
    - Settings: `SERIAL6_PROTOCOL=45` (DDS on USB if02), `VISO_TYPE=1`, `EK3_SRC2/3_POSXY=6`, `EK3_SRC2/3_YAW=1`, `RC6_OPTION=90` (later 0, see the wheel), `SCR_ENABLE=1`, `VISO_DELAY_MS=250`.
    - `srcfs_gps_fallback.lua` is running (`SRCFS_*` present).
    - `ATC_INPUT_TC` and `EK3_SRC_OPTIONS` were left at drone 2's own values.
    - Backup: `drone2_before_ngps_20261209_161134.param`.
  - **Container:** `vps-jp7` was recreated. The old one pinned the old FC's if02 and is kept as `vps-jp7-oldfc`, with no restart.
    - The new one mounts `/dev` with a cgroup rule for ttyACM (`c 166:* rmw`).
    - `~/ngps_ws/run_fc_dds_agent.sh` finds `usb-CubePilot_*-if02` (env `FC_DDS_DEV`).
    - The DDS session is up: all `/ap/*` topics, IMU about 139 Hz. Start the agent before or while the FC boots. The FC keeps pinging, so no reboot is needed.
  - **Camera:** `rtsp_camera_node.py` with `rtsp_url:=rtsp://192.168.144.25:8554/main.264` gives `/camera/image_raw/compressed` at 25 Hz, H.265 1280x720.
  - **Frame size fixed:** `rtsp_camera_node.py` has new `output_width`/`output_height` parameters, which scale on the hardware (nvvidconv). Use them with `-p output_width:=640 -p output_height:=360` to get 640x360 at 25 Hz.
  - **TensorRT engine rebuilt on this Orin** (TRT 10.16) from `~/LightGlue-ONNX/weights/superpoint_lightglue_k1024_640x360.onnx`, using `scripts/build_tensorrt_engine.sh`.
    - `test_trt_matcher.py` on an A8 frame pair: 516 matches, about 67 ms, the same as the old engine, but without the "different device" warning.
    - The old engine is kept as `weights/...engine.nov21-bak`.
    - Stop `qwen-vl` while building, for memory.
  - **ngps node (`NGPS_CAMERA=a8mini`) on 640x360 A8 frames** runs the full loop at about 1 Hz ("searching: matches 0", because there is no map). "no altitude data from /ap/pose/filtered" appears until the FC has a home position (indoors), and nothing goes to `/ap/tf`.
  - **FC profiles** (`fc_backups/fc_profile.py show|prearm|gps|ngps`). Each switch takes a backup and reboots the FC; it refuses if the vehicle is armed.
    - With the ngps setup, `VISO_TYPE=1` and no ngps data gives "PreArm: VisOdom: not healthy", which blocks arming.
    - **gps** profile (`VISO_TYPE=0`, `RC6_OPTION=0`) is for mav-agent/GPS flights. It is active since 2026-12-09 16:35.
    - **ngps** profile is `VISO_TYPE=1` and `VISO_DELAY_MS=250`. Both profiles set `RC6_OPTION=0` and `SRCFS_SW_CH=11`.
  - The button A ch6 test (history): ch6 low/high gave "Using EKF Source Set 1/3", and the Lua fallback returned to GPS within about 1 s.
    - A rested HIGH and still sent STABILIZE, so the switch moved to the wheel; see above.
  - **Open items:**
    - Make a map of the flying field.
    - Measure the `a8mini` HFOV, offsets and latency (they are provisional).
    - Optionally adapt the SITL + sat-cam stack to plain docker (it was written for distrobox) and move it off ports 14550/14551 and DDS domain 0.
- ngps source switch: the old `apply_ngps_params.py` used `RC8_OPTION=90`. On drone 2 it is the wheel (ch11) through the Lua script, because ch8 is button C (GUIDED) and A could not toggle ch6.
`MNT1_TYPE` 8 -> 0 (2026-12-08, user-approved): the FC's Siyi driver forces LOCK/FOLLOW and streams targets,
which would override mav-agent's FPV lock-forward. A8 is now controlled only via the SIYI SDK (mav-agent/ngps).
Before 2026-12-09 the FC came up in RTL after reboots (ch8 high, `RC8_OPTION=4`). It now comes up in GUIDED (see the Herelink buttons above).
Compass (2026-12-09): calibrated outdoors; `COMPASS_USE2=0` (internal AK09916 disagreed: "Compasses inconsistent").
Only the external DroneCAN GPS compass (DEV_ID 96771) is used. Pre-arm then passes indoors in STABILIZE.
Bench test 2026-12-09 (props off): mav-agent set_mode LOITER/ALT_HOLD/STABILIZE confirmed; arm refused indoors
(GPS bad fix + "Logging failed"). ESCs: T-Motor AIR 40A (PWM only; outputs are PWM since `BRD_IO_DSHOT=0`, so
`MOT_PWM_TYPE=6` falls back to PWM 1000-2000 us); user calibrated ESCs manually; motor test 15 % (1150 us): order
and direction correct. SD card was missing (MAVFTP errno 28 = FR_NOT_ENABLED); inserted + FC rebooted 2026-12-09: mounts (`/APM` present).
**USB:** Orin hub port 1-2.4.2 (CH334 hub 1a86:8091) stopped enumerating the Cube (error -71/-110, xHCI "invalid
context state"); the Cube works on Windows and on Orin socket 1-2.3. Use socket 1-2.3; avoid the CH334 hub.
Gimbal lock-forward on this drone holds yaw -12.6 / pitch 4.1 / roll 12.6 deg (video rolled ~10 deg): check mount / SIYI cal.
Pre-arm also: "RC not found", "Check mag field: 1015, max 875" (compass cal / interference). The old drone's notes follow.

**Flight controller (old drone): CubeOrange+ over USB.** Reflashed 2026-11-21 (user-approved) with
**ArduCopter 4.8.0-dev @91deccf6 + DDS**: the snktshrma fork commit ngps_flight validates against
(DDS external-odom timestamp fix + DDS statustext). Built in `~/ngps_ws/fw/` (`build_fw.sh`).
4.8 renamed many params to SI units: `SYSID_THISMAV` -> `MAV_SYSID`, `ANGLE_MAX` -> `ATC_ANGLE_MAX` (deg),
`ARMING_CHECK` -> `ARMING_SKIPCHK`, `RTL_ALT` -> `RTL_ALT_M`, `WPNAV_*` -> `WP_*`, `PSC_*` -> `PSC_NE_*`/`PSC_D_*`.
Values migrated correctly (diffed against the backup). Use the new names with `get_param`/`set_param`.
- USB `if00` (`ttyACM0`) = MAVLink (mav-agent). USB `if02` (`ttyACM1`, SERIAL6) = **DDS** for ngps_flight
  (micro-ROS agent in container `vps-jp7`, `~/ngps_ws/run_fc_dds_agent.sh`). Both run at once.
- ngps FC config applied by `/home/vyom/Documents/dev/fc_backups/apply_ngps_params.py` (log alongside it):
  `SERIAL6_PROTOCOL=45`, `VISO_TYPE=1`, `VISO_DELAY_MS=250`, `VISO_QUAL_MIN=0`, `EK3_SRC2_POSXY=6`,
  `EK3_SRC2_YAW=1`, **`RC8_OPTION=90`** (EKF source-set switch: GPS <-> ExtNav; map a transmitter switch to ch8),
  and `srcfs_gps_fallback.lua` uploaded to `APM/scripts` (running: `SRCFS_*` params present).
  `ATC_INPUT_TC=0.15` and `EK3_SRC_OPTIONS=1` were restored to pre-flash values (4.8 changed both defaults).
Earlier read-only facts (still true):
- `/dev/serial/by-id/usb-CubePilot_CubeOrange+_40001D000E51333338373339-if00` -> `ttyACM0` is
  MAVLink2. `if02` -> `ttyACM1` is not MAVLink. Use the by-id path; ttyACM numbers can change.
  `scripts/run_mcp_a8.sh` auto-detects it.
- Read from the FC (2026-11-21): sysid 2 (now 3, see below), `FRAME_CLASS=1` (quad), `SERIAL0_PROTOCOL=2`,
  `GPS1_TYPE=9` (DroneCAN), `EK3_SRC1_POSXY=3` (GPS), `MNT1_TYPE=0` (the FC does not drive the
  A8 gimbal, so the SIYI-SDK FPV lock has no competition), `CAM1_TYPE=0`.
- Full param backup before any FC change: `/home/vyom/Documents/dev/fc_backups/cubeorangeplus_sysid2_ac463_20261121_222937.param`
  (1167/1167 params, ArduCopter 4.6.3 stock, no DDS). Post-flash dump: `cubeorangeplus_after_flash_480dev_91deccf6.param`.
  Rollback = flash stock 4.6.3 and load the pre-flash file in a GCS.
- The user is in `dialout`. ModemManager is not installed (it would probe ttyACM ports and break MAVLink).
- Only one process can own the serial port. **mavlink-router** owns it in the field layout (section 5).
  Built from source (`~/Documents/dev/mavlink-router`, commit 5e38c7a) into `~/.local/bin/mavlink-routerd`
  (no apt package on 24.04). Its default `TcpServerPort=5760` is disabled in our configs: it would clash
  with SITL and expose MAVLink unauthenticated on every interface.
- **MAVLink identity:** mav-agent uses the vehicle's sysid with component 191 (`MAV_COMP_ID_ONBOARD_COMPUTER`),
  so it is distinct from a GCS (255). `--mav-sysid` / `--mav-compid` override. `status` prints the ids.

**Real FC behind mavlink-router, verified 2026-12-07 (read-only):** `scripts/run_router.sh` owns `if00`;
mav-agent connected in 0.4 s via `udpin:127.0.0.1:14551` and Mission Planner on .40 (255/190) shared the link.
- **`MAV_SYSID` is now 3** (was 2 on 2026-11-21). mav-agent adopts it automatically: ids vehicle 3/1, mav-agent 3/191.
- Also on the link: `1/0` HEARTBEAT type 27 (ADS-B, autopilot INVALID) and `0/0` msg id 11039, about 2 Hz.
  Most likely the ADS-B carrier board's receiver (`ADSB_TYPE=1`, `SERIAL5_PROTOCOL=1`) forwarded by ArduPilot.
  mav-agent's vehicle filter ignores both.
- **Safety params as read: `FS_THR_ENABLE=0` (RC failsafe OFF), `FS_GCS_ENABLE=0`, `FENCE_ENABLE=0`.**
  `WP_YAW_BEHAVIOR=2`, `RTL_ALT_M=15`, `MAV_GCS_SYSID=255`, `SERIAL1/2_PROTOCOL=2`, `SERIAL3/4=5` (GPS).
  Set RC failsafe and a fence before any agent-controlled flight (not done: needs the user's values).
  Also read: `AVOID_ENABLE=3` (fence avoidance on), battery FS already on (LOW 12.8 V -> RTL, CRT 12.4 V -> LAND,
  10000 mAh), fence pre-configured but off (`FENCE_TYPE=7`, `RADIUS=300`, `ALT_MAX=100`, `ACTION=1`),
  `FS_GCS_TIMEOUT=5`, `FS_OPTIONS=16`, `FS_THR_VALUE=950`, `RC3_MIN=985`. No RC input seen on the bench (0 channels).

**Proposed failsafe/fence set (SITL-tested 2026-12-07, NOT applied to the real FC yet):**
`FS_THR_ENABLE=1` (RTL), `FS_THR_VALUE=950`, `FS_GCS_ENABLE=1` (RTL), `FS_GCS_TIMEOUT=5`, `FS_OPTIONS=24`
(continue if landing; continue in pilot modes on GCS loss), `FENCE_ENABLE=1`, `FENCE_TYPE=3` (alt + circle),
`FENCE_ACTION=1` (RTL or land), `FENCE_RADIUS=100`, `FENCE_ALT_MAX=40`, `FENCE_MARGIN=2`, keep `AVOID_ENABLE=3`,
`BATT_FS_LOW_ACT=2`, `BATT_FS_CRT_ACT=1`. Battery volts depend on cell count (4S assumed from current values:
3.6/3.5 V per cell = `BATT_LOW_VOLT=14.4`, `BATT_CRT_VOLT=14.0`). SITL results, each while mav-agent flew GUIDED:
- Position target outside the fence: ArduPilot ignores it (mav-agent still reports "sent": no ACK exists).
- Fence avoidance on: an 8 m/s push stops at 98 m of the 100 m fence. mav-agent cannot drive through the fence.
- Avoidance off (SITL only): radius and altitude breaches -> RTL in 0.5 s; mav-agent's velocity stream aborts
  with the takeover reason; agent latched out until disarm.
- RC loss (`SIM_RC_FAIL=1`) -> RTL 0.5 s. GCS heartbeats stop while mav-agent keeps talking -> RTL 0.7 s
  (mav-agent does not count as a GCS). GCS lost while the pilot flies LOITER -> continues (FS_OPTIONS bit 4).
  Battery low -> RTL, critical -> LAND (after `BATT_LOW_TIMER` 10 s each).
- `FS_GCS_ENABLE=1` means closing Mission Planner or losing the Microhard link in flight triggers RTL
  (unless the pilot is flying a manual mode).
- Fence pre-arm needs a position estimate: no arming indoors without GPS while the fence is on.

**Network as found 2026-12-07** (Microhard + A8 cabled into br0): only two hosts answer on 192.168.144.0/24:
- `.25` A8 (MAC 7c:19:2e:..). Firmware camera 0.3.2, gimbal 0.4.4. Main stream **H.264 1920x1080 2 Mbps 25 fps**.
  RTSP verified through mav-agent (first frame 1.4 s, scaled 640x360). The image was first upside down
  (gimbal reported pitch -176 deg with mount set to normal); corrected by the user 2026-12-07. Now:
  mount normal (0x0A byte 5 = 1), FPV, `lock-forward` passes (yaw 0.6, pitch 0.6, roll 0.8 deg), image upright.
  If it ever reads pitch ~ +/-180 again, the image is inverted: that flips the sign of both yaw and
  climb commands in `tracker.py`, so fix it before any follow test.
- `.100` **air Microhard radio** (MAC OUI 00:0f:92, 0.5 ms, web UI https://192.168.144.100).
- `.102` **ground Microhard radio** (00:0f:92:16:e7:15, ~2.1 ms over the air).
- `.40` **GCS: Windows PC running Mission Planner** (~2.8 ms). `orin.conf` sends GCS MAVLink here (UDP 14550).
  Verified 2026-12-07 with SITL behind the router: Mission Planner showed the vehicle, and its heartbeats
  (255/190, ~1 Hz) and TIMESYNC came back over the radio to the Orin (1 of 49 packets lost).

## 5. Running

```bash
cd /home/vyom/Documents/dev/mav_agent

# Field layout: router owns the FC; mav-agent and the GCS (QGC over Microhard) share it
# Router runs as a systemd service (enabled at boot, restarts 3 s after a USB drop / FC reboot):
#   systemctl status mav-agent-router; journalctl -u mav-agent-router -f
#   unit: config/systemd/mav-agent-router.service (copy to /etc/systemd/system after edits, then daemon-reload)
#   For SITL: sudo systemctl stop mav-agent-router, then scripts/run_router.sh sitl
# MCP server is also a service (enabled at boot, SKIP_GIMBAL=1 so the A8 does not move at boot):
#   systemctl status mav-agent-mcp; journalctl -u mav-agent-mcp -f   (unit: config/systemd/mav-agent-mcp.service)
#   Before a mission: python3 scripts/siyi_gimbal.py tilt --pitch -45   (matches CAMERA_PITCH in the unit)
#   The MCP server holds udp :14551; scripts/diagnostics use the router's `tools` endpoint udpin:127.0.0.1:14552.
scripts/run_mcp_a8.sh                      # auto-uses udpin:127.0.0.1:14551 while the router runs

# Real vehicle, A8 camera: check link -> gimbal FPV + center -> MCP server (FC auto-detected on USB)
scripts/run_mcp_a8.sh                      # add QWEN_URL=http://<qwen-host>:8000/v1 once vision exists
#   env: CAM_IP, RTSP_URL, FC_CONNECTION, QWEN_URL, QWEN_API, MCP_HOST, SKIP_GIMBAL=1, CAMERA_PITCH (deg, default 0)

# Same thing by hand
.venv/bin/python scripts/siyi_gimbal.py lock-forward
.venv/bin/mav-cli --mcp --connection /dev/serial/by-id/usb-CubePilot_CubeOrange+_40001D000E51333338373339-if00,115200 \
  --image-source rtsp --rtsp rtsp://192.168.144.25:8554/main.264 \
  --qwen-base-url http://<qwen-host>:8000/v1

# Natural-language TUI instead of MCP
OPENAI_API_KEY=... .venv/bin/mav-cli --connection ... --image-source rtsp --rtsp ...
```

Health: `curl 127.0.0.1:8765/health`. Keep `--mcp-host` on loopback unless LAN control is
intended: the server has no auth and exposes arm/takeoff/set_param.

## 6. Testing without hardware (all verified 2026-11-21)

```bash
# SITL (prebuilt in ~/Documents/ardupilot). Serves MAVLink on tcp:127.0.0.1:5760.
# Run the binary directly: sim_vehicle.py's MAVProxy exits when it has no TTY.
~/Documents/ardupilot/build/sitl/bin/arducopter -w --model + --speedup 1 \
  --defaults ~/Documents/ardupilot/Tools/autotest/default_params/copter.parm -I0

.venv/bin/mav-cli --mcp --connection tcp:127.0.0.1:5760 --image-source rtsp --rtsp rtsp://127.0.0.1:8554/main.264

# Call a tool by hand
curl -s -X POST 127.0.0.1:8765/mcp -H 'Content-Type: application/json' \
  -d '{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"status","arguments":{}}}'
```

Router layout in SITL (verified 2026-12-07): start SITL, then `scripts/run_router.sh sitl`, then
`mav-cli --mcp --connection udpin:127.0.0.1:14551 ...`. A fake GCS on udp 14550 sending 10 Hz GCS heartbeats
saw the vehicle go STABILIZE -> GUIDED -> LAND and armed -> disarmed while mav-agent flew
arm_takeoff 5 m, move_to_position x=8, land, and set/get_param over MCP. The GCS's own param reads were
answered, and no COMMAND_ACK meant for mav-agent (1/191) leaked to the GCS. Before the connect fix, all 5
trials locked onto the GCS heartbeat first and left `target_system=0` (state reads then found nothing).

To stand in for the A8 RTSP stream, use a `GstRtspServer` serving `videotestsrc` at `:8554/main.264`.
For the Qwen-VL endpoint, use a stub `/v1/chat/completions` returning `{"name":..,"bbox":[x1,y1,x2,y2]}`.
Verified: MCP handshake as sent by Claude Code, connect, status, vehicle_state, arm_takeoff,
move_to_position, move_velocity with default duration, land (state live), describe, and the
follow loop (CSRT about 190 Hz on 640x360; the loop runs at 30 Hz).
Real FC (USB, read-only): connect, status, vehicle_state, get_param. set_param tested in SITL only.
Not yet verified: real Qwen-VL output, the router with the real FC (USB unplugged on 2026-12-07),
and the A8 image orientation in FPV mode (section 4).

## 7. Local changes vs upstream (uncommitted, `git diff`)

1. `skills/registry.py`: agent/MCP tool args are now optional (`None` default). Before, every
   field was `required`, so `vehicle_state {}`, `describe {}`, and `move_velocity` without
   `duration` were rejected, contradicting the descriptions ("omit for default").
2. `skills/vision.py`: `follow` treats an empty `duration` as 0 (it was `float("")` -> error).
3. `control/mavlink_backend.py`: **stale-state fix**. pymavlink queues all messages and
   `recv_match` returns the oldest, so `is_armed`/`get_flight_mode`/`get_vehicle_state` lagged
   reality by the time the link had been idle (in SITL, LAND showed as GUIDED at 5 m for about 15 s).
   Now the queue is drained first, and only HEARTBEATs from the target system's autopilot count.
   Before, a GCS/gimbal heartbeat could be read as the vehicle's mode. The queue is also drained
   before arm/takeoff so COMMAND_ACK matching uses the fresh reply.
4. `mcp/protocol.py`: answers MCP `ping` (spec-required keepalive).
5. `perception/rtsp.py`, `perception/source.py`: RTSP frames scaled to `PerceptionConfig`
   size (640x360) to match the follow gains.
6. `pyproject.toml`: add `pyserial` (pymavlink serial links failed with "connection failed").
7. `control/mavlink_backend.py`: **get_param/set_param were always failing**. `get_parameter`
   passed `timeout=` to pymavlink's `param_fetch_one` (no such argument, and it doesn't return a value),
   and `set_parameter` called `mavlink.param_set` (doesn't exist). Both now use the PARAM_VALUE
   handshake. `set_param` returns success only when the FC echoes the new value.
8. New: `scripts/siyi_gimbal.py`, `scripts/run_mcp_a8.sh`, this file, `CLAUDE.md`.
9. `control/mavlink_backend.py` `connect()`: waits for a **vehicle** heartbeat (skips GCS/gimbal/companion)
   and sets target_system/component from it. Before, the first heartbeat of any kind returned, so behind
   mavlink-router a GCS heartbeat left pymavlink with target 0/0. Also adopts the companion identity
   (vehicle sysid, comp 191; `ControlConfig.mav_source_system/component`, CLI `--mav-sysid/--mav-compid`).
10. `skills/meta.py`: `status` prints the MAVLink ids. New: `config/mavlink-router/`, `scripts/run_router.sh`;
    `run_mcp_a8.sh` uses the router's UDP endpoint when `mavlink-routerd` is running.
11. Control authority, fresh mode reads, heading hold and absolute `set_yaw` (section 10). ACK reads
    (`_wait_ack`) skip ACKs for other commands, since heartbeat requests now generate ACKs too.
12. Streamed setpoints (`move_velocity`, `move_trajectory`, `set_yaw`, `set_yaw_rate`) abort as soon as
    mav-agent loses control. `control_block_reason()` requests a fresh heartbeat: after a few idle seconds the
    UDP buffer is full, Linux drops the newest packets, and the queue alone showed "armed in RTL" after landing.

## 8. README vs code (stale or misleading)

- README: `--qwen-base-url` defaults to `http://127.0.0.1:8000/v1`. Code (`defaults.py`):
  `http://100.107.137.26:8000/v1` (a remote host, unreachable from this Orin). Pass `--qwen-base-url` explicitly.
- README vLLM recipe (`nvcr.io/nvidia/vllm:26.04-py3` + `Qwen2.5-VL-7B-Instruct-NVFP4`) targets
  a discrete NVIDIA GPU. NVFP4 needs Blackwell FP4 hardware, so it will not run as written on Orin
  (Ampere). Host Qwen on a GPU box, or use a Jetson-specific vLLM build with a non-NVFP4 quant / smaller model.
- `tools/list` exposes 23 tools (`help` is hidden from agents). `rtsp url=` can switch the stream at runtime.
- The TUI exits without `OPENAI_API_KEY`, even for `!command` direct skills.
- `ruff check src` reports 19 issues (all pre-existing upstream).

## 9. Open items

- **Qwen-VL: on the Orin since 2026-12-09.**
  - Model: Qwen2.5-VL-3B-Instruct Q4_K_M with the f16 mmproj, in `~/models/qwen2.5-vl-3b/`.
  - Server: llama.cpp `llama-server`, built at `~/llama.cpp/build` with CUDA sm_87.
  - Service: `qwen-vl` (`config/systemd/qwen-vl.service`), enabled at boot, on `127.0.0.1:8080/v1`. It uses about 3.5 GB of RAM.
  - `mav-agent-mcp` sets `QWEN_URL=http://127.0.0.1:8080/v1` and `QWEN_MODEL=qwen2.5-vl-3b`.
  - Measured speed on 640x360 frames: a bbox in about 2–4 s; `describe` in about 7 s for a full scene and about 2 s for a short question.
  - Bbox accuracy: within about 5 px on a synthetic scene. On the live A8 frame, the person and monitor boxes were correct.
  - **Prompt and parser change** (`qwen_bbox.py`):
    - The old "return {'bbox':...} or None" prompt made the 3B model answer `None` even for obvious objects.
    - It now uses Qwen2.5-VL's native grounding prompt ("Locate the X ..., output its bbox coordinates using JSON format").
    - The parser accepts `[{"bbox_2d": [...]}]` (fenced or not), `{"bbox": [...]}` and single quotes.
    - The coordinates are pixels of the frame sent. Qwen3-VL would answer on a 0–1000 scale, so the code would need to scale them if the model changes.
  - **Limitation:** the 3B model can invent a box for an absent object. Asked for "drone" with none in view, it boxed a desk device. Check the `follow` log line ("Qwen bbox query=... xyxy=...") before trusting a lock.
  - Alternatives: a bigger model on a GPU host (`QWEN_URL=...`), or DashScope (`QWEN_API=remote` + `ALIBABA_API_KEY`).
- **A8:** done 2026-12-07: stream, `lock-forward` (FPV, centered within 1 deg) and upright image verified.
  Drone 2 (2026-12-09): `lock-forward` gives yaw 0.0 / pitch 0.0 / roll 0.1, with no yaw offset needed.
  Before this, the gimbal ignored every angle/center command, and its rest yaw changed with each power cycle.
  The cause was the A8 gimbal motors not running (fixed in hardware). If that happens again, check the motors before using `--yaw-offset`.
- **GCS over Microhard:** decide the GCS laptop IP and the far radio's settings; set `gcs` Address in
  `orin.conf`. Not done yet: GCS failsafe policy (mav-agent sends no heartbeat), NAT internet, systemd units.
- Follow gains were tuned in Gazebo. Expect retuning (`DroneVisualServoingController`) for the A8 FOV.
- **`follow` behaviour changed 2026-12-09** (`tracker.py`).
  - **Before:** it always flew forward at a constant 0.2 m/s. It also climbed or descended to centre the target vertically, which with a level camera means descending towards a person below.
  - **Now:** altitude is always held, and it yaws to keep the target centred (0.001 rad/s per px, max 0.5).
  - **Forward/back only with `keep_distance=true`.** It holds the box height at `target_size` (default 0.5 of the frame). Speed is 1.0 m/s per unit of height error, with a 0.05 deadband and a 0.5 m/s cap either way.
  - It does not move forward when the box touches the top or bottom edge, or when the target is more than half a frame-width off centre.
  - Default is yaw only, intended for the first outdoor flights.
  - **Confirmation step (default `confirm=true`):**
    1. `follow` locks on (Qwen box, then CSRT) and **sends no motion**. The state is CONFIRM.
    2. The operator checks the box on the follow video.
    3. `follow_confirm` starts motion. Before starting, it re-checks GUIDED, armed, and that the pilot hasn't taken over.
    4. `stop` cancels. Without a confirmation, the wait expires after 20 s with nothing sent.
    - `status` shows the follow state.
    - `stop_motion` is sent only if motion was actually sent.
    - `confirm=false` skips the step (SITL only).
- **Tilted camera (2026-12-11, user request: the forward camera needed the target far away at low altitude).**
  - `mav-cli --camera-pitch DEG` (negative = down; `run_mcp_a8.sh` env `CAMERA_PITCH`; the service sets -45).
    At -10 or below, `keep_distance` holds the box bottom (feet) on `target_row_frac` 0.5 of the frame instead of the
    box height: 2.0 m/s per frame-height fraction, 0.05 deadband, 0.5 m/s cap. At a held altitude h the feet on the
    centre row mean ground distance h / tan(-pitch) (= h at -45). Feet cut off at the bottom edge -> backs off at max.
    No forward motion while the target is more than half a frame-width off centre. `target_size` is not used.
  - A8 at -45 sees about 20-70 deg below horizontal (VFOV ~51 deg): ground from 0.35 h to 2.8 h. A target farther than
    ~2.8x the altitude is out of view.
  - Yaw gain is unchanged (0.001 rad/s per px). With the tilt each pixel is ~1.4x more bearing, so turning is a bit softer.
  - **Gimbal check:** `--gimbal-ip` (run_mcp_a8.sh passes `CAM_IP`) makes `follow` read the A8 pitch (SIYI SDK,
    read only, `perception/siyi.py`) before locking on. Tilted: refuses unless within 5 deg, and refuses if the gimbal
    does not answer (a tilted law with a level camera would back off forever). Forward: refuses only if tilted > 20 deg.
  - Bench 2026-12-11 on drone 2's A8: `tilt --pitch -45` -> follow mode, pitch -44.9; the check passed for -45 and refused
    for -30 and 0. Unit tests: `tests/test_camera_tilt.py` (control law, check, SIYI reader vs a fake gimbal). Not flown yet.
- **Target ground position (2026-12-11, display only, never used for control).** `geo.py` casts the box's bottom
  centre (feet) through a pinhole camera at `--camera-pitch` and intersects flat ground at the relative altitude.
  Inputs: `--camera-hfov` (default 81 deg, A8 mini spec, **not measured on this unit**) and the last
  GLOBAL_POSITION_INT (lat/lon, relative alt, heading), cached by `MavlinkBackend._on_message` ->
  `latest_position()` (no extra MAVLink traffic; stale after 2 s). Shown as "target 4.2 m, brg 131  lat, lon":
  bottom of the follow video (white ring = the feet point used), in `status`, in the `follow` reply and in the
  ~1 s follow log line. None below 1.5 m relative altitude (baro drift on the ground is ~1 m), at/above the
  horizon, or beyond 200 m. Error sources: altitude above the target's ground (home-relative baro), flat ground,
  HFOV, and in FPV mode the body's own pitch/roll. Live check 2026-12-11: cache 0.1 s old, heading 121 deg.
  Unit tests: `tests/test_geo.py`.
- **Low-delay video (2026-12-11, user request: "real time, no delay, quality not a concern").**
  - Measured as gimbal pitch step -> first changed frame at a viewer of `:8555/follow` on the Orin:
    **519 ms before, ~200 ms after** (the A8's own motor + encode is ~175 ms of that), 25 fps.
  - Camera input (`perception/rtsp.py`): GStreamer `rtspsrc latency=0` -> `parsebin` -> `nvv4l2decoder disable-dpb`
    -> `nvvidconv` 640x360 (hardware), instead of OpenCV/FFmpeg software decode (~320 ms more delay, 56% of a core).
    Falls back to OpenCV if `nvv4l2decoder` is missing or gives no frame in 8 s; restarts if the pipeline exits.
    The follow tracker reads these frames too, so control sees the camera sooner as well.
  - Overlay (`overlay.py`): draws on the **newest camera frame** the moment it arrives (`wait_frame`), max 30 fps;
    the box comes from the latest tracker result (it may trail the person by one tracker step, ~90 ms).
    Before, it re-sent the tracker's last processed frame at 15 fps.
  - Server (`scripts/overlay_rtsp_server.py`): frames are pushed to the encoder on arrival (appsrc keeps 1 buffer,
    drops older); the last frame is repeated every 0.2 s only during pauses. Before, the encoder pulled
    duplicates as fast as it could (~130-180 frames/s). nvv4l2h264enc: no B-frames, poc-type 2, small VBV,
    1 Mbps, IDR every 30 frames. Server alone: 62 -> 16 ms median (stamp probe). Tests: `tests/test_rtsp_stream.py`.
  - Not controllable here: the Herelink player's own buffer and the radio link.
- **Follow video (overlay): `rtsp://192.168.144.30:8555/follow`**, H.264 640x360 at up to 30 fps (camera: 25).
  - Verified on the Herelink ground unit (192.168.144.11), 2026-12-09.
  - Shows the camera, plus:
    - **CONFIRM:** a blinking yellow box with "CONFIRM TARGET: <query> (Ns)";
    - **TRACKING:** a green box with the forward speed and yaw rate being sent;
    - **ENDED:** a red banner with the reason, shown for 6 s;
    - otherwise "mav-agent: idle".
  - `mav_agent/overlay.py` renders the frames and starts `scripts/overlay_rtsp_server.py`. That helper runs on the system python, which has GstRtspServer (the venv doesn't). It uses the Jetson hardware H.264 encoder, with x264 as fallback, and sends a keyframe every 1 s.
  - Frames are rendered and encoded only while a viewer is connected.
  - The stream is view-only on all interfaces. The MCP control API stays on loopback.
  - `mav-cli --overlay-port 0` disables it.
  - Bench dry run on live A8 frames, with a recording backend and no FC: Qwen locked on in about 1 s, the CSRT tracker held for 40 s with 0 losses, and commands ran at about 11–12 per second (CPU CSRT, not the 30 Hz in the comments).

## 10. Safety notes

- `follow` streams vx = 0.2 m/s forward continuously and yaws toward the target. It runs until
  `stop`, CSRT loses track for 100 frames, or `duration` expires. `stop_motion` does NOT stop follow.
- `move_to_position` is BODY_OFFSET: x forward, y right, z down (the skill negates z internally).
- `set_param` writes FC parameters with no confirmation. Agents should not call it casually.
- **Control authority (pilot override latch), fixed and SITL-tested 2026-12-07.** While armed, if the mode
  changes to anything mav-agent did not request (pilot RC switch, GCS, ArduPilot failsafe), mav-agent latches
  out: every motion skill, `set_mode`/`land`/`rtl`/`loiter`, `arm`/`arm_takeoff`, `disarm` and `follow`
  return "Pilot/GCS has control ...". It clears only when someone else puts the vehicle back in GUIDED,
  or on disarm. Motion skills and `follow` never switch modes themselves any more (before, they forced
  GUIDED, which undid a pilot takeover). The follow loop checks every frame and ends on takeover.
  Logic: `MavlinkBackend._on_message` (pymavlink message hook), `control_block_reason()`, `agent_has_control()`.
  Limits: if mav-agent itself selected LOITER and the pilot then also selects LOITER, that is not
  detectable from the heartbeat (same mode), so mav-agent could later `set_mode GUIDED`. A connection made
  while the vehicle is armed and not in GUIDED starts latched.
- **Mode reads are fresh.** `get_flight_mode`/`is_armed` request a HEARTBEAT (`MAV_CMD_REQUEST_MESSAGE` 0)
  and use only one received after the request (SITL: pilot LOITER visible 0.07 s later). `set_mode` now
  returns True only when the vehicle reports the new mode (2 s timeout).
- **Heading:** `move_to_position` holds the current heading (relative yaw 0 in BODY_OFFSET), so consecutive
  body-frame moves share one frame (SITL: 15 m square closed within 0.1 m, heading constant). `set_yaw` is an
  absolute compass heading (LOCAL_NED; before it was relative to the current heading because ArduPilot
  treats yaw in BODY frames as relative). `stop_motion` holds yaw too (zero yaw rate).
- Test new behaviour in SITL first (section 6). Keep an RC override and a GCS on a separate link.
