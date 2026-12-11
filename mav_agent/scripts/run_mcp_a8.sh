#!/usr/bin/env bash
# Start the mav-agent MCP server on the Orin NX with the SIYI A8 mini (Ethernet) as the camera.
#
#   scripts/run_mcp_a8.sh                      # FC on USB (auto-detected, see below)
#   FC_CONNECTION=udp:0.0.0.0:14550 scripts/run_mcp_a8.sh
#   QWEN_URL=http://<gpu-host>:8000/v1 scripts/run_mcp_a8.sh
#   CAMERA_PITCH=-45 scripts/run_mcp_a8.sh    # camera tilted 45 deg down (follow uses the feet row)
#
# Steps: check the camera link -> set the gimbal (CAMERA_PITCH=0: FPV mode, centred, like a
# hard-mounted forward camera; below 0: follow mode tilted to that pitch) -> start `mav-cli --mcp`
# reading the A8 RTSP main stream. follow reads the gimbal pitch and refuses on a mismatch.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CAM_IP="${CAM_IP:-192.168.144.25}"
RTSP_URL="${RTSP_URL:-rtsp://${CAM_IP}:8554/main.264}"
# FC is on USB on this vehicle: prefer the stable by-id name (ttyACM numbers can change),
# take the MAVLink interface (if00) when the board exposes two (e.g. MAVLink + SLCAN).
if [[ -z "${FC_CONNECTION:-}" ]] && pgrep -x mavlink-routerd >/dev/null; then
  # mavlink-router owns the FC port (scripts/run_router.sh); take our UDP endpoint from it.
  FC_CONNECTION="udpin:127.0.0.1:14551"
elif [[ -z "${FC_CONNECTION:-}" ]]; then
  # This vehicle: usb-CubePilot_CubeOrange+_<serial>-if00 -> ttyACM0 (if02 is not MAVLink).
  FC_DEV="$(ls /dev/serial/by-id/*{CubePilot,ArduPilot,Holybro,mRo,Hex}*-if00 /dev/ttyACM0 2>/dev/null | head -n1 || true)"
  if [[ -z "$FC_DEV" ]]; then
    echo "No USB flight controller found (/dev/serial/by-id/*ArduPilot*, /dev/ttyACM0). Set FC_CONNECTION." >&2
    exit 1
  fi
  FC_CONNECTION="${FC_DEV},115200"   # baud is ignored by USB CDC but pymavlink wants one
fi
QWEN_URL="${QWEN_URL:-}"            # empty -> code default (defaults.py QWEN_DEFAULT_BASE_URL)
QWEN_MODEL="${QWEN_MODEL:-}"        # empty -> code default; the Orin's llama-server answers to any name
QWEN_API="${QWEN_API:-local}"       # local | remote (remote needs ALIBABA_API_KEY)
MCP_HOST="${MCP_HOST:-127.0.0.1}"   # 0.0.0.0 exposes vehicle control to the LAN
SKIP_GIMBAL="${SKIP_GIMBAL:-0}"
CAMERA_PITCH="${CAMERA_PITCH:-0}"   # deg, negative = down; must match the gimbal (siyi_gimbal.py tilt)

if ! ping -c1 -W2 "$CAM_IP" >/dev/null 2>&1; then
  echo "Camera $CAM_IP unreachable. Check A8 power and the Ethernet cable (br0 = 192.168.144.30/24)." >&2
  exit 1
fi

if [[ "$SKIP_GIMBAL" != "1" ]]; then
  if [[ "$CAMERA_PITCH" =~ ^0*(\.0*)?$ ]]; then
    gimbal=(lock-forward)
  else
    gimbal=(tilt --pitch "$CAMERA_PITCH")
  fi
  /usr/bin/python3 "$REPO/scripts/siyi_gimbal.py" "${gimbal[@]}" --ip "$CAM_IP" \
    || { echo "Gimbal ${gimbal[*]} failed; set SKIP_GIMBAL=1 to start anyway." >&2; exit 1; }
fi

args=(--mcp --mcp-host "$MCP_HOST" --connection "$FC_CONNECTION"
      --image-source rtsp --rtsp "$RTSP_URL" --qwen-api "$QWEN_API"
      --camera-pitch "$CAMERA_PITCH" --gimbal-ip "$CAM_IP")
[[ -n "$QWEN_URL" ]] && args+=(--qwen-base-url "$QWEN_URL")
[[ -n "$QWEN_MODEL" ]] && args+=(--qwen-model "$QWEN_MODEL")

echo "mav-cli ${args[*]}"
exec "$REPO/.venv/bin/mav-cli" "${args[@]}"
