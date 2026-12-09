#!/usr/bin/env bash
# Start mavlink-router so mav-agent and a GCS can share the flight controller.
#
#   scripts/run_router.sh          # real vehicle: CubeOrange+ USB -> mav-agent :14551 + GCS 192.168.144.40:14550
#   scripts/run_router.sh sitl     # SITL tcp:5760 -> mav-agent :14551 + local GCS :14550
#
# Then start mav-agent (scripts/run_mcp_a8.sh picks up the router automatically).
# Built from source into ~/.local/bin (github.com/mavlink-router/mavlink-router).
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TARGET="${1:-orin}"
CONF="$REPO/config/mavlink-router/${TARGET}.conf"
ROUTERD="${ROUTERD:-$(command -v mavlink-routerd || echo "$HOME/.local/bin/mavlink-routerd")}"

[[ -f "$CONF" ]] || { echo "No config $CONF (use: orin | sitl)" >&2; exit 1; }
[[ -x "$ROUTERD" ]] || { echo "mavlink-routerd not found ($ROUTERD)" >&2; exit 1; }
if pgrep -x mavlink-routerd >/dev/null; then
  echo "mavlink-routerd is already running." >&2; exit 1
fi
if [[ "$TARGET" == "orin" ]]; then
  dev="$(sed -n 's/^Device *= *//p' "$CONF")"
  [[ -e "$dev" ]] || { echo "FC not found at $dev (USB cable? board serial?)" >&2; exit 1; }
  if fuser "$dev" >/dev/null 2>&1; then
    echo "$dev is already open by another process (only one can own it):" >&2
    fuser -v "$dev" >&2 || true
    exit 1
  fi
fi

echo "$ROUTERD -c $CONF"
exec "$ROUTERD" -c "$CONF"
