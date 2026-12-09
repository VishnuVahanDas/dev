#!/usr/bin/env bash
# Call one mav-agent skill on the local MCP server (service mav-agent-mcp, 127.0.0.1:8765).
#
#   scripts/mav.sh status
#   scripts/mav.sh arm_takeoff altitude=3
#   scripts/mav.sh move_to_position x=2 y=0 z=0
#   scripts/mav.sh follow query="person in dark jacket"
#   scripts/mav.sh follow_confirm
#   scripts/mav.sh list            # all skills and their arguments
#
# Arguments are key=value (quote values with spaces). Prints the skill's reply text.
set -euo pipefail
URL="${MCP_URL:-http://127.0.0.1:8765/mcp}"
[[ $# -ge 1 ]] || { sed -n '2,11p' "$0"; exit 2; }

exec /usr/bin/python3 - "$URL" "$@" <<'EOF'
import json, sys, urllib.request

url, tool, *pairs = sys.argv[1:]
if tool == "list":
    body = {"jsonrpc": "2.0", "id": 1, "method": "tools/list"}
else:
    args = {}
    for p in pairs:
        if "=" not in p:
            sys.exit(f"argument {p!r} is not key=value")
        k, v = p.split("=", 1)
        args[k] = v
    body = {"jsonrpc": "2.0", "id": 1, "method": "tools/call",
            "params": {"name": tool, "arguments": args}}
req = urllib.request.Request(url, json.dumps(body).encode(), {"Content-Type": "application/json"})
try:
    with urllib.request.urlopen(req, timeout=180) as r:
        resp = json.load(r)
except OSError as e:
    sys.exit(f"mav-agent MCP server not reachable at {url}: {e}")
if "error" in resp:
    sys.exit(f"error: {resp['error'].get('message')}")
res = resp["result"]
if tool == "list":
    for t in res["tools"]:
        props = t["inputSchema"].get("properties", {})
        print(f"{t['name']:18s} {' '.join(props)}")
else:
    print("\n".join(c.get("text", "") for c in res.get("content", [])))
EOF
