# dev: Orin drone workspace

The working files from the Jetson Orin NX companion computer on the CubeOrange+ drone.

| Folder | What it is | Upstream |
|---|---|---|
| `mav_agent/` | Skill-based drone control (MCP server, LangGraph TUI) for ArduCopter + SIYI A8. See `mav_agent/agent.md`. | fork of `snktshrma/mav_agent` |
| `ngps_flight/` | Visual navigation (NGPS) flight stack | fork of `snktshrma/ngps_flight` |
| `fc_backups/` | Flight-controller parameter backups and the ngps param script | - |

Not included: `mavlink-router` (unmodified upstream; build it from github.com/mavlink-router/mavlink-router),
Python virtualenvs, and the TensorRT/ONNX weights in `ngps_flight/ap_ngps_ros2/weights/`.

## Field test

Checklist for the first mav-agent field flight on drone 2:
[`mav_agent/docs/field_test_drone2.md`](mav_agent/docs/field_test_drone2.md)

## ngps field map

How to make the satellite map of a new flying field for ngps (and the steps up to an ngps flight):
[`ngps_flight/docs/field_map_drone2.md`](ngps_flight/docs/field_map_drone2.md)

## Updating this repo

`mav_agent/` and `ngps_flight/` are separate git clones on the Orin, and they keep their own history.
Plain `git add` skips files inside them, so use the sync script:

```bash
cd ~/Documents/dev
./sync_repo.sh
git commit -m "..."
git push
```
