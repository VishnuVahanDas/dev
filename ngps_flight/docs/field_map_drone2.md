# Making an ngps map of the flying field (drone 2)

ngps works out the drone's position by matching the A8's straight-down camera image against a
**georeferenced satellite map** of the area. Before any ngps flight at a new field, that field
needs its own map. This page covers drone 2 (Orin NX + SIYI A8 mini + CubeOrange+ `2D0045`).

Order of work: **1. satellite map → 2. site config → 3. GPS survey flight (calibration + "today's map")
→ 4. offline replay vs GPS → 5. ngps flight in shadow mode → 6. switch to ngps with the wheel.**

## Naming and privacy

- Name every site `site_<field>` (for example `site_north_field`). Maps and configs named
  `site_*` are **kept off GitHub** by `.gitignore`. They contain the field's location, and the
  imagery licence allows use for this aircraft's own localisation only (no sharing).
- Downloading the map sends the field's location to Mapbox. That is unavoidable for a satellite map.
- Keep the Mapbox token in the shell environment only. Never put it in a file that is committed.

## What a map is

A folder `ngps_config/tiff/site_<field>/` containing:

| File | What it is |
|---|---|
| `mosaic.tif` | RGB image on the web-map tile grid (Mapbox z20 is about 0.12 m per pixel) |
| `metadata.json` | Corner bounds (`min_lon,min_lat,max_lon,max_lat`), zoom, metres per pixel, centre |
| `preview.jpg` | Small preview to check by eye |

---

## 1. Download the satellite map (`make_map.py`)

The tool supports Mapbox, GSI (Japan only) and Ottawa imagery. **For a field outside Japan or
Ottawa, use Mapbox.**

1. Create a free Mapbox account and copy an access token.
2. On the Orin:
   ```bash
   export MAPBOX_API_KEY=<your token>
   cd ~/Documents/dev/ngps_flight
   python3 ngps_config/tools/make_map.py --name site_<field> \
       --lat <field centre latitude> --lon <field centre longitude> \
       --source mapbox --size-m 800
   ```
   - `--size-m` is the side of the square in metres. Make it **larger than the whole flying area
     plus a margin**; 800 m to 1 km is good for a first test.
   - It takes a few minutes. A warning about missing (black) tiles means Mapbox has gaps there.
     The tool stops if more than 20 % are missing.
3. Open `ngps_config/tiff/site_<field>/preview.jpg` and check:
   - the field is in the middle and the whole flying area is inside;
   - the image is sharp and recent enough (no big construction changes, crops very different, etc.).

**Ground height:** the tool's terrain step uses Japanese elevation data only. For other sites it
skips it (`terrain_m` stays empty). That is fine for a **flat field**. For a sloping field, tell the
team: ngps sizes its map crop from height above home, so 20 m of slope at 50 m height is a 40 %
scale error.

## 2. Site config for ngps

1. Copy an existing config:
   ```bash
   cd ~/Documents/dev/ngps_flight/ap_ngps_ros2/config
   cp ngps_config_nagano1.yaml ngps_config_site_<field>.yaml
   ```
2. Edit `ngps_config_site_<field>.yaml`:
   - `reference_image_path` → `ngps_config/tiff/site_<field>/mosaic.tif`
   - `reference_min_lon / min_lat / max_lon / max_lat` → the `bounds` from `metadata.json`
   - the metres-per-pixel / zoom setting → the values from `metadata.json`
   - leave the camera values alone. They come from `camera.py`, profile `a8mini`, selected with
     `NGPS_CAMERA=a8mini`.
3. Check it with the repo's config checker (`ap_ngps_ros2/src/ap_ngps_ros2/config_check.py`), or
   ask Claude on the Orin to do steps 2-3.

## 3. GPS survey flight (strongly recommended before any ngps flight)

Satellite imagery can be months or years old: different season, crops, shadows. One normal GPS
flight over the field fixes three things at once.

**Setup:**
- FC in the **GPS profile**:
  `.venv/bin/python ~/Documents/dev/fc_backups/fc_profile.py show` should report `VISO_TYPE = 0`.
- A8 pointing **straight down**: `python3 scripts/siyi_gimbal.py look-down` (in `mav_agent`).
- Flight logger recording camera + FC data: `ap_dataset_logger` (`flight_log.sh`). The camera
  node needs `rtsp_url:=rtsp://192.168.144.25:8554/main.264 output_width:=640 output_height:=360`.
- Fly at the **height planned for ngps**. Higher is better for ngps; stay within your legal limit.
  Cover the area in a lawn-mower pattern, plus some turns and a climb/descent.

**Then use the recording for:**
1. **A8 calibration:** field of view, image "up" vs heading (yaw offset), the off-nadir pixel, and
   image delay. The `a8mini` values in `camera.py` are provisional (spec sheet, offsets 0) until this
   is done. See `ap_dataset_logger/scripts/measure_camera_latency.py` and how the ZR10 was measured
   (notes in `camera.py`).
2. **"Today's map":** paste the flight's own frames onto the satellite map:
   ```bash
   # inside the vps-jp7 container
   python3 ngps_config/tools/make_mosaic.py --bag bags/<survey flight> \
       --base site_<field> --name site_<field>_today
   ```
   Then point the config's `reference_image_path` at `site_<field>_today/mosaic.tif`.
3. **Offline replay:** run ngps on the recording and compare its positions with GPS, before ngps
   ever steers the drone.

## 4. ngps flights (after the replay looks good)

1. Switch the FC to the ngps profile (backup + FC reboot, drone disarmed):
   `.venv/bin/python ~/Documents/dev/fc_backups/fc_profile.py ngps`
2. Start ngps with the site config and `NGPS_CAMERA=a8mini`. GPS stays in control at first
   (**shadow mode**). Compare ngps with GPS in flight.
3. Only when they agree: **flick the Herelink wheel up** to switch the FC to ngps. The FC refuses
   if ngps is not healthy ("wheel up ignored: vision unhealthy").
   - **Wheel down** = back to GPS at any time.
   - It falls back to GPS by itself if ngps becomes unhealthy, is more than 20 m off GPS, or on RC,
     battery or EKF failsafe.
4. After ngps flights, switch back for normal flying: `fc_profile.py gps`.

## Before starting, have ready

- [ ] Field centre latitude/longitude and the size of the flying area
- [ ] Mapbox token (set as `MAPBOX_API_KEY` on the Orin only)
- [ ] Planned ngps flying height (within legal limits)
- [ ] Whether the field is flat or sloping

Related: `mav_agent/agent.md` (drone 2 setup, FC profiles, wheel switch),
`mav_agent/docs/field_test_drone2.md` (mav-agent field test), `ngps_config/tools/*.py` (tool help: `--help`).
