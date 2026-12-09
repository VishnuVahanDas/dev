"""The one place the flight camera's intrinsics live (selected by NGPS_CAMERA; default SIYI ZR10).

Both live nodes take their defaults from here and the per-map configs no longer
repeat them, so a map config cannot quietly carry a stale value again: flight 2's
Maxar config still said HFOV 71.8 deg after the 49.2 measurement, which oversized
every map crop 1.6x. config_check rejects any config that overrides these with a
different value; change them here, and only after measuring.
"""

import os

# Camera profiles. NGPS_CAMERA selects one (default zr10, the measured flight camera), so both
# nodes, config_check and the map tools stay consistent. Values are at the 640 px working width.
PROFILES = {
    # SIYI ZR10 as mounted, all measured in flight.
    'zr10': {
        # Horizontal field of view, measured on flight 1.
        'HFOV_DEG': 49.2,
        # Image "up" relative to the vehicle's heading. 1.3 was the Japan value; Ottawa flights 11
        # and 12 showed VO rotated 3-6 deg clockwise of GPS on every heading, and replaying flight
        # 12 at -3.7 cut the median error vs GPS from 9.4 to 3.4 m (2026-10-26). Re-check at a new
        # site or after a remount.
        'YAW_OFFSET_DEG': -3.7,
        # The camera points ~3 deg off nadir: the pixel below the aircraft, as a fraction of the
        # image size from the centre (+x right, +y down). Fitted on flight 1's climb and checked
        # on its descent.
        'NADIR_OFFSET_X_FRAC': 0.05757,
        'NADIR_OFFSET_Y_FRAC': -0.00184,
    },
    # SIYI A8 mini at 1x zoom, gimbal held at pitch -90 with yaw following the airframe.
    # PROVISIONAL (2026-11-26): HFOV is SIYI's published spec (HFOV 81 / VFOV 65 / DFOV 93 deg,
    # A8 mini FAQ), not a measurement; offsets are assumed zero and latency is unmeasured.
    # Measure all four on a flight (as was done for the ZR10) before relying on ExtNav fixes.
    'a8mini': {
        'HFOV_DEG': 81.0,
        'YAW_OFFSET_DEG': 0.0,
        'NADIR_OFFSET_X_FRAC': 0.0,
        'NADIR_OFFSET_Y_FRAC': 0.0,
    },
}

CAMERA = os.environ.get('NGPS_CAMERA', 'zr10').strip().lower()
if CAMERA not in PROFILES:
    raise ValueError(f'NGPS_CAMERA={CAMERA!r}: unknown camera, use one of {sorted(PROFILES)}')

HFOV_DEG = PROFILES[CAMERA]['HFOV_DEG']
YAW_OFFSET_DEG = PROFILES[CAMERA]['YAW_OFFSET_DEG']
NADIR_OFFSET_X_FRAC = PROFILES[CAMERA]['NADIR_OFFSET_X_FRAC']
NADIR_OFFSET_Y_FRAC = PROFILES[CAMERA]['NADIR_OFFSET_Y_FRAC']

# Parameter name -> canonical value, per node.
PARAMS = {
    'vo_ngps_fusion_node': {
        'hfov_deg': HFOV_DEG,
        'camera_yaw_offset_deg': YAW_OFFSET_DEG,
        'camera_nadir_offset_x_frac': NADIR_OFFSET_X_FRAC,
        'camera_nadir_offset_y_frac': NADIR_OFFSET_Y_FRAC,
    },
    'ngps_localization_node': {
        'kernel_hfov_deg': HFOV_DEG,
        'camera_yaw_offset_deg': YAW_OFFSET_DEG,
        'camera_nadir_offset_x_frac': NADIR_OFFSET_X_FRAC,
        'camera_nadir_offset_y_frac': NADIR_OFFSET_Y_FRAC,
    },
}
