"""Where is the tracked object on the ground? Flat-ground camera-ray geometry, display only.

The follow box's bottom centre (the target's feet) is cast as a ray from the camera and
intersected with flat ground at the vehicle's relative altitude. That gives the target's
horizontal distance, bearing and lat/lon. Nothing here commands the vehicle.

Assumptions (each one is an error source):
- The ground is flat, at the home altitude (alt_rel = height above the target's ground).
- Pinhole camera with square pixels; `hfov_deg` is the horizontal field of view of the frame
  (A8 mini at 1x: ~81 deg spec, not yet measured on this unit).
- The camera pitch is `camera_pitch_deg` relative to the horizon, the camera roll is level and its
  yaw is the vehicle heading. True for the A8 in follow mode (pitch/roll stabilised, yaw follows the
  nose); in FPV mode the body's own pitch/roll tilt the camera and add error.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

EARTH_RADIUS_M = 6_378_137.0
MIN_ALT_M = 1.5  # below this no estimate: on the ground the baro drift alone is ~1 m
MAX_RANGE_M = 200.0  # rays this close to the horizon are too sensitive to be useful


@dataclass(frozen=True)
class GroundFix:
    distance_m: float  # horizontal, vehicle to target
    bearing_deg: float  # true, 0..360, from the vehicle to the target
    forward_m: float  # along the vehicle heading
    right_m: float  # to the right of the heading
    lat: float | None = None
    lon: float | None = None

    def label(self) -> str:
        pos = f"  {self.lat:.6f}, {self.lon:.6f}" if self.lat is not None else ""
        return f"target {self.distance_m:.1f} m, brg {self.bearing_deg:03.0f}{pos}"


def ground_offset(
    u: float,
    v: float,
    frame_w: float,
    frame_h: float,
    *,
    hfov_deg: float,
    camera_pitch_deg: float,
    alt_m: float,
) -> tuple[float, float] | None:
    """(forward_m, right_m) of the ground point seen at pixel (u, v), or None if it is at or
    above the horizon, too far away, or the altitude is too low to trust."""
    if alt_m is None or alt_m < MIN_ALT_M or frame_w <= 0 or frame_h <= 0:
        return None
    f = (frame_w / 2) / math.tan(math.radians(hfov_deg) / 2)
    x = (u - frame_w / 2) / f  # right
    y = (v - frame_h / 2) / f  # down
    a = math.radians(-camera_pitch_deg)  # depression angle of the optical axis
    # Ray in the level vehicle frame (forward, right, down): axis + x*right + y*camera-down.
    fwd = math.cos(a) - y * math.sin(a)
    down = math.sin(a) + y * math.cos(a)
    if down <= 1e-6:
        return None
    t = alt_m / down
    forward_m, right_m = t * fwd, t * x
    if math.hypot(forward_m, right_m) > MAX_RANGE_M:
        return None
    return forward_m, right_m


def locate_target(
    box: tuple[float, float, float, float],
    frame_w: float,
    frame_h: float,
    *,
    hfov_deg: float,
    camera_pitch_deg: float,
    alt_m: float | None,
    heading_deg: float | None,
    lat: float | None = None,
    lon: float | None = None,
) -> GroundFix | None:
    """Ground fix of a box (x, y, w, h) from its bottom centre (the target's feet)."""
    if alt_m is None or heading_deg is None:
        return None
    x, y, w, h = box
    off = ground_offset(
        x + w / 2,
        y + h,
        frame_w,
        frame_h,
        hfov_deg=hfov_deg,
        camera_pitch_deg=camera_pitch_deg,
        alt_m=alt_m,
    )
    if off is None:
        return None
    fwd, right = off
    bearing = (heading_deg + math.degrees(math.atan2(right, fwd))) % 360.0
    t_lat = t_lon = None
    if lat is not None and lon is not None:
        psi = math.radians(heading_deg)
        north = fwd * math.cos(psi) - right * math.sin(psi)
        east = fwd * math.sin(psi) + right * math.cos(psi)
        t_lat = lat + math.degrees(north / EARTH_RADIUS_M)
        t_lon = lon + math.degrees(east / (EARTH_RADIUS_M * math.cos(math.radians(lat))))
    return GroundFix(math.hypot(fwd, right), bearing, fwd, right, t_lat, t_lon)
