"""Target ground position from the follow box: geometry, backend cache, follow wiring."""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest

from mav_agent.control.mavlink_backend import MavlinkBackend
from mav_agent.geo import ground_offset, locate_target
from mav_agent.tracker import FollowController

W, H, HFOV = 640, 360, 81.0
F = (W / 2) / math.tan(math.radians(HFOV / 2))


def feet_box(u, v, w=40, h=100):
    """Box whose bottom centre (feet) is at pixel (u, v)."""
    return (u - w / 2, v - h, w, h)


def test_centre_at_minus_45_is_altitude_away():
    fwd, right = ground_offset(W / 2, H / 2, W, H, hfov_deg=HFOV, camera_pitch_deg=-45, alt_m=4)
    assert fwd == pytest.approx(4.0)
    assert right == pytest.approx(0.0, abs=1e-9)


@pytest.mark.parametrize("v", [100, 180, 250, 359])
def test_centre_column_matches_angle_formula(v):
    beta = math.atan((v - H / 2) / F)  # angle below the optical axis
    expect = 4 / math.tan(math.radians(45) + beta)
    fwd, right = ground_offset(W / 2, v, W, H, hfov_deg=HFOV, camera_pitch_deg=-45, alt_m=4)
    assert fwd == pytest.approx(expect)
    assert right == pytest.approx(0.0, abs=1e-9)


def test_nadir_centre_is_below_the_drone():
    fwd, right = ground_offset(W / 2, H / 2, W, H, hfov_deg=HFOV, camera_pitch_deg=-90, alt_m=10)
    assert math.hypot(fwd, right) == pytest.approx(0.0, abs=1e-6)


def test_right_edge_on_centre_row():
    fwd, right = ground_offset(W, H / 2, W, H, hfov_deg=HFOV, camera_pitch_deg=-45, alt_m=4)
    t = 4 / math.sin(math.radians(45))
    assert fwd == pytest.approx(4.0)
    assert right == pytest.approx(t * math.tan(math.radians(HFOV / 2)))


@pytest.mark.parametrize(
    ("v", "pitch", "alt"),
    [(H / 2, 0, 4), (50, 0, 4), (H / 2, -45, 0.9), (H / 2, -45, -6)],
)
def test_no_fix_at_or_above_horizon_or_on_ground(v, pitch, alt):
    assert ground_offset(W / 2, v, W, H, hfov_deg=HFOV, camera_pitch_deg=pitch, alt_m=alt) is None


def test_far_rays_rejected():
    # level camera, a row just below centre: hundreds of metres away -> too sensitive, None
    assert ground_offset(W / 2, H / 2 + 1, W, H, hfov_deg=HFOV, camera_pitch_deg=0, alt_m=4) is None


def test_locate_bearing_and_latlon_heading_east():
    lat, lon = 26.7248661, 78.8107235
    fix = locate_target(
        feet_box(W / 2, H / 2),
        W,
        H,
        hfov_deg=HFOV,
        camera_pitch_deg=-45,
        alt_m=4,
        heading_deg=90,
        lat=lat,
        lon=lon,
    )
    assert fix.distance_m == pytest.approx(4.0)
    assert fix.bearing_deg == pytest.approx(90.0)
    assert fix.lat == pytest.approx(lat, abs=1e-9)
    east_m = math.radians(fix.lon - lon) * 6_378_137.0 * math.cos(math.radians(lat))
    assert east_m == pytest.approx(4.0, rel=1e-6)
    assert "target 4.0 m, brg 090" in fix.label()


def test_locate_right_of_heading_north():
    fix = locate_target(
        feet_box(W, H / 2),
        W,
        H,
        hfov_deg=HFOV,
        camera_pitch_deg=-45,
        alt_m=4,
        heading_deg=0,
        lat=0.0,
        lon=0.0,
    )
    assert 0 < fix.bearing_deg < 90  # ahead and to the right of north
    assert fix.lon > 0 and fix.lat > 0


def test_locate_bearing_wraps():
    fix = locate_target(
        feet_box(0, H / 2),
        W,
        H,
        hfov_deg=HFOV,
        camera_pitch_deg=-45,
        alt_m=4,
        heading_deg=10,
    )
    assert fix.bearing_deg > 300  # 10 deg minus ~50 deg -> wraps past north
    assert fix.lat is None and fix.label() == "target 6.3 m, brg 320"  # no lat/lon part


def test_locate_needs_heading_and_alt():
    box = feet_box(W / 2, H / 2)
    kw = {"hfov_deg": HFOV, "camera_pitch_deg": -45}
    assert locate_target(box, W, H, alt_m=None, heading_deg=0, **kw) is None
    assert locate_target(box, W, H, alt_m=4, heading_deg=None, **kw) is None


# ---- backend cache ---------------------------------------------------------------------------


def gpi(sys=2, comp=1, hdg=9000, rel_mm=4000):
    return SimpleNamespace(
        get_type=lambda: "GLOBAL_POSITION_INT",
        get_srcSystem=lambda: sys,
        get_srcComponent=lambda: comp,
        lat=267248661,
        lon=788107235,
        relative_alt=rel_mm,
        hdg=hdg,
    )


def test_backend_caches_vehicle_position_only():
    b = MavlinkBackend("udp:127.0.0.1:1")
    b.mavlink = SimpleNamespace(target_system=2)
    assert b.latest_position() is None
    b._on_message(None, gpi(sys=255, comp=190))  # a GCS: ignored
    assert b.latest_position() is None
    b._on_message(None, gpi())
    pos = b.latest_position()
    assert pos["lat"] == pytest.approx(26.7248661)
    assert pos["alt_rel_m"] == pytest.approx(4.0)
    assert pos["heading_deg"] == pytest.approx(90.0)
    b._on_message(None, gpi(hdg=65535))
    assert b.latest_position()["heading_deg"] is None


def test_backend_position_goes_stale():
    b = MavlinkBackend("udp:127.0.0.1:1")
    b.mavlink = SimpleNamespace(target_system=2)
    b._on_message(None, gpi())
    t, msg = b._last_global
    b._last_global = (t - 5, msg)
    assert b.latest_position() is None


# ---- follow wiring ---------------------------------------------------------------------------


def test_follow_locate_uses_backend_position():
    control = SimpleNamespace(
        latest_position=lambda: {
            "lat": 0.0,
            "lon": 0.0,
            "alt_rel_m": 4.0,
            "heading_deg": 0.0,
            "age_s": 0.1,
        }
    )
    f = FollowController(control=control, get_frame=lambda: None, camera_pitch_deg=-45)
    fix = f.locate(feet_box(W / 2, H / 2), W, H)
    assert fix.distance_m == pytest.approx(4.0)
    assert fix.bearing_deg == pytest.approx(0.0)


def test_follow_locate_without_telemetry():
    f = FollowController(control=SimpleNamespace(), get_frame=lambda: None, camera_pitch_deg=-45)
    assert f.locate(feet_box(W / 2, H / 2), W, H) is None
    f2 = FollowController(
        control=SimpleNamespace(latest_position=lambda: None), get_frame=lambda: None
    )
    assert f2.locate(feet_box(W / 2, H / 2), W, H) is None


def test_status_label_shows_fix():
    from mav_agent.geo import GroundFix
    from mav_agent.skills.meta import _follow_label

    v = SimpleNamespace(
        state="TRACKING",
        query="person",
        confirm_deadline=None,
        message="",
        target_fix=GroundFix(4.2, 131.0, 3.0, 2.9, 26.7, 78.8),
    )
    assert "estimated target 4.2 m, brg 131" in _follow_label(v)
