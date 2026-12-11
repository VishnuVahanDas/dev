"""Tilted-camera follow: feet-row distance law, gimbal pitch check, SIYI attitude reader."""

from __future__ import annotations

import socket
import struct
import threading

import pytest

import mav_agent.tracker as tracker_mod
from mav_agent.perception import siyi
from mav_agent.tracker import DroneVisualServoingController, FollowController

FH = 360  # frame height used by the follow loop (640x360)


def feet_box(feet_frac: float, h: float = 100.0) -> tuple[float, float]:
    """(box_y, box_h) of a box whose bottom edge is at feet_frac of the frame height."""
    return feet_frac * FH - h, h


# ---- control law ---------------------------------------------------------------------------


def test_level_camera_unchanged():
    c = DroneVisualServoingController()
    assert not c.tilted
    assert c.forward_speed(100, 0.2 * FH, FH) == pytest.approx(0.3)  # small box -> forward
    assert c.forward_speed(10, 0.8 * FH, FH) == pytest.approx(-0.3)  # big box -> back off


@pytest.mark.parametrize(
    ("feet", "sign"),
    [(0.5, 0), (0.52, 0), (0.3, +1), (0.7, -1), (1.0, -1)],
)
def test_tilted_holds_feet_on_centre_row(feet, sign):
    c = DroneVisualServoingController(camera_pitch_deg=-45)
    assert c.tilted
    y, h = feet_box(feet)
    vx = c.forward_speed(y, h, FH)
    assert (vx > 0) - (vx < 0) == sign
    if sign:
        assert vx == pytest.approx(max(-0.5, min(0.5, 2.0 * (0.5 - feet))))


def test_tilted_ignores_box_height():
    c = DroneVisualServoingController(camera_pitch_deg=-45)
    y_small, h_small = feet_box(0.5, h=30)
    y_big, h_big = feet_box(0.5, h=170)
    assert c.forward_speed(y_small, h_small, FH) == 0.0
    assert c.forward_speed(y_big, h_big, FH) == 0.0


def test_tilted_box_cut_at_bottom_backs_off_at_max():
    c = DroneVisualServoingController(camera_pitch_deg=-45)
    vx = c.forward_speed(FH - 50, 50, FH)  # feet at (below) the bottom edge: very close
    assert vx == pytest.approx(-0.5)


def test_tilted_box_at_top_edge_may_still_go_forward():
    c = DroneVisualServoingController(camera_pitch_deg=-45)
    assert c.forward_speed(0, 60, FH) > 0  # feet high in frame: far, head cut off is fine


def test_tilted_turns_before_closing_in():
    c = DroneVisualServoingController(camera_pitch_deg=-45)
    y, h = feet_box(0.2)
    assert c.forward_speed(y, h, FH, error_x=250, center_x=320) == 0.0
    assert c.forward_speed(y, h, FH, error_x=50, center_x=320) > 0


def test_small_pitch_is_level_law():
    assert not DroneVisualServoingController(camera_pitch_deg=-5).tilted
    assert DroneVisualServoingController(camera_pitch_deg=-10).tilted


def test_compute_velocity_tilted_holds_altitude():
    c = DroneVisualServoingController(camera_pitch_deg=-45)
    y, h = feet_box(0.3)
    vx, vy, vz, yaw = c.compute_velocity_control(
        320, y + h / 2, 320, 180, keep_distance=True, box=(270, y, 100, h), frame_h=FH
    )
    assert vx > 0 and vy == 0 and vz == 0 and yaw == 0


# ---- gimbal pitch check at follow start ----------------------------------------------------


def make_follow(monkeypatch, pitch_cfg, reading, gimbal_ip="192.0.2.1"):
    monkeypatch.setattr(tracker_mod, "read_gimbal_pitch", lambda ip: reading)
    return FollowController(
        control=None, get_frame=lambda: None, camera_pitch_deg=pitch_cfg, gimbal_ip=gimbal_ip
    )


def test_check_tilted_match(monkeypatch):
    assert make_follow(monkeypatch, -45, (-44.0, False))._camera_pitch_problem() is None


def test_check_tilted_but_gimbal_level(monkeypatch):
    msg = make_follow(monkeypatch, -45, (0.3, False))._camera_pitch_problem()
    assert msg and "tilt --pitch -45" in msg


def test_check_tilted_gimbal_silent_refuses(monkeypatch):
    msg = make_follow(monkeypatch, -45, None)._camera_pitch_problem()
    assert msg and "did not answer" in msg


def test_check_level_gimbal_silent_allows(monkeypatch):
    assert make_follow(monkeypatch, 0, None)._camera_pitch_problem() is None


def test_check_level_but_gimbal_tilted(monkeypatch):
    msg = make_follow(monkeypatch, 0, (-45.0, False))._camera_pitch_problem()
    assert msg and "lock-forward" in msg


def test_check_inverted_mount(monkeypatch):
    # an upside-down A8 reports pitch mirrored: -45 physical reads as 180 - (-45) = -135 wrapped
    assert make_follow(monkeypatch, -45, (-135.0, True))._camera_pitch_problem() is None


def test_no_gimbal_ip_no_check(monkeypatch):
    def boom(ip):
        raise AssertionError("should not read the gimbal")

    monkeypatch.setattr(tracker_mod, "read_gimbal_pitch", boom)
    f = FollowController(control=None, get_frame=lambda: None, camera_pitch_deg=-45)
    assert f._camera_pitch_problem() is None


def test_track_refuses_before_video_or_motion(monkeypatch):
    f = make_follow(monkeypatch, -45, (0.0, False))
    assert "tilt --pitch -45" in f.track("person", keep_distance=True)
    assert not f._tracking_active


# ---- SIYI attitude reader against a fake gimbal --------------------------------------------


def _reply(cmd: int, data: bytes) -> bytes:
    head = b"\x55\x66\x02" + struct.pack("<HH", len(data), 0) + bytes([cmd]) + data
    return head + struct.pack("<H", siyi._crc16(head))


@pytest.fixture
def fake_gimbal():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    sock.settimeout(0.2)
    state = {"pitch": -45.0, "mount": 1, "run": True}

    def serve():
        while state["run"]:
            try:
                raw, addr = sock.recvfrom(1024)
            except TimeoutError:
                continue
            cmd = raw[7]
            if cmd == siyi.CMD_ATTITUDE:
                data = struct.pack("<hhhhhh", 12, int(state["pitch"] * 10), -3, 0, 0, 0)
            elif cmd == siyi.CMD_CONFIG:
                data = bytes([0, 0, 0, 0, 1, state["mount"], 0])
            else:
                continue
            sock.sendto(_reply(cmd, data), addr)

    t = threading.Thread(target=serve, daemon=True)
    t.start()
    yield sock.getsockname()[1], state
    state["run"] = False
    t.join(1)
    sock.close()


def test_read_gimbal_pitch(fake_gimbal):
    port, state = fake_gimbal
    assert siyi.read_gimbal_pitch("127.0.0.1", port) == (-45.0, False)
    state["mount"] = 2
    assert siyi.read_gimbal_pitch("127.0.0.1", port) == (-45.0, True)


def test_read_gimbal_pitch_silent():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    try:
        assert siyi.read_gimbal_pitch("127.0.0.1", port, timeout=0.05) is None
    finally:
        s.close()


def test_crc_matches_gimbal_script():
    import importlib.util
    from pathlib import Path

    path = Path(__file__).resolve().parents[1] / "scripts" / "siyi_gimbal.py"
    spec = importlib.util.spec_from_file_location("siyi_gimbal_script", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    for cmd in (siyi.CMD_ATTITUDE, siyi.CMD_CONFIG):
        assert siyi._packet(cmd, 7) == mod.build_packet(cmd, b"", 7)
