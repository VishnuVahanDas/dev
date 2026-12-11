"""RTSPStream frame hand-off used by the low-delay overlay (no camera needed)."""

from __future__ import annotations

import threading
import time

import numpy as np

from mav_agent.perception import rtsp
from mav_agent.perception.rtsp import RTSPStream


def test_wait_frame_returns_only_newer_frames():
    s = RTSPStream("rtsp://x", (4, 2))
    assert s.wait_frame(0, 0.01) is None
    f1 = np.zeros((2, 4, 3), np.uint8)
    s._publish(f1)
    seq, f = s.wait_frame(0, 0.01)
    assert seq == 1 and f is f1
    assert s.wait_frame(seq, 0.01) is None  # nothing newer yet


def test_wait_frame_wakes_on_new_frame():
    s = RTSPStream("rtsp://x", (4, 2))
    s._publish(np.zeros((2, 4, 3), np.uint8))
    f2 = np.ones((2, 4, 3), np.uint8)
    threading.Timer(0.05, s._publish, args=(f2,)).start()
    t0 = time.time()
    seq, f = s.wait_frame(1, 2.0)
    assert seq == 2 and f is f2
    assert time.time() - t0 < 0.5  # woken by the frame, not by the timeout


def test_get_frame_is_a_copy():
    s = RTSPStream("rtsp://x", (4, 2))
    f1 = np.zeros((2, 4, 3), np.uint8)
    s._publish(f1)
    g = s.get_frame()
    g[:] = 9
    assert f1.max() == 0


def test_falls_back_to_opencv_without_hw(monkeypatch):
    monkeypatch.setattr(rtsp, "hw_decode_available", lambda: False)
    called = {}

    def fake_cv(self):
        called["cv"] = True
        self.backend = "opencv"
        return True

    monkeypatch.setattr(RTSPStream, "_start_opencv", fake_cv)
    s = RTSPStream("rtsp://x", (4, 2))
    assert s.start() and called["cv"] and s.backend == "opencv"


def test_hw_pipeline_scales_and_skips_buffering():
    cmd = " ".join(rtsp._hw_pipeline("rtsp://cam/main", 640, 360))
    assert "latency=0" in cmd and "disable-dpb=true" in cmd
    assert "width=640,height=360" in cmd and "nvv4l2decoder" in cmd
