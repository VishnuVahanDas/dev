"""RTSP camera input, lowest delay first.

Preferred: GStreamer with the Jetson hardware decoder (nvv4l2decoder), no jitter buffer
(latency=0), no decoded-picture buffering, scaled to `size` in hardware. Measured on the A8
(2026-12-11, gimbal pitch step to first changed frame): about 177 ms, vs about 497 ms for
OpenCV/FFmpeg software decode, which is the fallback when the hardware path is unavailable or
gives no frame.
"""

from __future__ import annotations

import logging
import shutil
import subprocess
import threading
import time

import cv2
import numpy as np

logger = logging.getLogger(__name__)

FIRST_FRAME_TIMEOUT_S = 8.0


def _hw_pipeline(url: str, width: int, height: int) -> list[str]:
    return [
        "gst-launch-1.0", "-q",
        "rtspsrc", f"location={url}", "latency=0", "drop-on-latency=true",
        "!", "parsebin",  # depayload + parse H.264 or H.265
        "!", "nvv4l2decoder", "disable-dpb=true", "enable-max-performance=true",
        "!", "nvvidconv",
        "!", f"video/x-raw,width={width},height={height},format=BGRx",
        "!", "videoconvert", "n-threads=2",
        "!", "video/x-raw,format=RGB",
        "!", "fdsink", "fd=1", "sync=false",
    ]  # fmt: skip


def hw_decode_available() -> bool:
    if shutil.which("gst-launch-1.0") is None or shutil.which("gst-inspect-1.0") is None:
        return False
    try:
        return (
            subprocess.run(
                ["gst-inspect-1.0", "nvv4l2decoder"], capture_output=True, timeout=10, check=False
            ).returncode
            == 0
        )
    except (OSError, subprocess.TimeoutExpired):
        return False


class RTSPStream:
    def __init__(self, url: str, size: tuple[int, int] | None = None, *, hw: bool = True) -> None:
        self.url = url
        # (width, height) to scale to. The follow controller's gains are in pixels and were
        # tuned at the UDP path's 640x360, so RTSP cameras (e.g. SIYI A8 at 1080p) must match.
        self.size = size
        self.hw = hw
        self.backend: str | None = None  # "gst-hw" or "opencv" once started
        self.cap = None
        self._proc: subprocess.Popen[bytes] | None = None
        self._lock = threading.Lock()
        self._new = threading.Condition(self._lock)
        self._latest: np.ndarray | None = None
        self.seq = 0  # increments with every new frame
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    # ---- start / stop --------------------------------------------------------------------

    def start(self) -> bool:
        if self._thread is not None and self._thread.is_alive():
            return True
        self.stop()
        self._stop.clear()
        if self.hw and self.size is not None and hw_decode_available() and self._start_hw():
            return True
        return self._start_opencv()

    def _start_hw(self) -> bool:
        w, h = self.size  # type: ignore[misc]
        try:
            self._proc = subprocess.Popen(
                _hw_pipeline(self.url, w, h),
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                bufsize=0,
            )
        except OSError as e:
            logger.warning("RTSP hardware decode failed to start: %s", e)
            return False
        self._thread = threading.Thread(target=self._hw_loop, args=(w, h), daemon=True)
        self._thread.start()
        if self.wait_frame(0, FIRST_FRAME_TIMEOUT_S) is not None:
            self.backend = "gst-hw"
            logger.info("RTSP %s: hardware decode (low latency)", self.url)
            return True
        logger.warning("RTSP hardware decode gave no frame in %.0f s; using OpenCV", FIRST_FRAME_TIMEOUT_S)
        self.stop()
        self._stop.clear()
        return False

    def _start_opencv(self) -> bool:
        self.cap = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG)
        if not self.cap.isOpened():
            return False
        self.backend = "opencv"
        self._thread = threading.Thread(target=self._cv_loop, daemon=True)
        self._thread.start()
        logger.info("RTSP %s: OpenCV/FFmpeg software decode", self.url)
        return True

    def stop(self) -> None:
        self._stop.set()
        proc, self._proc = self._proc, None
        if proc is not None:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
        if self._thread:
            self._thread.join(timeout=2.0)
            self._thread = None
        if self.cap:
            self.cap.release()
            self.cap = None
        with self._lock:
            self._latest = None

    # ---- readers -------------------------------------------------------------------------

    def _publish(self, rgb: np.ndarray) -> None:
        with self._new:
            self._latest = rgb
            self.seq += 1
            self._new.notify_all()

    def _hw_loop(self, w: int, h: int) -> None:
        size = w * h * 3
        proc = self._proc
        assert proc is not None and proc.stdout is not None
        out = proc.stdout
        while not self._stop.is_set():
            buf = bytearray(size)
            view, got = memoryview(buf), 0
            while got < size:
                n = out.readinto(view[got:])
                if not n:
                    break
                got += n
            if got < size:
                if not self._stop.is_set():
                    logger.warning("RTSP hardware decode ended; restarting in 1 s")
                    self._stop.wait(1.0)
                    if self._stop.is_set():
                        return
                    try:
                        proc = self._proc = subprocess.Popen(
                            _hw_pipeline(self.url, w, h),
                            stdout=subprocess.PIPE,
                            stderr=subprocess.DEVNULL,
                            bufsize=0,
                        )
                        out = proc.stdout
                    except OSError:
                        return
                continue
            self._publish(np.frombuffer(buf, np.uint8).reshape(h, w, 3))

    def _cv_loop(self) -> None:
        while not self._stop.is_set():
            ok, bgr = self.cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            if self.size is not None and (bgr.shape[1], bgr.shape[0]) != self.size:
                bgr = cv2.resize(bgr, self.size, interpolation=cv2.INTER_AREA)
            self._publish(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))

    # ---- consumers -----------------------------------------------------------------------

    def get_frame(self):
        with self._lock:
            if self._latest is None:
                return None
            return self._latest.copy()

    def wait_frame(self, after_seq: int, timeout: float) -> tuple[int, np.ndarray] | None:
        """Block until a frame newer than `after_seq` exists; (seq, frame) or None on timeout.
        The frame is shared, read only (no copy)."""
        with self._new:
            if not self._new.wait_for(
                lambda: self.seq > after_seq and self._latest is not None, timeout
            ):
                return None
            return self.seq, self._latest
