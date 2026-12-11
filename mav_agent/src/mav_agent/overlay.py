"""Annotated "follow" video: camera frames + target box + follow state, served over RTSP.

The RTSP server itself is scripts/overlay_rtsp_server.py, run on the system python (it needs
GstRtspServer / python3-gi, which the venv lacks). This module starts it, reads its
"clients <n>" lines, and while at least one viewer is connected renders frames and writes them
to its stdin as raw RGB (WIDTH x HEIGHT x 3). With no viewer nothing is rendered or encoded.

Shown on the video:
  CONFIRM   yellow box, "CONFIRM TARGET: <query>" + countdown: locked on, NOT moving yet
  TRACKING  green box, "FOLLOWING <query>" + the velocity / yaw-rate commands being sent
  ENDED     red banner with the reason (lost, cancelled, pilot took control, ...) for a few s
  idle      camera only, small "mav-agent: idle" label
"""

from __future__ import annotations

import logging
import socket
import subprocess
import threading
import time
from pathlib import Path
from typing import TYPE_CHECKING
from urllib.parse import urlparse

import cv2
import numpy as np

from mav_agent.tracker import DroneVisualServoingController

if TYPE_CHECKING:
    from mav_agent.session import DroneSession

logger = logging.getLogger(__name__)

WIDTH, HEIGHT = 640, 360
SERVER_SCRIPT = Path(__file__).resolve().parents[2] / "scripts" / "overlay_rtsp_server.py"
SYSTEM_PYTHON = "/usr/bin/python3"
ENDED_SHOW_S = 6.0

YELLOW = (255, 210, 0)  # RGB
GREEN = (40, 220, 40)
RED = (235, 40, 40)
WHITE = (255, 255, 255)


def local_ip_toward(host: str | None) -> str:
    """This machine's IP on the route to `host` (e.g. the camera), for the URL shown to users."""
    if host:
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                s.connect((host, 9))  # no packet is sent for UDP connect
                return s.getsockname()[0]
        except OSError:
            pass
    return "127.0.0.1"


def _banner(img: np.ndarray, text: str, color, y: int = 0, scale: float = 0.6) -> None:
    (tw, th), base = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)
    cv2.rectangle(img, (0, y), (min(WIDTH, tw + 16), y + th + base + 10), (0, 0, 0), -1)
    cv2.putText(img, text, (8, y + th + 5), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 2, cv2.LINE_AA)


def render(frame: np.ndarray | None, view, now: float | None = None) -> np.ndarray:
    """One annotated RGB frame (WIDTH x HEIGHT) from a camera frame and a FollowView."""
    now = time.time() if now is None else now
    if frame is None:
        img = np.full((HEIGHT, WIDTH, 3), 40, np.uint8)
        cv2.putText(img, "NO CAMERA FRAME", (190, 185), cv2.FONT_HERSHEY_SIMPLEX, 0.8, WHITE, 2)
    else:
        img = frame if frame.shape[:2] == (HEIGHT, WIDTH) else cv2.resize(frame, (WIDTH, HEIGHT))
        img = np.ascontiguousarray(img, dtype=np.uint8).copy()
    sx = WIDTH / frame.shape[1] if frame is not None else 1.0
    sy = HEIGHT / frame.shape[0] if frame is not None else 1.0

    cx, cy = WIDTH // 2, HEIGHT // 2
    cv2.drawMarker(img, (cx, cy), WHITE, cv2.MARKER_CROSS, 18, 1)

    state = view.state
    if state == "ENDED" and view.ended_at and now - view.ended_at > ENDED_SHOW_S:
        state = "IDLE"
    color = {"CONFIRM": YELLOW, "TRACKING": GREEN}.get(state, RED)

    if state in ("CONFIRM", "TRACKING") and view.box is not None:
        x, y, w, h = view.box
        p1 = (int(x * sx), int(y * sy))
        p2 = (int((x + w) * sx), int((y + h) * sy))
        thick = 3 if state == "TRACKING" or int(now * 2) % 2 == 0 else 1  # CONFIRM blinks
        cv2.rectangle(img, p1, p2, color, thick)
        tc = ((p1[0] + p2[0]) // 2, (p1[1] + p2[1]) // 2)
        cv2.drawMarker(img, tc, color, cv2.MARKER_CROSS, 14, 2)
        cv2.line(img, (cx, cy), tc, color, 1, cv2.LINE_AA)
        cv2.putText(
            img,
            view.query or "target",
            (p1[0], max(14, p1[1] - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            color,
            2,
            cv2.LINE_AA,
        )
    elif state in ("CONFIRM", "TRACKING"):
        _banner(img, "TARGET NOT VISIBLE (tracker searching)", RED, y=HEIGHT - 30, scale=0.5)
    if state in ("CONFIRM", "TRACKING") and view.box is not None and view.target_fix is not None:
        fx, fy = int((view.box[0] + view.box[2] / 2) * sx), int((view.box[1] + view.box[3]) * sy)
        cv2.circle(img, (fx, fy), 5, WHITE, 2, cv2.LINE_AA)  # the feet point the estimate uses
        _banner(img, view.target_fix.label(), WHITE, y=HEIGHT - 30, scale=0.5)

    if state == "CONFIRM":
        left = max(0.0, (view.confirm_deadline or now) - now)
        _banner(img, f"CONFIRM TARGET: {view.query}  ({left:.0f}s)", YELLOW)
        _banner(
            img, "not moving - follow_confirm to start, stop to cancel", WHITE, y=30, scale=0.45
        )
    elif state == "TRACKING":
        if not view.keep_distance:
            mode = "yaw only"
        elif view.camera_pitch <= DroneVisualServoingController.TILT_MIN_DEG:
            mode = f"keep distance, cam {view.camera_pitch:.0f} deg"
        else:
            mode = f"keep distance {view.target_size:.2f}"
        _banner(img, f"FOLLOWING {view.query}  [{mode}]", GREEN)
        if view.cmd is not None:
            vx, _vy, _vz, yr = view.cmd
            _banner(
                img, f"fwd {vx:+.2f} m/s   yaw {yr:+.2f} rad/s   alt hold", WHITE, y=30, scale=0.45
            )
    elif state == "ENDED":
        _banner(img, f"FOLLOW ENDED: {view.message or 'stopped'}", RED)
    else:
        cv2.putText(
            img,
            "mav-agent: idle",
            (8, HEIGHT - 10),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            WHITE,
            1,
            cv2.LINE_AA,
        )
    return img


class OverlayStreamer:
    """Runs the RTSP helper and feeds it annotated frames while someone is watching."""

    def __init__(self, session: DroneSession, port: int, *, fps: int = 30, path: str = "/follow"):
        self._session = session
        self._port = port
        self._fps = fps
        self._path = path
        self._proc: subprocess.Popen | None = None
        self._clients = 0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        cam = urlparse(session.rtsp_url or "").hostname
        self.url = f"rtsp://{local_ip_toward(cam)}:{port}{path}"

    def start(self) -> None:
        if not SERVER_SCRIPT.exists():
            logger.warning("overlay: %s missing, follow video disabled", SERVER_SCRIPT)
            return
        self._thread = threading.Thread(target=self._run, daemon=True, name="overlay")
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._kill()

    def _spawn(self) -> bool:
        cmd = [
            SYSTEM_PYTHON,
            str(SERVER_SCRIPT),
            "--port",
            str(self._port),
            "--path",
            self._path,
            "--width",
            str(WIDTH),
            "--height",
            str(HEIGHT),
            "--fps",
            str(self._fps),
        ]
        try:
            self._proc = subprocess.Popen(
                cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=False, bufsize=0
            )
        except OSError as e:
            logger.warning("overlay: cannot start RTSP helper: %s", e)
            return False
        threading.Thread(target=self._read_events, args=(self._proc,), daemon=True).start()
        return True

    def _read_events(self, proc: subprocess.Popen) -> None:
        assert proc.stdout is not None
        for raw in proc.stdout:
            line = raw.decode(errors="replace").strip()
            if line.startswith("clients "):
                try:
                    self._clients = int(line.split()[1])
                except ValueError:
                    continue
                logger.info("overlay: %d viewer(s) on %s", self._clients, self.url)
            elif line.startswith("ready"):
                logger.info("overlay: %s (%s)", self.url, line)
        self._clients = 0

    def _kill(self) -> None:
        proc, self._proc = self._proc, None
        if proc is not None:
            try:
                if proc.stdin:
                    proc.stdin.close()
                proc.terminate()
                proc.wait(timeout=3)
            except (OSError, subprocess.TimeoutExpired):
                proc.kill()

    def _next_frame(self, last_seq: int) -> tuple[int, np.ndarray | None]:
        """Newest camera frame, as soon as it arrives (lowest delay). Always the live camera,
        never the tracker's older frame: the box is drawn from the latest tracker result."""
        self._session.start_video()
        fs = self._session.get_frame_source()
        wait = getattr(fs, "wait_frame", None)
        if callable(wait):
            got = wait(last_seq, 0.25)
            if got is not None:
                return got
            return last_seq, None  # no new frame in 0.25 s: the server repeats the last one
        self._stop.wait(1.0 / self._fps)  # sources without wait_frame: fixed rate
        return last_seq, self._session.get_frame()

    def _run(self) -> None:
        min_period = 1.0 / self._fps
        last_seq, last_sent = 0, 0.0
        while not self._stop.is_set():
            if self._proc is None or self._proc.poll() is not None:
                self._kill()
                if not self._spawn():
                    self._stop.wait(10)
                    continue
            if self._clients <= 0:
                self._stop.wait(0.2)
                continue
            try:
                last_seq, frame = self._next_frame(last_seq)
                t0 = time.time()
                if frame is None and t0 - last_sent < 0.5:
                    continue  # stream still fresh; don't redraw "NO CAMERA FRAME" over a pause
                if t0 - last_sent < min_period:
                    self._stop.wait(min_period - (t0 - last_sent))  # cap at fps
                    t0 = time.time()
                view = self._session.get_tracker().view()
                img = render(frame, view, t0)
                assert self._proc is not None and self._proc.stdin is not None
                self._proc.stdin.write(img.tobytes())
                last_sent = t0
            except (BrokenPipeError, OSError):
                logger.warning("overlay: RTSP helper exited; restarting")
                self._kill()
                self._stop.wait(2)
                continue
            except Exception:
                logger.exception("overlay: render failed")
                self._stop.wait(0.1)
