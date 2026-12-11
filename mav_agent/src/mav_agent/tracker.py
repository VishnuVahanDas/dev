from __future__ import annotations

import logging
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass, replace
from typing import TYPE_CHECKING

import cv2
import numpy as np

from mav_agent.control.protocol import FlightBackend
from mav_agent.defaults import DEFAULT_CAMERA_HFOV_DEG, DEFAULT_QWEN_MODEL, QWEN_API
from mav_agent.geo import GroundFix, locate_target
from mav_agent.perception.siyi import pitch_error, read_gimbal_pitch
from mav_agent.qwen_bbox import get_bbox_from_qwen_frame

if TYPE_CHECKING:
    from mav_agent.session import DroneSession

logger = logging.getLogger(__name__)

GetFrameFn = Callable[[], np.ndarray | None]


class DroneVisualServoingController:
    """Image-based follow for a forward-looking camera.

    - Yaw: turn toward the target (horizontal pixel error -> yaw rate).
    - Forward/back (only with keep_distance): hold the target's apparent HEIGHT at
      `target_height_frac` of the frame. Smaller than that -> move forward, bigger -> back off.
      Forward motion is suppressed while the box touches the top/bottom edge (a cut-off box looks
      smaller than the target is) or while the target is far off-center (turn first).
    - Vertical: altitude is held unless lock_altitude=False. With a level camera a target seen
      from above sits below the image center, so vertical centering would descend toward it.

    Tilted camera (camera_pitch_deg <= TILT_MIN_DEG, e.g. -45 on the A8 in follow mode): the
    distance cue is the target's FEET row (box bottom) instead of its box height. At a held
    altitude h, the feet on the image's centre row mean a ground distance of h / tan(-pitch)
    (= h at -45). Feet below the centre row -> too close -> back off; above -> forward.
    `target_height_frac` is not used then.

    Before 2026-12-09 this always flew forward at a constant 0.2 m/s and descended to center the
    target vertically (it would close in on a person indefinitely).
    """

    TILT_MIN_DEG = -10.0  # camera pitch at or below this uses the feet-row distance law

    def __init__(
        self,
        lateral_error_to_yaw_rate=0.001,
        max_yaw_rate=0.5,
        distance_gain=1.0,
        target_height_frac=0.5,
        size_deadband=0.05,
        max_forward=0.5,
        max_backward=0.5,
        vertical_error_gain=0.0012,
        max_vz=0.45,
        camera_pitch_deg=0.0,
        row_gain=2.0,
        target_row_frac=0.5,
    ):
        self.lateral_error_to_yaw_rate = lateral_error_to_yaw_rate  # rad/s per pixel
        self.max_yaw_rate = max_yaw_rate  # rad/s
        self.distance_gain = distance_gain  # m/s per unit of (target - actual) height fraction
        self.target_height_frac = target_height_frac  # box height / frame height to hold
        self.size_deadband = size_deadband
        self.max_forward = max_forward  # m/s
        self.max_backward = max_backward  # m/s
        self.vertical_error_gain = vertical_error_gain  # m/s down per px (lock_altitude=False)
        self.max_vz = max_vz
        self.camera_pitch_deg = camera_pitch_deg  # deg, negative = down (SIYI convention)
        self.row_gain = row_gain  # m/s per unit of feet-row error (frame-height fraction), tilted
        self.target_row_frac = target_row_frac  # feet row / frame height to hold, tilted

    @property
    def tilted(self) -> bool:
        return self.camera_pitch_deg <= self.TILT_MIN_DEG

    def forward_speed(self, box_y, box_h, frame_h, error_x=0.0, center_x=None) -> float:
        """Body-frame forward speed (m/s, negative = back off): from the box height with a
        level camera, from the feet row (box bottom) with a tilted one."""
        if frame_h <= 0 or box_h <= 0:
            return 0.0
        edge = 2.0  # px
        if self.tilted:
            # > 0: feet above the target row = too far -> forward. A box cut off at the bottom
            # edge puts the feet at (or below) the edge: too close, so it backs off.
            err = self.target_row_frac - (box_y + box_h) / frame_h
            if abs(err) < self.size_deadband:
                return 0.0
            vx = max(-self.max_backward, min(self.max_forward, self.row_gain * err))
        else:
            err = self.target_height_frac - box_h / frame_h  # > 0: too small/far -> forward
            if abs(err) < self.size_deadband:
                return 0.0
            vx = max(-self.max_backward, min(self.max_forward, self.distance_gain * err))
            if vx > 0 and (box_y <= edge or box_y + box_h >= frame_h - edge):
                return 0.0  # box cut off by the frame: it may be closer than it looks
        if vx > 0 and center_x and abs(error_x) > 0.5 * center_x:
            return 0.0  # target far off to the side: turn toward it first
        return vx

    def compute_velocity_control(
        self,
        target_x,
        target_y,
        center_x,
        center_y,
        lock_altitude=True,
        *,
        keep_distance=False,
        box=None,
        frame_h=None,
    ):
        """(vx, vy, vz, yaw_rate) in body frame. box = (x, y, w, h) of the target, frame_h = height."""
        error_x = target_x - center_x
        error_y = target_y - center_y
        vx = 0.0
        if keep_distance and box is not None and frame_h:
            vx = self.forward_speed(box[1], box[3], frame_h, error_x, center_x)
        vy = 0.0
        yaw_rate = self.lateral_error_to_yaw_rate * error_x
        yaw_rate = max(-self.max_yaw_rate, min(self.max_yaw_rate, yaw_rate))
        if lock_altitude:
            vz = 0.0
        else:
            vz = self.vertical_error_gain * error_y
            vz = max(-self.max_vz, min(self.max_vz, vz))
        return vx, vy, vz, yaw_rate


def _control_under_lock(session: DroneSession | None, fn: Callable[[], bool]) -> bool:
    if session is not None:
        return session.under_dispatch_lock(fn)
    return fn()


def _create_csrt_tracker():
    legacy = getattr(cv2, "legacy", None)
    if legacy is not None and hasattr(legacy, "TrackerCSRT_create"):
        return legacy.TrackerCSRT_create()
    if hasattr(cv2, "TrackerCSRT_create"):
        return cv2.TrackerCSRT_create()
    raise RuntimeError(
        "OpenCV CSRT tracker not available. Reinstall with: pip install opencv-contrib-python-headless"
    )


@dataclass
class FollowView:
    """What the follow loop is doing, for the video overlay and status (copied on read)."""

    state: str = "IDLE"  # IDLE | CONFIRM | TRACKING | ENDED
    query: str | None = None
    message: str = ""
    frame: np.ndarray | None = None  # last frame the tracker processed (RGB)
    box: tuple[float, float, float, float] | None = None  # x, y, w, h on `frame`
    cmd: tuple[float, float, float, float] | None = None  # vx, vy, vz, yaw_rate last sent
    confirm_deadline: float | None = None
    keep_distance: bool = False
    target_size: float = 0.5
    camera_pitch: float = 0.0  # deg; <= -10 means the feet-row distance law
    target_fix: GroundFix | None = None  # where the target is on the ground (display only)
    ended_at: float | None = None


class FollowController:
    """Qwen detection -> CSRT tracking loop -> visual servoing (velocity + yaw rate).

    With confirm=True (the default) the loop starts in CONFIRM: the target box is tracked and
    shown on the overlay video, but NO motion is sent until `confirm()` (skill follow_confirm).
    It ends by itself after `confirm_timeout` s without a confirmation.
    """

    CONFIRM_TIMEOUT = 20.0
    PITCH_TOL_DEG = 5.0  # tilted: gimbal must be within this of --camera-pitch
    LEVEL_MAX_DEG = 20.0  # level: refuse if the gimbal is tilted more than this

    def __init__(
        self,
        control: FlightBackend,
        get_frame: GetFrameFn,
        *,
        session: DroneSession | None = None,
        qwen_model: str = DEFAULT_QWEN_MODEL,
        qwen_base_url: str | None = None,
        qwen_api: str = QWEN_API,
        api_key: str | None = None,
        servoing_controller: DroneVisualServoingController | None = None,
        camera_pitch_deg: float = 0.0,
        gimbal_ip: str | None = None,
        camera_hfov_deg: float = DEFAULT_CAMERA_HFOV_DEG,
    ) -> None:
        self._control = control
        self._get_frame = get_frame
        self._session = session
        self._qwen_model = qwen_model
        self._qwen_base_url = qwen_base_url
        self._qwen_api = qwen_api
        self._api_key = api_key
        self.servoing_controller = servoing_controller or DroneVisualServoingController(
            camera_pitch_deg=camera_pitch_deg
        )
        self._gimbal_ip = gimbal_ip or None  # SIYI SDK, read only: checks the pitch at follow
        self.camera_hfov_deg = camera_hfov_deg
        self._tracking_active = False
        self._tracking_thread: threading.Thread | None = None
        self._current_object: str | None = None
        self._last_bbox: tuple[float, float, float, float] | None = None
        self._keep_distance = False
        self._sent_motion = False
        self._view = FollowView()
        self._view_lock = threading.Lock()

    # ---- state for the overlay / status ---------------------------------------------------

    def _set_view(self, **changes) -> None:
        with self._view_lock:
            for k, v in changes.items():
                setattr(self._view, k, v)
            if changes.get("state") == "ENDED":
                self._view.ended_at = time.time()

    def view(self) -> FollowView:
        with self._view_lock:
            return replace(self._view)

    def state(self) -> str:
        return self.view().state

    # ---- control ---------------------------------------------------------------------------

    def _motion_preflight(self) -> str | None:
        if not self._control.is_connected:
            return "Vehicle not connected. Run connect first."
        # Never switch to GUIDED here: leaving GUIDED is how a pilot/GCS takes control.
        from mav_agent.skills.helpers import ensure_guided_armed

        return ensure_guided_armed(self._control)

    def locate(self, box, frame_w: float, frame_h: float) -> GroundFix | None:
        """Target's ground position from its box (feet) and the vehicle's last streamed
        position; None without fresh telemetry, below 1.5 m, or at/above the horizon."""
        latest = getattr(self._control, "latest_position", None)
        if box is None or not callable(latest):
            return None
        try:
            pos = latest()
        except Exception:
            logger.debug("latest_position failed", exc_info=True)
            return None
        if not pos:
            return None
        return locate_target(
            box,
            frame_w,
            frame_h,
            hfov_deg=self.camera_hfov_deg,
            camera_pitch_deg=self.servoing_controller.camera_pitch_deg,
            alt_m=pos.get("alt_rel_m"),
            heading_deg=pos.get("heading_deg"),
            lat=pos.get("lat"),
            lon=pos.get("lon"),
        )

    def _camera_pitch_problem(self) -> str | None:
        """Refuse follow if the gimbal's pitch does not match what the control law assumes.

        A tilted law with a level camera sees the feet below centre at any distance and backs
        off forever; that case also refuses when the gimbal cannot be read. No gimbal_ip: no check.
        """
        if not self._gimbal_ip:
            return None
        pitch = self.servoing_controller.camera_pitch_deg
        tilted = self.servoing_controller.tilted
        got = read_gimbal_pitch(self._gimbal_ip)
        if got is None:
            if tilted:
                return (
                    f"Gimbal at {self._gimbal_ip} did not answer, so its pitch can't be checked "
                    f"against camera pitch {pitch:.0f} deg. Not following. Check the A8, or run "
                    f"scripts/siyi_gimbal.py tilt --pitch {pitch:.0f}."
                )
            logger.warning("gimbal %s did not answer; pitch not checked", self._gimbal_ip)
            return None
        reported, inverted = got
        if tilted:
            if pitch_error(reported, pitch, inverted) > self.PITCH_TOL_DEG:
                return (
                    f"Gimbal pitch is {reported:.1f} deg but follow is set for {pitch:.0f} deg "
                    f"(tilted camera). Run scripts/siyi_gimbal.py tilt --pitch {pitch:.0f} first."
                )
        elif pitch_error(reported, 0.0, inverted) > self.LEVEL_MAX_DEG:
            return (
                f"Gimbal pitch is {reported:.1f} deg but follow is set for a forward camera. "
                "Run scripts/siyi_gimbal.py lock-forward, or restart mav-agent with "
                f"--camera-pitch {reported:.0f}."
            )
        logger.info("gimbal pitch %.1f deg (follow set for %.0f)", reported, pitch)
        return None

    def _agent_has_control(self) -> bool:
        check = getattr(self._control, "agent_has_control", None)
        if not callable(check):
            return True
        return _control_under_lock(self._session, check)

    def track(
        self,
        query: str | None = None,
        duration: float = 0.0,
        *,
        keep_distance: bool = False,
        target_size: float | None = None,
        confirm: bool = True,
        confirm_timeout: float | None = None,
    ) -> str:
        """Follow `query`. Holds altitude and yaws toward the target. keep_distance also moves
        forward/back to hold the target at `target_size` (box height / frame height).
        confirm=True: lock on and wait for confirm() before sending any motion."""
        if self._tracking_active:
            return (
                f"Follow already running ({self.state()}, {self._current_object}). Run stop first."
            )
        if target_size is not None:
            if not 0.05 <= target_size <= 0.95:
                return "Invalid target_size (expected 0.05..0.95, box height / frame height)."
            self.servoing_controller.target_height_frac = target_size
        self._keep_distance = keep_distance
        pitch_problem = self._camera_pitch_problem()
        if pitch_problem:
            return pitch_problem
        if self._session is not None and not self._session.start_video():
            return (
                "Error: No video source. For mavlink use --image-source udp with "
                "--video-port, or --image-source rtsp with --rtsp. For ros2, camera comes "
                "from --ros-image-topic."
            )
        preflight = self._motion_preflight()
        if preflight:
            return preflight
        frame = self._get_frame()
        if frame is None:
            return "Error: No video frame available"
        try:
            bbox = get_bbox_from_qwen_frame(
                frame,
                query,
                api_key=self._api_key,
                model_name=self._qwen_model,
                base_url=self._qwen_base_url,
                qwen_api=self._qwen_api,
            )
            if bbox is None:
                self._set_view(
                    state="ENDED",
                    query=query,
                    frame=frame,
                    box=None,
                    cmd=None,
                    message=f"no {query or 'object'} found",
                )
                return f"No object detected for query={query!r}"
            csrt = _create_csrt_tracker()
            x1, y1, x2, y2 = bbox
            x, y, w, h = x1, y1, x2 - x1, y2 - y1
            self._last_bbox = (x1, y1, x2, y2)
            fh, fw = frame.shape[:2]
            logger.info(
                "Qwen bbox query=%r xyxy=[%.0f,%.0f,%.0f,%.0f] csrt=(%.0f,%.0f,%.0f,%.0f) frame=%dx%d",
                query,
                x1,
                y1,
                x2,
                y2,
                x,
                y,
                w,
                h,
                fw,
                fh,
            )
            if not csrt.init(frame, (x, y, w, h)):
                return (
                    f"Failed to initialize CSRT tracker. Qwen bbox xyxy="
                    f"[{x1:.0f},{y1:.0f},{x2:.0f},{y2:.0f}] on {fw}x{fh} frame."
                )
            self._current_object = query or "object"
            self._sent_motion = False
            timeout = self.CONFIRM_TIMEOUT if confirm_timeout is None else confirm_timeout
            self._set_view(
                state="CONFIRM" if confirm else "TRACKING",
                query=self._current_object,
                message="",
                frame=frame,
                box=(x, y, w, h),
                cmd=None,
                confirm_deadline=time.time() + timeout if confirm else None,
                keep_distance=keep_distance,
                target_size=self.servoing_controller.target_height_frac,
                camera_pitch=self.servoing_controller.camera_pitch_deg,
                target_fix=self.locate((x, y, w, h), fw, fh),
                ended_at=None,
            )
            self._tracking_active = True
            self._tracking_thread = threading.Thread(
                target=self._visual_servoing_loop,
                args=(csrt, duration),
                daemon=True,
            )
            self._tracking_thread.start()
            fix = self.view().target_fix
            box_txt = (
                f"bbox xyxy=[{x1:.0f},{y1:.0f},{x2:.0f},{y2:.0f}] on {fw}x{fh}, "
                f"size {h / fh:.2f} of frame height. "
                + (f"Estimated {fix.label()} (flat ground, display only). " if fix else "")
            )
            sc = self.servoing_controller
            if not keep_distance:
                mode_txt = "Altitude held; yaw only (no forward/back motion). "
            elif sc.tilted:
                mode_txt = (
                    f"Altitude held; keeping distance by the target's feet row "
                    f"({sc.target_row_frac:.2f} of frame height, camera {sc.camera_pitch_deg:.0f} deg: "
                    "ground distance ~ altitude / tan(-pitch)); target_size is not used. "
                )
            else:
                mode_txt = (
                    f"Altitude held; keeping distance (target size {sc.target_height_frac:.2f}). "
                )
            if confirm:
                return (
                    f"Target locked: {self._current_object}, {box_txt}"
                    "NOT MOVING YET. Check the box on the follow video "
                    "(overlay stream, e.g. on the Herelink), then run follow_confirm to start "
                    f"or stop to cancel. Expires in {timeout:.0f} s without confirmation. "
                    + mode_txt
                )
            return (
                f"Tracking started for {self._current_object} (no confirmation), {box_txt}"
                + mode_txt
                + "Runs until stop or CSRT loses the target."
            )
        except Exception as e:
            self.stop()
            logger.exception("track failed")
            return f"Tracking failed: {e}"

    def confirm(self) -> str:
        """Start sending motion for a target that is waiting in CONFIRM."""
        v = self.view()
        if v.state != "CONFIRM" or not self._tracking_active:
            return (
                f"Nothing to confirm (follow state: {v.state}"
                + (f", {v.message}" if v.message else "")
                + "). Run follow first."
            )
        preflight = self._motion_preflight()  # time has passed: re-check GUIDED + armed + latch
        if preflight:
            self._tracking_active = False
            self._set_view(state="ENDED", message="confirm refused: " + preflight)
            return preflight
        self._set_view(state="TRACKING", confirm_deadline=None)
        logger.info("follow confirmed: %s", v.query)
        return f"Confirmed. Following {v.query}. Run stop to end."

    def _visual_servoing_loop(self, csrt, duration: float) -> None:
        start_time = time.time()
        lost_track_count = 0
        max_lost_frames = 100
        frame_count = 0
        end_msg = "stopped"
        logger.info("Visual servo loop started (state %s)", self.state())
        try:
            while self._tracking_active:
                view = self.view()
                if view.state == "CONFIRM":
                    if view.confirm_deadline and time.time() > view.confirm_deadline:
                        end_msg = "not confirmed in time, nothing sent"
                        logger.info("follow: %s", end_msg)
                        break
                elif duration > 0 and time.time() - start_time >= duration:
                    end_msg = f"duration {duration:.0f} s reached"
                    break
                frame = self._get_frame()
                if frame is None:
                    time.sleep(0.01)
                    continue
                frame_count += 1
                if not self._agent_has_control():
                    end_msg = "pilot/GCS took control (left GUIDED)"
                    logger.warning("follow stopped: vehicle left GUIDED or pilot/GCS took control")
                    break
                ok, bbox = csrt.update(frame)
                if not ok:
                    lost_track_count += 1
                    self._set_view(frame=frame, box=None, target_fix=None)
                    if lost_track_count >= max_lost_frames:
                        end_msg = "target lost"
                        logger.warning("CSRT lost track after %d frames", frame_count)
                        break
                    continue
                lost_track_count = 0
                x, y, w, h = bbox
                fh, fw = frame.shape[:2]
                fix = self.locate((x, y, w, h), fw, fh)
                if view.state == "CONFIRM":
                    self._set_view(frame=frame, box=(x, y, w, h), target_fix=fix)
                    time.sleep(0.033)
                    continue
                current_x = x + w / 2
                current_y = y + h / 2
                center_x = fw / 2
                center_y = fh / 2
                vx, vy, vz, yaw_rate = self.servoing_controller.compute_velocity_control(
                    current_x,
                    current_y,
                    center_x,
                    center_y,
                    keep_distance=self._keep_distance,
                    box=(x, y, w, h),
                    frame_h=fh,
                )
                sent = _control_under_lock(
                    self._session,
                    lambda vx=vx, vy=vy, vz=vz, yaw_rate=yaw_rate: self._control.move_velocity(
                        vx, vy, vz, yaw_rate, 0, lock_altitude=True
                    ),
                )
                self._sent_motion = True
                self._set_view(
                    frame=frame, box=(x, y, w, h), cmd=(vx, vy, vz, yaw_rate), target_fix=fix
                )
                if frame_count == 1 or frame_count % 30 == 0:
                    logger.info(
                        "follow frame=%d bbox=(%.0f,%.0f,%.0f,%.0f) size=%.2f err=(%.0f,%.0f) "
                        "cmd vx=%.3f vy=%.3f vz=%.3f yaw_rate=%.3f sent=%s %s",
                        frame_count,
                        x,
                        y,
                        w,
                        h,
                        h / fh,
                        current_x - center_x,
                        current_y - center_y,
                        vx,
                        vy,
                        vz,
                        yaw_rate,
                        sent,
                        fix.label() if fix else "target position n/a",
                    )
                if not sent and frame_count <= 3:
                    logger.warning(
                        "move_velocity returned False (check GUIDED, armed, MAVLink link)"
                    )
                time.sleep(0.033)
        except Exception:
            end_msg = "error (see log)"
            logger.exception("visual servo loop error")
        finally:
            if self._sent_motion:
                _control_under_lock(self._session, lambda: self._control.stop_motion())
            self._tracking_active = False
            if self.state() != "ENDED":
                self._set_view(state="ENDED", message=end_msg, cmd=None, confirm_deadline=None)
            logger.info("Visual servo loop ended after %d frames (%s)", frame_count, end_msg)

    def stop(self) -> str:
        was = self.state()
        self._tracking_active = False
        if self._tracking_thread and self._tracking_thread.is_alive():
            self._tracking_thread.join(timeout=2.0)
        if self._sent_motion:
            _control_under_lock(self._session, lambda: self._control.stop_motion())
        self._current_object = None
        if was in ("CONFIRM", "TRACKING"):
            self._set_view(
                state="ENDED",
                message="cancelled" if was == "CONFIRM" else "stopped",
                cmd=None,
                confirm_deadline=None,
            )
        return "Follow cancelled (nothing was sent)" if was == "CONFIRM" else "Tracking stopped"

    def is_active(self) -> bool:
        return self._tracking_active

    def close(self) -> None:
        if self._tracking_active:
            self.stop()
