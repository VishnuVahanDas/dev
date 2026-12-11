from __future__ import annotations

import time

from pymavlink import mavutil

from mav_agent.control.capabilities import MAVLINK_CAPABILITIES
from mav_agent.control.vehicle_state import VehicleState
from mav_agent.defaults import (
    DEFAULT_CONNECTION,
    DEFAULT_MAV_SOURCE_COMPONENT,
    DEFAULT_TELEMETRY_HZ,
    POST_ARM_DELAY_S,
    TAKEOFF_ALT_TOLERANCE_M,
    TAKEOFF_ALT_WAIT_TIMEOUT_S,
)

MASK_USE_POSITION = 0b0000110111111000
# Position + yaw angle. In BODY frames ArduPilot treats yaw as relative, so yaw=0 holds heading.
MASK_USE_POSITION_YAW = 0b0000100111111000
MASK_USE_VELOCITY = 0b0000110111000111
MASK_USE_YAW = 0b0000100111000111
MASK_USE_VEL_YAW_RATE = 0b0000011111000111

FRAME_BODY_NED = mavutil.mavlink.MAV_FRAME_BODY_NED
FRAME_BODY_OFFSET = mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED
FRAME_LOCAL_NED = mavutil.mavlink.MAV_FRAME_LOCAL_NED  # yaw is an absolute heading here

MAV_CMD_REQUEST_MESSAGE = 512
MODE_CONFIRM_TIMEOUT_S = 2.0

COPTER_MODE_NUMBERS: dict[str, int] = {
    "STABILIZE": 0,
    "ACRO": 1,
    "ALT_HOLD": 2,
    "AUTO": 3,
    "GUIDED": 4,
    "LOITER": 5,
    "RTL": 6,
    "CIRCLE": 7,
    "LAND": 9,
    "BRAKE": 17,
}

COPTER_MODE_BY_NUMBER = {v: k for k, v in COPTER_MODE_NUMBERS.items()}

STREAM_HZ = 20.0

MAV_CMD_SET_MESSAGE_INTERVAL = 511
MSG_LOCAL_POSITION_NED = 32
MSG_GLOBAL_POSITION_INT = 33
MSG_ATTITUDE = 30
TELEMETRY_MESSAGE_IDS = (MSG_GLOBAL_POSITION_INT, MSG_LOCAL_POSITION_NED, MSG_ATTITUDE)

_MODE_ALIASES = {
    "ALTHOLD": "ALT_HOLD",
}


class MavlinkBackend:
    """Direct pymavlink FlightBackend for ArduPilot Copter GUIDED control."""

    def __init__(
        self,
        connection_string: str = DEFAULT_CONNECTION,
        *,
        source_system: int | None = None,
        source_component: int = DEFAULT_MAV_SOURCE_COMPONENT,
    ) -> None:
        self.connection_string = connection_string
        # Our own MAVLink identity. None -> adopt the vehicle's sysid (companion-computer
        # convention), so the FC and a GCS on the same link can tell us apart from the GCS (255).
        self.source_system = source_system
        self.source_component = source_component
        self.mavlink = None
        self.connected = False
        self._telemetry_stream_hz: float | None = None
        # Latest vehicle GLOBAL_POSITION_INT, cached by _on_message: (receive time, msg).
        self._last_global: tuple[float, object] | None = None
        self._reset_authority()

    def _reset_authority(self) -> None:
        # Control authority (see _on_message). _agent_mode: the mode mav-agent last asked for.
        # _override_mode: set while armed after someone else (pilot, GCS, failsafe) changed the
        # mode; mav-agent then refuses motion/mode/arm commands until the vehicle is put back in
        # GUIDED by someone else, or disarms.
        self._agent_mode: str | None = None
        self._override_mode: str | None = None
        self._mode_transition = False
        self._hb_mode: str | None = None
        self._hb_armed = False

    @property
    def backend_name(self) -> str:
        return "mavlink"

    @property
    def capabilities(self) -> frozenset[str]:
        return MAVLINK_CAPABILITIES

    @property
    def is_connected(self) -> bool:
        return self.connected

    def connect(self, heartbeat_timeout: float = 30.0) -> bool:
        try:
            self.mavlink = mavutil.mavlink_connection(
                self.connection_string,
                source_system=self.source_system or 255,
                source_component=self.source_component,
            )
            hb = self._wait_vehicle_heartbeat(heartbeat_timeout)
            if hb is None:
                return False
            # Target the autopilot explicitly. Behind mavlink-router the first HEARTBEAT is often
            # a GCS's, and pymavlink would otherwise leave target_system=0 / target_component=0.
            self.mavlink.target_system = hb.get_srcSystem()
            self.mavlink.target_component = hb.get_srcComponent()
            sysid = self.source_system or hb.get_srcSystem()
            self.mavlink.source_system = sysid
            self.mavlink.mav.srcSystem = sysid
            self.mavlink.mav.srcComponent = self.source_component
            self._reset_authority()
            self.mavlink.message_hooks.append(self._on_message)
            self._on_message(self.mavlink, hb)  # seed mode/armed (and the latch if already flying)
            self.connected = True
            self.ensure_telemetry_streams()
            return True
        except Exception:
            return False

    def _wait_vehicle_heartbeat(self, timeout: float):
        """First HEARTBEAT from a vehicle autopilot, skipping GCS/gimbal/companion heartbeats."""
        assert self.mavlink is not None
        deadline = time.time() + timeout
        while (remaining := deadline - time.time()) > 0:
            msg = self.mavlink.recv_match(type="HEARTBEAT", blocking=True, timeout=remaining)
            if msg is None:
                return None
            if self.mavlink.probably_vehicle_heartbeat(msg):
                return msg
        return None

    # ---- control authority -------------------------------------------------------------

    def _on_message(self, _conn, msg) -> None:
        """pymavlink hook: runs for every received message, in arrival order."""
        if msg.get_type() == "GLOBAL_POSITION_INT":
            target = getattr(self.mavlink, "target_system", None)
            if msg.get_srcSystem() == target and msg.get_srcComponent() == 1:
                self._last_global = (time.time(), msg)
            return
        if msg.get_type() != "HEARTBEAT" or not self._is_autopilot_heartbeat(msg):
            return
        mode = COPTER_MODE_BY_NUMBER.get(msg.custom_mode, f"MODE_{msg.custom_mode}")
        armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        self._hb_mode, self._hb_armed = mode, armed
        if not armed:
            self._override_mode = None  # on the ground: nothing to take over from
        elif self._override_mode is not None:
            if mode == "GUIDED":
                # We never request GUIDED while latched, so this is the pilot handing back.
                self._override_mode = None
                self._agent_mode = "GUIDED"
            else:
                self._override_mode = mode
        elif not self._mode_transition and mode != self._agent_mode:
            self._override_mode = mode

    def _poll(self) -> None:
        """Process everything queued (runs the authority hook), without blocking."""
        if self.connected and self.mavlink is not None:
            self._drain()

    def control_block_reason(self) -> str | None:
        """Why mav-agent must not command the vehicle right now, or None."""
        # Use a fresh heartbeat, not just what is queued: after a few idle seconds the UDP
        # receive buffer is full, the kernel drops the NEWEST packets, and the queue only holds
        # stale state (e.g. still "armed in RTL" after the vehicle landed and disarmed).
        # _autopilot_heartbeat drains (running the hook on queued messages in order) and then
        # waits for a heartbeat sent after the request.
        if self.connected and self.mavlink is not None:
            self._autopilot_heartbeat(timeout=1.5)
        if self._override_mode is None:
            return None
        return (
            f"Pilot/GCS has control: the vehicle was switched to {self._override_mode} by someone "
            "other than mav-agent. mav-agent will not move the vehicle, change modes or arm until "
            "the pilot switches back to GUIDED (RC or GCS). Do not try to take control back."
        )

    def agent_has_control(self) -> bool:
        """Non-blocking check for loops: armed, in GUIDED, and not taken over."""
        self._poll()
        return self._override_mode is None and self._hb_armed and self._hb_mode == "GUIDED"

    def _request_heartbeat(self) -> None:
        assert self.mavlink is not None
        self.mavlink.mav.command_long_send(
            self.mavlink.target_system,
            self.mavlink.target_component,
            MAV_CMD_REQUEST_MESSAGE,
            0,
            0,  # HEARTBEAT
            0,
            0,
            0,
            0,
            0,
            0,
        )

    def link_ids(self) -> str | None:
        """'vehicle S/C, mav-agent S/C' MAVLink ids, once connected."""
        if self.mavlink is None or not self.connected:
            return None
        m = self.mavlink
        return (
            f"vehicle {m.target_system}/{m.target_component}, "
            f"mav-agent {m.mav.srcSystem}/{m.mav.srcComponent}"
        )

    def close(self) -> None:
        self.stop_motion()
        self._telemetry_stream_hz = None

    def set_message_interval(self, message_id: int, rate_hz: float) -> bool:
        """Request MAVLink message rate via MAV_CMD_SET_MESSAGE_INTERVAL (ArduPilot 4.0+)."""
        if not self.connected or self.mavlink is None:
            return False
        if rate_hz <= 0:
            interval_us = -1
        else:
            interval_us = int(1_000_000 / rate_hz)
        self.mavlink.mav.command_long_send(
            self.mavlink.target_system,
            self.mavlink.target_component,
            MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            float(message_id),
            float(interval_us),
            0,
            0,
            0,
            0,
            0,
        )
        ack = self._wait_ack(MAV_CMD_SET_MESSAGE_INTERVAL, timeout=2)
        if ack is None:
            return False
        return ack.result in (
            mavutil.mavlink.MAV_RESULT_ACCEPTED,
            mavutil.mavlink.MAV_RESULT_IN_PROGRESS,
        )

    def latest_position(self, max_age: float = 2.0) -> dict[str, float | None] | None:
        """Last streamed position without blocking or reading the link: lat, lon (deg),
        alt_rel_m, heading_deg, age_s. None if nothing from the vehicle within max_age s.
        Fresh while some loop polls the link (the follow loop does, every frame)."""
        last = self._last_global
        if last is None:
            return None
        t, msg = last
        age = time.time() - t
        if age > max_age:
            return None
        hdg = None if msg.hdg == 65535 else msg.hdg / 100.0
        return {
            "lat": msg.lat / 1e7,
            "lon": msg.lon / 1e7,
            "alt_rel_m": msg.relative_alt / 1000.0,
            "heading_deg": hdg,
            "age_s": age,
        }

    def ensure_telemetry_streams(self, rate_hz: float = DEFAULT_TELEMETRY_HZ) -> bool:
        """Stream GLOBAL_POSITION_INT, LOCAL_POSITION_NED, and ATTITUDE from the autopilot."""
        if self._telemetry_stream_hz == rate_hz:
            return True
        ok = all(self.set_message_interval(msg_id, rate_hz) for msg_id in TELEMETRY_MESSAGE_IDS)
        if ok:
            self._telemetry_stream_hz = rate_hz
        return ok

    def get_vehicle_state(
        self,
        timeout: float = 2.0,
        *,
        rate_hz: float = DEFAULT_TELEMETRY_HZ,
        ensure_streams: bool = True,
    ) -> VehicleState | None:
        """Read lat/lon, local NED pose, altitude, and yaw from streamed MAVLink messages."""
        if not self.connected or self.mavlink is None:
            return None
        if ensure_streams:
            self.ensure_telemetry_streams(rate_hz=rate_hz)
        self._drain()  # only use messages that arrive from now on
        state = VehicleState()
        deadline = time.time() + timeout
        need_global = True
        need_local = True
        need_yaw = True
        while time.time() < deadline and (need_global or need_local or need_yaw):
            msg = self.mavlink.recv_match(blocking=True, timeout=0.25)
            if msg is None:
                continue
            mtype = msg.get_type()
            if mtype == "GLOBAL_POSITION_INT":
                state.merge_global_position_int(msg)
                need_global = False
                if state.yaw_deg is not None:
                    need_yaw = False
            elif mtype == "LOCAL_POSITION_NED":
                state.merge_local_position_ned(msg)
                need_local = False
            elif mtype == "ATTITUDE":
                state.merge_attitude_yaw(msg.yaw)
                need_yaw = False
        return state if state.has_data else None

    def _wait_takeoff_altitude(
        self, target_alt: float, timeout: float = TAKEOFF_ALT_WAIT_TIMEOUT_S
    ) -> bool:
        min_alt = max(0.2, target_alt - TAKEOFF_ALT_TOLERANCE_M)
        deadline = time.time() + timeout
        self.ensure_telemetry_streams()
        while time.time() < deadline:
            state = self.get_vehicle_state(timeout=0.5, ensure_streams=False)
            if state is not None and state.alt_rel_m is not None and state.alt_rel_m >= min_alt:
                return True
            time.sleep(0.2)
        return False

    def send_position_target_local_ned(
        self,
        *,
        frame_id: int,
        type_mask: int,
        x: float = 0.0,
        y: float = 0.0,
        z: float = 0.0,
        vx: float = 0.0,
        vy: float = 0.0,
        vz: float = 0.0,
        yaw: float = 0.0,
        yaw_rate: float = 0.0,
    ) -> bool:
        if not self.connected or self.mavlink is None:
            return False
        self.mavlink.mav.set_position_target_local_ned_send(
            0,
            self.mavlink.target_system,
            self.mavlink.target_component,
            frame_id,
            type_mask,
            x,
            y,
            z,
            vx,
            vy,
            vz,
            0,
            0,
            0,
            yaw,
            yaw_rate,
        )
        return True

    def _stream_setpoint(
        self,
        send_once,
        duration: float,
        rate_hz: float = STREAM_HZ,
    ) -> bool:
        if duration <= 0:
            return send_once()
        end = time.time() + duration
        interval = 1.0 / rate_hz
        while time.time() < end:
            # Abort as soon as we lose control (pilot/GCS/failsafe changed mode). ArduPilot
            # ignores setpoints outside GUIDED, but if GUIDED is handed back mid-stream the
            # old command would otherwise resume moving the vehicle.
            if not self.agent_has_control():
                return False
            if not send_once():
                return False
            time.sleep(interval)
        return True

    def move_velocity(
        self,
        vx: float,
        vy: float,
        vz: float = 0.0,
        yaw_rate: float = 0.0,
        duration: float = 0.0,
        *,
        lock_altitude: bool = True,
    ) -> bool:
        down = 0.0 if lock_altitude else vz
        type_mask = MASK_USE_VEL_YAW_RATE

        def send():
            return self.send_position_target_local_ned(
                frame_id=FRAME_BODY_NED,
                type_mask=type_mask,
                vx=vx,
                vy=vy,
                vz=down,
                yaw_rate=yaw_rate,
            )

        ok = self._stream_setpoint(send, duration)
        if duration > 0:
            self.stop_motion()
        return ok

    def move_to_position(
        self,
        x: float,
        y: float,
        z: float,
        duration: float = 0.0,
    ) -> bool:
        _ = duration
        # Hold the current heading (relative yaw 0). Without a yaw, ArduPilot turns the nose
        # toward each target (WP_YAW_BEHAVIOR), so the next body-frame move uses a new heading.
        return self.send_position_target_local_ned(
            frame_id=FRAME_BODY_OFFSET,
            type_mask=MASK_USE_POSITION_YAW,
            x=x,
            y=y,
            z=-z,
            yaw=0.0,
        )

    def set_yaw(self, yaw_rad: float, duration: float = 0.0) -> bool:
        """Turn to an absolute heading (0 = north, pi/2 = east) and hold position."""

        def send():
            return self.send_position_target_local_ned(
                frame_id=FRAME_LOCAL_NED,
                type_mask=MASK_USE_YAW,
                x=0.0,
                y=0.0,
                z=0.0,
                vx=0.0,
                vy=0.0,
                vz=0.0,
                yaw=yaw_rad,
                yaw_rate=0.0,
            )

        return self._stream_setpoint(send, duration)

    def set_yaw_rate(self, yaw_rate: float, duration: float = 0.0) -> bool:
        def send():
            return self.send_position_target_local_ned(
                frame_id=FRAME_BODY_NED,
                type_mask=MASK_USE_VEL_YAW_RATE,
                yaw_rate=yaw_rate,
            )

        ok = self._stream_setpoint(send, duration)
        if duration > 0:
            self.stop_motion()
        return ok

    def move_trajectory(
        self,
        duration: float,
        vx: float = 0.0,
        vy: float = 0.0,
        vz: float = 0.0,
        yaw_rate: float = 0.0,
        *,
        lock_altitude: bool = True,
    ) -> bool:
        """Stream velocity setpoints for a timed segment (ArduPilot GUIDED)."""
        if duration <= 0:
            return False
        return self.move_velocity(
            vx,
            vy,
            vz,
            yaw_rate,
            duration,
            lock_altitude=lock_altitude,
        )

    def stop_motion(self) -> bool:
        if not self.connected or self.mavlink is None:
            return False
        # Zero velocity and zero yaw rate (yaw ignored would hand yaw to ArduPilot's auto-yaw).
        return self.send_position_target_local_ned(
            frame_id=FRAME_BODY_NED,
            type_mask=MASK_USE_VEL_YAW_RATE,
        )

    def set_mode(self, mode: str) -> bool:
        if not self.connected or self.mavlink is None:
            return False
        key = mode.strip().upper().replace("-", "_")
        key = _MODE_ALIASES.get(key, key)
        if key not in COPTER_MODE_NUMBERS:
            return False
        if self.control_block_reason() is not None:  # also processes queued heartbeats first
            return False
        # Ignore heartbeats still showing the old mode until the FC confirms the new one;
        # otherwise those in-flight heartbeats would look like someone else's mode change.
        self._mode_transition = True
        self._agent_mode = key
        try:
            self.mavlink.mav.command_long_send(
                self.mavlink.target_system,
                self.mavlink.target_component,
                mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                0,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                COPTER_MODE_NUMBERS[key],
                0,
                0,
                0,
                0,
                0,
            )
            deadline = time.time() + MODE_CONFIRM_TIMEOUT_S
            while time.time() < deadline:
                hb = self._autopilot_heartbeat(timeout=max(0.05, deadline - time.time()))
                if hb is not None and hb.custom_mode == COPTER_MODE_NUMBERS[key]:
                    return True
                time.sleep(0.1)
            return False
        finally:
            self._mode_transition = False

    def _is_autopilot_heartbeat(self, msg) -> bool:
        """HEARTBEAT from the vehicle's autopilot (not a GCS, gimbal, camera, companion...)."""
        assert self.mavlink is not None
        return (
            msg.get_type() == "HEARTBEAT"
            and msg.get_srcSystem() == self.mavlink.target_system
            and msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID
        )

    def _drain(self, max_msgs: int = 20000):
        """Discard queued (stale) messages; return the newest autopilot HEARTBEAT among them.

        pymavlink queues everything received while nobody is reading, and recv_match()
        returns the oldest first, so without draining, state reads lag reality.
        """
        assert self.mavlink is not None
        last_hb = None
        for _ in range(max_msgs):
            msg = self.mavlink.recv_match(blocking=False)
            if msg is None:
                break
            if self._is_autopilot_heartbeat(msg):
                last_hb = msg
        return last_hb

    def _autopilot_heartbeat(self, timeout: float = 2.0):
        """A fresh autopilot HEARTBEAT (sent after this call started), or None.

        ArduPilot only sends HEARTBEAT at 1 Hz and it is the only source of the flight mode,
        so the newest queued one can be ~1 s stale. Ask for one now (MAV_CMD_REQUEST_MESSAGE).
        """
        if not self.connected or self.mavlink is None:
            return None
        self._drain()
        t_req = time.time()
        self._request_heartbeat()
        deadline = t_req + timeout
        while (remaining := deadline - time.time()) > 0:
            msg = self.mavlink.recv_match(type="HEARTBEAT", blocking=True, timeout=remaining)
            if msg is None:
                return None
            if self._is_autopilot_heartbeat(msg) and msg._timestamp >= t_req:
                return msg
        return None

    def get_flight_mode(self) -> str | None:
        msg = self._autopilot_heartbeat()
        if msg is None:
            return None
        return COPTER_MODE_BY_NUMBER.get(msg.custom_mode, f"MODE_{msg.custom_mode}")

    def is_armed(self) -> bool:
        msg = self._autopilot_heartbeat()
        if msg is None:
            return False
        return bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def _send_arm_disarm(self, arm: bool) -> bool:
        assert self.mavlink is not None
        self._drain()  # so the COMMAND_ACK read below is the reply to this command
        self.mavlink.mav.command_long_send(
            self.mavlink.target_system,
            self.mavlink.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1 if arm else 0,
            0,
            0,
            0,
            0,
            0,
            0,
        )
        ack = self._wait_ack(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, timeout=3)
        return ack is not None and ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED

    def _wait_ack(self, command: int, timeout: float):
        """COMMAND_ACK for `command` addressed to us, skipping ACKs for other commands."""
        assert self.mavlink is not None
        deadline = time.time() + timeout
        while (remaining := deadline - time.time()) > 0:
            ack = self.mavlink.recv_match(type="COMMAND_ACK", blocking=True, timeout=remaining)
            if ack is None:
                return None
            if ack.command == command:
                return ack
        return None

    def _wait_armed(self, timeout_s: float = 3.0, *, armed: bool = True) -> bool:
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            if self.is_armed() == armed:
                return True
            time.sleep(0.2)
        return False

    def disarm(self) -> bool:
        if not self.connected or self.mavlink is None:
            return False
        if not self.is_armed():
            return True
        if self.control_block_reason() is not None:
            return False
        if not self._send_arm_disarm(False):
            return False
        return self._wait_armed(timeout_s=3.0, armed=False)

    def arm(self, *, set_guided: bool = True) -> bool:
        _ = set_guided
        if not self.connected or self.mavlink is None:
            return False
        if not self.set_mode("GUIDED"):
            return False
        if self.is_armed():
            return True
        if not self._send_arm_disarm(True):
            return False
        if not self._wait_armed(timeout_s=3.0, armed=True):
            return False
        time.sleep(POST_ARM_DELAY_S)
        return True

    def _send_takeoff(self, altitude: float) -> bool:
        assert self.mavlink is not None
        self._drain()  # so the COMMAND_ACK read below is the reply to this command
        self.mavlink.mav.command_long_send(
            self.mavlink.target_system,
            self.mavlink.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            altitude,
        )
        ack = self._wait_ack(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, timeout=3)
        if ack is not None:
            return ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED
        return True  # no ACK seen: let the altitude wait decide

    def takeoff(self, altitude: float = 3.0) -> bool:
        if not self.connected or self.mavlink is None:
            return False
        if not self.set_mode("GUIDED"):
            return False
        if not self.is_armed():
            return False
        if not self._send_takeoff(altitude):
            return False
        return self._wait_takeoff_altitude(altitude)

    def arm_and_takeoff(self, altitude: float = 3.0) -> bool:
        if not self.arm():
            return False
        if not self._send_takeoff(altitude):
            return False
        return self._wait_takeoff_altitude(altitude)

    def _wait_param_value(self, name: str, timeout: float):
        """Wait for the PARAM_VALUE reply for ``name`` (ArduPilot echoes it on read and on set)."""
        assert self.mavlink is not None
        want = name.upper()
        deadline = time.time() + timeout
        while (remaining := deadline - time.time()) > 0:
            msg = self.mavlink.recv_match(type="PARAM_VALUE", blocking=True, timeout=remaining)
            if msg is None:
                return None
            pid = msg.param_id
            if isinstance(pid, bytes):
                pid = pid.decode("ascii", errors="ignore")
            if pid.rstrip("\x00").upper() == want:
                return msg
        return None

    def get_parameter(self, name: str, timeout: float = 5.0) -> float | None:
        # pymavlink's param_fetch_one() only sends the request (and takes no timeout),
        # so request + wait for the matching PARAM_VALUE explicitly.
        if not self.connected or self.mavlink is None:
            return None
        name = name.strip().upper()
        for _ in range(3):
            self._drain()
            self.mavlink.param_fetch_one(name)
            msg = self._wait_param_value(name, timeout / 3)
            if msg is not None:
                return float(msg.param_value)
        return None

    def set_parameter(self, name: str, value: float, timeout: float = 5.0) -> bool:
        """Set a parameter; True only once the FC echoes the new value back."""
        if not self.connected or self.mavlink is None:
            return False
        name = name.strip().upper()
        for _ in range(3):
            self._drain()
            self.mavlink.param_set_send(name, float(value))
            msg = self._wait_param_value(name, timeout / 3)
            if msg is not None and abs(float(msg.param_value) - float(value)) <= 1e-4 * max(
                1.0, abs(float(value))
            ):
                return True
        return False


MavlinkConnection = MavlinkBackend
