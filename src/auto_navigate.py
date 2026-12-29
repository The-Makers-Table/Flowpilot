#!/usr/bin/env python3
"""
auto_navigate.py — Arming & Wall-Following Navigation Controller
=================================================================
Connects to the Flight Controller through the TCP bridge in start_drone.py,
alongside any other client such as the dashboard.

Execution sequence
──────────────────
  PHASE 0  Wait for FC heartbeat
  PHASE 1  Wait for EKF to become healthy (optical flow + rangefinder valid)
  PHASE 2  Switch to GUIDED mode
           (not GUIDED_NOGPS: that mode only runs the attitude controller and
           ignores velocity setpoints.  GUIDED works without GPS because
           start_drone.py seeds the EKF origin and optical flow supplies a
           relative position estimate.)
  PHASE 3  Arm the drone
  PHASE 4  Takeoff to TAKEOFF_ALT_M (1.0 m by default)
  PHASE 5  Wall-following traversal loop (right-hand rule)
  PHASE 6  Land + Disarm  (triggered by SIGINT or max_runtime_s)

Wall-following algorithm
────────────────────────
  At each NAV_LOOP_HZ cycle:
  1.  Read the 72 obstacle sectors that start_drone.py publishes to a shared
      file.  If they are older than OBSTACLE_MAX_AGE_S, hover instead of moving.
  2.  Extract:
        front_dist  = minimum of sectors [346°–360°] + [0°–14°]  (±15° cone)
        wall point  = distance and bearing of the nearest point on the right side
  3.  Fly along the wall at right angles to that point, correct the distance to
      it, and yaw to keep it at 3 o'clock (see wall_follow_command).
  4.  State machine:
        CRUISE   → wall alongside: forward at WALL_FOLLOW_SPEED_MS
        CORNER   → wall ended: the same rule circles right around the corner
        TURNING  → wall ahead: zero forward, yaw left 90°
        STOP_SAFE→ blocked ahead and left (dead-end) — hover + alert

Usage
──────
  # Full autonomous flight:
  python3 auto_navigate.py

  # Test arm only (no takeoff/navigation):
  python3 auto_navigate.py --arm-only

  # Test mode switch only:
  python3 auto_navigate.py --mode-only

  # Limit runtime (auto-land after N seconds):
  python3 auto_navigate.py --max-runtime 120
"""

import argparse
import json
import logging
import math
import os
import signal
import sys
import time
from enum import Enum, auto
from typing import List, Optional, Tuple

import numpy as np
from pymavlink import mavutil

import config

# ─────────────────────────────────────────────────────────────────────────────
# LOGGING
# ─────────────────────────────────────────────────────────────────────────────

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(message)s",
    datefmt="%H:%M:%S",
)
log = logging.getLogger("auto_navigate")

# ─────────────────────────────────────────────────────────────────────────────
# MAVLINK HELPERS
# ─────────────────────────────────────────────────────────────────────────────

def connect_fc() -> mavutil.mavfile:
    """Connect to FC via the TCP bridge exposed by start_drone.py."""
    bridge_addr = f"tcp:{config.FC_BRIDGE_HOST}:{config.FC_BRIDGE_PORT}"
    log.info(f"Connecting to FC bridge on {bridge_addr}")
    log.info("  (start_drone.py must already be running — it owns /dev/ttyAMA4)")
    mav = mavutil.mavlink_connection(
        bridge_addr,
        source_system=254,   # secondary GCS ID — won't clash with start_drone.py (255)
        source_component=0,
    )
    log.info("Waiting for FC heartbeat via bridge (timeout 15 s)...")
    hb = mav.wait_heartbeat(timeout=15)
    if hb is None:
        log.critical("No heartbeat received — is start_drone.py running?")
        sys.exit(1)
    log.info(f"FC connected via bridge: sys={mav.target_system} comp={mav.target_component}")
    return mav


# ArduCopter mode numbers (hardcoded — avoids mav.mode_mapping() returning
# plane modes when a GCS heartbeat arrives before the FC heartbeat on the bridge)
COPTER_MODES = {
    "STABILIZE":    0,
    "ALT_HOLD":     2,
    "AUTO":         3,
    "GUIDED":       4,
    "LOITER":       5,
    "RTL":          6,
    "CIRCLE":       7,
    "LAND":         9,
    "GUIDED_NOGPS": 20,
}


def set_mode(mav: mavutil.mavfile, mode_name: str, retries: int = 5) -> bool:
    """
    Command the FC to switch flight mode.
    Uses hardcoded ArduCopter mode numbers to avoid pymavlink mode_mapping()
    returning plane modes when a GCS heartbeat arrives first on the TCP bridge.
    Returns True on success, False on timeout.
    """
    if mode_name not in COPTER_MODES:
        log.error(f"Mode '{mode_name}' not in known Copter mode list: {list(COPTER_MODES.keys())}")
        return False

    mode_id = COPTER_MODES[mode_name]
    for attempt in range(1, retries + 1):
        log.info(f"Setting mode {mode_name} (attempt {attempt}/{retries})...")
        # MAV_CMD_DO_SET_MODE — works regardless of pymavlink's cached mode map
        mav.mav.command_long_send(
            target_system=mav.target_system,
            target_component=mav.target_component,
            command=mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            confirmation=0,
            param1=mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            param2=float(mode_id),
            param3=0, param4=0, param5=0, param6=0, param7=0,
        )
        # Wait for HEARTBEAT confirming custom_mode matches
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            msg = mav.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
            if msg and msg.custom_mode == mode_id:
                log.info(f"Mode confirmed: {mode_name}")
                return True

    return False


def arm(mav: mavutil.mavfile, retries: int = 5) -> bool:
    """
    Send the MAVLink arm command and wait for confirmation.
    Returns True on success.
    """
    # Flush any stale COMMAND_ACK messages (e.g. from a prior mode-change command)
    # so we don't accidentally consume a mode-change ACK as an ARM ACK.
    while mav.recv_match(type="COMMAND_ACK", blocking=False) is not None:
        pass
    # Also drain any queued STATUSTEXT so we only see fresh ones
    while mav.recv_match(type="STATUSTEXT", blocking=False) is not None:
        pass

    for attempt in range(1, retries + 1):
        log.info(f"Sending ARM command (attempt {attempt}/{retries})...")
        mav.mav.command_long_send(
            target_system=mav.target_system,
            target_component=mav.target_component,
            command=mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            confirmation=0,
            param1=1,       # 1 = ARM
            param2=0,       # 0 = normal arm (use 21196 to force past checks)
            param3=0, param4=0, param5=0, param6=0, param7=0,
        )
        # Collect ACKs and STATUSTEXT for up to 3 s
        # STATUSTEXT tells us the exact human-readable rejection reason
        deadline = time.monotonic() + 3.0
        armed = False
        while time.monotonic() < deadline:
            msg = mav.recv_match(type=["COMMAND_ACK", "STATUSTEXT"],
                                 blocking=True, timeout=0.5)
            if msg is None:
                continue
            if msg.get_type() == "STATUSTEXT":
                text = msg.text.rstrip("\x00").strip()
                log.warning(f"FC says: {text}")
                continue
            # COMMAND_ACK
            cmd = getattr(msg, "command", None)
            result = getattr(msg, "result", -1)
            if cmd != mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                log.debug(f"Ignoring ACK for cmd={cmd} (not ARM)")
                continue
            if result == 0:
                log.info("Armed successfully ✓")
                return True
            else:
                log.warning(f"ARM ACK result={result} — FC refused arm")
                armed = False
                break
        time.sleep(1.0)
    log.error("Failed to arm after all retries")
    return False


def disarm(mav: mavutil.mavfile) -> None:
    """Send the disarm command (best-effort)."""
    log.info("Disarming...")
    mav.mav.command_long_send(
        target_system=mav.target_system,
        target_component=mav.target_component,
        command=mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        confirmation=0,
        param1=0,       # 0 = DISARM
        param2=21196,   # Magic number to force-disarm in-flight if needed
        param3=0, param4=0, param5=0, param6=0, param7=0,
    )


def land(mav: mavutil.mavfile) -> None:
    """Command the FC to land at current position."""
    log.info("Commanding LAND mode...")
    set_mode(mav, "LAND")


def land_and_disarm(mav: mavutil.mavfile, timeout_s: float = 20.0) -> None:
    """
    Land and wait for ArduPilot to disarm itself on touchdown.  The motors are
    only force-stopped if that never happens and the drone is on the floor.
    """
    land(mav)
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        msg = mav.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
        if (msg is not None and msg.get_srcSystem() == mav.target_system
                and not msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
            log.info("Landed and disarmed ✓")
            return
    alt = get_current_altitude_m(mav)
    if 0 <= alt < config.TOUCHDOWN_ALT_M:
        disarm(mav)
    else:
        log.error(f"Still armed at {alt:.2f} m — NOT forcing disarm in the air")


def get_current_altitude_m(mav: mavutil.mavfile, timeout: float = 2.0) -> float:
    """
    Height above the floor in metres from the downward rangefinder, or -1 on
    timeout.  VFR_HUD.alt is deliberately not used: it is height above sea
    level, which is only the same thing if home happens to be at 0 m.
    """
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        msg = mav.recv_match(type="DISTANCE_SENSOR", blocking=True, timeout=0.5)
        if msg is not None and msg.orientation == 25:   # 25 = facing down
            return msg.current_distance / 100.0
    return -1.0


def send_velocity_body(mav: mavutil.mavfile,
                        vx_ms: float, vy_ms: float, vz_ms: float,
                        yaw_rate_rads: float = 0.0) -> None:
    """
    Send SET_POSITION_TARGET_LOCAL_NED in BODY_NED frame with velocity control.

    vx_ms  — Forward/backward speed (m/s). Positive = forward.
    vy_ms  — Right/left speed (m/s).       Positive = right.
    vz_ms  — Up/down speed (m/s).          Positive = DOWN (NED convention!).
    yaw_rate_rads — Yaw rate (rad/s).      Positive = clockwise/right turn.

    type_mask: ignore position & acceleration, use velocity + yaw-rate.
    Bit 0 (x pos), 1 (y pos), 2 (z pos), 3 (x vel), 4 (y vel), 5 (z vel),
         6 (ax), 7 (ay), 8 (az), 10 (force), 11 (yaw), 12 (yaw_rate)
    Keep bits 3,4,5,12 = 0  →  use vx, vy, vz, yaw_rate
    Mask = 0b1111111111000111 = 0xFFC7
    """
    TYPE_MASK = (
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
    )

    mav.mav.set_position_target_local_ned_send(
        time_boot_ms=int((time.monotonic()) * 1000) & 0xFFFFFFFF,
        target_system=mav.target_system,
        target_component=mav.target_component,
        coordinate_frame=mavutil.mavlink.MAV_FRAME_BODY_NED,
        type_mask=TYPE_MASK,
        x=0, y=0, z=0,
        vx=vx_ms,
        vy=vy_ms,
        vz=vz_ms,
        afx=0, afy=0, afz=0,
        yaw=0,
        yaw_rate=yaw_rate_rads,
    )


def hover(mav: mavutil.mavfile) -> None:
    """Command zero velocity in all axes (hold position)."""
    send_velocity_body(mav, 0.0, 0.0, 0.0)


# ─────────────────────────────────────────────────────────────────────────────
# EKF HEALTH CHECK
# ─────────────────────────────────────────────────────────────────────────────

# EKF status flags (EKF_STATUS_REPORT flags bitmask)
EKF_FLAG_ATTITUDE      = 0x001
EKF_FLAG_VELOCITY_HORIZ= 0x002
EKF_FLAG_VELOCITY_VERT = 0x004
EKF_FLAG_POS_HORIZ_REL = 0x008
EKF_FLAG_POS_HORIZ_ABS = 0x010
EKF_FLAG_POS_VERT_ABS  = 0x020
EKF_FLAG_POS_VERT_AGL  = 0x040
EKF_FLAG_CONST_POS_MODE= 0x080
EKF_FLAG_PRED_POS_HORIZ_REL = 0x100
EKF_FLAG_PRED_POS_HORIZ_ABS = 0x200

# Minimum flags required before arming in optical-flow-only mode
EKF_REQUIRED_FLAGS = (
    EKF_FLAG_ATTITUDE        |   # attitude solution healthy
    EKF_FLAG_VELOCITY_HORIZ  |   # horizontal velocity from optical flow healthy
    EKF_FLAG_VELOCITY_VERT   |   # vertical velocity healthy
    EKF_FLAG_POS_VERT_AGL        # altitude-above-ground from rangefinder healthy
)


def wait_for_ekf_healthy(mav: mavutil.mavfile, soak_s: float = config.EKF_SOAK_S) -> bool:
    """
    Poll EKF_STATUS_REPORT until the required flags are set for `soak_s` seconds
    continuously.  Returns True when the EKF is confirmed healthy.
    """
    log.info(f"Waiting for EKF health (need {soak_s:.0f} s continuous)...")
    healthy_since: Optional[float] = None

    deadline = time.monotonic() + 120.0   # absolute max wait: 2 minutes

    while time.monotonic() < deadline:
        msg = mav.recv_match(type="EKF_STATUS_REPORT", blocking=True, timeout=1.0)
        if msg is None:
            healthy_since = None
            log.debug("No EKF_STATUS_REPORT — waiting...")
            continue

        flags = msg.flags
        if (flags & EKF_REQUIRED_FLAGS) == EKF_REQUIRED_FLAGS:
            if healthy_since is None:
                healthy_since = time.monotonic()
                log.info(f"EKF flags OK (0x{flags:04X}) — soak timer started")
            elapsed = time.monotonic() - healthy_since
            if elapsed >= soak_s:
                log.info(f"EKF healthy for {elapsed:.1f} s ✓")
                return True
        else:
            if healthy_since is not None:
                log.warning(f"EKF flags dropped (0x{flags:04X}) — resetting soak timer")
            healthy_since = None

    log.error("EKF did not reach healthy state within timeout")
    return False


# ─────────────────────────────────────────────────────────────────────────────
# LIDAR SECTOR EXTRACTION  (from OBSTACLE_DISTANCE echoed back by FC)
# ─────────────────────────────────────────────────────────────────────────────

class ObstacleSectors:
    """
    Latest RPLidar sector array, published by start_drone.py as a 72-element
    uint16 file.  The file is used instead of an FC echo because PRX1_TYPE is
    not compiled into this firmware build.
    """
    EXPECTED_ELEMENTS = config.OBSTACLE_SECTORS

    def __init__(self, path: str = config.OBSTACLE_FILE):
        self._path = path
        self._distances: List[int] = [config.OBSTACLE_MAX_CM] * config.OBSTACLE_SECTORS
        self._fresh = False

    def refresh(self) -> None:
        """Read the file; mark the data unusable if it is missing, partial or old."""
        self._fresh = False
        try:
            age = time.time() - os.path.getmtime(self._path)
            arr = np.fromfile(self._path, dtype=np.uint16)
        except OSError:
            return
        if len(arr) == self.EXPECTED_ELEMENTS and age <= config.OBSTACLE_MAX_AGE_S:
            self._distances = arr.tolist()
            self._fresh = True

    def sector_cm(self, angle_deg: float) -> int:
        """Return the obstacle distance (cm) in the given direction."""
        idx = int(round(angle_deg / config.OBSTACLE_SECTOR_DEG)) % config.OBSTACLE_SECTORS
        return self._distances[idx]

    def min_in_cone_cm(self, centre_deg: float, half_width_deg: float = 15.0) -> int:
        """Return the minimum distance in a cone centred at `centre_deg`."""
        n_sectors = int(half_width_deg / config.OBSTACLE_SECTOR_DEG)
        min_d = config.OBSTACLE_MAX_CM
        for delta in range(-n_sectors, n_sectors + 1):
            d = self.sector_cm(centre_deg + delta * config.OBSTACLE_SECTOR_DEG)
            if d < min_d:
                min_d = d
        return min_d

    def nearest_wall(self) -> Tuple[float, float]:
        """
        Distance (m) and bearing (deg, 90 = right) of the nearest wall point on
        the right-hand side.

        On a flat wall several neighbouring sectors are almost equally close, so
        LiDAR noise makes the single closest one jump around.  The bearing is
        therefore the middle of the run of sectors within 10 % of the minimum.
        """
        lo, hi = (int(a / config.OBSTACLE_SECTOR_DEG) for a in config.WALL_SEARCH_DEG)
        d = self._distances[lo:hi]
        i = min(range(len(d)), key=d.__getitem__)
        if d[i] >= config.OBSTACLE_MAX_CM:
            return d[i] / 100.0, 90.0            # nothing in range: fly straight
        first = last = i
        while first > 0 and d[first - 1] <= 1.1 * d[i]:
            first -= 1
        while last < len(d) - 1 and d[last + 1] <= 1.1 * d[i]:
            last += 1
        middle = lo + (first + last + 1) / 2     # +1: sector k spans k to k + 1
        return d[i] / 100.0, middle * config.OBSTACLE_SECTOR_DEG

    @property
    def has_data(self) -> bool:
        return self._fresh


def publish_nav_status(state: str, **distances_cm) -> None:
    """Share the navigator's state with the dashboard (best effort)."""
    try:
        tmp = config.NAV_STATUS_FILE + ".tmp"
        with open(tmp, "w") as f:
            json.dump({"t": time.time(), "state": state, **distances_cm}, f)
        os.replace(tmp, config.NAV_STATUS_FILE)
    except OSError as exc:
        log.debug(f"nav status write error: {exc}")


# ─────────────────────────────────────────────────────────────────────────────
# TAKEOFF
# ─────────────────────────────────────────────────────────────────────────────

def takeoff(mav: mavutil.mavfile, target_alt_m: float = config.TAKEOFF_ALT_M) -> bool:
    """
    Command a GUIDED takeoff to `target_alt_m` metres.
    Monitors RANGEFINDER altitude and returns when within TAKEOFF_TOLERANCE_M.
    """
    log.info(f"Takeoff to {target_alt_m:.1f} m...")

    # ArduPilot GUIDED takeoff via MAV_CMD_NAV_TAKEOFF
    mav.mav.command_long_send(
        target_system=mav.target_system,
        target_component=mav.target_component,
        command=mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        confirmation=0,
        param1=0,   # min pitch
        param2=0, param3=0, param4=0,   # unused for copter
        param5=0, param6=0,
        param7=target_alt_m,            # target altitude (m)
    )

    ack = mav.recv_match(type="COMMAND_ACK", blocking=True, timeout=3.0,
                         condition=f"COMMAND_ACK.command=={mavutil.mavlink.MAV_CMD_NAV_TAKEOFF}")
    if ack is None or ack.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
        log.error(f"Takeoff not accepted: {'no reply' if ack is None else ack.result}")
        return False

    log.info("Climbing — waiting for target altitude...")
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline:
        alt = get_current_altitude_m(mav, timeout=1.0)
        if alt >= 0:
            log.info(f"  Altitude: {alt:.2f} m / {target_alt_m:.2f} m")
            if abs(alt - target_alt_m) <= config.TAKEOFF_TOLERANCE_M:
                log.info("Target altitude reached ✓")
                return True
        time.sleep(0.5)

    log.error("Takeoff timeout — target altitude not reached")
    return False


# ─────────────────────────────────────────────────────────────────────────────
# WALL-FOLLOWING STATE MACHINE
# ─────────────────────────────────────────────────────────────────────────────

def wall_follow_command(dist_m: float, bearing_deg: float,
                        speed_ms: float) -> Tuple[float, float, float]:
    """
    Velocity (forward, right) in m/s and yaw rate in rad/s that keep the nearest
    wall point at WALL_TARGET_DIST_M and at 3 o'clock.

    The motion is the sum of two perpendicular parts:
      along the wall     constant speed, at right angles to the wall point
      towards the wall   proportional to the distance error
    On a straight wall (bearing 90°) this is plain forward flight.  Where the
    wall ends, the nearest point is the corner itself.  It slips behind 90°, so
    the "along" direction swings right and the drone circles the corner.
    """
    b = math.radians(bearing_deg)
    toward = config.WALL_P_GAIN * (dist_m - config.WALL_TARGET_DIST_M)
    toward = max(-0.3, min(0.3, toward))
    vx = speed_ms * math.sin(b) + toward * math.cos(b)
    vy = -speed_ms * math.cos(b) + toward * math.sin(b)
    yaw_rate = config.WALL_YAW_GAIN * (b - math.pi / 2)
    limit = math.radians(config.TURN_RATE_DEG_S)
    return vx, vy, max(-limit, min(limit, yaw_rate))


class NavState(Enum):
    CRUISE   = auto()   # Moving forward, maintaining right-wall distance
    CORNER   = auto()   # Right-hand wall ended — circling right around the corner
    TURNING  = auto()   # Yawing left 90° (right-hand rule wall follow)
    STOP_SAFE= auto()   # Dead-end / obstacle all around — hover in place


def wall_follow_loop(mav: mavutil.mavfile,
                     obs: ObstacleSectors,
                     max_runtime_s: float,
                     shutdown_event) -> bool:
    """
    Main wall-following navigation loop.

    Right-hand rule:
    - Normally, cruise forward while keeping a wall ~60 cm to the right.
    - Where that wall ends, circle right around its corner and keep following it.
    - If something appears < FRONT_BRAKE_DIST_M ahead, stop forward motion and
      yaw left by 90° (turn away from the obstacle).
    - If both front AND left are blocked, hover and log a dead-end warning.
    - If LiDAR data goes stale, hover; after LIDAR_LOST_LAND_S, give up and land.

    Returns True if the caller should land, or False if the pilot (or the
    dashboard) changed mode or disarmed, in which case they have control.
    """
    TURN_RATE_RADS = math.radians(config.TURN_RATE_DEG_S)

    state = NavState.CRUISE
    turn_start_t = 0.0
    last_cmd_t   = 0.0
    start_t      = time.monotonic()
    last_lidar_t = start_t

    log.info("Wall-following loop started. Ctrl+C to stop.")

    while not shutdown_event.is_set():
        loop_start = time.monotonic()

        # ── Check max runtime ─────────────────────────────────────────────────
        if (time.monotonic() - start_t) >= max_runtime_s:
            log.info(f"Max runtime ({max_runtime_s:.0f} s) reached — landing")
            break

        # ── Read obstacle sectors from shared file (written by start_drone.py) ──────
        obs.refresh()

        # Drain STATUSTEXT and other FC messages (non-blocking)
        while True:
            msg = mav.recv_match(blocking=False)
            if msg is None:
                break
            if msg.get_type() == "STATUSTEXT":
                sev = getattr(msg, "severity", 0)
                txt = getattr(msg, "text", "")
                if sev <= 4:
                    log.warning(f"[FC] {txt}")
            elif (msg.get_type() == "HEARTBEAT"
                    and msg.get_srcSystem() == mav.target_system
                    and msg.get_srcComponent() == config.FC_COMPONENT_ID):
                armed = msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                if msg.custom_mode != COPTER_MODES["GUIDED"] or not armed:
                    log.warning(f"Mode is now {msg.custom_mode}, armed={bool(armed)} "
                                "— someone else took control, navigation stopped")
                    return False

        if not obs.has_data:
            log.warning("No fresh LiDAR data — hovering")
            publish_nav_status("NO_LIDAR")
            hover(mav)
            if time.monotonic() - last_lidar_t > config.LIDAR_LOST_LAND_S:
                log.error("LiDAR lost — landing")
                break
            time.sleep(config.NAV_LOOP_S)
            continue

        last_lidar_t = time.monotonic()

        # ── Read obstacle distances ───────────────────────────────────────────
        front_cm = obs.min_in_cone_cm(0.0,   half_width_deg=15.0)
        right_cm = obs.min_in_cone_cm(90.0,  half_width_deg=15.0)
        left_cm  = obs.min_in_cone_cm(270.0, half_width_deg=15.0)

        front_m = front_cm / 100.0
        wall_m, wall_deg = obs.nearest_wall()

        log.info(
            f"[NAV {state.name}] front={front_cm}cm right={right_cm}cm left={left_cm}cm "
            f"wall={wall_m:.2f}m@{wall_deg:.0f}deg"
        )

        publish_nav_status(state.name, front_cm=front_cm, right_cm=right_cm,
                           left_cm=left_cm)

        # ── State machine ─────────────────────────────────────────────────────

        if state in (NavState.CRUISE, NavState.CORNER):
            if front_m < config.FRONT_BRAKE_DIST_M:
                # Obstacle ahead — check if also blocked on left
                if left_cm < int(config.SIDE_BLOCKED_DIST_M * 100):
                    log.warning("Blocked front AND left — entering STOP_SAFE")
                    state = NavState.STOP_SAFE
                else:
                    log.info("Obstacle ahead — turning left 90°")
                    state     = NavState.TURNING
                    turn_start_t = time.monotonic()
                    hover(mav)
            else:
                # Follow the wall, or the corner where it ends
                cornering = wall_deg > 90.0 + config.CORNER_ENTER_DEG
                new_state = NavState.CORNER if cornering else NavState.CRUISE
                if new_state != state:
                    log.info("Wall ends on the right — rounding the corner" if cornering
                             else "Wall alongside again — resuming CRUISE")
                    state = new_state
                vx, vy, yaw_rate = wall_follow_command(
                    wall_m, wall_deg,
                    config.CORNER_SPEED_MS if cornering else config.WALL_FOLLOW_SPEED_MS)
                send_velocity_body(mav, vx_ms=vx, vy_ms=vy, vz_ms=0.0,
                                   yaw_rate_rads=yaw_rate)
                last_cmd_t = time.monotonic()

        elif state == NavState.TURNING:
            elapsed_turn = time.monotonic() - turn_start_t
            if elapsed_turn >= config.TURN_90_DEG_S:
                log.info("90° turn complete — resuming CRUISE")
                state = NavState.CRUISE
                hover(mav)
            else:
                # Yaw left (negative yaw_rate in NED = counter-clockwise = left)
                send_velocity_body(mav, vx_ms=0.0, vy_ms=0.0, vz_ms=0.0,
                                   yaw_rate_rads=-TURN_RATE_RADS)
                last_cmd_t = time.monotonic()

        elif state == NavState.STOP_SAFE:
            # Re-evaluate every loop — exit if front clears
            if front_m >= config.FRONT_BRAKE_DIST_M:
                log.info("Front cleared — resuming CRUISE")
                state = NavState.CRUISE
            else:
                hover(mav)
                last_cmd_t = time.monotonic()

        # ── Velocity command keepalive ─────────────────────────────────────────
        # ArduPilot drops velocity control after ~3 s without a new command.
        # If we haven't sent anything for a while (e.g. state is STOP_SAFE and
        # front is blocked), re-send hover to prevent unexpected drift.
        if (time.monotonic() - last_cmd_t) > config.VEL_CMD_REPEAT_S:
            hover(mav)
            last_cmd_t = time.monotonic()

        # ── Loop timing ───────────────────────────────────────────────────────
        elapsed = time.monotonic() - loop_start
        sleep_s = config.NAV_LOOP_S - elapsed
        if sleep_s > 0:
            time.sleep(sleep_s)

    return True


# ─────────────────────────────────────────────────────────────────────────────
# ARGUMENT PARSING
# ─────────────────────────────────────────────────────────────────────────────

def parse_args():
    p = argparse.ArgumentParser(
        description="Autonomous wall-following drone controller (no ROS)"
    )
    p.add_argument(
        "--arm-only", action="store_true",
        help="Arm the drone and hover — do NOT takeoff or navigate",
    )
    p.add_argument(
        "--mode-only", action="store_true",
        help="Switch to GUIDED mode only — do NOT arm",
    )
    p.add_argument(
        "--max-runtime", type=float, default=300.0, metavar="SECONDS",
        help="Auto-land after this many seconds of navigation (default: 300)",
    )
    p.add_argument(
        "--skip-ekf-check", action="store_true",
        help="Skip EKF health soak (useful for bench testing without sensors)",
    )
    return p.parse_args()


# ─────────────────────────────────────────────────────────────────────────────
# MAIN
# ─────────────────────────────────────────────────────────────────────────────

_shutdown = False

def _sigint_handler(sig, frame):
    global _shutdown
    log.info("SIGINT received — initiating safe landing")
    _shutdown = True

signal.signal(signal.SIGINT, _sigint_handler)
signal.signal(signal.SIGTERM, _sigint_handler)


def main():
    global _shutdown
    args = parse_args()

    # ── Connect ───────────────────────────────────────────────────────────────
    mav = connect_fc()

    # ── Phase 1: EKF health ───────────────────────────────────────────────────
    if not args.skip_ekf_check and not args.mode_only:
        ok = wait_for_ekf_healthy(mav, soak_s=config.EKF_SOAK_S)
        if not ok:
            log.critical("EKF never healthy — aborting")
            sys.exit(1)
    else:
        log.info("EKF check skipped")

    if _shutdown:
        sys.exit(0)

    # ── Phase 2: GUIDED mode ──────────────────────────────────────────────────
    if not set_mode(mav, "GUIDED"):
        log.critical("Cannot switch to GUIDED mode — aborting "
                     "(needs a seeded EKF origin and healthy optical flow)")
        sys.exit(1)

    if args.mode_only:
        log.info("--mode-only flag set — done.")
        sys.exit(0)

    if _shutdown:
        sys.exit(0)

    # ── Phase 3: Arm ──────────────────────────────────────────────────────────
    if not arm(mav):
        log.critical("Arming failed — aborting")
        sys.exit(1)

    if args.arm_only:
        log.info("--arm-only flag set — hovering. Ctrl+C to land.")
        try:
            while not _shutdown:
                hover(mav)
                time.sleep(0.5)
        finally:
            land(mav)
            time.sleep(5.0)
            disarm(mav)
        sys.exit(0)

    if _shutdown:
        land(mav)
        disarm(mav)
        sys.exit(0)

    # ── Phase 4: Takeoff ──────────────────────────────────────────────────────
    climbed = takeoff(mav, target_alt_m=config.TAKEOFF_ALT_M)

    if _shutdown or not climbed:
        land_and_disarm(mav)
        sys.exit(0 if climbed else 1)

    # ── Phase 5: Wall-following ───────────────────────────────────────────────
    obs = ObstacleSectors()

    # Small class to wrap _shutdown as an event-like object for the loop
    class ShutdownEvent:
        def is_set(self):
            return _shutdown

    in_control = True
    try:
        in_control = wall_follow_loop(mav, obs, max_runtime_s=args.max_runtime,
                                      shutdown_event=ShutdownEvent())
    except Exception as exc:
        log.exception(f"Navigation loop error: {exc}")

    # ── Phase 6: Land + Disarm ────────────────────────────────────────────────
    if in_control:
        log.info("Navigation ended — landing")
        hover(mav)
        time.sleep(0.5)
        land_and_disarm(mav)
        log.info("Bye.")


if __name__ == "__main__":
    main()
