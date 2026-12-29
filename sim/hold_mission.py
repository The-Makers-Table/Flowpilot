#!/usr/bin/env python3
"""
hold_mission.py — Take off, hold position in LOITER for a while, land.

The same sequence as the real position-hold flights: climb in GUIDED, then switch
to LOITER with all sticks centred.  Simulation only: it sends RC overrides.
"""

import argparse
import os
import sys
import time

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402

M = mavutil.mavlink


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--connect", required=True)
    p.add_argument("--height", type=float, default=1.2)
    p.add_argument("--hold", type=float, default=40)
    args = p.parse_args()
    mav = mavutil.mavlink_connection(args.connect, source_system=255)
    mav.wait_heartbeat(timeout=60)
    mav.target_system, mav.target_component = 1, 1
    modes = mav.mode_mapping()
    height, armed, mode, relative = 0.0, False, None, False

    def spin(seconds, sticks=None):
        nonlocal height, armed, mode, relative
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if sticks:
                mav.mav.rc_channels_override_send(1, 1, *sticks, 0, 0, 0, 0)
            m = mav.recv_match(type=["HEARTBEAT", "DISTANCE_SENSOR", "EKF_STATUS_REPORT",
                                     "STATUSTEXT"], blocking=True, timeout=0.05)
            if m is None:
                continue
            kind = m.get_type()
            if kind == "HEARTBEAT" and m.get_srcComponent() == 1:
                armed, mode = bool(m.base_mode & 128), m.custom_mode
            elif kind == "DISTANCE_SENSOR" and m.orientation == 25:
                height = m.current_distance / 100
            elif kind == "EKF_STATUS_REPORT":
                relative = bool(m.flags & M.EKF_POS_HORIZ_REL)
            elif kind == "STATUSTEXT":
                print("FC:", m.text, flush=True)

    def until(test, seconds, what, action=None, sticks=None):
        end = time.monotonic() + seconds
        while not test():
            if time.monotonic() > end:
                sys.exit(f"Timed out: {what}")
            if action:
                action()
            spin(0.5, sticks)
        print(what, flush=True)

    centred, idle = (1500, 1500, 1500, 1500), (1500, 1500, 1000, 1500)
    mav.mav.request_data_stream_send(1, 1, M.MAV_DATA_STREAM_ALL, 10, 1)
    spin(5, idle)
    until(lambda: mode == modes["GUIDED"], 20, "GUIDED",
          lambda: mav.set_mode(modes["GUIDED"]), idle)
    # Without GPS the EKF reports a relative position only once it flies, so the
    # pre-flight check is that ArduPilot accepts the takeoff.
    until(lambda: armed, 60, "Armed", lambda: mav.mav.command_long_send(
        1, 1, M.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0), idle)
    until(lambda: height > 0.3, 20, "Airborne", lambda: mav.mav.command_long_send(
        1, 1, M.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, args.height), centred)
    until(lambda: height > args.height - 0.1, 15, "At height", sticks=centred)
    until(lambda: mode == modes["LOITER"], 10, "LOITER: holding position",
          lambda: mav.set_mode(modes["LOITER"]), centred)
    spin(args.hold, centred)
    until(lambda: mode == modes["LAND"], 10, "LAND", lambda: mav.set_mode(modes["LAND"]), centred)
    until(lambda: not armed, 30, "Landed and disarmed", sticks=centred)


if __name__ == "__main__":
    main()
