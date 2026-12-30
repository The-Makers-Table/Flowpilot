#!/usr/bin/env python3
"""
run_sim.py — Fly the real navigation stack through a simulated indoor space.

What is real:       ArduCopter (SITL) with this repo's parameters, its EKF3 and
                    controllers; src/start_drone.py; src/auto_navigate.py;
                    src/dashboard/bridge.py.
What is simulated:  vehicle physics, IMU, optical flow, rangefinder, walls, RPLidar.
Not modelled:       airflow near walls, poor floor texture, Raspberry Pi load.

Two physics engines:
  --physics builtin  ArduPilot's own simple quadcopter and flat 2D walls. Fast tests.
  --physics mujoco   MuJoCo: the airframe in sim/drones/*.toml, 3D walls, LiDAR that
                     tilts with the drone, real contacts, live view and video.

Examples:
  python3 sim/run_sim.py --world two_rooms --dashboard
  python3 sim/run_sim.py --world room --runtime 90 --out results/room
  python3 sim/run_sim.py --physics mujoco --world two_rooms --view
  python3 sim/run_sim.py --physics mujoco --drone cube_orange --mission hold --view
"""

import argparse
import csv
import dataclasses
import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO))
from sim.world import WORLDS  # noqa: E402

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402

LIDAR_HZ = 8.0
DRONE_RADIUS_M = 0.35           # 450 mm frame + 10-inch props; closer counts as a crash
EARTH_M_PER_DEG = 111319.49
HOME_LL = (0.001, 0.001)        # near the 0,0 origin that start_drone.py seeds


def find_sitl(explicit):
    for c in (explicit, os.environ.get("ARDUCOPTER_BIN"), shutil.which("arducopter"),
              Path.home() / "ardupilot/build/sitl/bin/arducopter"):
        if c and Path(c).is_file():
            return str(c)
    sys.exit("ArduCopter SITL not found. Run scripts/build_sitl.sh, then set ARDUCOPTER_BIN.")


class Truth(threading.Thread):
    """Reads the drone's true pose from SITL, feeds the LiDAR and watches for crashes."""

    def __init__(self, port, world, lidar_port, seed, lidar_fail_at, radius=DRONE_RADIUS_M):
        super().__init__(daemon=True)
        self.world, self.lidar_addr = world, ("127.0.0.1", lidar_port)
        self.rng = np.random.default_rng(seed)
        self.port, self.lidar_fail_at, self.radius = port, lidar_fail_at, radius
        self.rows, self.crash, self.error = [], None, None
        self.airborne_at = None
        self.stop = threading.Event()

    def run(self):
        try:
            self._run()
        except Exception as exc:          # surfaced by main(), never swallowed
            self.error = repr(exc)

    def _run(self):
        mav = mavutil.mavlink_connection(f"tcp:127.0.0.1:{self.port}", source_system=250,
                                         retries=30)
        mav.wait_heartbeat(timeout=60)
        mav.mav.command_long_send(mav.target_system, mav.target_component,
                                  mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                  mavutil.mavlink.MAVLINK_MSG_ID_SIM_STATE, 20000, 0, 0, 0, 0, 0)
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        x0, y0, _ = self.world.start
        origin = None
        next_scan, prev = 0.0, None
        mode = armed = None
        while not self.stop.is_set():
            m = mav.recv_match(type=["SIM_STATE", "HEARTBEAT"], blocking=True, timeout=1)
            if m is None:
                continue
            if m.get_type() == "HEARTBEAT":
                if m.get_srcSystem() == mav.target_system:
                    mode, armed = m.custom_mode, bool(m.base_mode & 128)
                continue
            lat, lon = m.lat_int / 1e7, m.lon_int / 1e7
            if origin is None:
                origin = (lat, lon, m.alt)
            x = x0 + (lat - origin[0]) * EARTH_M_PER_DEG
            y = y0 + (lon - origin[1]) * EARTH_M_PER_DEG
            z = m.alt - origin[2]
            now = time.monotonic()
            if z > 0.3 and self.airborne_at is None:
                self.airborne_at = now
            t = now - self.airborne_at if self.airborne_at else -1.0

            lidar_dead = self.lidar_fail_at is not None and t >= self.lidar_fail_at
            # lidar_port None: MuJoCo sends the scans itself
            if self.lidar_addr[1] and now >= next_scan and not lidar_dead:
                next_scan = now + 1.0 / LIDAR_HZ
                sock.sendto(self.world.scan(x, y, m.yaw, self.rng).tobytes(), self.lidar_addr)

            clear = self.world.clearance(x, y)
            self.rows.append((round(t, 3), x, y, z, m.roll, m.pitch, m.yaw, clear, mode, armed))
            if self.crash is None and self.airborne_at and (
                    clear < self.radius
                    or (prev and self.world.crosses_wall(prev, (x, y)))):
                self.crash = {"t": round(t, 1), "x": round(x, 2), "y": round(y, 2)}
            prev = (x, y)


def summarise(args, truth, nav_exit):
    goal = WORLDS[args.world].goal
    fly = [r for r in truth.rows if r[3] > 0.8 and r[0] >= 0]
    out = {"world": args.world, "physics": args.physics, "seed": args.seed, "nav_exit_code": nav_exit,
           "crash": truth.crash, "truth_error": truth.error,
           "took_off": truth.airborne_at is not None,
           "landed_and_disarmed": bool(truth.rows) and truth.rows[-1][3] < 0.2
                                  and truth.rows[-1][9] is False}
    if fly:
        a = np.array([r[:8] for r in fly], dtype=float)
        step = np.hypot(np.diff(a[::10, 1]), np.diff(a[::10, 2]))
        cruise = a[a[:, 0] > 5]
        target = 1.2 if args.mission == "hold" else 1.0
        if goal:
            out["reached_far_end"] = any(goal[0] < r[1] < goal[2] and goal[1] < r[2] < goal[3]
                                         for r in fly)
        out.update(flight_s=round(float(a[-1, 0] - a[0, 0]), 1),
                   distance_m=round(float(step.sum()), 1),
                   min_clearance_m=round(float(a[:, 7].min()), 3),
                   mean_height_m=round(float(cruise[:, 3].mean()), 3) if len(cruise) else None,
                   height_rms_error_m=round(float(np.sqrt(np.mean((cruise[:, 3] - target) ** 2))), 3)
                   if len(cruise) else None)
    out["success"] = bool(out["took_off"] and truth.crash is None and truth.error is None
                          and nav_exit == 0 and out["landed_and_disarmed"])
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--world", choices=WORLDS, default="furnished")
    p.add_argument("--runtime", type=float, default=90, help="seconds of navigation")
    p.add_argument("--seed", type=int, default=0, 
                   help="LiDAR noise; any seed above 0 also shifts the start by up to "
                        "0.15 m and 5 degrees")
    p.add_argument("--out", type=Path, help="folder for track.csv, summary.json and logs")
    p.add_argument("--dashboard", action="store_true", help="also start the web dashboard")
    p.add_argument("--lidar-fail-at", type=float, metavar="S",
                   help="cut the LiDAR this many seconds after takeoff")
    p.add_argument("--instance", type=int, default=0, help="run several at once: 0, 1, 2 ...")
    g = p.add_argument_group("MuJoCo only")
    g.add_argument("--physics", choices=("builtin", "mujoco"), default="builtin")
    g.add_argument("--drone", default="speedybee_f405", help="file name in sim/drones/")
    g.add_argument("--param", action="append", default=[], metavar="NAME=VALUE",
                   help="override an ArduPilot parameter for this flight; repeatable")
    g.add_argument("--view", action="store_true", help="live 3D window")
    g.add_argument("--mission", choices=("navigate", "hold"), default="navigate",
                   help="hold: take off, hold position in LOITER for --runtime s, land")
    g.add_argument("--push", type=float, nargs=4, action="append", default=[],
                   metavar=("T", "NORTH_N", "EAST_N", "SECONDS"),
                   help="push the drone T seconds after takeoff with this force; repeatable")
    p.add_argument("--sitl", help="path to the arducopter SITL binary")
    args = p.parse_args()

    sitl_bin = find_sitl(args.sitl)
    world = WORLDS[args.world]
    mj = args.physics == "mujoco"
    if not mj and (args.view or args.push or args.mission == "hold"):
        p.error("--view, --push and --mission hold need --physics mujoco")
    if mj:
        from sim.mujoco_model import Drone
        drone = Drone(args.drone)
        print(drone.describe(), flush=True)
    if args.seed:
        j = np.random.default_rng(args.seed).uniform(-1, 1, 3) * (0.15, 0.15, 5.0)
        world = dataclasses.replace(world, start=tuple(np.add(world.start, j).tolist()))
    if args.mission == "hold":                # hover in the middle, clear of the walls
        world = dataclasses.replace(world, start=(1.5, world.start[1] / 2, world.start[2]))
    base = 15760 + 40 * args.instance
    sitl_port, truth_port, bridge_port, lidar_port = base, base + 2, base + 20, base + 21
    dash_port = 8765 + args.instance
    work = Path(tempfile.mkdtemp(prefix="flowpilot_sim_"))
    out = args.out or work
    out.mkdir(parents=True, exist_ok=True)
    contact = out / "contact.json"
    contact.unlink(missing_ok=True)

    env = dict(os.environ, FC_SERIAL_PORT=f"tcp:127.0.0.1:{sitl_port}", MTF_DOWN_PORT="none",
               RPLIDAR_PORT=f"udp:{lidar_port}", FC_BRIDGE_PORT=str(bridge_port),
               DRONE_IPC_DIR=str(work), DASHBOARD_PORT=str(dash_port), PYTHONUNBUFFERED="1")
    procs = []

    def start(name, cmd, cwd=REPO):
        logf = open(out / f"{name}.log", "w")
        proc = subprocess.Popen(cmd, cwd=cwd, env=env, stdout=logf, stderr=subprocess.STDOUT)
        procs.append(proc)
        return proc

    # Being terminated must also stop the simulator, or it would keep its ports.
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    truth, nav_exit = None, None
    try:
        params = f"{REPO}/firmware_config/ardupilot_params.param,{REPO}/sim/sitl_overrides.parm"
        model = ["--model", "quad"]
        if mj:
            own = work / "airframe.parm"
            own_params = drone.spec["ardupilot"] | dict(x.split("=") for x in args.param)
            own.write_text("".join(f"{k} {v}\n" for k, v in own_params.items()))
            params += f",{own}"
            fdm = base + 31
            model = ["--model", "JSON:127.0.0.1", "--sim-port-in", str(base + 30),
                     "--sim-port-out", str(fdm)]
            cmd = [sys.executable, "sim/mujoco_sim.py", "--world", args.world, "--drone", args.drone,
                   "--start", *map(str, world.start), "--port", str(fdm), "--seed", str(args.seed),
                   "--lidar-port", str(lidar_port), "--out", str(out.resolve())]
            if args.lidar_fail_at is not None:
                cmd += ["--lidar-fail-at", str(args.lidar_fail_at)]
            for push in args.push:
                cmd += ["--push", *map(str, push)]
            start("mujoco", cmd + (["--view"] if args.view else []))
        start("sitl", [sitl_bin, *model, "--speedup", "1", "--wipe",
                       "--base-port", str(base), "--defaults", params,
                       "--home", f"{HOME_LL[0]},{HOME_LL[1]},0,{world.start[2] % 360}"], cwd=work)
        time.sleep(1.0)
        start("start_drone", [sys.executable, "src/start_drone.py"])
        truth = Truth(truth_port, world, None if mj else lidar_port, args.seed,
                      args.lidar_fail_at, drone.radius if mj else DRONE_RADIUS_M)
        truth.start()
        if args.dashboard:
            start("dashboard", [sys.executable, "src/dashboard/bridge.py"])
            print(f"Dashboard: http://localhost:{dash_port}", flush=True)
        # start_drone.py needs a heartbeat before its bridge starts listening
        deadline = time.monotonic() + 60
        while time.monotonic() < deadline:
            with socket.socket() as s:
                if s.connect_ex(("127.0.0.1", bridge_port)) == 0:
                    break
            time.sleep(0.5)
        print(f"World '{world.name}': {world.about}. Taking off when the EKF is ready.", flush=True)
        if args.mission == "hold":
            nav = start("hold_mission", [sys.executable, "sim/hold_mission.py", "--hold",
                                         str(args.runtime), "--connect",
                                         f"tcp:127.0.0.1:{bridge_port}"])
        else:
            nav = start("auto_navigate", [sys.executable, "src/auto_navigate.py",
                                          "--max-runtime", str(args.runtime)])
        while nav.poll() is None and truth.crash is None and truth.error is None:
            if contact.exists():
                truth.crash = json.loads(contact.read_text())
            if mj and procs[0].poll() is not None:
                truth.error = "MuJoCo stopped (window closed?), see mujoco.log"
            time.sleep(0.2)
        time.sleep(1.5)                       # let the final disarm reach the log
        if nav.poll() is None:
            print("CRASH or simulator error, stopping.", flush=True)
        nav_exit = nav.poll()
    except KeyboardInterrupt:
        pass
    finally:
        if truth:
            truth.stop.set()
            truth.join(timeout=3)
        for proc in reversed(procs):
            if proc.poll() is None:
                proc.send_signal(signal.SIGTERM)
        for proc in procs:
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()

    result = summarise(args, truth, nav_exit)
    with open(out / "track.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow("t x y z roll pitch yaw clearance mode armed".split())
        w.writerows([[f"{v:.4f}" if isinstance(v, float) else v for v in r] for r in truth.rows])
    (out / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
    print(f"Logs and track: {out}")
    sys.exit(0 if result["success"] else 1)


if __name__ == "__main__":
    main()
