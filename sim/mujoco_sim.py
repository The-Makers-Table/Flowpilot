#!/usr/bin/env python3
"""
mujoco_sim.py — MuJoCo physics and sensors for ArduPilot SITL (JSON interface).

Normally started by run_sim.py.  ArduPilot sends motor PWM; this program moves the
drone one step and answers with IMU, pose and rangefinder data.  Both advance in
lockstep, so a slow computer slows the simulation down instead of breaking it.
The simulated RPLidar goes to start_drone.py over UDP.  The flight is saved to
flight.npz, which render_video.py turns into video.
"""

import argparse
import json
import math
import signal
import socket
import struct
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from sim.mujoco_model import DRONES, Drone, PropAnimator, build  # noqa: E402
from sim.world import WORLDS  # noqa: E402

ENVIRONMENT = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)     # geom group seen by sensors
RECORD_HZ = 120
FLIP = np.array([1.0, -1.0, -1.0])                             # MuJoCo <-> ArduPilot axes


class Physics:
    def __init__(self, world, drone, rate, seed=0, pushes=(), lidar_addr=None, lidar_fail_at=None):
        self.world, self.drone, self.rate = world, drone, rate
        self.m = build(world, drone, timestep=1 / rate)
        self.d = mujoco.MjData(self.m)
        mujoco.mj_forward(self.m, self.d)
        self.body = self.m.body("drone").id
        self.hull = self.m.geom("hull").id
        self.floor = self.m.geom("floor").id
        self.site_lidar = self.m.site("lidar").id
        self.site_range = self.m.site("rangefinder").id
        self.start = self.d.qpos[:3].copy()
        self.rng = np.random.default_rng(seed)
        self.speed = np.zeros(4)              # rotor speed, 0 to 1
        self.omega = np.zeros(4)              # rotor speed, rad/s
        self.turbulence = np.zeros(3)
        self.airborne_at = None
        self.pushes, self.push = pushes, np.zeros(3)
        self.lidar_addr, self.lidar_fail_at = lidar_addr, lidar_fail_at
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.beams = drone.spec["lidar"]["beams"]
        self.beam, self.beam_credit = 0, 0.0
        self.scan = np.zeros((self.beams, 3), "<f4")
        self.points = np.full((self.beams, 3), np.nan, np.float32)
        self.hit = None                       # first contact with a wall or furniture
        self.log = {k: [] for k in ("t", "qpos", "speed", "push")}
        self.scan_log = {"t": [], "points": []}
        self.range_m = drone.sensor_height

    @property
    def flight_time(self):
        return self.d.time - self.airborne_at if self.airborne_at is not None else -1.0

    def _forces(self, pwm):
        """Motor lag, thrust, reaction and spin-up torque, ground effect, drag, turbulence, pushes."""
        spec, d, dt = self.drone.spec, self.d, self.m.opt.timestep
        mot = spec["motor"]
        throttle = np.clip((np.asarray(pwm[:4], float) - 1000) / 1000, 0, 1)
        self.speed += (throttle - self.speed) * (1 - math.exp(-dt / mot["time_constant_s"]))
        e = mot["thrust_expo"]
        thrust = mot["max_thrust_n"] * ((1 - e) * self.speed + e * self.speed**2)
        # A rotor that speeds up twists the body the other way. With 10-inch propellers
        # this gives most of the quick yaw response.
        omega = mot["max_rpm"] * math.pi / 30 * np.sqrt(thrust / mot["max_thrust_n"])
        spin_up = mot["rotor_inertia_kgm2"] * (omega - self.omega) / dt
        self.omega = omega
        rot = d.xmat[self.body].reshape(3, 3)
        height = max(d.xpos[self.body][2] + self.drone.motor_z, self.drone.prop_r / 2)
        thrust = thrust / (1 - (self.drone.prop_r / (4 * height))**2)      # Cheeseman-Bennett

        rel = self.drone.motor_pos - self.drone.com
        force = np.array([0, 0, thrust.sum()])
        torque = np.array([(rel[:, 1] * thrust).sum(), -(rel[:, 0] * thrust).sum(),
                           -(self.drone.motor_dir
                             * (thrust * mot["torque_ratio_m"] + spin_up)).sum()])
        vel = rot.T @ d.qvel[:3]
        force = force - np.array(spec["aero"]["drag_n_per_ms"]) * vel
        world_force = rot @ force

        if self.airborne_at is not None:
            tau, sigma = 0.5, spec["aero"]["turbulence_n"]
            self.turbulence += (-self.turbulence * dt / tau
                                + sigma * math.sqrt(2 * dt / tau) * self.rng.normal(size=3))
            world_force += self.turbulence
        self.push[:] = 0
        for t0, fx, fy, duration in self.pushes:
            if 0 <= self.flight_time - t0 < duration:
                self.push += (fx, -fy, 0)
        d.qfrc_applied[:] = 0
        mujoco.mj_applyFT(self.m, d, world_force + self.push, rot @ torque,
                          d.xipos[self.body], self.body, d.qfrc_applied)

    def _ray(self, origin, direction):
        geom = np.zeros(1, np.int32)
        return mujoco.mj_ray(self.m, self.d, origin, direction, ENVIRONMENT, 1, self.body, geom)

    def _lidar(self):
        """The head turns while the drone moves, so a scan is smeared like a real one."""
        cfg = self.drone.spec["lidar"]
        self.beam_credit += cfg["rev_per_s"] * self.beams * self.m.opt.timestep
        origin = self.d.site_xpos[self.site_lidar]
        rot = self.d.site_xmat[self.site_lidar].reshape(3, 3)
        while self.beam_credit >= 1:
            self.beam_credit -= 1
            a = 2 * math.pi * self.beam / self.beams                  # clockwise from ahead
            direction = rot @ (math.cos(a), -math.sin(a), 0)
            r = self._ray(origin, direction)
            r = r * (1 + self.rng.normal(0, cfg["noise"])) if r >= 0 else -1
            ok = cfg["range_m"][0] <= r <= cfg["range_m"][1]
            self.scan[self.beam] = (47, math.degrees(a), r * 1000) if ok else (0, math.degrees(a), 0)
            self.points[self.beam] = origin + r * direction if ok else np.nan
            self.beam += 1
            if self.beam == self.beams:
                self.beam = 0
                dead = self.lidar_fail_at is not None and self.flight_time >= self.lidar_fail_at
                if not dead:
                    if self.lidar_addr:
                        self.sock.sendto(self.scan.tobytes(), self.lidar_addr)
                    self.scan_log["t"].append(self.d.time)
                    self.scan_log["points"].append(self.points.copy())

    def step(self, pwm):
        self._forces(pwm)
        mujoco.mj_step(self.m, self.d)
        if self.airborne_at is None and self.d.qpos[2] - self.start[2] > 0.3:
            self.airborne_at = self.d.time
        self._lidar()
        cfg = self.drone.spec["rangefinder"]
        if round(self.d.time * self.rate) % max(1, self.rate // 50) == 0:     # 50 Hz sensor
            down = -self.d.site_xmat[self.site_range].reshape(3, 3)[:, 2]
            r = self._ray(self.d.site_xpos[self.site_range], down)
            r = r if r >= 0 else cfg["range_m"][1] + 1
            self.range_m = max(cfg["range_m"][0], r + self.rng.normal(0, cfg["noise_m"]))
        if self.hit is None:
            for c in self.d.contact:
                if self.hull in c.geom and self.floor not in c.geom:
                    self.hit = {"t": round(self.flight_time, 1), "x": round(float(c.pos[0]), 2),
                                "y": round(float(-c.pos[1]), 2)}
                    break
        if len(self.log["t"]) <= self.d.time * RECORD_HZ:
            for k, v in (("t", self.d.time), ("qpos", self.d.qpos.copy()),
                         ("speed", self.speed.copy()), ("push", self.push.copy())):
                self.log[k].append(v)

    def reply(self):
        """State for ArduPilot. Height is that of the downward sensor above the floor."""
        d = self.d
        pos = (d.qpos[:3] - self.start) * FLIP
        pos[2] -= self.drone.sensor_height
        w, x, y, z = d.qpos[3], d.qpos[4], -d.qpos[5], -d.qpos[6]
        # "attitude" looks redundant, but Copter-4.7.0 only passes rng_1 on when it is
        # present: SIM_JSON.cpp tests bits 7-12 for the rangefinders, which are 10-15.
        euler = [math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
                 math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))),
                 math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))]
        return ("\n" + json.dumps({
            "timestamp": d.time,
            "imu": {"gyro": (d.sensor("gyro").data * FLIP).tolist(),
                    "accel_body": (d.sensor("accel").data * FLIP).tolist()},
            "position": pos.tolist(), "velocity": (d.qvel[:3] * FLIP).tolist(),
            "quaternion": [w, x, y, z], "attitude": euler, "rng_1": self.range_m}) + "\n").encode()

    def save(self, folder, names):
        np.savez_compressed(folder / "flight.npz", **{k: np.array(v) for k, v in self.log.items()},
                            scan_t=np.array(self.scan_log["t"]),
                            scan_points=np.array(self.scan_log["points"], np.float32),
                            airborne_at=-1.0 if self.airborne_at is None else self.airborne_at,
                            start=np.array(self.world.start), **names)


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--world", choices=WORLDS, default="furnished")
    p.add_argument("--start", type=float, nargs=3, metavar=("X", "Y", "YAW"))
    p.add_argument("--drone", choices=DRONES, default="speedybee_f405")
    p.add_argument("--port", type=int, default=9002)
    p.add_argument("--lidar-port", type=int)
    p.add_argument("--lidar-fail-at", type=float)
    p.add_argument("--push", type=float, nargs=4, action="append", default=[],
                   metavar=("T", "NORTH_N", "EAST_N", "SECONDS"))
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--view", action="store_true", help="open the live 3D window")
    p.add_argument("--out", type=Path, default=Path("."))
    args = p.parse_args()

    world = WORLDS[args.world]
    if args.start:
        import dataclasses
        world = dataclasses.replace(world, start=tuple(args.start))
    drone = Drone(args.drone)
    print(drone.describe(), flush=True)

    server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    server.bind(("127.0.0.1", args.port))
    server.settimeout(0.2)
    running = [True]
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: running.__setitem__(0, False))

    phys, viewer, props, last, next_draw = None, None, None, None, 0.0
    drawn_at = 0.0
    try:
        while running[0]:
            try:
                data, addr = server.recvfrom(256)
            except socket.timeout:
                continue
            magic, rate, frame = struct.unpack_from("<HHI", data)
            if magic != 18458:
                continue
            pwm = struct.unpack_from("<16H", data, 8)
            if phys is None:
                phys = Physics(world, drone, rate, args.seed, args.push,
                               ("127.0.0.1", args.lidar_port) if args.lidar_port else None,
                               args.lidar_fail_at)
                print(f"ArduPilot connected, {rate} steps per second", flush=True)
                if args.view:
                    import mujoco.viewer
                    # The window draws a copy with low walls, so that you can see inside.
                    seen = build(world, drone, wall_height=0.7)
                    seen_data = mujoco.MjData(seen)
                    seen_data.qpos[:] = phys.d.qpos
                    mujoco.mj_forward(seen, seen_data)
                    props = PropAnimator(seen, drone)
                    viewer = mujoco.viewer.launch_passive(seen, seen_data, show_left_ui=False,
                                                          show_right_ui=False)
                    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
                    viewer.cam.trackbodyid = phys.body
                    viewer.cam.distance, viewer.cam.elevation, viewer.cam.azimuth = 3.2, -42, 60
            if frame != last:                      # ArduPilot repeats a frame if unanswered
                last, hit_before = frame, phys.hit
                phys.step(pwm)
                if phys.hit and not hit_before:
                    (args.out / "contact.json").write_text(json.dumps(phys.hit))
                    print("CONTACT", phys.hit, flush=True)
            server.sendto(phys.reply(), addr)
            if viewer is not None and time.monotonic() >= next_draw:
                next_draw = time.monotonic() + 1 / 60
                if not viewer.is_running():
                    break
                with viewer.lock():
                    props.update(phys.d.time - drawn_at, phys.speed)
                    seen_data.qpos[:] = phys.d.qpos
                    mujoco.mj_forward(seen, seen_data)
                drawn_at = phys.d.time
                viewer.sync()
    finally:
        if viewer is not None:
            viewer.close()
        if phys is not None:
            phys.save(args.out, {"world": args.world, "drone": args.drone})


if __name__ == "__main__":
    main()
