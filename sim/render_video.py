#!/usr/bin/env python3
"""
render_video.py — Turn a recorded MuJoCo flight into a video.

The flight is not simulated again: every frame shows the recorded state, so any
number of camera angles and any quality can be made from one flight.

  python3 sim/render_video.py results/tour --camera chase
  python3 sim/render_video.py results/tour --camera overview --lidar --trail
  python3 sim/render_video.py results/hold --camera tripod --start 10 --end 25 --size 3840x2160
"""

import argparse
import dataclasses
import math
import os
import subprocess
import sys
import time
from pathlib import Path

if sys.platform == "linux":
    os.environ.setdefault("MUJOCO_GL", "egl")       # draws without opening a window
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from sim.mujoco_model import WALL_HEIGHT_M, Drone, PropAnimator, build  # noqa: E402
from sim.world import WORLDS  # noqa: E402

CAMERAS = ("chase", "overview", "top", "orbit", "tripod", "onboard")
FONTS = ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",)


class Flight:
    def __init__(self, folder):
        f = np.load(folder / "flight.npz")
        self.t = f["t"] - max(0.0, float(f["airborne_at"]))     # 0 = takeoff
        self.offset = max(0.0, float(f["airborne_at"]))
        self.qpos, self.speed, self.push = f["qpos"], f["speed"], f["push"]
        self.scan_t, self.scans = f["scan_t"] - self.offset, f["scan_points"]
        self.drone = Drone(str(f["drone"]))
        self.world = dataclasses.replace(WORLDS[str(f["world"])], start=tuple(f["start"]))

    def at(self, t):
        i = int(np.clip(np.searchsorted(self.t, t), 1, len(self.t) - 1))
        a = float(np.clip((t - self.t[i - 1]) / (self.t[i] - self.t[i - 1]), 0, 1))
        q = (1 - a) * self.qpos[i - 1] + a * self.qpos[i]
        q[3:7] /= np.linalg.norm(q[3:7])
        return q, (1 - a) * self.speed[i - 1] + a * self.speed[i], self.push[i]

    def latest_scan(self, t):
        i = np.searchsorted(self.scan_t, t) - 1
        if i < 0 or t - self.scan_t[i] > 0.4:
            return np.empty((0, 3))
        p = self.scans[i]
        return p[np.isfinite(p[:, 0])]


def heading(q):
    w, x, y, z = q[3:7]
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class Camera:
    """Smooth camera moves. The chase camera stays out of the walls."""

    def __init__(self, kind, model, data, flight, distance):
        self.kind, self.m, self.d = kind, model, data
        self.cam = mujoco.MjvCamera()
        self.scale = flight.drone.radius / 0.18
        self.distance = distance
        self.pos = self.yaw = self.reach = None
        w = flight.world._w
        lo, hi = w.reshape(-1, 2).min(0), w.reshape(-1, 2).max(0)
        self.centre = np.array([(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, 0.4])
        self.extent = hi - lo
        if kind == "onboard":
            self.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
            self.cam.fixedcamid = model.camera("onboard").id

    def update(self, q, t, dt, aspect):
        c, k = self.cam, 1 - math.exp(-dt / 0.35)
        if self.kind == "onboard":
            return c
        if self.kind in ("overview", "top"):
            wide = self.extent[0] > self.extent[1]      # long side across the picture
            across, deep = self.extent if wide else self.extent[::-1]
            need = max(across / aspect * 1.15, deep) + 1.9
            if self.kind == "top":
                c.lookat[:] = self.centre * (1, 1, 0)
                c.azimuth, c.elevation = (90 if wide else 0), -89.9
            else:
                c.lookat[:] = self.centre
                c.azimuth, c.elevation = (72 if wide else -18) + 6 * math.sin(t / 14), -52
            c.distance = self.distance or need / (2 * math.tan(math.radians(25)))
            return c
        yaw = heading(q)
        if self.pos is None:
            self.pos, self.yaw = q[:3].copy(), yaw
        if self.kind != "tripod":                      # a tripod never follows the drone
            self.pos += (q[:3] - self.pos) * (1 - math.exp(-dt / 0.12))
        self.yaw += math.remainder(yaw - self.yaw, 2 * math.pi) * k
        c.lookat[:] = self.pos + (0, 0, 0.04)
        want = self.distance or {"chase": 1.25, "orbit": 1.15, "tripod": 1.0}[self.kind] * self.scale
        if self.kind == "chase":
            c.azimuth, c.elevation = math.degrees(self.yaw) - 14, -24
        elif self.kind == "tripod":
            c.azimuth, c.elevation = 100, -12
        else:
            c.azimuth, c.elevation = 35 + 8 * t, -16
        az, el = math.radians(c.azimuth), math.radians(c.elevation)
        back = -np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
        geom = np.zeros(1, np.int32)
        r = mujoco.mj_ray(self.m, self.d, c.lookat, back, np.array([1, 0, 0, 0, 0, 0], np.uint8),
                          1, -1, geom)
        free = min(want, r - 0.10) if r >= 0 else want
        self.reach = free if self.reach is None else min(free, self.reach + (free - self.reach) * k)
        c.distance = max(self.reach, 0.35 * self.scale)
        return c


def add_line(scene, a, b, width, rgba, kind=mujoco.mjtGeom.mjGEOM_CAPSULE):
    if scene.ngeom >= scene.maxgeom:
        return
    g = scene.geoms[scene.ngeom]
    mujoco.mjv_initGeom(g, kind, np.zeros(3), np.zeros(3), np.zeros(9), np.float32(rgba))
    mujoco.mjv_connector(g, kind, width, np.float64(a), np.float64(b))
    g.emission = 0.6
    g.category = mujoco.mjtCatBit.mjCAT_DECOR          # overlays cast no shadow
    scene.ngeom += 1


def add_dot(scene, p, size, rgba):
    if scene.ngeom >= scene.maxgeom:
        return
    g = scene.geoms[scene.ngeom]
    mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.full(3, size), np.float64(p),
                        np.eye(3).ravel(), np.float32(rgba))
    g.emission = 0.9
    g.category = mujoco.mjtCatBit.mjCAT_DECOR          # overlays cast no shadow
    scene.ngeom += 1


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("run", type=Path, help="folder written by run_sim.py --out")
    p.add_argument("--camera", choices=CAMERAS, default="chase")
    p.add_argument("--distance", type=float, help="camera distance in metres")
    p.add_argument("--start", type=float, help="seconds after takeoff (default: just before)")
    p.add_argument("--end", type=float)
    p.add_argument("--size", default="1920x1080")
    p.add_argument("--fps", type=int, default=60)
    p.add_argument("--slow", type=float, default=1, help="2 = half speed")
    p.add_argument("--lidar", action="store_true", help="show LiDAR points and beams")
    p.add_argument("--trail", action="store_true", help="show the path flown so far")
    p.add_argument("--wall-height", type=float, help="lower walls to look inside "
                   "(default: 0.7 m for overview and top)")
    p.add_argument("--no-label", action="store_true", help="leave out the 'Simulation' label")
    p.add_argument("--still", type=float, metavar="T", help="save one PNG at this time instead")
    p.add_argument("-o", "--out", type=Path)
    args = p.parse_args()

    flight = Flight(args.run)
    w, h = (int(v) for v in args.size.split("x"))
    wall = args.wall_height or (0.7 if args.camera in ("overview", "top") else WALL_HEIGHT_M)
    model = build(flight.world, flight.drone, wall_height=wall, size=(w, h))
    data = mujoco.MjData(model)
    props = PropAnimator(model, flight.drone)
    camera = Camera(args.camera, model, data, flight, args.distance)
    renderer = mujoco.Renderer(model, h, w, max_geom=20000)
    path = flight.qpos[::12, :3]
    path_t = flight.t[::12]
    font = next((ImageFont.truetype(f, round(h / 45)) for f in FONTS if Path(f).exists()), None)

    def frame(t, dt):
        q, speed, push = flight.at(t)
        data.qpos[:] = q
        props.update(dt, speed)
        mujoco.mj_forward(model, data)
        cam = camera.update(q, t, dt, w / h)
        renderer.update_scene(data, cam)
        scene = renderer.scene
        far = args.camera in ("overview", "top")
        if args.trail:
            k = int(np.searchsorted(path_t, t))
            pts = [*path[max(0, k - 6000):k], q[:3]]
            for a, b in zip(pts, pts[1:]):
                if np.linalg.norm(b - a) > 1e-4:
                    add_line(scene, a, b, .014 if far else .005, (0.10, 0.45, 0.95, 0.9))
        if args.lidar:
            pts = flight.latest_scan(t)
            head = data.site("lidar").xpos
            for i, x in enumerate(pts):
                add_dot(scene, x, .022 if far else .010, (1.0, 0.15, 0.10, 1))
                if i % 6 == 0:
                    add_line(scene, head, x, .0025 if far else .0010, (1.0, 0.25, 0.15, 0.22))
        size = np.linalg.norm(push)
        if size > 0:                                   # arrow ends at the drone
            u, r = push / size, flight.drone.radius
            add_line(scene, q[:3] - u * (r + .08 * size + .05), q[:3] - u * r * .5, .022,
                     (1.0, 0.55, 0.0, 1), mujoco.mjtGeom.mjGEOM_ARROW)
        img = Image.fromarray(renderer.render())
        if not args.no_label and font:
            draw = ImageDraw.Draw(img, "RGBA")
            text = "Simulation: ArduPilot firmware + MuJoCo physics"
            box = draw.textbbox((0, 0), text, font=font)
            pad, x, y = h // 90, h // 36, h - h // 36 - box[3]
            draw.rectangle((x - pad, y - pad, x + box[2] + pad, y + box[3] + pad), (20, 24, 30, 170))
            draw.text((x, y), text, (255, 255, 255, 255), font=font)
        return img

    if args.still is not None:
        out = args.out or args.run / f"{args.camera}_{args.still:g}s.png"
        for t in np.arange(max(flight.t[0], args.still - 2), args.still, 1 / 30):   # settle camera
            q, _, _ = flight.at(t)
            data.qpos[:] = q
            mujoco.mj_forward(model, data)
            camera.update(q, t, 1 / 30, w / h)
        frame(args.still, 1 / 60).save(out)
        print(out)
        return

    t0 = max(flight.t[0], -1.5 if args.start is None else args.start)
    t1 = flight.t[-1] if args.end is None else min(args.end, flight.t[-1])
    n = int((t1 - t0) * args.fps * args.slow)
    if n < 1:
        sys.exit(f"Nothing to render: the flight covers {flight.t[0]:.0f} to {flight.t[-1]:.0f} s")
    out = args.out or args.run / f"{args.camera}.mp4"
    try:
        enc = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", f"{w}x{h}", "-r", str(args.fps), "-i", "-", "-c:v", "libx264", "-crf", "16",
             "-preset", "medium", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out)],
            stdin=subprocess.PIPE)
    except FileNotFoundError:
        sys.exit("ffmpeg not found: sudo apt install ffmpeg")
    dt, began = 1 / (args.fps * args.slow), time.monotonic()
    for i in range(n):
        enc.stdin.write(frame(t0 + i * dt, dt).tobytes())
        if i and i % (args.fps * 5) == 0:
            left = (time.monotonic() - began) / i * (n - i)
            print(f"{100 * i // n} %, about {left:.0f} s left", flush=True)
    enc.stdin.close()
    if enc.wait():
        sys.exit("ffmpeg failed")
    print(out)


if __name__ == "__main__":
    main()
