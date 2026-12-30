#!/usr/bin/env python3
"""
show_drone.py — Look at one airframe: checks the spec and the CAD placement, and
makes a turntable clip for the video.

  python3 sim/show_drone.py speedybee_f405                 # four views in one PNG
  python3 sim/show_drone.py speedybee_f405 --turntable     # 12 s rotating MP4
"""

import argparse
import math
import os
import subprocess
import sys
from pathlib import Path

if sys.platform == "linux":
    os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco
import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from sim.mujoco_model import DRONES, Drone, build, load_cad  # noqa: E402
from sim.world import World  # noqa: E402

STUDIO = World("studio", "Open floor", [(-9, -9, 9, -9), (9, -9, 9, 9), (9, 9, -9, 9), (-9, 9, -9, -9)],
               (0, 0, 0))


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("drone", choices=DRONES)
    p.add_argument("--turntable", action="store_true")
    p.add_argument("--seconds", type=float, default=12)
    p.add_argument("--size", default="1920x1080")
    p.add_argument("--fps", type=int, default=60)
    p.add_argument("-o", "--out", type=Path)
    args = p.parse_args()

    drone = Drone(args.drone)
    print(drone.describe())
    print(f"Centre of gravity {np.round(drone.com * 1000, 1)} mm from the frame centre")
    cad = load_cad(drone.spec)
    for c, (tri, _) in zip(drone.spec.get("cad", []), cad):
        pts = tri.reshape(-1, 3) * 1000
        print(f"CAD {c['file']}: {len(tri)} triangles, x {pts[:, 0].min():.0f}..{pts[:, 0].max():.0f}, "
              f"y {pts[:, 1].min():.0f}..{pts[:, 1].max():.0f}, z {pts[:, 2].min():.0f}..{pts[:, 2].max():.0f} mm")
    if cad:
        k = drone.arm / math.sqrt(2) * 1000
        print(f"The motors are drawn at x, y = ±{k:.0f} mm. If the CAD arms end elsewhere, correct "
              "motor_to_motor_mm, rotate_deg or offset_mm.")

    w, h = (int(v) for v in args.size.split("x"))
    model = build(STUDIO, drone, wall_height=0.002, size=(w, h))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    renderer = mujoco.Renderer(model, h, w)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = 0, 0, data.qpos[2] + (drone.lidar_z + drone.ground_z) / 3
    cam.distance = drone.radius * 2.5

    def shot(azimuth, elevation):
        cam.azimuth, cam.elevation = azimuth, elevation
        renderer.update_scene(data, cam)
        return renderer.render()

    if not args.turntable:
        out = args.out or Path(f"{args.drone}.png")
        views = [Image.fromarray(shot(*v)).resize((w // 2, h // 2))
                 for v in ((140, -20), (180, -4), (90, -4), (0, -89.9))]     # 3/4, front, side, top
        sheet = Image.new("RGB", (w, h))
        for i, v in enumerate(views):
            sheet.paste(v, (i % 2 * (w // 2), i // 2 * (h // 2)))
        sheet.save(out)
    else:
        out = args.out or Path(f"{args.drone}_turntable.mp4")
        enc = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s",
             f"{w}x{h}", "-r", str(args.fps), "-i", "-", "-c:v", "libx264", "-crf", "16",
             "-pix_fmt", "yuv420p", str(out)], stdin=subprocess.PIPE)
        n = int(args.seconds * args.fps)
        for i in range(n):
            enc.stdin.write(shot(140 + 360 * i / n, -18).tobytes())
        enc.stdin.close()
        if enc.wait():
            sys.exit("ffmpeg failed")
    print(out)


if __name__ == "__main__":
    main()
