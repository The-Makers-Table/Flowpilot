"""
mujoco_model.py — Builds the MuJoCo scene: a drone from sim/drones/*.toml inside
a floor plan from sim/world.py.

MuJoCo axes: X forward/north, Y left/west, Z up.  ArduPilot axes: X north, Y east,
Z down.  Converting between them only flips the signs of Y and Z.

Geom groups: 0 = what the LiDAR sees and the drone can hit, 1 = decoration,
2 = drone (visible), 3 = drone (collision shape, hidden).
"""

import io
import math
import tomllib
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

DRONE_DIR = Path(__file__).resolve().parent / "drones"
DRONES = sorted(p.stem for p in DRONE_DIR.glob("*.toml"))
WALL_THICKNESS_M = 0.10
WALL_HEIGHT_M = 2.4
# ArduPilot quad X motor order: (x sign, y sign, spin seen from above: +1 = CCW)
MOTORS = [(1, -1, 1), (-1, 1, 1), (1, 1, -1), (-1, -1, -1)]


class Drone:
    """Airframe data with mass, centre of gravity and inertia worked out."""

    def __init__(self, name):
        with open(DRONE_DIR / f"{name}.toml", "rb") as f:
            self.spec = s = tomllib.load(f)
        self.arm = s["airframe"]["motor_to_motor_mm"] / 2000
        self.prop_r = s["airframe"]["prop_diameter_in"] * 0.0254 / 2
        self.radius = self.arm + self.prop_r
        self.sensor_height = s["airframe"]["sensor_height_mm"] / 1000
        k = self.arm / math.sqrt(2)
        self.motor_z = 0.022
        self.motor_pos = np.array([(sx * k, sy * k, self.motor_z) for sx, sy, _ in MOTORS])
        self.motor_dir = np.array([m[2] for m in MOTORS])

        blobs = []                                   # (mass, position, box size)
        for p in s["part"]:
            m = p["mass_g"] / 1000
            if p.get("at_motors"):
                blobs += [(m / 4, pos, np.full(3, 0.025)) for pos in self.motor_pos]
            else:
                blobs.append((m, np.array(p["pos_mm"]) / 1000, np.array(p["size_mm"]) / 1000))
        self.mass = sum(b[0] for b in blobs)
        self.com = sum(m * p for m, p, _ in blobs) / self.mass
        inertia = np.zeros((3, 3))
        for m, p, size in blobs:
            d = p - self.com
            inertia += m * (d @ d * np.eye(3) - np.outer(d, d))
            inertia += np.diag(m / 12 * (np.sum(size**2) - size**2))
        self.inertia = inertia
        battery = next(p for p in s["part"] if "battery" in p["name"])
        self.battery_size = np.array(battery["size_mm"]) / 1000
        self.battery_pos = np.array(battery["pos_mm"]) / 1000
        self.sensor_z = self.battery_pos[2] - self.battery_size[2] / 2 - 0.004
        self.sensor_x = self.battery_size[0] / 2 + 0.018
        self.ground_z = self.sensor_z - self.sensor_height       # bottom of the legs
        self.lidar_z = s["lidar"]["height_mm"] / 1000

    def describe(self):
        tw = 4 * self.spec["motor"]["max_thrust_n"] / (self.mass * 9.81)
        return (f"{self.spec['name']}: {self.mass * 1000:.0f} g, "
                f"{self.radius * 2000:.0f} mm across, thrust-to-weight {tw:.1f}")


def load_mesh(path):
    """Triangles (n, 3, 3) from an STL or OBJ file, in the file's own units."""
    raw = Path(path).read_bytes()
    if Path(path).suffix.lower() == ".obj":
        verts, faces = [], []
        for line in raw.decode(errors="replace").splitlines():
            w = line.split()
            if w and w[0] == "v":
                verts.append([float(v) for v in w[1:4]])
            elif w and w[0] == "f":
                i = [int(v.split("/")[0]) for v in w[1:]]
                i = [k - 1 if k > 0 else len(verts) + k for k in i]
                faces += [(i[0], i[k], i[k + 1]) for k in range(1, len(i) - 1)]
        return np.array(verts)[np.array(faces)]
    n = int.from_bytes(raw[80:84], "little") if len(raw) >= 84 else -1
    if len(raw) == 84 + 50 * n:                              # binary STL
        rec = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
        return np.frombuffer(raw, rec, offset=84)["v"].astype(float)
    v = [w.split()[1:4] for w in raw.decode(errors="replace").splitlines()
         if w.split()[:1] == ["vertex"]]
    if not v:
        raise ValueError(f"{path} is not an STL or OBJ mesh. Export it from Fusion 360 with "
                         "Save As Mesh (a STEP or F3D file does not work here).")
    return np.array(v, float).reshape(-1, 3, 3)


def _stl(tri):
    rec = np.zeros(len(tri), [("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    rec["v"] = tri
    return bytes(80) + len(tri).to_bytes(4, "little") + rec.tobytes()


def load_cad(spec):
    """All [[cad]] bodies, placed in the drone's axes in metres: [(triangles, color)]."""
    bodies = [(c, load_mesh(DRONE_DIR / c["file"])) for c in spec.get("cad", [])]
    if not bodies:
        return []
    out = []
    for c, tri in bodies:
        if len(tri) > 200_000:
            raise ValueError(f"{c['file']} has {len(tri)} triangles, MuJoCo allows 200000. "
                             "Export it again with a lower refinement.")
        x, y, z = np.radians(c.get("rotate_deg", (0, 0, 0)))
        rx = np.array([[1, 0, 0], [0, math.cos(x), -math.sin(x)], [0, math.sin(x), math.cos(x)]])
        ry = np.array([[math.cos(y), 0, math.sin(y)], [0, 1, 0], [-math.sin(y), 0, math.cos(y)]])
        rz = np.array([[math.cos(z), -math.sin(z), 0], [math.sin(z), math.cos(z), 0], [0, 0, 1]])
        out.append(tri @ (rz @ ry @ rx).T * c.get("unit_mm", 1) / 1000)
    # Bodies exported from one design share its origin, so centre them together.
    every = np.concatenate([t.reshape(-1, 3) for t in out])
    centre = (every.min(0) + every.max(0)) / 2
    return [(t - centre + np.array(c.get("offset_mm", (0, 0, 0))) / 1000,
             c.get("color", (0.15, 0.16, 0.18))) for (c, _), t in zip(bodies, out)]


def _png(rgb):
    buf = io.BytesIO()
    Image.fromarray(np.clip(rgb, 0, 255).astype(np.uint8)).save(buf, "PNG")
    return buf.getvalue()


def _textures():
    """Wooden floor and painted wall, generated so that no image files are needed."""
    rng = np.random.default_rng(3)
    n, plank = 1024, 128
    floor = np.zeros((n, n, 3))
    grain = rng.normal(0, 1, (n, 32)).repeat(32, axis=1)
    grain = (grain + np.roll(grain, 1, 0) + np.roll(grain, 2, 0)) / 3
    for i, r in enumerate(range(0, n, plank)):
        cut = rng.integers(200, 800)
        for a, b in ((0, cut), (cut, n)):
            floor[r:r + plank, a:b] = np.array([176, 137, 98]) * rng.uniform(0.86, 1.08)
        floor[r:r + 3] *= 0.62
        floor[r:r + plank, cut:cut + 3] *= 0.62
    floor += grain[..., None] * 7 + rng.normal(0, 3, (n, n, 1))
    wall = np.full((256, 256, 3), [226, 228, 226]) + rng.normal(0, 2.5, (256, 256, 1))
    return {"floor.png": _png(floor), "wall.png": _png(wall)}


def _geom(kind, pos, size, rgba=None, group=2, **kw):
    a = {"type": kind, "pos": pos, "size": size, "rgba": rgba, "group": group, **kw}
    if group != 0 and group != 3:
        a.update(contype=0, conaffinity=0)
    a["mass"] = 0            # the drone's mass and inertia come from its spec file only
    out = []
    for k, v in a.items():
        if v is None:
            continue
        if not isinstance(v, (str, int, float)):
            v = " ".join(f"{x:.5g}" for x in v)
        out.append(f'{k}="{v}"')
    return f"<geom {' '.join(out)}/>"


def _drone_xml(d, start):
    dark, carbon = (0.10, 0.10, 0.11, 1), (0.16, 0.17, 0.18, 1)
    metal, gold = (0.72, 0.73, 0.75, 1), (0.85, 0.65, 0.25, 1)
    x, y, yaw = start
    half = math.radians(-yaw) / 2
    ix = d.inertia
    g = []
    cad = d.spec.get("cad", [])
    hidden = {p for c in cad for p in c.get("replaces", [])}
    s500 = d.spec["airframe"].get("style") == "s500"
    # --- collision: legs and one cylinder that covers the propellers
    k = d.arm / math.sqrt(2)
    feet = [(sx * .11, sy * .145) if s500 else (sx * k * .8, sy * k * .8) for sx, sy, _ in MOTORS]
    for fx, fy in feet:
        g.append(_geom("sphere", (fx, fy, d.ground_z + .005), [.005], group=3,
                       friction="0.9 0.02 0.001"))

    def tube(a, b, size, color):
        ends = " ".join(f"{v:.4f}" for v in (*a, *b))
        c = " ".join(map(str, color))
        g.append(f'<geom type="capsule" fromto="{ends}" size="{size}" rgba="{c}" group="2" '
                 'contype="0" conaffinity="0" mass="0"/>')

    if "legs" not in hidden and s500:                # two T-shaped tubes with foam ends
        for sy in (-1, 1):
            zf = d.ground_z + .009
            tube((0, sy * .055, -.012), (0, sy * .145, zf), .008, dark)
            tube((-.13, sy * .145, zf), (.13, sy * .145, zf), .006, dark)
            for sx in (-1, 1):
                tube((sx * .125, sy * .145, zf), (sx * .085, sy * .145, zf), .009, (.2, .2, .22, 1))
    elif "legs" not in hidden:
        for fx, fy in feet:
            tube((fx * .775, fy * .775, 0), (fx, fy, d.ground_z + .005), .004, (.13, .13, .14, 1))
    g.append(_geom("cylinder", (0, 0, d.motor_z + .008), (d.radius, .012), group=3, name="hull"))
    # --- frame
    if "frame" in hidden:
        pass
    elif s500:
        for z in (0, .026):
            g.append(_geom("cylinder", (0, 0, z), (.075, .001), dark))
        for sx, sy, _ in MOTORS:                     # arm colours show the front
            c = (0.80, 0.10, 0.08, 1) if sx > 0 else (0.90, 0.90, 0.90, 1)
            u, a = np.array([sx, sy]) / math.sqrt(2), 45 * sx * sy
            g.append(_geom("box", (*(u * (d.arm + .05) / 2), .006), (d.arm / 2 - .02, .012, .006),
                           c, euler=(0, 0, a)))
            g.append(_geom("cylinder", (*(u * d.arm), .004), (.021, .005), c))
    else:
        g.append(_geom("box", (0, 0, 0), (.055, .026, .0015), carbon))
        g.append(_geom("box", (0, 0, .024), (.052, .024, .001), carbon))
        for a in (45, 135):
            g.append(_geom("box", (0, 0, -.003), (d.arm, .0085, .0025), carbon, euler=(0, 0, a)))
    pi_z = .062 if d.spec["flight_controller"] == "cube" else .034
    # --- flight controller
    if "electronics" not in hidden:
        if d.spec["flight_controller"] == "cube":
            g.append(_geom("box", (0, 0, .030), (.047, .022, .006), dark))
            g.append(_geom("box", (.005, 0, .045), (.019, .019, .011), (0.95, 0.38, 0.05, 1)))
        else:
            g.append(_geom("box", (0, 0, .007), (.016, .016, .001), (0.10, 0.12, 0.30, 1)))
            g.append(_geom("box", (0, 0, .015), (.016, .016, .001), (0.10, 0.12, 0.30, 1)))
            g.append(_geom("box", (0, 0, .0165), (.004, .004, .001), dark))
            g.append(_geom("box", (.017, 0, .010), (.003, .008, .004), gold))
        # --- Raspberry Pi: board, cooler, USB/Ethernet ports, GPIO header
        g.append(_geom("box", (0, 0, pi_z), (.0425, .028, .0008), (0.05, 0.42, 0.20, 1)))
        g.append(_geom("box", (.006, 0, pi_z + .006), (.021, .019, .005), metal))
        for yy in (-.018, .0, .018):
            g.append(_geom("box", (-.036, yy, pi_z + .0085), (.009, .0068, .0075), metal))
        g.append(_geom("box", (.008, .0245, pi_z + .005), (.0255, .0025, .004), dark))
    # --- RPLidar A1: base plate, motor, rotating head (body "lidar_head")
    if "lidar" not in hidden:
        base = d.lidar_z - .034
        for sx in (-1, 1):
            for sy in (-1, 1):
                g.append(f'<geom type="cylinder" fromto="{sx*.033:.3f} {sy*.026:.3f} {pi_z-.012:.3f} '
                         f'{sx*.033:.3f} {sy*.026:.3f} {base:.3f}" size="0.0022" rgba="0.75 0.6 0.3 1" '
                         'group="2" contype="0" conaffinity="0" mass="0"/>')
        g.append(_geom("box", (0, 0, base), (.048, .035, .003), dark))
        g.append(_geom("cylinder", (-.036, 0, base + .010), (.012, .010), metal))
        g.append(_geom("cylinder", (.012, 0, base + .009), (.034, .008), dark))
    head = "" if "lidar" in hidden else (
        _geom("cylinder", (0, 0, 0), (.035, .012), (0.07, 0.07, 0.08, 1))
            + _geom("box", (.031, .010, 0), (.006, .006, .007), (0.55, 0.05, 0.05, 1))
            + _geom("box", (.031, -.010, 0), (.006, .006, .007), (0.25, 0.25, 0.30, 1)))
    # --- battery, straps, downward MTF-01P
    if "battery" not in hidden:
        g.append(_geom("box", d.battery_pos, d.battery_size / 2, (0.12, 0.22, 0.55, 1)))
        g.append(_geom("box", d.battery_pos, (.008, d.battery_size[1] / 2 + .001,
                                              d.battery_size[2] / 2 + .001), (0.8, 0.1, 0.1, 1)))
        s = (d.sensor_x, 0, d.sensor_z + .006)
        g.append(_geom("box", s, (.010, .010, .005), (0.08, 0.30, 0.16, 1)))
        for yy in (-.004, .004):
            g.append(_geom("cylinder", (s[0], yy, d.sensor_z), (.003, .002), dark))
    for n, c in enumerate(cad):
        rgba = (*c.get("color", (0.15, 0.16, 0.18)), 1)
        g.append(_geom("mesh", (0, 0, 0), (0, 0, 0), rgba, mesh=f"cad{n}"))
    # --- motors and propellers
    props = ""
    for i, ((mx, my, mz), spin) in enumerate(zip(d.motor_pos, d.motor_dir)):
        if "motors" not in hidden:
            g.append(_geom("cylinder", (mx, my, .009), (min(.014, d.prop_r * .22), .010), metal))
            g.append(_geom("cylinder", (mx, my, .021), (.0035, .006), gold))
        c = (0.95, 0.45, 0.10, 1) if mx > 0 else (0.75, 0.78, 0.80, 1)   # orange = front
        blades = "".join(
            _geom("box", (d.prop_r * .52 * math.cos(a), d.prop_r * .52 * math.sin(a), 0),
                  (d.prop_r * .48, d.prop_r * .085, .0008), c,
                  euler=(10 * spin, 0, math.degrees(a)), name=f"blade{i}_{j}")
            for j, a in enumerate(np.arange(d.spec["airframe"]["prop_blades"])
                                  * 2 * math.pi / d.spec["airframe"]["prop_blades"]))
        disc = _geom("cylinder", (0, 0, 0), (d.prop_r, .0006), (*c[:3], 0), name=f"disc{i}")
        if "props" in hidden:                        # still there, but invisible
            blades, disc = blades.replace('group="2"', 'group="4"'), disc.replace('group="2"', 'group="4"')
        props += (f'<body name="prop{i}" pos="{mx:.5f} {my:.5f} {mz + .006:.5f}">'
                  f'{blades}{disc}</body>')
    return f"""
    <body name="drone" pos="{x} {-y} {-d.ground_z:.5f}" quat="{math.cos(half):.8f} 0 0 {math.sin(half):.8f}">
      <freejoint name="drone"/>
      <inertial pos="{d.com[0]:.6f} {d.com[1]:.6f} {d.com[2]:.6f}" mass="{d.mass:.5f}"
        fullinertia="{ix[0,0]:.4e} {ix[1,1]:.4e} {ix[2,2]:.4e} {ix[0,1]:.4e} {ix[0,2]:.4e} {ix[1,2]:.4e}"/>
      <site name="imu" group="4"/>
      <site name="lidar" pos="0.012 0 {d.lidar_z:.4f}" group="4"/>
      <site name="rangefinder" pos="{d.sensor_x:.4f} 0 {d.sensor_z:.4f}" group="4"/>
      <camera name="onboard" pos="{d.arm * .75:.4f} 0 {d.lidar_z + .03:.4f}" xyaxes="0 -1 0 0.17 0 1" fovy="75"/>
      {"".join(g)}
      <body name="lidar_head" pos="0.012 0 {d.lidar_z:.4f}">{head}</body>
      {props}
    </body>"""


def _world_xml(world, wall_height):
    t, h, out = WALL_THICKNESS_M, wall_height, []
    eight = np.arange(8) * math.pi / 4 + 0.1

    def outside(x, y):
        return not np.all(np.isfinite(world.raycast(x, y, eight)))

    for x1, y1, x2, y2 in world.segments:
        a, b = np.array([x1, y1], float), np.array([x2, y2], float)
        u = (b - a) / np.linalg.norm(b - a)
        n, mid = np.array([-u[1], u[0]]), (a + b) / 2
        # Outer walls grow outwards so that the room keeps its exact size.
        shift = np.zeros(2)
        for side in (1, -1):
            if outside(*(mid + side * 0.01 * n)):
                shift = side * n * t / 2
                break
        if shift.any():                              # close the outer corners
            a = a - u * t if outside(*(a + shift - u * t / 2)) else a
            b = b + u * t if outside(*(b + shift + u * t / 2)) else b
        c, half = (a + b) / 2 + shift, np.linalg.norm(b - a) / 2
        yaw = math.degrees(math.atan2(-u[1], u[0]))
        out.append(_geom("box", (c[0], -c[1], h / 2), (half, t / 2, h / 2), group=0,
                         euler=(0, 0, yaw), material="wall"))
        out.append(_geom("box", (c[0], -c[1], .04), (half, t / 2 + .008, .04),
                         (0.93, 0.93, 0.92, 1), group=1, euler=(0, 0, yaw)))
    for x1, y1, x2, y2, fh, kind in world.furniture:
        fh = min(fh, h + 0.05) if h < 2 else fh
        c, half = ((x1 + x2) / 2, -(y1 + y2) / 2), ((x2 - x1) / 2, (y2 - y1) / 2)
        body = (0.36, 0.47, 0.56, 1) if kind == "cupboard" else (0.62, 0.44, 0.27, 1)
        trim = (0.24, 0.32, 0.39, 1) if kind == "cupboard" else (0.45, 0.30, 0.18, 1)
        out.append(_geom("box", (*c, fh / 2), (*half, fh / 2), body, group=0))
        if kind == "cupboard":                       # door gap and handles
            front = c[1] + half[1]
            out.append(_geom("box", (c[0], front, fh / 2), (.004, .003, fh / 2 - .03), trim, 1))
            for s in (-.04, .04):
                out.append(_geom("box", (c[0] + s, front + .008, fh / 2), (.006, .008, .07),
                                 (0.8, 0.8, 0.8, 1), 1))
        else:                                        # shelves with books on both long sides
            rng = np.random.default_rng(1)
            for side in (-1, 1):
                yy = c[1] + side * half[1]
                for z in np.arange(.06, fh - .3, .38):
                    out.append(_geom("box", (c[0], yy, z + .17), (half[0] - .03, .002, .16), trim, 1))
                    px = c[0] - half[0] + .05
                    while px < c[0] + half[0] - .1:
                        w, bh = rng.uniform(.012, .028), rng.uniform(.09, .14)
                        col = (*rng.uniform(.25, .85, 3), 1)
                        if rng.random() > .2:
                            out.append(_geom("box", (px + w, yy, z + .01 + bh), (w, .006, bh), col, 1))
                        px += 2 * w + .003
    return "\n".join(out)


def build(world, drone, wall_height=WALL_HEIGHT_M, timestep=1 / 1200, size=(3840, 2160)):
    """Compile the scene. A low wall_height is for filming only."""
    (x1, y1), (x2, y2) = world._w[:, :2].min(0), world._w[:, :2].max(0)
    x2, y2 = max(x2, world._w[:, 2].max()), max(y2, world._w[:, 3].max())
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    hx, hy = (x2 - x1) / 2 + 1.5, (y2 - y1) / 2 + 1.5
    cad = load_cad(drone.spec)
    files = {f"cad{n}.stl": _stl(tri) for n, (tri, _) in enumerate(cad)}
    xml = f"""
<mujoco model="flowpilot">
  <option timestep="{timestep}" integrator="implicitfast"/>
  <compiler angle="degree" autolimits="true"/>
  <statistic center="{cx} {-cy} 1" extent="4"/>
  <visual>
    <global offwidth="{size[0]}" offheight="{size[1]}" fovy="50"/>
    <quality shadowsize="8192" offsamples="4"/>
    <headlight ambient="0.38 0.38 0.40" diffuse="0.25 0.25 0.25" specular="0 0 0"/>
    <map znear="0.005" zfar="15" shadowclip="1.5"/>
    <rgba haze="0.75 0.79 0.84 1"/>
  </visual>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.80 0.84 0.89" rgb2="0.50 0.56 0.64" width="256" height="1536"/>
    <texture name="floor" type="2d" file="floor.png"/>
    <texture name="wall" type="2d" file="wall.png"/>
    <material name="floor" texture="floor" texrepeat="0.8 0.8" texuniform="true" reflectance="0.05"/>
    <material name="wall" texture="wall" specular="0.05" shininess="0.05"/>
    {"".join(f'<mesh name="cad{n}" file="cad{n}.stl" inertia="shell"/>' for n in range(len(cad)))}
  </asset>
  <worldbody>
    <light pos="{cx - 1} {-cy + 1} 5.5" dir="0.15 -0.15 -1" diffuse="0.55 0.54 0.50" specular="0.2 0.2 0.2" cutoff="75" exponent="1" attenuation="1 0 0"/>
    <light pos="{cx + 2} {-cy - 1} 5" dir="-0.3 0.2 -1" diffuse="0.18 0.19 0.22" castshadow="false"/>
    <geom name="floor" type="plane" pos="{cx} {-cy} 0" size="{hx} {hy} 0.1" material="floor" friction="0.9 0.02 0.001"/>
    {_world_xml(world, wall_height)}
    {_drone_xml(drone, world.start)}
  </worldbody>
  <sensor>
    <accelerometer name="accel" site="imu"/>
    <gyro name="gyro" site="imu"/>
    <velocimeter name="velocity" site="imu"/>
  </sensor>
</mujoco>"""
    return mujoco.MjModel.from_xml_string(xml, _textures() | files)


class PropAnimator:
    """Visual only: turns the propellers and LiDAR head, and fades fast props to a disc."""

    def __init__(self, model, drone):
        def gid(n):
            return mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, n)
        self.m, self.d = model, drone
        self.props = [model.body(f"prop{i}").id for i in range(4)]
        self.head = model.body("lidar_head").id
        self.discs = [gid(f"disc{i}") for i in range(4)]
        self.blades = [[gid(f"blade{i}_{j}") for j in range(drone.spec["airframe"]["prop_blades"])]
                       for i in range(4)]
        self.angle, self.head_angle = np.zeros(4), 0.0

    def update(self, dt, speed):
        """speed: rotor speed of each motor, 0 to 1."""
        # Drawn slower than reality: real props only look like flicker on video.
        self.angle += self.d.motor_dir * np.minimum(speed * 160, 55) * dt
        self.head_angle -= self.d.spec["lidar"]["rev_per_s"] * 2 * math.pi * dt
        for i in range(4):
            self.m.body_quat[self.props[i]] = _yaw_quat(self.angle[i])
            fast = float(np.clip((speed[i] - .05) / .15, 0, 1))
            self.m.geom_rgba[self.discs[i], 3] = .22 * fast
            for b in self.blades[i]:
                self.m.geom_rgba[b, 3] = 1 - .55 * fast
        self.m.body_quat[self.head] = _yaw_quat(self.head_angle)


def _yaw_quat(a):
    return math.cos(a / 2), 0, 0, math.sin(a / 2)
