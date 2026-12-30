# MuJoCo simulation

A 3D simulation of the drone for Ubuntu 24.04. The **real ArduPilot firmware** (software-in-the-loop) and **this repository's own flight code** fly a drone whose physics run in [MuJoCo](https://mujoco.org).

```text
auto_navigate.py ─┐
dashboard ────────┤ MAVLink ── start_drone.py ── ArduCopter SITL ── motor PWM ──► MuJoCo
                  │                  ▲                 ▲                            │
                  │                  └── LiDAR scans ──┼────────────────────────────┤
                  └                                    └── IMU, pose, rangefinder ──┘
```

## Install (once)

```bash
bash scripts/setup_mujoco_ubuntu24.sh
```

It installs system packages, a Python environment in `.venv` and ArduCopter 4.7.0 in `~/ardupilot`.

## Fly

```bash
source .venv/bin/activate
```

| Shot | Command |
|---|---|
| Autonomous tour, live window | `python sim/run_sim.py --physics mujoco --world two_rooms --runtime 90 --view --out results/tour` |
| Same, with the web dashboard | add `--dashboard`, then open http://localhost:8765 |
| Position hold with two pushes | `python sim/run_sim.py --physics mujoco --drone cube_orange --world room --mission hold --runtime 30 --push 12 4 0 1 --push 22 0 -4 1 --out results/hold` |
| LiDAR failure: hover, then land | `python sim/run_sim.py --physics mujoco --lidar-fail-at 20 --out results/lidar_fail` |

`--push T NORTH EAST SECONDS` pushes with a force in newtons, `T` seconds after takeoff. In the live window: drag to orbit, right-drag to move, scroll to zoom.

## Make video

Each flight is recorded in `flight.npz`, so one flight gives any number of camera angles:

```bash
python sim/render_video.py results/tour --camera chase
python sim/render_video.py results/tour --camera overview --lidar --trail
python sim/render_video.py results/hold --camera tripod --start 10 --end 25 --size 3840x2160
```

Cameras: `chase`, `overview`, `top`, `orbit`, `tripod` (does not follow, best for the push), `onboard`. Options: `--lidar`, `--trail`, `--slow 2`, `--fps`, `--still T` (one PNG). Videos carry a "Simulation" label; `--no-label` removes it, in which case label the shot yourself.

## Match it to the real drone

Edit [`sim/drones/speedybee_f405.toml`](../sim/drones/speedybee_f405.toml) or [`cube_orange.toml`](../sim/drones/cube_orange.toml). Values marked **ASSUMED** are typical figures, not measurements of these drones. In order of importance:

1. Total mass with battery (kitchen scale)
2. Motor-to-motor distance and propeller size
3. Motor model and battery, for maximum thrust
4. The real gains (`ATC_*`), if they were tuned; the simulation uses ArduPilot's defaults

Mass, centre of gravity and inertia are calculated from the parts list.

### Fly your own CAD model

1. In Fusion 360, right-click the component and choose **Save As Mesh**: STL (binary), unit millimetre. Hide screws and electronics first; the limit is 200,000 triangles per file.
2. Put the file in `sim/drones/cad/`.
3. Remove the `#` in front of the `[[cad]]` block at the end of the drone's `.toml` file.
4. Check it: `python sim/show_drone.py speedybee_f405` makes a picture with four views and prints the size. Correct `rotate_deg` until the front faces forward and the top faces up.
5. For the video: `python sim/show_drone.py speedybee_f405 --turntable`

The CAD model changes the look only. Mass comes from the parts list, and collisions use a cylinder around the propellers.

## What is modelled

| Modelled | Not modelled |
|---|---|
| Rigid body from the parts list; contacts with walls, floor and furniture | Airflow near walls and ceiling |
| Motor lag, thrust curve, reaction torque, propeller spin-up torque, ground effect, drag | Battery voltage sag |
| Small random airflow | Propeller vibration |
| LiDAR: 360 beams at 8 Hz, noise, tilts and moves with the drone during a scan | Glass, mirrors and dark surfaces |
| Downward range beam with noise | Floor texture: optical flow is computed by ArduPilot from the true motion, plus noise |
| | Raspberry Pi load, sensor wiring, the 1 MB custom firmware build |

Furniture is taller than the flight height on purpose: a 2D LiDAR flying at 1 m looks straight over a normal table.

## Results

Five 60 s flights per floor plan from varied starts, custom-frame model with 10-inch propellers (`python sim/evaluate.py --physics mujoco --jobs 3`):

| World | Flights without a crash | Reached the far end | Closest approach | Mean distance flown | Height error (RMS) |
|---|---|---|---|---|---|
| Empty room | 5 / 5 | - | 0.47 m | 17.0 m | 8 cm |
| Furnished room | 5 / 5 | - | 0.47 m | 15.9 m | 8 cm |
| L-shaped corridor | 5 / 5 | 5 / 5 | 0.44 m | 17.4 m | 8 cm |
| Two rooms | 5 / 5 | 5 / 5 | 0.47 m | 16.7 m | 8 cm |

Position hold, S500 model: hover wander of about 2 cm (1 sigma) and about 60 cm of movement after a 4 N push lasting 1 s, then back to its place in a few seconds. These are simulated numbers for assumed hardware, **not measurements of the real drone**.

## Problems

| Symptom | Fix |
|---|---|
| Live window does not open under Wayland | Log in with "Ubuntu on Xorg", or leave out `--view` and render video afterwards |
| `render_video.py` reports an EGL error | Install the graphics driver, or use `MUJOCO_GL=osmesa python sim/render_video.py ...` (slow) |
| "address already in use" | Another simulation is running: stop it, or add `--instance 1` |
| Anything else | Read the `.log` files in the `--out` folder |
