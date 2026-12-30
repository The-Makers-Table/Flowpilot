"""MuJoCo physics checks. Skipped when MuJoCo is not installed."""

import math

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
from sim.mujoco_model import DRONES, Drone, _stl, load_cad, load_mesh  # noqa: E402
from sim.mujoco_sim import Physics  # noqa: E402
from sim.world import WORLDS  # noqa: E402

RATE = 1200


def hover_pwm(drone):
    mot, need = drone.spec["motor"], drone.mass * 9.81 / 4 / drone.spec["motor"]["max_thrust_n"]
    e = mot["thrust_expo"]
    u = (-(1 - e) + math.sqrt((1 - e) ** 2 + 4 * e * need)) / (2 * e)
    return [1000 + 1000 * u] * 4 + [0] * 12


@pytest.fixture(params=DRONES)
def phys(request):
    return Physics(WORLDS["furnished"], Drone(request.param), RATE)


def lift(phys, height=1.0):
    phys.d.qpos[2] += height
    phys.speed[:] = (hover_pwm(phys.drone)[0] - 1000) / 1000


def test_simulated_mass_is_the_mass_in_the_spec_file(phys):
    assert phys.m.body_mass.sum() == pytest.approx(phys.drone.mass)


def test_rests_on_its_legs_with_the_sensor_at_the_right_height(phys):
    for _ in range(RATE):
        phys.step([1000] * 16)
    assert abs(phys.d.qpos[2] - phys.start[2]) < 0.002
    assert phys.d.sensor("accel").data == pytest.approx([0, 0, 9.81], abs=0.02)
    assert phys.d.site_xpos[phys.site_range][2] == pytest.approx(phys.drone.sensor_height, abs=0.002)


def test_hover_thrust_balances_weight(phys):
    lift(phys)
    for _ in range(RATE // 4):
        phys.step(hover_pwm(phys.drone))
    assert abs(phys.d.qvel[2]) < 0.06


@pytest.mark.parametrize("motors, axis, sign", [
    ((1, 2), 0, 1),      # left motors up: rolls right
    ((0, 2), 1, 1),      # front motors up: pitches up
    ((0, 1), 2, 1),      # counter-clockwise props up: yaws right
])
def test_motor_order_matches_ardupilot_quad_x(phys, motors, axis, sign):
    lift(phys)
    start = phys.d.qpos.copy()
    rates = []
    for extra in (0, 60):               # difference to plain hover: the battery is off-centre
        mujoco.mj_resetData(phys.m, phys.d)
        phys.d.qpos[:] = start
        mujoco.mj_forward(phys.m, phys.d)
        pwm = hover_pwm(phys.drone)
        phys.speed[:] = (pwm[0] - 1000) / 1000
        for i in motors:
            pwm[i] += extra
        for _ in range(60):
            phys.step(pwm)
        rates.append(phys.d.sensor("gyro").data * (1, -1, -1))
    gyro = rates[1] - rates[0]
    assert gyro[axis] * sign > 0
    assert np.argmax(np.abs(gyro)) == axis


def test_propeller_spin_up_gives_a_quick_yaw_kick(phys):
    """Without it, a 10-inch drone rings in yaw under ArduPilot's default gains."""
    lift(phys)
    phys.omega[:] = 0
    pwm = hover_pwm(phys.drone)
    for _ in range(300):
        phys.step(pwm)
    before = phys.d.sensor("gyro").data[2]
    pwm[0] += 60
    pwm[1] += 60
    for _ in range(120):                       # 0.1 s
        phys.step(pwm)
    kick = before - phys.d.sensor("gyro").data[2]
    drag_only = (2 * 0.06 * phys.drone.spec["motor"]["max_thrust_n"]
                 * phys.drone.spec["motor"]["torque_ratio_m"] / phys.drone.inertia[2, 2] * 0.1)
    assert kick > 2 * drag_only


def test_lidar_agrees_with_the_floor_plan(phys):
    """The 3D scan of a level drone must match the 2D ray casting."""
    lift(phys)
    x, y, yaw = phys.world.start
    mujoco.mj_forward(phys.m, phys.d)
    phys.beam_credit = phys.beams
    phys._lidar()
    got = phys.scan
    a = np.radians(got[:, 1])
    ox = x + 0.012 * math.cos(math.radians(yaw))           # LiDAR sits 12 mm ahead of centre
    want = phys.world.raycast(ox, y, math.radians(yaw) + a)
    ok = got[:, 0] > 0
    assert ok.sum() > 300
    assert np.median(np.abs(got[ok, 2] / 1000 / want[ok] - 1)) < 0.02


def test_flying_into_a_wall_is_reported(phys):
    lift(phys)
    phys.d.qpos[0] = phys.drone.radius - 0.02
    phys.step(hover_pwm(phys.drone))
    assert phys.hit is not None


def test_cad_mesh_is_scaled_turned_centred_and_replaces_the_frame(tmp_path):
    """A 300 x 200 x 10 mm slab drawn off-centre and standing on its side."""
    v = np.array([(x, y, z) for x in (0, 300) for y in (0, 10) for z in (0, 200)], float) + 50
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    text = "".join(f"v {a} {b} {c}\n" for a, b, c in v)
    text += "".join("f " + " ".join(str(i + 1) for i in q) + "\n" for q in quads)
    (tmp_path / "slab.obj").write_text(text)
    drone = Drone("speedybee_f405")
    drone.spec["cad"] = [{"file": str(tmp_path / "slab.obj"), "rotate_deg": [90, 0, 0],
                          "offset_mm": [0, 0, 20], "replaces": ["frame", "legs"]}]
    (tri, _), = load_cad(drone.spec)
    pts = tri.reshape(-1, 3)
    assert pts.min(0) == pytest.approx([-.150, -.100, .015])
    assert pts.max(0) == pytest.approx([.150, .100, .025])
    (tmp_path / "slab.stl").write_bytes(_stl(tri))
    assert load_mesh(tmp_path / "slab.stl") == pytest.approx(tri, abs=1e-6)
    plain, cad = (Physics(WORLDS["room"], d, RATE) for d in (Drone("speedybee_f405"), drone))
    assert cad.m.nmesh == 1
    assert cad.m.body_mass.sum() == pytest.approx(plain.m.body_mass.sum())   # looks only


def test_a_step_file_gets_a_helpful_error(tmp_path):
    (tmp_path / "frame.stl").write_text("ISO-10303-21; not a mesh, but long enough" * 4)
    with pytest.raises(ValueError, match="Save As Mesh"):
        load_mesh(tmp_path / "frame.stl")
