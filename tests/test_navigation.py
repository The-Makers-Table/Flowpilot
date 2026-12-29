"""auto_navigate.py: wall following on an ideal point drone, and its safety exits."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

import auto_navigate as an
import config
import start_drone as sd
from sim.world import WORLDS

GUIDED, LAND = an.COPTER_MODES["GUIDED"], an.COPTER_MODES["LAND"]


class IdealDrone:
    """Follows velocity commands perfectly, on a fake clock, inside a floor plan."""

    def __init__(self, world, monkeypatch):
        self.world, self.t = world, 0.0
        self.x, self.y = world.start[:2]
        self.yaw, self.v = math.radians(world.start[2]), (0.0, 0.0, 0.0)
        self.path, self.commands, self.messages = [], [], []
        self.target_system = self.target_component = 1
        self.rng = np.random.default_rng(0)
        monkeypatch.setattr(an, "time", SimpleNamespace(
            monotonic=lambda: self.t, time=lambda: self.t, sleep=self.sleep))
        monkeypatch.setattr(an, "send_velocity_body", self.command)
        monkeypatch.setattr(an, "publish_nav_status", lambda *a, **k: None)

    def command(self, _mav, vx_ms, vy_ms, vz_ms, yaw_rate_rads=0.0):
        self.v = (vx_ms, vy_ms, yaw_rate_rads)
        self.commands.append(self.v)

    def sleep(self, s):
        for _ in range(5):
            dt, (vx, vy, r) = s / 5, self.v
            self.x += (vx * math.cos(self.yaw) - vy * math.sin(self.yaw)) * dt
            self.y += (vx * math.sin(self.yaw) + vy * math.cos(self.yaw)) * dt
            self.yaw += r * dt
            self.t += dt
        self.path.append((self.x, self.y))

    def recv_match(self, **_):
        return self.messages.pop(0) if self.messages else None

    def lidar(self, alive=lambda: True):
        drone = self

        class Obs(an.ObstacleSectors):
            def refresh(self):
                self._fresh = alive()
                if self._fresh:
                    self._distances = sd.bin_scan(
                        drone.world.scan(drone.x, drone.y, drone.yaw, drone.rng).tolist()).tolist()
        return Obs()


NEVER = SimpleNamespace(is_set=lambda: False)


def heartbeat(mode, armed=True):
    return SimpleNamespace(get_type=lambda: "HEARTBEAT", get_srcSystem=lambda: 1,
                           get_srcComponent=lambda: 1, custom_mode=mode,
                           base_mode=128 if armed else 0)


@pytest.mark.parametrize("name", ["room", "furnished", "corridor", "two_rooms", "narrow_door"])
def test_follows_walls_without_touching_them(name, monkeypatch):
    d = IdealDrone(WORLDS[name], monkeypatch)
    assert an.wall_follow_loop(d, d.lidar(), 120, NEVER) is True
    assert min(d.world.clearance(x, y) for x, y in d.path) > 0.3
    assert sum(math.dist(a, b) for a, b in zip(d.path, d.path[1:])) > 15   # really travelled


def test_dead_end_stops_safely(monkeypatch):
    d = IdealDrone(WORLDS["dead_end"], monkeypatch)
    an.wall_follow_loop(d, d.lidar(), 60, NEVER)
    assert min(d.world.clearance(x, y) for x, y in d.path) > 0.25
    assert math.dist(d.path[-1], d.path[-100]) < 0.05


def test_lidar_loss_stops_then_lands(monkeypatch):
    d = IdealDrone(WORLDS["room"], monkeypatch)
    assert an.wall_follow_loop(d, d.lidar(alive=lambda: d.t < 3), 120, NEVER) is True
    assert abs(d.t - 3 - config.LIDAR_LOST_LAND_S) < 0.5
    assert all(c == (0, 0, 0) for c in d.commands[-10:])


@pytest.mark.parametrize("hb", [heartbeat(LAND), heartbeat(GUIDED, armed=False)])
def test_yields_when_someone_else_takes_control(hb, monkeypatch):
    d = IdealDrone(WORLDS["room"], monkeypatch)
    d.messages = [hb]
    assert an.wall_follow_loop(d, d.lidar(), 120, NEVER) is False
    assert d.commands == []


def test_old_obstacle_file_is_rejected(tmp_path):
    import os
    import time
    f = tmp_path / "obs.bin"
    obs = an.ObstacleSectors(str(f))
    obs.refresh()
    assert not obs.has_data                        # missing
    np.full(72, 123, dtype=np.uint16).tofile(f)
    obs.refresh()
    assert obs.has_data and obs.sector_cm(0) == 123
    old = time.time() - config.OBSTACLE_MAX_AGE_S - 1
    os.utime(f, (old, old))
    obs.refresh()
    assert not obs.has_data                        # stale


def test_failed_takeoff_is_reported(monkeypatch):
    calls = []
    mav = SimpleNamespace(
        target_system=1, target_component=1,
        mav=SimpleNamespace(command_long_send=lambda **k: calls.append(k)),
        recv_match=lambda **k: SimpleNamespace(result=4))
    assert an.takeoff(mav) is False
    assert calls


def sectors(**at):
    """Obstacle array that is empty except for {bearing_deg: cm}."""
    obs = an.ObstacleSectors("unused")
    for deg, cm in at.items():
        obs._distances[int(int(deg[1:]) / config.OBSTACLE_SECTOR_DEG)] = cm
    return obs


def test_wall_alongside_means_straight_flight():
    vx, vy, yaw = an.wall_follow_command(config.WALL_TARGET_DIST_M, 90, 0.35)
    assert (vx, vy, yaw) == pytest.approx((0.35, 0, 0))


def test_corner_behind_means_swing_and_yaw_right():
    vx, vy, yaw = an.wall_follow_command(config.WALL_TARGET_DIST_M, 120, 0.25)
    assert vx > 0 and vy > 0 and yaw > 0


def test_too_close_on_the_diagonal_backs_away():
    """The old rule was blind here: this is how it hit door frames."""
    b = math.radians(45)
    vx, vy, yaw = an.wall_follow_command(0.3, 45, 0.25)
    assert vx * math.cos(b) + vy * math.sin(b) < 0      # moving away from the point
    assert yaw < 0


def test_nearest_wall_centres_on_a_flat_wall_and_ignores_the_left():
    obs = sectors(d80=61, d85=60, d90=61, d95=62, d270=30)
    dist, bearing = obs.nearest_wall()
    assert dist == 0.60 and bearing == pytest.approx(90)
    assert sectors().nearest_wall() == (config.OBSTACLE_MAX_CM / 100, 90.0)


@pytest.mark.parametrize("name, region", [
    ("two_rooms", lambda x, y: x > 7),       # through the doorway, far side of room 2
    ("corridor", lambda x, y: y > 5),        # around the bend, end of the second leg
])
def test_rounds_corners_and_reaches_the_far_end(name, region, monkeypatch):
    d = IdealDrone(WORLDS[name], monkeypatch)
    an.wall_follow_loop(d, d.lidar(), 120, NEVER)
    assert any(region(x, y) for x, y in d.path)
    assert min(d.world.clearance(x, y) for x, y in d.path) > 0.45
