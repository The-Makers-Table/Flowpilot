"""start_drone.py: LiDAR binning and the shared MAVLink bridge."""
import socket
import threading
import time

import pytest
from pymavlink import mavutil

import config
import start_drone as sd

mavlink = mavutil.mavlink


def test_bin_scan_keeps_closest_return_and_ignores_bad_ones():
    s = sd.bin_scan([(47, 2, 1500), (47, 3, 900), (5, 91, 300), (47, 181, 0), (47, 359.9, 50)])
    assert s[0] == 90                          # closest of the two returns in 0-5 deg
    assert s[18] == config.OBSTACLE_MAX_CM     # low quality ignored
    assert s[36] == config.OBSTACLE_MAX_CM     # zero distance ignored
    assert s[71] == config.OBSTACLE_MIN_CM     # clamped to the minimum


class FakeFC:
    def __init__(self):
        self.written = []

    def write(self, data):
        self.written.append(data)


@pytest.fixture
def bridge(monkeypatch):
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    monkeypatch.setattr(config, "FC_BRIDGE_PORT", port)
    fc, stop = FakeFC(), threading.Event()
    t = threading.Thread(target=sd.mavlink_tcp_bridge_thread, args=(fc, stop), daemon=True)
    t.start()

    def connect():
        for _ in range(50):
            try:
                c = socket.create_connection(("127.0.0.1", port), timeout=2)
                break
            except OSError:
                time.sleep(0.05)
        c.settimeout(2)
        return c
    yield fc, connect
    stop.set()
    t.join(3)


def wait_for(cond, timeout=3):
    end = time.monotonic() + timeout
    while not cond() and time.monotonic() < end:
        time.sleep(0.01)
    assert cond()


def packet(sysid):
    m = mavlink.MAVLink(None, srcSystem=sysid)
    return m.heartbeat_encode(6, 8, 0, 0, 4).pack(m)


def test_two_clients_both_receive_telemetry(bridge):
    _, connect = bridge
    a, b = connect(), connect()
    wait_for(lambda: len(sd._bridge_queues) == 2)
    sd.broadcast_to_clients(b"telemetry")
    assert a.recv(100) == b"telemetry"
    assert b.recv(100) == b"telemetry"
    a.close()
    wait_for(lambda: len(sd._bridge_queues) == 1)
    sd.broadcast_to_clients(b"still here")
    assert b.recv(100) == b"still here"
    b.close()
    wait_for(lambda: not sd._bridge_queues)


def test_split_packets_from_two_clients_do_not_interleave(bridge):
    fc, connect = bridge
    a, b = connect(), connect()
    pa, pb = packet(254), packet(253)
    a.sendall(pa[:7])
    time.sleep(0.1)
    b.sendall(pb)
    time.sleep(0.1)
    a.sendall(pa[7:])
    wait_for(lambda: len(fc.written) == 2)
    assert sorted(fc.written) == sorted([bytes(pa), bytes(pb)])
    a.close(), b.close()
