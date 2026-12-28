"""Runs the real node against a fake board on a pseudo terminal."""
import math
import os
import pty
import struct
import subprocess
import threading
import time
import tty

import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64
from std_srvs.srv import Trigger


def crc16(data):
    c = 0xFFFF
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = (c << 1 ^ 0x1021 if c & 0x8000 else c << 1) & 0xFFFF
    return c


def frame(yaw, rate, status, seq):  # written from the README, not from protocol.hpp
    q = [round(32767 * v) for v in (math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))]
    z = round(math.degrees(rate) * 16)
    p = struct.pack('<4h 3hBB 3hBB ihBB', *q, 0, 0, z, status, seq, 10, -20, 981, status, seq,
                    round(math.degrees(yaw) * 1e4), z, status, seq)
    p += struct.pack('<H', crc16(p))
    return b''.join(bytes([len(b) + 1]) + b for b in p.split(b'\0')) + b'\0'


class FakeBoard:
    """200 Hz, delivered in bunches of four like a busy host would see it."""

    def __init__(self, link):
        self.link, self.status, self.yaw, self.rate, self.seq = link, 0, 0.0, 0.5, 250
        self.streaming, self.commands, self.line = False, [], b''  # someone left the console open
        self.master = None
        self.plug()
        self.alive = True
        self.thread = threading.Thread(target=self.run)
        self.thread.start()

    def plug(self):
        master, slave = pty.openpty()
        tty.setraw(slave)
        os.set_blocking(master, False)
        if os.path.lexists(self.link):
            os.unlink(self.link)
        os.symlink(os.ttyname(slave), self.link)
        self.slave, self.master = slave, master

    def unplug(self):
        m, self.master = self.master, None
        time.sleep(0.05)
        os.unlink(self.link), os.close(m), os.close(self.slave)

    def run(self):
        due = time.monotonic()
        while self.alive:
            due += 0.02
            time.sleep(max(0, due - time.monotonic()))
            out = b''
            for _ in range(4):
                self.yaw += self.rate * 0.005
                self.seq = (self.seq + 1) % 256
                out += frame(self.yaw, self.rate, self.status, self.seq)
            if self.master is None:
                continue
            try:
                if self.streaming:
                    os.write(self.master, out)
                self.line += os.read(self.master, 100)
            except BlockingIOError:
                pass
            *lines, self.line = self.line.split(b'\r')
            for cmd in filter(None, lines):
                self.commands.append(cmd.decode())
                self.streaming = cmd == b'run'
                if cmd == b'zero':
                    self.yaw = 0.0
                if not self.streaming:
                    os.write(self.master, b'ok\r\n')

    def close(self):
        self.alive = False
        self.thread.join()


@pytest.fixture
def setup(tmp_path):
    board = FakeBoard(str(tmp_path / 'imu'))
    proc = subprocess.Popen([os.environ['IMU_NODE'], '--ros-args', '-p', f'port:={board.link}'])
    rclpy.init()
    node = rclpy.create_node('listener')
    yield board, proc, node
    proc.terminate()
    code = proc.wait(5)
    node.destroy_node()
    rclpy.shutdown()
    board.close()
    assert code == 0


def spin(node, condition, seconds=8):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        if condition():
            return True
    return False


def test_node(setup):
    board, proc, node = setup
    imu, yaw, diag = [], [], []
    node.create_subscription(Imu, 'imu/data', imu.append, qos_profile_sensor_data)
    node.create_subscription(Float64, 'imu/yaw', yaw.append, qos_profile_sensor_data)
    node.create_subscription(DiagnosticArray, '/diagnostics', lambda m: diag.append(m.status[0]), 10)

    def message(text):
        return lambda: diag and diag[-1].message.startswith(text)

    # uncalibrated: reported, but nothing published
    assert spin(node, message('calibrating')), diag
    assert not imu and board.commands == ['run']

    board.status = 1
    assert spin(node, lambda: len(imu) >= 600)
    m = imu[-1]
    assert m.header.frame_id == 'imu_link'
    assert m.angular_velocity.z == pytest.approx(0.5, abs=0.001)
    a = m.linear_acceleration
    assert (a.x, a.y, a.z) == pytest.approx((0.1, -0.2, 9.81), abs=1e-4)
    q = m.orientation
    turn = 2 * math.atan2(q.z, q.w) - yaw[-1].data
    assert abs(math.remainder(turn, 2 * math.pi)) < 0.003  # the topics may be one sample apart
    assert m.orientation_covariance[0] > 0

    # bunched delivery, evenly spaced stamps, close to the present
    t = [x.header.stamp.sec + x.header.stamp.nanosec * 1e-9 for x in imu[-200:]]
    steps = [b - a for a, b in zip(t, t[1:])]
    print(f'stamp steps {min(steps) * 1e3:.2f} to {max(steps) * 1e3:.2f} ms')
    assert 0.003 < min(steps) and max(steps) < 0.007, (min(steps), max(steps))
    assert abs(time.time() - t[-1]) < 0.1

    assert spin(node, message('OK')) and spin(node, lambda: diag[-1].values[0].value.startswith(('19', '20')))
    assert [v.value for v in diag[-1].values[1:]] == ['0', '0']

    for service, command in (('zero_yaw', 'zero'), ('calibrate', 'cal')):
        client = node.create_client(Trigger, f'/robot_imu/{service}')
        assert client.wait_for_service(5)
        before = yaw[-1].data
        future = client.call_async(Trigger.Request())
        assert spin(node, future.done) and future.result().success
        n = len(imu)
        assert spin(node, lambda: len(imu) > n + 20), 'stream did not resume'
        assert board.commands[-2:] == [command, 'run']
        if command == 'zero':
            assert before > 1 and abs(yaw[-1].data) < 0.5

    board.status = 5
    assert spin(node, message('sensor missing'))

    board.unplug()
    assert spin(node, message('no data'))
    n = len(imu)
    board.streaming = False
    board.plug()
    assert spin(node, lambda: len(imu) > n + 20), 'did not reconnect'
    assert proc.poll() is None
