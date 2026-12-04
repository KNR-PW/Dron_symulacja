"""Testy protokolu TOP na symulatorze kamery (localhost UDP). Bez ROS-a: pytest test_top_gimbal.py"""
import math
import socket
import threading
import time

import pytest

from drone_hardware.top_gimbal import (
    Status, TopGimbal, build_frame, checksum, dec_s16, enc_s16, parse_frames)


class FakeCamera:
    """Udaje kamere TOP: echo komend, strumien GAC po GAA, ruch z predkoscia z komendy."""

    def __init__(self, stream=True, support_roll=True, reject=False, start=(0.0, 0.0, 0.0)):
        self.stream, self.support_roll, self.reject = stream, support_roll, reject
        self.att = list(start)
        self.target = list(start)
        self.speed = [60.0] * 3
        self.rate = 0
        self.peer = None
        self.received = []
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', 0))
        self.sock.settimeout(0.01)
        self.port = self.sock.getsockname()[1]
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _reply(self, ident, data, rw='w'):
        self.sock.sendto(build_frame(ident, data, rw=rw, addr='GU').encode(), self.peer)

    def _loop(self):
        last = time.monotonic()
        last_tx = 0.0
        while self.running:
            try:
                data, self.peer = self.sock.recvfrom(1024)
                for _a, _rw, ident, d in parse_frames(data.decode()):
                    self.received.append(ident)
                    self._on(ident, d)
            except socket.timeout:
                pass
            now = time.monotonic()
            dt, last = now - last, now
            for i in range(3):
                step = self.speed[i] * dt
                e = self.target[i] - self.att[i]
                self.att[i] += max(-step, min(step, e))
            if self.stream and self.rate and self.peer and now - last_tx > 1.0 / self.rate:
                last_tx = now
                self._reply('GAC', ''.join(enc_s16(round(a * 100)) for a in self.att), rw='r')

    def _on(self, ident, d):
        if self.reject and ident != 'GAA':
            self.sock.sendto(build_frame('ERE', '!!', addr='GU').encode(), self.peer)
            return
        if ident == 'GAA':
            self.rate = int(d, 16)
        elif ident == 'GAM':
            self.target[0], self.target[1] = dec_s16(d[0:4]) / 100, dec_s16(d[6:10]) / 100
            self.speed[0], self.speed[1] = int(d[4:6], 16) * 0.5, int(d[10:12], 16) * 0.5
        elif ident == 'GDM':
            self.target[0] += dec_s16(d[0:4]) / 100
            self.target[1] += dec_s16(d[6:10]) / 100
        elif ident == 'GAR':
            if self.support_roll:
                self.target[2] = dec_s16(d[0:4]) / 100
                self.speed[2] = int(d[4:6], 16) * 0.5
        self._reply(ident, d)

    def close(self):
        self.running = False
        self.thread.join()
        self.sock.close()


def make(cam_kwargs=None, wait_att=True):
    cam = FakeCamera(**(cam_kwargs or {}))
    g = TopGimbal('127.0.0.1', cam.port, attitude_hz=50)
    g.start()
    if wait_att:
        t0 = time.monotonic()
        while g.attitude() is None and time.monotonic() - t0 < 2.0:
            time.sleep(0.02)
    return cam, g


@pytest.mark.parametrize('frame', [
    '#TPUG2wPTZ006A', '#TPUG2wGSYE276', '#TPUG6wGAYEF073248', '#TPUG2wGAA0136',
    '#TPUD2wAWB0144', '#tpUDDwIPV192.168.31.22D7', '#TPUG8wGOT0280016895'])
def test_checksum_pdf_examples(frame):
    assert checksum(frame[:-2]) == frame[-2:]
    assert len(parse_frames('xx' + frame + frame)) == 2


def test_encoding_pdf_example():
    assert enc_s16(-5000) == 'EC78'
    assert dec_s16('EC78') == -5000
    assert build_frame('GAA', '01') == '#TPUG2wGAA0136'


def test_rotate_ok():
    cam, g = make()
    try:
        r = g.rotate_by(20.0, -30.0, 0.0, speed_dps=60.0)
        assert r.status == Status.OK, r.message
        assert abs(r.yaw - 20.0) <= 1.0 and abs(r.pitch + 30.0) <= 1.0
        r = g.rotate_by(-5.0, 10.0, 5.0, speed_dps=60.0)      # przyrost od obecnej pozycji
        assert r.status == Status.OK, r.message
        assert abs(r.yaw - 15.0) <= 1.0 and abs(r.pitch + 20.0) <= 1.0 and abs(r.roll - 5) <= 1
    finally:
        g.close()
        cam.close()


def test_clamp():
    cam, g = make({'start': (0.0, -80.0, 0.0)})
    try:
        r = g.rotate_by(0.0, -30.0, 0.0, speed_dps=60.0)
        assert r.status == Status.OK and r.clamped
        assert abs(r.pitch + 90.0) <= 1.0
    finally:
        g.close()
        cam.close()


def test_roll_unsupported_timeout():
    cam, g = make({'support_roll': False})
    try:
        r = g.rotate_by(0.0, 0.0, 10.0, speed_dps=60.0, extra_timeout_s=0.5)
        assert r.status == Status.TIMEOUT and 'roll' in r.message
    finally:
        g.close()
        cam.close()


def test_no_telemetry_uses_relative():
    cam, g = make({'stream': False}, wait_att=False)
    try:
        r = g.rotate_by(10.0, 5.0, 0.0)
        assert r.status == Status.SENT_UNVERIFIED and math.isnan(r.yaw)
        assert 'GDM' in cam.received
        assert g.rotate_by(0.0, 0.0, 5.0).status == Status.NOT_AVAILABLE
    finally:
        g.close()
        cam.close()


def test_rejected():
    cam, g = make({'reject': True})
    try:
        assert g.rotate_by(10.0, 0.0, 0.0).status == Status.REJECTED
    finally:
        g.close()
        cam.close()


def test_no_camera():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]           # port bez nikogo czytajacego
    g = TopGimbal('127.0.0.1', port)
    g.start()
    try:
        r = g.rotate_by(10.0, 0.0, 0.0, ack_timeout_s=0.2)
        assert r.status == Status.NO_RESPONSE
        assert g.rotate_by(float('nan'), 0, 0).status == Status.INVALID_INPUT
    finally:
        g.close()
        s.close()
