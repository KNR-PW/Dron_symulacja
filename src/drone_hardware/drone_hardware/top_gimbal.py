"""
top_gimbal - sterowanie gimbalem kamer TOP (云卓 / Skydroid C10, C12, C13, C14PRO...) po UDP.

Protokol: "TOP协议 V1.2.0".
Ramka ASCII: '#TP' | src,dst (np. 'UG') | dlugosc danych (1 znak hex) | 'w'/'r' | ident (3 znaki)
             | dane | CRC (2 znaki hex, suma bajtow od '#' do konca danych & 0xFF).
Komendy G (gimbal) zawsze z naglowkiem '#TP'. Kamera odsyla echo komendy (adresy zamienione),
blad to ident 'ERE'.

Uzywane komendy:
  GAA  wlaczenie strumienia katow (kamera wysyla GAC z zadana czestotliwoscia)
  GAC  katy yaw/pitch/roll, 3 x int16 hex, 0.01 deg
  GAM  yaw + pitch, kat ABSOLUTNY + predkosc
  GDM  yaw + pitch, kat WZGLEDNY + predkosc (fallback, gdy nie ma telemetrii)
  GAR  roll, kat absolutny + predkosc (wg changelogu V1.0.7 wiekszosc modeli roll ignoruje)

Jednostki: kat 0.01 deg (tekst PDF mowi 0.5 deg, ale przyklad -50 deg = -5000 = 0xEC78 i ramka
GAC sa w 0.01 deg - przyjete 0.01, sprawdzic na stole), predkosc 0.5 deg/s.
Yaw: w prawo +, pitch: w gore +. Zakres katow +-90 deg.

Czesc protokolowa (TopGimbal) nie zalezy od ROS-a. TopGimbalService podpina ja do noda.
"""
import math
import socket
import threading
import time
from dataclasses import dataclass

ANGLE_LIMIT_DEG = 90.0
ANGLE_LSB_DEG = 0.01
SPEED_LSB_DPS = 0.5


class Status:
    """Musi sie zgadzac ze stalymi w drone_interfaces/srv/GimbalRotate.srv."""
    OK = 0
    SENT_UNVERIFIED = 1
    TIMEOUT = 2
    NO_RESPONSE = 3
    REJECTED = 4
    NOT_AVAILABLE = 5
    INVALID_INPUT = 6


# ---------------------------------------------------------------- ramki

def checksum(body: str) -> str:
    return '%02X' % (sum(body.encode('ascii')) & 0xFF)


def build_frame(ident: str, data: str = '', rw: str = 'w', addr: str = 'UG',
                header: str = '#TP') -> str:
    if len(data) > 0xF:
        raise ValueError(f'dane za dlugie ({len(data)} > 15): {data}')
    body = f'{header}{addr}{len(data):X}{rw}{ident}{data}'
    return body + checksum(body)


def enc_s16(value: int) -> str:
    return '%04X' % (int(value) & 0xFFFF)


def dec_s16(text: str) -> int:
    v = int(text, 16)
    return v - 0x10000 if v & 0x8000 else v


def enc_angle(deg: float) -> str:
    return enc_s16(round(deg / ANGLE_LSB_DEG))


def enc_speed(dps: float, vmax: int) -> str:
    return '%02X' % max(1, min(vmax, int(round(dps / SPEED_LSB_DPS))))


def clamp_angle(deg: float) -> float:
    return max(-ANGLE_LIMIT_DEG, min(ANGLE_LIMIT_DEG, deg))


def _find_header(text: str, start: int) -> int:
    idx = [i for i in (text.find('#TP', start), text.find('#tp', start)) if i >= 0]
    return min(idx) if idx else -1


def parse_frames(text: str):
    """Wszystkie poprawne ramki z datagramu -> lista (addr, rw, ident, data)."""
    frames = []
    i = 0
    while True:
        i = _find_header(text, i)
        if i < 0 or len(text) - i < 12:
            return frames
        try:
            n = int(text[i + 5], 16)
        except ValueError:
            i += 1
            continue
        end = i + 12 + n
        frame = text[i:end]
        if end > len(text) or checksum(frame[:-2]) != frame[-2:].upper():
            i += 1
            continue
        frames.append((frame[3:5], frame[6], frame[7:10], frame[10:10 + n]))
        i = end


# ---------------------------------------------------------------- klient

@dataclass
class GimbalResult:
    status: int
    message: str
    clamped: bool = False
    yaw: float = math.nan
    pitch: float = math.nan
    roll: float = math.nan

    @property
    def success(self) -> bool:
        return self.status in (Status.OK, Status.SENT_UNVERIFIED)


class TopGimbal:
    STALE_S = 1.0          # telemetria starsza niz to = brak telemetrii
    KEEPALIVE_S = 2.0      # co tyle ponawiamy GAA, gdy nie przychodzi GAC
    EPS_DEG = 1e-3

    def __init__(self, ip: str, port: int = 5000, attitude_hz: int = 10, logger=None):
        self.addr = (ip, int(port))
        self.attitude_hz = max(1, min(100, int(attitude_hz)))
        self._log = logger
        self._sock = None
        self._thread = None
        self._running = False
        self._cv = threading.Condition()
        self._cmd_lock = threading.Lock()     # jeden obrot naraz
        self._att = None                      # (yaw, pitch, roll) [deg]
        self._att_t = 0.0
        self._acks = {}                       # ident -> czas ostatniego echa
        self._error_t = 0.0
        self._last_gaa_t = 0.0
        self._telemetry_ok = False            # do logowania tylko zmian
        self._start_t = 0.0

    # -- cykl zycia
    def start(self):
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind(('', 0))
        self._sock.settimeout(0.2)
        self._running = True
        self._start_t = time.monotonic()
        self._thread = threading.Thread(target=self._rx_loop, name='top_gimbal_rx', daemon=True)
        self._thread.start()
        self._enable_attitude_stream()
        self._info(f'TOP gimbal: {self.addr[0]}:{self.addr[1]}, telemetria {self.attitude_hz} Hz')

    def close(self):
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self._sock is not None:
            self._sock.close()
            self._sock = None

    # -- logi
    def _info(self, m):
        if self._log:
            self._log.info(m)

    def _warn(self, m):
        if self._log:
            self._log.warn(m)

    # -- TX/RX
    def _send(self, frame: str) -> bool:
        try:
            self._sock.sendto(frame.encode('ascii'), self.addr)
            return True
        except OSError as e:
            self._warn(f'TOP gimbal: blad wysylania {frame}: {e}')
            return False

    def _enable_attitude_stream(self):
        self._last_gaa_t = time.monotonic()
        self._send(build_frame('GAA', '%02X' % self.attitude_hz))

    def _rx_loop(self):
        while self._running:
            try:
                data, _ = self._sock.recvfrom(1024)
            except socket.timeout:
                data = None
            except OSError:
                if not self._running:
                    return
                time.sleep(0.2)
                continue
            now = time.monotonic()
            if data:
                for _addr, _rw, ident, payload in parse_frames(data.decode('ascii', 'replace')):
                    self._handle(ident, payload, now)

            fresh = now - self._att_t < self.KEEPALIVE_S
            if fresh != self._telemetry_ok:
                self._telemetry_ok = fresh
                (self._info if fresh else self._warn)(
                    f'TOP gimbal: telemetria katow {"jest" if fresh else "utracona"}')
            elif self._att is None and self._start_t and now - self._start_t > self.KEEPALIVE_S:
                self._start_t = 0.0
                self._warn(f'TOP gimbal: brak odpowiedzi z {self.addr[0]}:{self.addr[1]} '
                           f'(IP/port? kamera wlaczona?)')
            # kamera mogla sie zrestartowac -> wlacz strumien ponownie
            if not fresh and now - self._last_gaa_t > self.KEEPALIVE_S:
                self._enable_attitude_stream()

    def _handle(self, ident, payload, now):
        with self._cv:
            if ident == 'GAC' and len(payload) == 12:
                self._att = tuple(dec_s16(payload[k:k + 4]) * ANGLE_LSB_DEG for k in (0, 4, 8))
                self._att_t = now
            elif ident == 'ERE':
                self._error_t = now
            else:
                self._acks[ident] = now
            self._cv.notify_all()

    # -- API
    def attitude(self, max_age: float = STALE_S):
        """(yaw, pitch, roll) [deg] albo None, gdy telemetria nieswieza."""
        with self._cv:
            if self._att is None or time.monotonic() - self._att_t > max_age:
                return None
            return self._att

    def _command(self, ident: str, data: str, ack_timeout: float) -> str:
        """Wysyla komende, czeka na echo. -> 'ack' | 'error' | 'none' | 'send_fail'."""
        t0 = time.monotonic()
        if not self._send(build_frame(ident, data)):
            return 'send_fail'
        deadline = t0 + ack_timeout
        with self._cv:
            while True:
                if self._acks.get(ident, 0.0) >= t0:
                    return 'ack'
                if self._error_t >= t0:
                    return 'error'
                rem = deadline - time.monotonic()
                if rem <= 0:
                    return 'none'
                self._cv.wait(rem)

    def rotate_by(self, d_yaw: float, d_pitch: float, d_roll: float, speed_dps: float = 30.0,
                  tolerance_deg: float = 1.0, extra_timeout_s: float = 3.0,
                  ack_timeout_s: float = 0.5) -> GimbalResult:
        """Obrot o zadane przyrosty [deg]. Blokuje do dojazdu / timeoutu."""
        d = (float(d_yaw), float(d_pitch), float(d_roll))
        if not all(math.isfinite(v) for v in d):
            return GimbalResult(Status.INVALID_INPUT, f'niepoprawne zadanie {d}')
        if self._sock is None:
            return GimbalResult(Status.NOT_AVAILABLE, 'gimbal nie uruchomiony')
        speed_dps = max(SPEED_LSB_DPS, float(speed_dps))
        move_yp = abs(d[0]) > self.EPS_DEG or abs(d[1]) > self.EPS_DEG
        move_r = abs(d[2]) > self.EPS_DEG

        with self._cmd_lock:
            start = self.attitude()
            if start is None:
                return self._rotate_blind(d, move_yp, move_r, speed_dps, ack_timeout_s)
            if not move_yp and not move_r:
                return GimbalResult(Status.OK, 'zerowa zmiana kata', False, *start)

            raw = tuple(s + dd for s, dd in zip(start, d))
            target = tuple(clamp_angle(v) for v in raw)
            clamped = any(abs(a - b) > self.EPS_DEG for a, b in zip(raw, target))

            acks = []
            if move_yp:
                acks.append(self._command(
                    'GAM', enc_angle(target[0]) + enc_speed(speed_dps, 99)
                    + enc_angle(target[1]) + enc_speed(speed_dps, 99), ack_timeout_s))
            if move_r:
                acks.append(self._command(
                    'GAR', enc_angle(target[2]) + enc_speed(speed_dps, 127), ack_timeout_s))
            if 'error' in acks:
                return GimbalResult(Status.REJECTED, 'kamera odrzucila komende (ERE)', clamped,
                                    *(self.attitude() or start))
            if 'send_fail' in acks:
                return GimbalResult(Status.NOT_AVAILABLE, 'blad gniazda UDP', clamped, *start)

            axes = ([0, 1] if move_yp else []) + ([2] if move_r else [])
            span = max(abs(target[i] - start[i]) for i in axes)
            deadline = time.monotonic() + span / speed_dps + extra_timeout_s
            cur = start
            with self._cv:
                while True:
                    if self._att is not None and time.monotonic() - self._att_t <= self.STALE_S:
                        cur = self._att
                        err = max(abs(target[i] - cur[i]) for i in axes)
                        if err <= tolerance_deg:
                            return GimbalResult(
                                Status.OK, f'OK, blad {err:.2f} deg'
                                + (' (cel przyciety do +-90 deg)' if clamped else ''),
                                clamped, *cur)
                    rem = deadline - time.monotonic()
                    if rem <= 0:
                        break
                    self._cv.wait(min(rem, 0.2))

            moved = max(abs(cur[i] - start[i]) for i in axes) > tolerance_deg
            if all(a == 'none' for a in acks) and not moved:
                return GimbalResult(Status.NO_RESPONSE, 'brak echa komendy i brak ruchu gimbala',
                                    clamped, *cur)
            worst = max(axes, key=lambda i: abs(target[i] - cur[i]))
            name = ('yaw', 'pitch', 'roll')[worst]
            note = ' (roll moze byc nieobslugiwany przez ten model)' if worst == 2 else ''
            return GimbalResult(
                Status.TIMEOUT, f'nie dojechal: {name} {cur[worst]:.1f} zamiast '
                f'{target[worst]:.1f} deg{note}', clamped, *cur)

    def _rotate_blind(self, d, move_yp, move_r, speed_dps, ack_timeout_s) -> GimbalResult:
        """Brak telemetrii: yaw/pitch komenda wzgledna GDM, roll niewykonalny."""
        if not move_yp:
            if move_r:
                return GimbalResult(Status.NOT_AVAILABLE,
                                    'brak telemetrii katow - roll wzgledny niewykonalny')
            return GimbalResult(Status.SENT_UNVERIFIED, 'zerowa zmiana kata (brak telemetrii)')
        dy, dp = clamp_angle(d[0]), clamp_angle(d[1])
        clamped = abs(dy - d[0]) > self.EPS_DEG or abs(dp - d[1]) > self.EPS_DEG
        ack = self._command('GDM', enc_angle(dy) + enc_speed(speed_dps, 99)
                            + enc_angle(dp) + enc_speed(speed_dps, 99), ack_timeout_s)
        roll_note = ', roll POMINIETY' if move_r else ''
        if ack == 'ack':
            return GimbalResult(Status.SENT_UNVERIFIED,
                                f'komenda wzgledna przyjeta, brak telemetrii katow{roll_note}',
                                clamped)
        if ack == 'error':
            return GimbalResult(Status.REJECTED, 'kamera odrzucila komende (ERE)', clamped)
        if ack == 'send_fail':
            return GimbalResult(Status.NOT_AVAILABLE, 'blad gniazda UDP', clamped)
        return GimbalResult(Status.NO_RESPONSE,
                            f'kamera {self.addr[0]}:{self.addr[1]} nie odpowiada', clamped)


# ---------------------------------------------------------------- ROS 2

class TopGimbalService:
    """Parametry + serwis GimbalRotate na podanym nodzie.

    Parametry: gimbal_ip ('' = wylaczony), gimbal_port, gimbal_speed [deg/s],
    gimbal_tolerance [deg], gimbal_attitude_hz, gimbal_extra_timeout [s].
    """

    def __init__(self, node, srv_name: str, callback_group=None):
        from drone_interfaces.srv import GimbalRotate   # lokalnie: protokol testowalny bez ROS
        self._node = node
        node.declare_parameter('gimbal_ip', '')
        node.declare_parameter('gimbal_port', 5000)
        node.declare_parameter('gimbal_speed', 30.0)
        node.declare_parameter('gimbal_tolerance', 1.0)
        node.declare_parameter('gimbal_attitude_hz', 10)
        node.declare_parameter('gimbal_extra_timeout', 3.0)
        p = lambda n: node.get_parameter(n).value          # noqa: E731
        self.speed = float(p('gimbal_speed'))
        self.tolerance = float(p('gimbal_tolerance'))
        self.extra_timeout = float(p('gimbal_extra_timeout'))

        ip = str(p('gimbal_ip')).strip()
        self.gimbal = None
        if ip:
            self.gimbal = TopGimbal(ip, int(p('gimbal_port')), int(p('gimbal_attitude_hz')),
                                    logger=node.get_logger())
            try:
                self.gimbal.start()
            except OSError as e:
                node.get_logger().error(f'TOP gimbal: nie da sie otworzyc UDP: {e}')
                self.gimbal = None
        else:
            node.get_logger().info('TOP gimbal wylaczony (parametr gimbal_ip pusty)')

        self.srv = node.create_service(GimbalRotate, srv_name, self._callback,
                                       callback_group=callback_group)

    def _callback(self, request, response):
        log = self._node.get_logger()
        log.info(f'gimbal_rotate: dyaw {request.d_yaw:.1f} dpitch {request.d_pitch:.1f} '
                 f'droll {request.d_roll:.1f} deg')
        if self.gimbal is None:
            res = GimbalResult(Status.NOT_AVAILABLE, 'gimbal nieskonfigurowany (gimbal_ip)')
        else:
            res = self.gimbal.rotate_by(request.d_yaw, request.d_pitch, request.d_roll,
                                        self.speed, self.tolerance, self.extra_timeout)
        (log.info if res.success else log.error)(f'gimbal_rotate: {res.message}')
        response.status = res.status
        response.success = res.success
        response.clamped = res.clamped
        response.message = res.message
        response.yaw, response.pitch, response.roll = res.yaw, res.pitch, res.roll
        return response

    def close(self):
        if self.gimbal is not None:
            self.gimbal.close()
