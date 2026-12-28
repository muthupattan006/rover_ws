"""Arduino Mega 2560 bridge protocol + driver tests against an in-memory emulator."""
import math
import threading
import time

from rover_hardware.mega_driver import MegaSerialDriver
from rover_hardware.mega_protocol import (WheelSpeedEstimator, fmt_mechanism, fmt_pwm,
                                          fmt_signs, fmt_velocity, median, parse_line)
from rover_hardware.motor_driver import MotorDriverError, create_driver


def _approx(a, b, rel=0.2, abs_tol=1e-6):
    return abs(a - b) <= max(abs_tol, rel * max(abs(a), abs(b)))


# ------------------------------------------------------------------ protocol
def test_format_commands():
    assert fmt_pwm(1500, -20.4) == 'P 1000 -20\n'
    assert fmt_velocity(10, -2.25) in ('V 10.0 -2.2\n', 'V 10.0 -2.3\n')
    assert fmt_signs([1, -1, 1, 1, -1, 1]) == 'C 1 -1 1 1 -1 1\n'
    assert fmt_mechanism('D', 1500) == 'D 1000\n'
    assert fmt_mechanism('A', -250.4) == 'A -250\n'
    try:
        fmt_signs([1, 1])
        raise AssertionError('expected ValueError')
    except ValueError:
        pass


def test_parse_lines():
    assert parse_line('E 120 1 0 3 -4 0 6\r\n') == ('E', 120, [1, 0, 3, -4, 0, 6])
    assert parse_line('I mega_rover_bridge 0.3.0 encoders=4 imu=none') == (
        'I', 'mega_rover_bridge 0.3.0 encoders=4 imu=none'
    )
    assert parse_line('U 12 1 -2 8192 3 4 -5') == ('U', 12, [1, -2, 8192, 3, 4, -5])
    assert parse_line('U 12 1 2') is None
    assert parse_line('! unknown command') == ('!', 'unknown command')
    assert parse_line('E 1 2 3') is None
    assert parse_line('garbage') is None
    assert parse_line('') is None


def test_median():
    assert median([3, 1, 2]) == 2 and median([1, 2]) == 1.5 and median([]) is None


def test_estimator_four_corner_encoders_mask():
    # LM (idx 1) and RM (idx 4) disabled just like mega_rover_bridge v0.3.0
    est = WheelSpeedEstimator(counts_per_wheel_rev=1000, window_s=0.1,
                              mask=[True, False, True, True, False, True])
    est.add(1000, [0] * 6)
    est.add(1100, [100, 0, 100, -50, 0, -50])
    left, right = est.side_speeds()
    assert _approx(left, 2 * math.pi * 1.0, rel=1e-6)
    assert _approx(right, -2 * math.pi * 0.5, rel=1e-6)
    est.add(5, [0] * 6)   # millis restarted -> history cleared
    assert est.side_speeds() is None


# ------------------------------------------------------------------ firmware emulator
class FakeMega:
    """Minimal emulation of single-board firmware/mega_rover_bridge v0.3.0."""

    def __init__(self, ticks_per_duty=1.0, imu=True):
        self.rx = b''
        self.tx = []
        self.counts = [0] * 6
        self.duty = (0.0, 0.0)
        self.commands = []
        self.lock = threading.Lock()
        self.t0 = time.monotonic()
        self.last_report = 0.0
        self.k = ticks_per_duty
        self.imu = imu

    def write(self, data):
        with self.lock:
            self.rx += data
            while b'\n' in self.rx:
                line, self.rx = self.rx.split(b'\n', 1)
                self._handle(line.decode())

    def _handle(self, line):
        self.commands.append(line)
        if line == '?':
            who = '0x68' if self.imu else 'none'
            self.tx.append(('I mega_rover_bridge 0.3.0 encoders=4 imu=%s\n' % who).encode())
            if self.imu:
                self.tx.append(b'U 100 0 0 8192 655 0 -655\n')
        elif line.startswith('P '):
            _, l, r = line.split()
            self.duty = (float(l), float(r))
        elif line == 'S':
            self.duty = (0.0, 0.0)
        elif line == 'R':
            self.counts = [0] * 6

    def read(self, n):
        time.sleep(0.005)
        with self.lock:
            now = time.monotonic()
            if now - self.last_report >= 0.02:
                dt = now - self.last_report if self.last_report else 0.0
                self.last_report = now
                for i in (0, 2, 3, 5):  # LM (1) & RM (4) disabled
                    self.counts[i] += int(round((self.duty[0] if i < 3 else self.duty[1]) * self.k * dt))
                ms = int((now - self.t0) * 1000)
                self.tx.append(('E %d %s\n' % (ms, ' '.join(map(str, self.counts)))).encode())
            out = b''.join(self.tx)
            self.tx = []
            return out

    def close(self):
        pass


PARAMS = {
    'serial_port': '/dev/ttyACM0',
    'control_mode': 'pwm',
    'max_wheel_speed_rad_s': 5.0,
    'counts_per_wheel_rev': 1000,
    'encoders_available': True,
    'encoder_signs': [1, 1, 1, 1, 1, 1],
    'encoder_mask': [True, False, True, True, False, True],
}


def make(params=PARAMS, fake=None):
    fake = fake or FakeMega()
    drv = MegaSerialDriver(dict(params), serial_factory=lambda port, baud: fake)
    return drv, fake


def test_connect_handshake_and_stop_on_close():
    drv, fake = make()
    drv.connect(timeout=2.0)
    try:
        assert '?' in fake.commands
        assert 'C 1 1 1 1 1 1' in fake.commands
        assert 'R' in fake.commands
        assert drv.has_feedback
        assert drv._ident.startswith('mega_rover_bridge')
    finally:
        drv.close()
    assert fake.commands[-1] == 'S'


def test_swap_sides_commands_encoders_and_imu():
    fake = FakeMega(ticks_per_duty=1.0, imu=True)
    drv, _ = make(dict(PARAMS, swap_sides=True), fake=fake)
    drv.connect(timeout=2.0)
    try:
        drv.set_wheel_velocities(2.5, -5.0)
        assert fake.commands[-1] == 'P -1000 500'
        deadline = time.monotonic() + 1.0
        speeds = None
        while time.monotonic() < deadline:
            drv.set_wheel_velocities(2.5, -5.0)
            time.sleep(0.05)
            speeds = drv.read_wheel_velocities()
        assert _approx(speeds[0], math.pi)
        assert _approx(speeds[1], -2 * math.pi)
        assert drv.imu_raw is not None and drv.imu_raw[2][2] == 8192
        drv.set_mechanism(0.5, -0.25)
        assert fake.commands[-2:] == ['D 500', 'A -250']
    finally:
        drv.close()


def test_duty_cap_and_missing_port():
    drv, fake = make(dict(PARAMS, max_duty_permille=600))
    drv.connect(timeout=2.0)
    try:
        drv.set_wheel_velocities(5.0, -2.5)
        assert fake.commands[-1] == 'P 600 -500'
    finally:
        drv.close()

    try:
        MegaSerialDriver({'control_mode': 'pwm', 'max_wheel_speed_rad_s': 5.0})
        raise AssertionError('expected MotorDriverError')
    except MotorDriverError:
        pass


def test_factory_mega_only():
    drv = create_driver('mega_serial', {'serial_port': '/dev/ttyACM0', 'max_wheel_speed_rad_s': 5.0})
    assert isinstance(drv, MegaSerialDriver)
    try:
        create_driver('esp32_serial', {})
        raise AssertionError('esp32_serial should be removed')
    except MotorDriverError:
        pass
