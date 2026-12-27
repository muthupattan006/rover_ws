"""ESP32 bridge protocol + driver tests against an in-memory firmware emulator."""
import math
import threading
import time

import pytest
from rover_hardware.esp32_driver import Esp32SerialDriver
from rover_hardware.esp32_protocol import (WheelSpeedEstimator, fmt_pwm, fmt_signs,
                                           fmt_velocity, median, parse_line)
from rover_hardware.motor_driver import MotorDriverError, create_driver


# ------------------------------------------------------------------ protocol
def test_format_commands():
    assert fmt_pwm(1500, -20.4) == 'P 1000 -20\n'
    assert fmt_velocity(10, -2.25) == 'V 10.0 -2.2\n' or fmt_velocity(10, -2.25) == 'V 10.0 -2.3\n'
    assert fmt_signs([1, -1, 1, 1, -1, 1]) == 'C 1 -1 1 1 -1 1\n'
    with pytest.raises(ValueError):
        fmt_signs([1, 1])


def test_parse_lines():
    assert parse_line('E 120 1 2 3 -4 5 6\r\n') == ('E', 120, [1, 2, 3, -4, 5, 6])
    assert parse_line('I esp32_motor_bridge 0.1.0') == ('I', 'esp32_motor_bridge 0.1.0')
    assert parse_line('! bad P') == ('!', 'bad P')
    assert parse_line('E 1 2 3') is None          # truncated line
    assert parse_line('garbage') is None
    assert parse_line('') is None


def test_median():
    assert median([3, 1, 2]) == 2 and median([1, 2]) == 1.5 and median([]) is None


def test_estimator_median_rejects_slipping_wheel():
    est = WheelSpeedEstimator(counts_per_wheel_rev=1000, window_s=0.1)
    est.add(0, [0] * 6)
    # left: one wheel spins 3x faster (slip); right: normal
    est.add(100, [100, 100, 300, 100, 100, 100])
    left, right = est.side_speeds()
    assert left == pytest.approx(2 * math.pi * 1.0)      # 100 counts / 0.1 s = 1 rev/s
    assert right == pytest.approx(2 * math.pi * 1.0)


def test_estimator_mask_and_reboot():
    est = WheelSpeedEstimator(1000, mask=[False, True, True, True, True, True])
    est.add(1000, [0] * 6)
    est.add(1100, [999, 50, 50, 50, 50, 50])
    assert est.side_speeds()[0] == pytest.approx(math.pi)
    est.add(5, [0] * 6)                                    # millis restarted -> history cleared
    assert est.side_speeds() is None
    with pytest.raises(ValueError):
        WheelSpeedEstimator(1000, mask=[False, False, False, True, True, True])


# ------------------------------------------------------------------ firmware emulator
class FakeEsp32:
    """Minimal emulation of firmware/esp32_motor_bridge over a fake serial port."""

    def __init__(self, ticks_per_duty=1.0):
        self.rx = b''
        self.tx = []
        self.counts = [0] * 6
        self.duty = (0.0, 0.0)
        self.commands = []
        self.lock = threading.Lock()
        self.t0 = time.monotonic()
        self.last_report = 0.0
        self.k = ticks_per_duty

    # pyserial-like API
    def write(self, data):
        with self.lock:
            self.rx += data
            while b'\n' in self.rx:
                line, self.rx = self.rx.split(b'\n', 1)
                self._handle(line.decode())

    def _handle(self, line):
        self.commands.append(line)
        if line == '?':
            self.tx.append(b'I esp32_motor_bridge 0.1.0 layout=1 channels=2 encoders=6\n')
        elif line.startswith('P'):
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
                for i in range(6):
                    self.counts[i] += int(round((self.duty[0] if i < 3 else self.duty[1]) * self.k * dt))
                ms = int((now - self.t0) * 1000)
                self.tx.append(('E %d %s\n' % (ms, ' '.join(map(str, self.counts)))).encode())
            out = b''.join(self.tx)
            self.tx = []
            return out

    def close(self):
        pass


PARAMS = {'serial_port': '/dev/fake', 'control_mode': 'pwm', 'max_wheel_speed_rad_s': 5.0,
          'counts_per_wheel_rev': 1000, 'encoders_available': True,
          'encoder_signs': [1, -1, 1, 1, 1, 1]}


def make(params=PARAMS, fake=None):
    fake = fake or FakeEsp32()
    drv = Esp32SerialDriver(dict(params), serial_factory=lambda port, baud: fake)
    return drv, fake


def test_connect_handshake_sends_config():
    drv, fake = make()
    drv.connect(timeout=2.0)
    try:
        assert '?' in fake.commands
        assert 'C 1 -1 1 1 1 1' in fake.commands
        assert 'R' in fake.commands
        assert drv.has_feedback
    finally:
        drv.close()
    assert fake.commands[-1] == 'S'                       # close always stops


def test_pwm_scaling_and_feedback():
    drv, fake = make(fake=FakeEsp32(ticks_per_duty=1.0))
    drv.connect(timeout=2.0)
    try:
        drv.set_wheel_velocities(2.5, -5.0)              # half and full reverse
        assert fake.commands[-1] == 'P 500 -1000'
        deadline = time.monotonic() + 1.0
        speeds = None
        while time.monotonic() < deadline:
            drv.set_wheel_velocities(2.5, -5.0)
            time.sleep(0.05)
            speeds = drv.read_wheel_velocities()
        # 500 counts/s at 1000 counts/rev -> 0.5 rev/s = pi rad/s
        assert speeds[0] == pytest.approx(math.pi, rel=0.2)
        assert speeds[1] == pytest.approx(-2 * math.pi, rel=0.2)
    finally:
        drv.close()


def test_duty_cap():
    drv, fake = make(dict(PARAMS, max_duty_permille=600))
    drv.connect(timeout=2.0)
    try:
        drv.set_wheel_velocities(5.0, -2.5)            # full forward, half reverse
        assert fake.commands[-1] == 'P 600 -500'
    finally:
        drv.close()


def test_no_feedback_without_calibration():
    p = dict(PARAMS, counts_per_wheel_rev=None)
    drv, _ = make(p)
    assert not drv.has_feedback
    assert drv.read_wheel_velocities() is None


def test_velocity_mode_requires_cpr():
    with pytest.raises(MotorDriverError):
        make(dict(PARAMS, control_mode='velocity', counts_per_wheel_rev=None))


def test_velocity_mode_sends_counts_per_second_and_gains():
    drv, fake = make(dict(PARAMS, control_mode='velocity', velocity_kp=0.1, velocity_ki=0.2))
    drv.connect(timeout=2.0)
    try:
        assert any(c.startswith('G 0.100000 0.200000') for c in fake.commands)
        drv.set_wheel_velocities(2 * math.pi, 0.0)       # 1 rev/s = 1000 counts/s
        assert fake.commands[-1] == 'V 1000.0 0.0'
    finally:
        drv.close()


def test_missing_port_and_silent_device():
    with pytest.raises(MotorDriverError):
        Esp32SerialDriver({'control_mode': 'pwm', 'max_wheel_speed_rad_s': 5.0})

    class Silent(FakeEsp32):
        def _handle(self, line):
            pass
    drv, _ = make(fake=Silent())
    with pytest.raises(MotorDriverError):
        drv.connect(timeout=0.5)


def test_factory_knows_esp32():
    with pytest.raises(MotorDriverError):            # params incomplete -> clear error, not crash
        create_driver('esp32_serial', {})


# ------------------------------------------------------------ mega_rover_bridge (2026-12-23)
class FakeMega(FakeEsp32):
    """FakeEsp32 that identifies as mega_rover_bridge and also streams IMU lines."""

    def _handle(self, line):
        if line == '?':
            self.commands.append(line)
            self.tx.append(b'I mega_rover_bridge 0.1.0 encoders=6 imu=0x68\n')
            self.tx.append(b'U 100 0 0 8192 655 0 -655\n')
            return
        super()._handle(line)


def test_parse_imu_and_mechanism_format():
    from rover_hardware.esp32_protocol import fmt_mechanism
    assert parse_line('U 12 1 -2 8192 3 4 -5') == ('U', 12, [1, -2, 8192, 3, 4, -5])
    assert parse_line('U 12 1 2') is None
    assert fmt_mechanism('D', 1500) == 'D 1000\n'
    assert fmt_mechanism('A', -250.4) == 'A -250\n'


def test_mega_swap_sides_commands_encoders_and_imu():
    fake = FakeMega(ticks_per_duty=1.0)
    drv, _ = make(dict(PARAMS, swap_sides=True), fake=fake)
    drv.connect(timeout=2.0)
    try:
        assert drv._ident.startswith('mega_rover_bridge')
        assert 'C 1 1 1 1 -1 1' in fake.commands              # signs swapped to board order
        drv.set_wheel_velocities(2.5, -5.0)                    # rover left 2.5, rover right -5
        assert fake.commands[-1] == 'P -1000 500'              # board left = rover right
        deadline = time.monotonic() + 1.0
        speeds = None
        while time.monotonic() < deadline:
            drv.set_wheel_velocities(2.5, -5.0)
            time.sleep(0.05)
            speeds = drv.read_wheel_velocities()
        assert speeds[0] == pytest.approx(math.pi, rel=0.2)    # rover left measured from board right
        assert speeds[1] == pytest.approx(-2 * math.pi, rel=0.2)
        assert drv.imu_raw is not None and drv.imu_raw[2][2] == 8192
        drv.set_mechanism(0.5, -0.25)
        assert fake.commands[-2:] == ['D 500', 'A -250']
    finally:
        drv.close()


def test_factory_knows_mega():
    from rover_hardware.motor_driver import create_driver
    drv = create_driver('mega_serial', {'serial_port': '/dev/fake', 'max_wheel_speed_rad_s': 5.0})
    assert drv.swap is False


# ------------------------------------------------------------ ESP32 motors + Mega encoders (2026-12-25)
class FakeDrive(FakeEsp32):
    """esp32_drive_bridge: motors only, never sends encoder lines."""

    def _handle(self, line):
        if line == '?':
            self.commands.append(line)
            self.tx.append(b'I esp32_drive_bridge 0.2.0 drivers=4\n')
            return
        super()._handle(line)

    def read(self, n):
        time.sleep(0.005)
        with self.lock:
            out = b''.join(self.tx)
            self.tx = []
            return out


class FakeEncMega(FakeEsp32):
    """mega_rover_bridge 0.2: encoders follow the duty of the drive board."""

    def __init__(self, drive):
        super().__init__(ticks_per_duty=1.0)
        self.drive = drive

    def _handle(self, line):
        if line == '?':
            self.commands.append(line)
            self.tx.append(b'I mega_rover_bridge 0.2.0 encoders=6 imu=none\n')
            return
        super()._handle(line)

    def read(self, n):
        self.duty = self.drive.duty
        return super().read(n)


def test_two_boards_commands_to_esp32_counts_from_mega():
    drive = FakeDrive()
    mega = FakeEncMega(drive)
    boards = {'/dev/esp': drive, '/dev/mega': mega}
    params = dict(PARAMS, serial_port='/dev/esp', encoder_port='/dev/mega', swap_sides=True)
    drv = Esp32SerialDriver(params, serial_factory=lambda port, baud: boards[port])
    drv.connect(timeout=2.0)
    try:
        assert 'esp32_drive_bridge' in drv._ident and 'mega_rover_bridge' in drv._ident
        assert any(c.startswith('C ') for c in mega.commands)     # encoder signs go to the Mega
        assert not any(c.startswith('C ') for c in drive.commands)
        assert 'R' in mega.commands
        deadline = time.monotonic() + 1.0
        speeds = None
        while time.monotonic() < deadline:
            drv.set_wheel_velocities(2.5, -5.0)
            time.sleep(0.05)
            speeds = drv.read_wheel_velocities()
        assert drive.commands[-1] == 'P -1000 500'                 # swapped sides on the ESP32
        assert speeds[0] == pytest.approx(math.pi, rel=0.2)
        assert speeds[1] == pytest.approx(-2 * math.pi, rel=0.2)
    finally:
        drv.close()
    assert drive.commands[-1] == 'S'


def test_one_board_missing_reports_port():
    drive = FakeDrive()

    class Silent(FakeDrive):
        def _handle(self, line):
            self.commands.append(line)
    boards = {'/dev/esp': drive, '/dev/mega': Silent()}
    params = dict(PARAMS, serial_port='/dev/esp', encoder_port='/dev/mega')
    drv = Esp32SerialDriver(params, serial_factory=lambda port, baud: boards[port])
    with pytest.raises(Exception, match='/dev/mega'):
        drv.connect(timeout=0.6)
