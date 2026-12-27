"""MotorDriver for the ESP32 motor bridge (Cytron MDD10A + OE-775 encoders).

Pi <-USB serial-> ESP32 (firmware/esp32_motor_bridge) -> MDD10A -> 6 motors.
2026-12-25 team hardware: TWO boards. serial_port = ESP32 (firmware/esp32_drive_bridge, 4x BTS7960,
motors only) and encoder_port = Arduino Mega (firmware/mega_rover_bridge, encoders + IMU only).
Without encoder_port everything goes over serial_port (one board, the old layout).

control_mode:
  pwm       open loop. wheel rad/s -> duty = w / max_wheel_speed_rad_s.
            Works before the encoders are calibrated. Use it for the first test.
  velocity  closed loop on the ESP32 (PI + feed-forward in counts/s).
            Needs counts_per_wheel_rev.
Odometry feedback is reported only when odometry.encoders_available is true
AND counts_per_wheel_rev is known. It is never derived from commands.
"""
import math
import threading
import time

from rover_hardware.esp32_protocol import (FIRMWARE_NAMES, WheelSpeedEstimator, fmt_gains,
                                           fmt_mechanism, fmt_pwm, fmt_signs, fmt_velocity,
                                           parse_line)
from rover_hardware.motor_driver import MotorDriver, MotorDriverError


def _open_serial(port, baud):
    import serial
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.timeout = 0.1
    ser.write_timeout = 0.2
    # Keep DTR/RTS low so opening the port does not hold the ESP32 in reset/boot mode.
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser


class Esp32SerialDriver(MotorDriver):

    def __init__(self, params, logger=None, serial_factory=_open_serial):
        self.log = logger
        self.port = params.get('serial_port')
        if not self.port:
            raise MotorDriverError('motor_controller.serial_port is not set (see motor_controller.yaml)')
        self.baud = int(params.get('baudrate') or 115200)
        self.enc_port = params.get('encoder_port') or ''        # Mega; '' = same board as motors
        self.mode = params.get('control_mode', 'pwm')
        self.max_w = params.get('max_wheel_speed_rad_s')
        self.cpr = params.get('counts_per_wheel_rev')
        self.signs = list(params.get('encoder_signs') or [1] * 6)
        self.kp = float(params.get('velocity_kp', 0.0))
        self.ki = float(params.get('velocity_ki', 0.0))
        self.stale_s = float(params.get('feedback_timeout_s', 0.3))
        self.max_duty = max(0.0, min(1000.0, float(params.get('max_duty_permille', 1000))))
        window = float(params.get('velocity_window_s', 0.1))
        mask = params.get('encoder_mask')
        # swap_sides: the board's 'left' channel (encoders FL ML RL, CAD names) is on the ROVER's right
        # (chassis_frame7: the camera end is the front). Swaps commands and encoder groups.
        self.swap = bool(params.get('swap_sides', False))
        self.connect_timeout = float(params.get('connect_timeout_s', 6.0))   # Mega resets on open
        if self.swap and mask is not None:
            mask = list(mask[3:]) + list(mask[:3])
        self._factory = serial_factory

        if self.mode not in ('pwm', 'velocity'):
            raise MotorDriverError("control_mode must be 'pwm' or 'velocity'")
        if self.mode == 'pwm' and not self.max_w:
            raise MotorDriverError('pwm mode needs motor_controller.max_wheel_speed_rad_s')
        if self.mode == 'velocity' and not self.cpr:
            raise MotorDriverError('velocity mode needs motor_controller.counts_per_wheel_rev '
                                   '(measure it with: ros2 run rover_hardware encoder_monitor)')
        self._feedback = bool(params.get('encoders_available')) and bool(self.cpr)
        self.estimator = WheelSpeedEstimator(self.cpr, window, mask) if self.cpr else None

        self.ser = None              # motor board
        self.enc = None              # encoder board (None = same as self.ser)
        self._idents = {}
        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._thread = None
        self._last_rx = None
        self._ident = None
        self._error = None
        self.last_counts = None
        self.imu_raw = None          # (host monotonic s, firmware ms, [ax ay az gx gy gz]) or None
        self.on_imu = None           # optional callback(ms, values), called from the reader thread

    # ------------------------------------------------------------ helpers
    def _info(self, msg):
        if self.log:
            self.log.info('[esp32] ' + msg)

    def _write(self, text, ser=None):
        if self._error:
            raise MotorDriverError('serial link failed: %s' % self._error)
        try:
            (ser or self.ser).write(text.encode('ascii'))
        except Exception as exc:  # noqa: BLE001 - serial.SerialException and OSError
            self._error = str(exc)
            raise MotorDriverError('serial write failed: %s' % exc)

    def _reader(self, ser, port):
        buf = b''
        while not self._stop_evt.is_set():
            try:
                chunk = ser.read(256)
            except Exception as exc:  # noqa: BLE001
                self._error = str(exc)
                return
            if not chunk:
                continue
            buf += chunk
            while b'\n' in buf:
                raw, buf = buf.split(b'\n', 1)
                msg = parse_line(raw.decode('ascii', errors='replace'))
                if msg is None:
                    continue
                if msg[0] == 'E':
                    counts = msg[2][3:] + msg[2][:3] if self.swap else msg[2]
                    with self._lock:
                        self._last_rx = time.monotonic()
                        self.last_counts = counts
                        if self.estimator:
                            self.estimator.add(msg[1], counts)
                elif msg[0] == 'U':
                    self.imu_raw = (time.monotonic(), msg[1], msg[2])
                    if self.on_imu:
                        self.on_imu(msg[1], msg[2])
                elif msg[0] == 'I':
                    if msg[1].startswith(FIRMWARE_NAMES):
                        self._idents[port] = msg[1]
                        self._ident = ' + '.join(self._idents.values())
                    self._info(msg[1])
                elif self.log:
                    self.log.error('[esp32] ' + msg[1])

    # ------------------------------------------------------------ MotorDriver API
    def connect(self, timeout=None):
        timeout = self.connect_timeout if timeout is None else timeout
        links = [(self.port, 'ser')] + ([(self.enc_port, 'enc')] if self.enc_port else [])
        self._threads = []
        for port, attr in links:
            try:
                setattr(self, attr, self._factory(port, self.baud))
            except Exception as exc:  # noqa: BLE001
                self.close()
                raise MotorDriverError('cannot open %s: %s' % (port, exc))
            t = threading.Thread(target=self._reader, args=(getattr(self, attr), port), daemon=True)
            t.start()
            self._threads.append(t)
        self._thread = self._threads[0]
        end = time.monotonic() + timeout
        while len(self._idents) < len(links) and time.monotonic() < end:
            for port, attr in links:
                if port not in self._idents:
                    self._write('?\n', getattr(self, attr))
            time.sleep(0.25)
        missing = [port for port, _ in links if port not in self._idents]
        if missing:
            self.close()
            raise MotorDriverError('no reply from the firmware on %s (flashed? right port/baud?)'
                                   % ', '.join(missing))
        self._write('S\n')
        enc = self.enc or self.ser
        self._write(fmt_signs(self.signs[3:] + self.signs[:3] if self.swap else self.signs), enc)
        if self.mode == 'velocity':
            kff = 0.0
            if self.max_w:   # duty permille per count/s at full speed
                kff = 1000.0 / (self.max_w * self.cpr / (2.0 * math.pi))
            self._write(fmt_gains(self.kp, self.ki, kff))
        self._write('R\n', enc)
        self._info('connected: %s (mode=%s, feedback=%s)' % (self._ident, self.mode, self._feedback))

    def set_wheel_velocities(self, left, right):
        if self.swap:
            left, right = right, left
        if self.mode == 'pwm':
            scale = 1000.0 / self.max_w
            cap = lambda d: max(-self.max_duty, min(self.max_duty, d))  # noqa: E731
            self._write(fmt_pwm(cap(left * scale), cap(right * scale)))
        else:
            k = self.cpr / (2.0 * math.pi)
            self._write(fmt_velocity(left * k, right * k))

    def set_mechanism(self, drum, actuator):
        """Drum motors / linear actuator duty in -1..1 (open loop). mega_rover_bridge only."""
        self._write(fmt_mechanism('D', drum * 1000.0))
        self._write(fmt_mechanism('A', actuator * 1000.0))

    def stop(self):
        if self.ser is not None and not self._error:
            self._write('S\n')

    def read_wheel_velocities(self):
        if not self._feedback:
            return None
        with self._lock:
            if self._last_rx is None or time.monotonic() - self._last_rx > self.stale_s:
                return None
            return self.estimator.side_speeds()

    def close(self):
        try:
            if self.ser is not None and not self._error:
                self.ser.write(b'S\n')
        except Exception:  # noqa: BLE001
            pass
        self._stop_evt.set()
        for t in getattr(self, '_threads', []):
            t.join(timeout=1.0)
        for ser in (self.ser, self.enc):
            if ser is not None:
                try:
                    ser.close()
                except Exception:  # noqa: BLE001
                    pass

    @property
    def has_feedback(self):
        return self._feedback
