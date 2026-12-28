"""MotorDriver for the single-board Arduino Mega 2560 bridge.

Pi <-USB serial (/dev/ttyACM0)-> Arduino Mega 2560 (firmware/mega_rover_bridge)
  -> 4x BTS7960 (500 Hz Timer1 SW PWM) + 4 active corner encoders (LF, LR, RF, RR)
  -> optional MPU6050 IMU on I2C (D20/D21, NO magnetometer).

control_mode:
  pwm       open loop. wheel rad/s -> duty = w / max_wheel_speed_rad_s.
            Works on mega_rover_bridge v0.3.0 (capped to max_duty_permille).
  velocity  reserved for closed-loop firmware builds (needs counts_per_wheel_rev).

Odometry feedback is reported only when odometry.encoders_available is true
AND counts_per_wheel_rev is known. It is never derived from commands.
"""
import math
import threading
import time

from rover_hardware.mega_protocol import (FIRMWARE_NAMES, WheelSpeedEstimator, fmt_gains,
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
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser


class MegaSerialDriver(MotorDriver):

    def __init__(self, params, logger=None, serial_factory=_open_serial):
        self.log = logger
        self.port = params.get('serial_port')
        if not self.port:
            raise MotorDriverError('motor_controller.serial_port is not set (see motor_controller.yaml)')
        self.baud = int(params.get('baudrate') or 115200)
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
        # swap_sides: the board's 'left' channel (encoders LF LM LR, CAD names) is on the ROVER's right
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

        self.ser = None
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
            self.log.info('[mega] ' + msg)

    def _write(self, text):
        if self._error:
            raise MotorDriverError('serial link failed: %s' % self._error)
        try:
            self.ser.write(text.encode('ascii'))
        except Exception as exc:  # noqa: BLE001 - serial.SerialException and OSError
            self._error = str(exc)
            raise MotorDriverError('serial write failed: %s' % exc)

    def _reader(self):
        buf = b''
        while not self._stop_evt.is_set():
            try:
                chunk = self.ser.read(256)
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
                        self._ident = msg[1]
                    self._info(msg[1])
                elif self.log:
                    self.log.error('[mega] ' + msg[1])

    # ------------------------------------------------------------ MotorDriver API
    def connect(self, timeout=None):
        timeout = self.connect_timeout if timeout is None else timeout
        try:
            self.ser = self._factory(self.port, self.baud)
        except Exception as exc:  # noqa: BLE001
            self.close()
            raise MotorDriverError('cannot open %s: %s' % (self.port, exc))
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()
        end = time.monotonic() + timeout
        while self._ident is None and time.monotonic() < end:
            self._write('?\n')
            time.sleep(0.25)
        if self._ident is None:
            self.close()
            raise MotorDriverError(
                'no reply from mega_rover_bridge on %s (flashed? right port/baud?)' % self.port
            )
        self._write('S\n')
        self._write(fmt_signs(self.signs[3:] + self.signs[:3] if self.swap else self.signs))
        if self.mode == 'velocity':
            kff = 0.0
            if self.max_w:   # duty permille per count/s at full speed
                kff = 1000.0 / (self.max_w * self.cpr / (2.0 * math.pi))
            self._write(fmt_gains(self.kp, self.ki, kff))
        self._write('R\n')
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
        """Drum motors / linear actuator duty in -1..1 (accepted by mega_rover_bridge)."""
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
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:  # noqa: BLE001
                pass

    @property
    def has_feedback(self):
        return self._feedback
