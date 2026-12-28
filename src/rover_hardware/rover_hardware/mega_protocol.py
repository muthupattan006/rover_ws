"""Line protocol of firmware/mega_rover_bridge (Arduino Mega 2560, pure Python, unit-tested).

Encoder order everywhere: 0 LF (FL), 1 LM (ML, disabled), 2 LR (RL),
                          3 RF (FR), 4 RM (MR, disabled), 5 RR (RR).
See firmware/mega_rover_bridge/mega_rover_bridge.ino for the authoritative description.
"""
import math
from collections import deque

FIRMWARE_NAME = 'mega_rover_bridge'
FIRMWARE_NAMES = ('mega_rover_bridge',)
IMU_FIELDS = 6       # U <ms> ax ay az gx gy gz (raw int16, optional MPU6050 on Mega I2C)
NUM_ENCODERS = 6
LEFT = (0, 1, 2)
RIGHT = (3, 4, 5)
DUTY_LIMIT = 1000


def fmt_pwm(left, right):
    clamp = lambda v: int(max(-DUTY_LIMIT, min(DUTY_LIMIT, round(v))))  # noqa: E731
    return 'P %d %d\n' % (clamp(left), clamp(right))


def fmt_mechanism(kind, duty):
    """kind 'D' (drum motors) or 'A' (linear actuator); duty permille -1000..1000."""
    if kind not in ('D', 'A'):
        raise ValueError('mechanism kind must be D or A')
    return '%s %d\n' % (kind, int(max(-DUTY_LIMIT, min(DUTY_LIMIT, round(duty)))))


def fmt_velocity(left_cps, right_cps):
    return 'V %.1f %.1f\n' % (left_cps, right_cps)


def fmt_gains(kp, ki, kff):
    return 'G %.6f %.6f %.6f\n' % (kp, ki, kff)


def fmt_signs(signs):
    if len(signs) != NUM_ENCODERS:
        raise ValueError('need %d encoder signs' % NUM_ENCODERS)
    return 'C ' + ' '.join('1' if s >= 0 else '-1' for s in signs) + '\n'


def parse_line(line):
    """Return ('E', ms, [counts]) | ('U', ms, [ax ay az gx gy gz]) | ('I', text) | ('!', text) | None."""
    line = line.strip()
    if not line:
        return None
    if line.startswith('E '):
        parts = line.split()
        if len(parts) != 2 + NUM_ENCODERS:
            return None
        try:
            return 'E', int(parts[1]), [int(v) for v in parts[2:]]
        except ValueError:
            return None
    if line.startswith('U '):
        parts = line.split()
        if len(parts) != 2 + IMU_FIELDS:
            return None
        try:
            return 'U', int(parts[1]), [int(v) for v in parts[2:]]
        except ValueError:
            return None
    if line[0] in 'I!' and (len(line) == 1 or line[1] == ' '):
        return line[0], line[2:]
    return None


def median(values):
    v = sorted(values)
    n = len(v)
    if n == 0:
        return None
    return v[n // 2] if n % 2 else (v[n // 2 - 1] + v[n // 2]) / 2.0


class WheelSpeedEstimator:
    """Wheel angular speed from cumulative counts over a short time window.

    Low-resolution Hall encoders (7 PPR) quantize badly over one 20 ms
    report, so speed is taken over `window_s`. Each side uses the median of its
    enabled encoders (robust to one slipping or lifted rocker-bogie wheel).
    """

    def __init__(self, counts_per_wheel_rev, window_s=0.1, mask=None):
        if not counts_per_wheel_rev or counts_per_wheel_rev <= 0:
            raise ValueError('counts_per_wheel_rev must be positive')
        self.rad_per_count = 2.0 * math.pi / float(counts_per_wheel_rev)
        self.window_ms = window_s * 1000.0
        self.mask = list(mask) if mask is not None else [True] * NUM_ENCODERS
        if not any(self.mask[i] for i in LEFT) or not any(self.mask[i] for i in RIGHT):
            raise ValueError('each side needs at least one enabled encoder')
        self.samples = deque()

    def add(self, ms, counts):
        if self.samples and ms < self.samples[-1][0]:
            self.samples.clear()          # Mega rebooted (millis restarted)
        self.samples.append((ms, list(counts)))
        while len(self.samples) > 2 and ms - self.samples[1][0] >= self.window_ms:
            self.samples.popleft()

    def wheel_speeds(self):
        """Per-encoder rad/s, or None if fewer than two samples."""
        if len(self.samples) < 2:
            return None
        (t0, c0), (t1, c1) = self.samples[0], self.samples[-1]
        dt = (t1 - t0) / 1000.0
        if dt <= 0:
            return None
        return [(b - a) * self.rad_per_count / dt for a, b in zip(c0, c1)]

    def side_speeds(self):
        """(left, right) rad/s as the median of enabled encoders, or None."""
        w = self.wheel_speeds()
        if w is None:
            return None
        left = median([w[i] for i in LEFT if self.mask[i]])
        right = median([w[i] for i in RIGHT if self.mask[i]])
        return left, right
