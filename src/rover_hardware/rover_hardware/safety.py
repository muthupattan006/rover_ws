"""Pure-Python safety helpers (no ROS imports, unit-testable)."""


def clamp(value, limit):
    """Clamp value to [-limit, limit]."""
    return max(-limit, min(limit, value))


class CommandWatchdog:
    """Reports a command as stale when none arrived within `timeout` seconds."""

    def __init__(self, timeout):
        if timeout <= 0.0:
            raise ValueError('timeout must be positive')
        self.timeout = timeout
        self._last = None

    def feed(self, now):
        self._last = now

    def is_stale(self, now):
        return self._last is None or (now - self._last) > self.timeout


class SlewRateLimiter:
    """Limit how fast a value may change (acceleration limit)."""

    def __init__(self, max_rate):
        self.max_rate = abs(max_rate)
        self.value = 0.0

    def step(self, target, dt):
        if dt <= 0.0:
            return self.value
        max_delta = self.max_rate * dt
        self.value += max(-max_delta, min(max_delta, target - self.value))
        return self.value

    def reset(self):
        self.value = 0.0


class EStopLatch:
    """Software emergency-stop latch.

    Once triggered it stays active until an explicit reset (a second,
    deliberate action, mirroring the CAC E-STOP rule). Reset is refused while
    the trigger input is still asserted.

    NOTE: this is a supplementary software stop. The rulebook requires a
    hardware E-STOP that physically disconnects the batteries; software can
    never replace it.
    """

    def __init__(self):
        self.active = False
        self._input = False

    def set_input(self, asserted):
        self._input = bool(asserted)
        if self._input:
            self.active = True

    def reset(self):
        if self._input:
            return False
        self.active = False
        return True
