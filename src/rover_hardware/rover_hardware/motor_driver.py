"""Replaceable motor-driver interface.

Implementations:
  mock          MockMotorDriver: never touches hardware, no feedback.
  esp32_serial  Esp32SerialDriver: ESP32 + Cytron MDD10A + OE-775 encoders
                (rover_hardware/esp32_driver.py, firmware/esp32_motor_bridge).
To add hardware: subclass MotorDriver and register it in `create_driver`.
"""
import abc


class MotorDriverError(RuntimeError):
    """Raised when the motor driver cannot be created or fails."""


class MotorDriver(abc.ABC):
    """Abstract left/right (skid-steer) motor driver."""

    @abc.abstractmethod
    def connect(self):
        """Open the hardware connection; raise MotorDriverError on failure."""

    @abc.abstractmethod
    def set_wheel_velocities(self, left, right):
        """Command wheel angular velocities in rad/s (positive = forward)."""

    @abc.abstractmethod
    def stop(self):
        """Command zero velocity immediately. Must be safe to call anytime."""

    @abc.abstractmethod
    def read_wheel_velocities(self):
        """Return measured (left, right) rad/s, or None if no encoders."""

    @abc.abstractmethod
    def close(self):
        """Stop the motors and release the hardware."""

    @property
    @abc.abstractmethod
    def has_feedback(self):
        """True if read_wheel_velocities returns real encoder measurements."""


class MockMotorDriver(MotorDriver):
    """Records commands only. Never moves motors, never invents feedback."""

    def __init__(self, logger=None):
        self._logger = logger
        self.last_command = (0.0, 0.0)
        self.connected = False

    def connect(self):
        self.connected = True
        if self._logger:
            self._logger.warn('MockMotorDriver active: commands are NOT sent to any hardware.')

    def set_wheel_velocities(self, left, right):
        self.last_command = (float(left), float(right))

    def stop(self):
        self.last_command = (0.0, 0.0)

    def read_wheel_velocities(self):
        return None

    def close(self):
        self.stop()
        self.connected = False

    @property
    def has_feedback(self):
        return False


def create_driver(name, params=None, logger=None):
    """Factory. `params` is the motor_controller config dict (for real drivers)."""
    if name == 'mock':
        return MockMotorDriver(logger=logger)
    if name in ('esp32_serial', 'mega_serial', 'esp32_mega'):   # same line protocol (firmware/*_bridge)
        from rover_hardware.esp32_driver import Esp32SerialDriver
        return Esp32SerialDriver(params or {}, logger=logger)
    raise MotorDriverError(
        "Motor driver '%s' is not implemented (available: mock, esp32_serial, esp32_mega)." % name)
