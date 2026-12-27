import pytest
from rover_hardware.motor_driver import (MockMotorDriver, MotorDriverError,
                                         create_driver)
from rover_hardware.safety import (CommandWatchdog, EStopLatch, SlewRateLimiter,
                                   clamp)


def test_watchdog():
    w = CommandWatchdog(0.5)
    assert w.is_stale(0.0)          # never fed -> stale (motors stay stopped)
    w.feed(1.0)
    assert not w.is_stale(1.4)
    assert w.is_stale(1.6)


def test_slew_limiter():
    s = SlewRateLimiter(1.0)
    assert s.step(10.0, 0.1) == pytest.approx(0.1)
    assert s.step(-10.0, 0.1) == pytest.approx(0.0)


def test_estop_requires_explicit_reset():
    e = EStopLatch()
    e.set_input(True)
    e.set_input(False)
    assert e.active                  # releasing the input does not reset
    assert e.reset()
    assert not e.active


def test_estop_reset_refused_while_asserted():
    e = EStopLatch()
    e.set_input(True)
    assert not e.reset()
    assert e.active


def test_clamp():
    assert clamp(5, 1) == 1 and clamp(-5, 1) == -1 and clamp(0.3, 1) == 0.3


def test_mock_driver_never_invents_feedback():
    d = create_driver('mock')
    assert isinstance(d, MockMotorDriver)
    d.connect()
    d.set_wheel_velocities(1.0, 2.0)
    assert d.read_wheel_velocities() is None
    assert not d.has_feedback
    d.close()
    assert d.last_command == (0.0, 0.0)


def test_unknown_driver_refused():
    with pytest.raises(MotorDriverError):
        create_driver('sabertooth')
