import pytest
from rover_teleoperation.teleop_logic import TeleopState


def make():
    return TeleopState(max_linear=0.2, max_angular=0.6, key_timeout=0.5, scale=1.0)


def test_starts_stopped():
    assert make().command(0.0) == (0.0, 0.0)


def test_forward_then_timeout():
    s = make()
    s.handle_key('w', 1.0)
    assert s.command(1.2) == pytest.approx((0.2, 0.0))
    assert s.command(1.6) == (0.0, 0.0)          # stale -> stop


def test_turns_and_reverse():
    s = make()
    s.handle_key('a', 0.0)
    assert s.command(0.1) == pytest.approx((0.0, 0.6))
    s.handle_key('s', 0.2)
    assert s.command(0.3) == pytest.approx((-0.2, 0.0))


def test_stop_key():
    s = make()
    s.handle_key('w', 0.0)
    s.handle_key(' ', 0.1)
    assert s.command(0.2) == (0.0, 0.0)


def test_scale_limits():
    s = make()
    for _ in range(20):
        s.handle_key('+', 0)
    assert s.scale == 1.0
    for _ in range(20):
        s.handle_key('-', 0)
    assert s.scale == pytest.approx(0.1)


def test_quit_and_estop_stop_motion():
    s = make()
    s.handle_key('w', 0.0)
    assert s.handle_key('!', 0.1) == 'estop'
    assert s.command(0.1) == (0.0, 0.0)
    assert s.handle_key('\x03', 0.2) == 'quit'


def test_invalid_limits():
    with pytest.raises(ValueError):
        TeleopState(0, 1, 1)
