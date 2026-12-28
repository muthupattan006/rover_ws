"""Unit tests for pure-Python EvoFox Elite X2 Pro joystick logic."""
import math

from rover_teleoperation.joy_logic import JoyTeleopState, apply_deadzone


def _frame(lin=0.0, ang=0.0, dpad_x=0.0, dpad_y=0.0, lb=False, rb=False, b=False):
    axes = [0.0, lin, 0.0, ang, 0.0, 0.0, dpad_x, dpad_y]
    buttons = [0, int(b), 0, 0, int(lb), int(rb), 0, 0]
    return axes, buttons


def test_deadzone_and_rescaling():
    assert apply_deadzone(0.05, 0.12) == 0.0
    assert apply_deadzone(-0.12, 0.12) == 0.0
    assert math.isclose(apply_deadzone(1.0, 0.12), 1.0)
    assert math.isclose(apply_deadzone(-1.0, 0.12), -1.0)
    mid = apply_deadzone(0.56, 0.12)
    assert math.isclose(mid, 0.5, abs_tol=1e-6)


def test_deadman_blocks_drive_and_mechanism():
    st = JoyTeleopState({'max_linear_speed': 0.25, 'max_angular_speed': 0.6, 'normal_scale': 0.5})
    st.update(*_frame(lin=1.0, ang=-1.0, dpad_x=1.0, dpad_y=1.0, lb=False), now=1.0)
    assert st.command(1.1) == (0.0, 0.0, 0.0, 0.0, False)


def test_drive_normal_and_turbo():
    st = JoyTeleopState({
        'max_linear_speed': 0.25,
        'max_angular_speed': 0.60,
        'normal_scale': 0.5,
        'turbo_scale': 1.0,
        'deadzone': 0.12,
    })
    st.update(*_frame(lin=1.0, ang=-1.0, lb=True, rb=False), now=1.0)
    lin, ang, drum, act, turbo = st.command(1.05)
    assert math.isclose(lin, 0.125)
    assert math.isclose(ang, -0.30)
    assert (drum, act, turbo) == (0.0, 0.0, False)

    st.update(*_frame(lin=1.0, ang=1.0, lb=True, rb=True), now=1.1)
    lin, ang, _, _, turbo = st.command(1.15)
    assert math.isclose(lin, 0.25)
    assert math.isclose(ang, 0.60)
    assert turbo is True


def test_dpad_mechanism_and_estop_edge():
    st = JoyTeleopState({'mechanism_duty': 0.5})
    assert st.update(*_frame(dpad_x=-1.0, dpad_y=1.0, lb=True, b=True), now=2.0) == 'estop'
    # Held B must not keep re-triggering rising edge
    assert st.update(*_frame(dpad_x=-1.0, dpad_y=1.0, lb=True, b=True), now=2.1) is None
    _, _, drum, act, _ = st.command(2.15)
    assert math.isclose(drum, -0.5)
    assert math.isclose(act, 0.5)


def test_timeout_stops_rover():
    st = JoyTeleopState({'joy_timeout_s': 0.5})
    st.update(*_frame(lin=1.0, dpad_x=1.0, lb=True), now=1.0)
    assert st.command(1.6) == (0.0, 0.0, 0.0, 0.0, False)
