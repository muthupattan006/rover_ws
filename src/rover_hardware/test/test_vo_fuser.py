import math

from rover_hardware.vo_fuser import VoFusion


def _drive(f, seconds, wheel_v, true_v, w=0.0, t=0.0, vo_ok=True, jump=0.0, state=(0.0, 0.0, 0.0)):
    """50 Hz gyro/wheel, 5 Hz VO delivered 0.3 s late."""
    x, y, th = state
    late = []
    for i in range(int(seconds * 50)):
        t += 0.02
        f.wheel(wheel_v)
        f.imu(t, w)
        th += w * 0.01; x += true_v * 0.02 * math.cos(th); y += true_v * 0.02 * math.sin(th); th += w * 0.01
        if i % 10 == 9:
            late.append((t, (x + jump, y, th)))
        while late and late[0][0] <= t - 0.3:
            f.vo(*late.pop(0), vo_ok)
    return t, (x, y, th)


def test_spinning_wheels_do_not_move_the_pose():
    f = VoFusion()
    _drive(f, 20.0, 0.12, 0.0)
    assert abs(f.pose[0]) < 0.06                     # wheels alone would say 2.4 m


def test_ten_percent_slip_and_turn_are_followed():
    f = VoFusion()
    _, (x, y, th) = _drive(f, 40.0, 0.132, 0.12, w=0.1)
    assert math.hypot(f.pose[0] - x, f.pose[1] - y) < 0.05 and abs(f.pose[2] - th) < 0.003


def test_lost_tracking_falls_back_to_scaled_wheels():
    f = VoFusion()
    t, s = _drive(f, 20.0, 0.132, 0.12)
    _, (x, _, _) = _drive(f, 10.0, 0.132, 0.12, t=t, vo_ok=False, state=s)
    assert abs(f.pose[0] - x) < 0.06


def test_impossible_vo_jump_is_ignored():
    f = VoFusion()
    t, s = _drive(f, 10.0, 0.0, 0.0)
    _drive(f, 5.0, 0.0, 0.0, t=t, jump=1.7, state=s)
    assert abs(f.pose[0]) < 0.02 and f.rejected >= 1
