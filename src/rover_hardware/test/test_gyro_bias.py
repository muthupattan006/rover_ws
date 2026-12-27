from rover_hardware.gyro_bias_tracker import StillBias


def test_bias_measured_when_still_and_updated_after_motion():
    e = StillBias(min_still_s=1.0, update_weight=0.5, max_step=1.0, update_still_s=1.0, calib_s=0.0)
    t = 0.0
    for _ in range(60):                                   # 1.2 s still at 0.01 rad/s offset
        e.sample((0.0, 0.0, 0.01), t, True); t += 0.02
    assert e.bias is not None and abs(e.bias[2] - 0.01) < 1e-9
    for _ in range(50):                                   # driving: turning at 0.5 rad/s, ignored
        e.sample((0.0, 0.0, 0.51), t, False); t += 0.02
    assert abs(e.bias[2] - 0.01) < 1e-9
    for _ in range(60):                                   # still again, offset drifted to 0.02
        e.sample((0.0, 0.0, 0.02), t, True); t += 0.02
    e.sample((0.0, 0.0, 0.5), t, False)                   # leaving: commit, blended 50/50
    assert abs(e.bias[2] - 0.015) < 1e-9


def test_short_stops_are_ignored():
    e = StillBias(min_still_s=1.0)
    t = 0.0
    for _ in range(20):
        e.sample((0.0, 0.0, 0.3), t, True); t += 0.02    # 0.4 s only
    e.sample((0.0, 0.0, 0.3), t, False)
    assert e.bias is None


def test_rocking_window_rejected():
    e = StillBias(min_still_s=1.0, max_std=0.004)
    t = 0.0
    for i in range(60):                                   # settling: +-0.05 rad/s oscillation
        e.sample((0.0, 0.0, 0.05 if i % 2 else -0.03), t, True); t += 0.02
    assert e.bias is None and e.rejected >= 1


def _still(e, t, seconds, z, ref=None):
    for i in range(int(seconds * 50)):
        e.sample((0.0, 0.0, z), t, True)
        if ref is not None and i % 10 == 9:
            e.reference(ref, t - 0.2, t)
        t += 0.02
    e.sample((0.0, 0.0, 0.3), t, False)
    return t + 0.02


def test_short_halts_do_not_update_and_steps_are_limited():
    e = StillBias(min_still_s=1.0, update_still_s=5.0, calib_s=0.0)
    t = _still(e, 0.0, 1.2, 0.0017)
    t = _still(e, t, 3.0, 0.0069)
    assert abs(e.bias[2] - 0.0017) < 1e-9
    _still(e, t, 6.0, 0.0069)
    assert 0.0 < e.bias[2] - 0.0017 <= 3.5e-4 + 1e-12


def test_creep_seen_by_visual_odometry_is_removed():
    e = StillBias(min_still_s=1.0, use_reference=True)
    _still(e, 0.0, 1.5, 0.0026, ref=0.0006)
    assert abs(e.bias[2] - 0.002) < 1e-9


def test_late_turn_rate_from_before_the_stop_is_ignored():
    e = StillBias(min_still_s=1.0, use_reference=True)
    t = _still(e, 0.0, 1.5, 0.002, ref=0.0)
    e.sample((0.0, 0.0, 0.002), t, True)
    e.reference(0.5, t - 0.3, t + 0.1)                    # started before the stop
    _still(e, t + 0.02, 6.0, 0.002, ref=0.0)
    assert abs(e.bias[2] - 0.002) < 1e-9


def test_start_up_standstill_is_averaged():
    e = StillBias(min_still_s=2.0, use_reference=True)
    t = 0.0
    for i in range(22 * 50):                              # 22 s still; first 2 s read 0.001 too high
        e.sample((0.0, 0.0, 0.003 if t < 2.0 else 0.002), t, True)
        if i % 10 == 9:
            e.reference(0.0, t - 0.2, t)
        t += 0.02
    assert abs(e.bias[2] - 0.002) < 1.5e-4
