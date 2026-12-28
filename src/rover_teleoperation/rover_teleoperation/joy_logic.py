"""Pure-Python joystick mapping & safety logic for the EvoFox Elite X2 Pro Wireless Controller.

Default button/axis indices follow standard Linux XInput mapping (`jstest /dev/input/js0`):
  - Left Stick Y  (axis 1): forward (+1) / backward (-1) -> cmd_vel.linear.x
  - Right Stick X (axis 3): left (+1) / right (-1)       -> cmd_vel.angular.z
  - D-pad Y       (axis 7): up (+1) / down (-1)          -> /mechanism/actuator
  - D-pad X       (axis 6): right (+1) / left (-1)       -> /mechanism/drum
  - LB            (button 4): deadman enable (hold to drive / run mechanism)
  - RB            (button 5): turbo (full scale while LB is also held)
  - B             (button 1): software e-stop (latched /estop = true)

If the EvoFox Elite X2 Pro is switched to DInput mode, set `angular_axis: 2` in
`config/joy_evofox_elite_x2_pro.yaml` after checking with `jstest /dev/input/js0`.
"""


def apply_deadzone(value, deadzone):
    """Return 0 inside |value| < deadzone, else smoothly rescaled to [-1, 1]."""
    v = max(-1.0, min(1.0, float(value)))
    dz = max(0.0, min(0.95, float(deadzone)))
    if abs(v) <= dz:
        return 0.0
    sign = 1.0 if v > 0.0 else -1.0
    return sign * (abs(v) - dz) / (1.0 - dz)


def _axis(axes, idx):
    return float(axes[idx]) if 0 <= idx < len(axes) else 0.0


def _btn(buttons, idx):
    return bool(buttons[idx]) if 0 <= idx < len(buttons) else False


class JoyTeleopState:
    """Stateful safety wrapper around raw Joy (axes, buttons) frames."""

    def __init__(self, cfg):
        self.max_lin = float(cfg.get('max_linear_speed', 0.25))
        self.max_ang = float(cfg.get('max_angular_speed', 0.65))
        self.normal_scale = float(cfg.get('normal_scale', 0.5))
        self.turbo_scale = float(cfg.get('turbo_scale', 1.0))
        self.deadzone = float(cfg.get('deadzone', 0.12))
        self.timeout_s = float(cfg.get('joy_timeout_s', 0.5))
        self.mech_duty = float(cfg.get('mechanism_duty', 0.5))

        self.linear_axis = int(cfg.get('linear_axis', 1))
        self.angular_axis = int(cfg.get('angular_axis', 3))
        self.actuator_axis = int(cfg.get('actuator_axis', 7))
        self.drum_axis = int(cfg.get('drum_axis', 6))
        self.invert_linear = bool(cfg.get('invert_linear', False))
        self.invert_angular = bool(cfg.get('invert_angular', False))
        self.invert_actuator = bool(cfg.get('invert_actuator', False))
        self.invert_drum = bool(cfg.get('invert_drum', False))

        self.enable_button = int(cfg.get('enable_button', 4))      # LB deadman
        self.turbo_button = int(cfg.get('turbo_button', 5))        # RB turbo
        self.estop_button = int(cfg.get('estop_button', 1))        # B e-stop
        self.require_enable = bool(cfg.get('require_enable_button', True))
        self.mech_require_enable = bool(cfg.get('mechanism_require_enable', True))

        self._last_rx = None
        self._axes = ()
        self._buttons = ()
        self._estop_prev = False

    def update(self, axes, buttons, now):
        """Process a new Joy message. Returns 'estop' on rising edge of B, else None."""
        self._axes = tuple(axes)
        self._buttons = tuple(buttons)
        self._last_rx = float(now)

        pressed = _btn(self._buttons, self.estop_button)
        rising = pressed and not self._estop_prev
        self._estop_prev = pressed
        return 'estop' if rising else None

    def is_stale(self, now):
        return self._last_rx is None or (float(now) - self._last_rx) > self.timeout_s

    def enabled(self, now):
        if self.is_stale(now):
            return False
        return (not self.require_enable) or _btn(self._buttons, self.enable_button)

    def command(self, now):
        """Return (linear_x, angular_z, drum_duty, actuator_duty, turbo_active)."""
        if self.is_stale(now):
            return 0.0, 0.0, 0.0, 0.0, False

        drive_ok = (not self.require_enable) or _btn(self._buttons, self.enable_button)
        mech_ok = (not self.mech_require_enable) or _btn(self._buttons, self.enable_button)
        turbo = drive_ok and _btn(self._buttons, self.turbo_button)
        scale = self.turbo_scale if turbo else self.normal_scale

        if drive_ok:
            lin_raw = apply_deadzone(_axis(self._axes, self.linear_axis), self.deadzone)
            ang_raw = apply_deadzone(_axis(self._axes, self.angular_axis), self.deadzone)
            if self.invert_linear:
                lin_raw = -lin_raw
            if self.invert_angular:
                ang_raw = -ang_raw
            lin = lin_raw * self.max_lin * scale
            ang = ang_raw * self.max_ang * scale
        else:
            lin, ang = 0.0, 0.0

        if mech_ok:
            act_raw = apply_deadzone(_axis(self._axes, self.actuator_axis), 0.25)
            drum_raw = apply_deadzone(_axis(self._axes, self.drum_axis), 0.25)
            if self.invert_actuator:
                act_raw = -act_raw
            if self.invert_drum:
                drum_raw = -drum_raw
            # Snap D-pad to exact +-mechanism_duty
            act = (1.0 if act_raw > 0.0 else (-1.0 if act_raw < 0.0 else 0.0)) * self.mech_duty
            drum = (1.0 if drum_raw > 0.0 else (-1.0 if drum_raw < 0.0 else 0.0)) * self.mech_duty
        else:
            drum, act = 0.0, 0.0

        return lin, ang, drum, act, turbo
