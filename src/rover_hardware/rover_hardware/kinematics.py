"""Skid-steer (6WD rocker-bogie) kinematics and wheel odometry integration.

The rover is modelled as a differential drive whose wheel separation is the
*effective* track width (calibrated; > geometric track because of skidding).
"""
import math


class SkidSteerKinematics:
    """Convert body twist <-> left/right wheel angular velocities."""

    def __init__(self, track_width, wheel_radius, max_wheel_speed=None):
        if track_width <= 0.0 or wheel_radius <= 0.0:
            raise ValueError('track_width and wheel_radius must be positive')
        self.track_width = float(track_width)
        self.wheel_radius = float(wheel_radius)
        self.max_wheel_speed = max_wheel_speed  # rad/s, None = unlimited

    def twist_to_wheels(self, linear, angular):
        """Return (left, right) wheel angular velocity in rad/s.

        If a wheel would exceed max_wheel_speed both wheels are scaled by the
        same factor, preserving the commanded path curvature.
        """
        half = self.track_width / 2.0
        left = (linear - angular * half) / self.wheel_radius
        right = (linear + angular * half) / self.wheel_radius
        if self.max_wheel_speed:
            peak = max(abs(left), abs(right))
            if peak > self.max_wheel_speed:
                scale = self.max_wheel_speed / peak
                left *= scale
                right *= scale
        return left, right

    def wheels_to_twist(self, left, right):
        """Return (linear m/s, angular rad/s) from wheel angular velocities."""
        v_left = left * self.wheel_radius
        v_right = right * self.wheel_radius
        return (v_left + v_right) / 2.0, (v_right - v_left) / self.track_width


class OdometryIntegrator:
    """Integrate body velocities into a planar pose (x, y, yaw)."""

    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

    def reset(self):
        self.x = self.y = self.yaw = 0.0

    def update(self, linear, angular, dt):
        """Second-order Runge-Kutta integration of a unicycle model."""
        if dt <= 0.0:
            return
        mid_yaw = self.yaw + angular * dt / 2.0
        self.x += linear * dt * math.cos(mid_yaw)
        self.y += linear * dt * math.sin(mid_yaw)
        self.yaw = math.atan2(math.sin(self.yaw + angular * dt),
                              math.cos(self.yaw + angular * dt))
