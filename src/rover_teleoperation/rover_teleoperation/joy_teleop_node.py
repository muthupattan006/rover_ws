"""ROS 2 joystick teleop node for EvoFox Elite X2 Pro Wireless Controller.

Subscribes to `/joy` (sensor_msgs/Joy from `joy_node`) and publishes:
  - /cmd_vel             (geometry_msgs/Twist)
  - /mechanism/drum      (std_msgs/Float64)
  - /mechanism/actuator  (std_msgs/Float64)
  - /estop               (std_msgs/Bool, latched) on B button press

Safety guarantees:
  - Hold LB (deadman) to drive or operate mechanism; release -> immediate zero.
  - Wireless disconnect / battery loss (> joy_timeout_s) -> immediate zero.
  - Always sends zero velocity & mechanism duty on shutdown.
"""
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, Float64

from rover_common.qos import LATCHED_QOS
from rover_teleoperation.joy_logic import JoyTeleopState


class JoyTeleopNode(Node):

    def __init__(self):
        super().__init__('evofox_joy_teleop')

        def p(name, default):
            return self.declare_parameter(name, default).value

        cfg = {
            'max_linear_speed': p('max_linear_speed', 0.25),
            'max_angular_speed': p('max_angular_speed', 0.65),
            'normal_scale': p('normal_scale', 0.5),
            'turbo_scale': p('turbo_scale', 1.0),
            'deadzone': p('deadzone', 0.12),
            'joy_timeout_s': p('joy_timeout_s', 0.5),
            'mechanism_duty': p('mechanism_duty', 0.5),
            'linear_axis': p('linear_axis', 1),
            'angular_axis': p('angular_axis', 3),
            'actuator_axis': p('actuator_axis', 7),
            'drum_axis': p('drum_axis', 6),
            'invert_linear': p('invert_linear', False),
            'invert_angular': p('invert_angular', False),
            'invert_actuator': p('invert_actuator', False),
            'invert_drum': p('invert_drum', False),
            'enable_button': p('enable_button', 4),
            'turbo_button': p('turbo_button', 5),
            'estop_button': p('estop_button', 1),
            'require_enable_button': p('require_enable_button', True),
            'mechanism_require_enable': p('mechanism_require_enable', True),
        }
        self.rate = float(p('publish_rate_hz', 20.0))
        self.state = JoyTeleopState(cfg)

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.drum_pub = self.create_publisher(Float64, 'mechanism/drum', 10)
        self.act_pub = self.create_publisher(Float64, 'mechanism/actuator', 10)
        self.estop_pub = self.create_publisher(Bool, 'estop', LATCHED_QOS)

        self.create_subscription(Joy, 'joy', self._on_joy, 10)
        self.create_timer(1.0 / max(1.0, self.rate), self._tick)
        self._last_log_state = None
        self.get_logger().info(
            'EvoFox Elite X2 Pro joy_teleop ready: hold LB to drive (L-stick Y / R-stick X), '
            'RB=turbo, B=e-stop, D-pad Up/Down=actuator, Left/Right=drum.'
        )

    def _on_joy(self, msg):
        action = self.state.update(msg.axes, msg.buttons, time.monotonic())
        if action == 'estop':
            self.estop_pub.publish(Bool(data=True))
            self.get_logger().error('JOYSTICK SOFTWARE E-STOP SENT (B button pressed)')

    def _publish_all(self, lin, ang, drum, act):
        tw = Twist()
        tw.linear.x = float(lin)
        tw.angular.z = float(ang)
        self.cmd_pub.publish(tw)
        self.drum_pub.publish(Float64(data=float(drum)))
        self.act_pub.publish(Float64(data=float(act)))

    def _tick(self):
        lin, ang, drum, act, turbo = self.state.command(time.monotonic())
        self._publish_all(lin, ang, drum, act)
        sig = (round(lin, 2), round(ang, 2), round(drum, 2), round(act, 2), turbo)
        if sig != self._last_log_state and (any(v != 0.0 for v in sig[:4]) or self._last_log_state is not None):
            self.get_logger().info(
                'cmd lin=%+.2f ang=%+.2f drum=%+.2f act=%+.2f turbo=%s' % sig,
                throttle_duration_sec=0.5,
            )
            self._last_log_state = sig

    def send_zero(self):
        for _ in range(3):
            self._publish_all(0.0, 0.0, 0.0, 0.0)
            time.sleep(0.03)


def main(args=None):
    rclpy.init(args=args)
    node = JoyTeleopNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.send_zero()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
