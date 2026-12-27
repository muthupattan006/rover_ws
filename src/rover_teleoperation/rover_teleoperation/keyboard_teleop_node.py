"""Keyboard teleop node. Must run in an interactive terminal:

    ros2 run rover_teleoperation keyboard_teleop --ros-args \
        --params-file $(ros2 pkg prefix rover_teleoperation)/share/rover_teleoperation/config/teleop.yaml

Publishes geometry_msgs/Twist on /cmd_vel at `publish_rate` Hz and always
sends zero velocity on exit.
"""
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, Float64

from rover_common.qos import LATCHED_QOS
from rover_teleoperation.teleop_logic import HELP, TeleopState


class KeyboardTeleop(Node):

    def __init__(self):
        super().__init__('keyboard_teleop')
        self.state = TeleopState(
            self.declare_parameter('max_linear_speed', 0.2).value,
            self.declare_parameter('max_angular_speed', 0.6).value,
            self.declare_parameter('key_timeout', 0.6).value,
            self.declare_parameter('initial_scale', 0.5).value)
        self.rate = self.declare_parameter('publish_rate', 10.0).value
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.estop_pub = self.create_publisher(Bool, 'estop', LATCHED_QOS)
        self.mech_duty = self.declare_parameter('mechanism_duty', 0.5).value
        self.drum_pub = self.create_publisher(Float64, 'mechanism/drum', 10)
        self.act_pub = self.create_publisher(Float64, 'mechanism/actuator', 10)

    def publish_mech(self, drum, act):
        self.drum_pub.publish(Float64(data=float(drum)))
        self.act_pub.publish(Float64(data=float(act)))

    def publish(self, lin, ang):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(lin), float(ang)
        self.pub.publish(msg)


def _read_key(timeout):
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    return sys.stdin.read(1) if ready else None


def main(args=None):
    if not sys.stdin.isatty():
        print('keyboard_teleop needs an interactive terminal (use `ros2 run`, not a '
              'background launch).', file=sys.stderr)
        return
    rclpy.init(args=args)
    node = KeyboardTeleop()
    settings = termios.tcgetattr(sys.stdin)
    print(HELP)
    last_print = None
    try:
        tty.setcbreak(sys.stdin.fileno())
        period = 1.0 / node.rate
        next_pub = time.monotonic()
        while rclpy.ok():
            key = _read_key(max(0.0, next_pub - time.monotonic()))
            now = time.monotonic()
            if key is not None:
                action = node.state.handle_key(key, now)
                if action == 'quit':
                    break
                if action == 'estop':
                    node.estop_pub.publish(Bool(data=True))
                    print('\n*** SOFTWARE E-STOP SENT ***')
            if now >= next_pub:
                lin, ang = node.state.command(now)
                node.publish(lin, ang)
                drum, act = node.state.mechanism(now, node.mech_duty)
                node.publish_mech(drum, act)
                status = (round(lin, 2), round(ang, 2), node.state.scale, drum, act)
                if status != last_print:
                    print('\rlinear %+.2f m/s  angular %+.2f rad/s  scale %.1f  drum %+.1f  actuator %+.1f   '
                          % status,
                          end='', flush=True)
                    last_print = status
                rclpy.spin_once(node, timeout_sec=0.0)
                next_pub = now + period
    except Exception as exc:  # noqa: BLE001
        print('\nteleop error: %s' % exc, file=sys.stderr)
    finally:
        for _ in range(3):          # make sure the stop command gets out
            node.publish(0.0, 0.0)
            node.publish_mech(0.0, 0.0)
            time.sleep(0.05)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        print('\nteleop stopped, zero velocity sent.')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
