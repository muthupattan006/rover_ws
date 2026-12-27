"""Teleop state machine (pure Python, unit-tested).

Hold-to-drive: a motion key sets the command; if no key arrives within
`key_timeout` the command returns to zero. Terminal key auto-repeat keeps a
held key alive. The base controller's own watchdog is a second, independent
safety layer.
"""

MOTION_KEYS = {
    'w': (1.0, 0.0),    # forward
    's': (-1.0, 0.0),   # reverse
    'a': (0.0, 1.0),    # rotate left
    'd': (0.0, -1.0),   # rotate right
    'q': (1.0, 1.0),    # forward-left arc
    'e': (1.0, -1.0),   # forward-right arc
}
# Mud mechanism, hold to run: (drum, actuator) duty direction, scaled by mechanism_duty.
MECH_KEYS = {
    'u': (1.0, 0.0),    # drums dig (collect)
    'j': (-1.0, 0.0),   # drums reverse (dump)
    'i': (0.0, 1.0),    # actuator extend
    'k': (0.0, -1.0),   # actuator retract
}
STOP_KEYS = {' ', 'x'}
SPEED_UP, SPEED_DOWN = '+', '-'
ESTOP_KEY = '!'
QUIT_KEYS = {'\x03'}   # Ctrl-C

HELP = """
Rover keyboard teleop (hold key to drive; release = stop)
  w : forward        s : reverse
  a : turn left      d : turn right
  q / e : forward arc left / right
  u / j : drums dig / dump      i / k : actuator extend / retract   (hold)
  space or x : STOP
  + / - : speed scale up / down
  !  : publish software E-STOP (reset via base_controller service)
  Ctrl-C : quit (publishes zero velocity)
"""


class TeleopState:

    def __init__(self, max_linear, max_angular, key_timeout, scale=0.5, scale_step=0.1):
        if max_linear <= 0 or max_angular <= 0 or key_timeout <= 0:
            raise ValueError('limits and timeout must be positive')
        self.max_linear = max_linear
        self.max_angular = max_angular
        self.key_timeout = key_timeout
        self.scale = scale
        self.scale_step = scale_step
        self.direction = (0.0, 0.0)
        self.last_key_time = None
        self.mech = (0.0, 0.0)
        self.last_mech_time = None

    def handle_key(self, key, now):
        """Process one key. Returns 'quit', 'estop', or None."""
        if key in QUIT_KEYS:
            self.direction = (0.0, 0.0)
            self.mech = (0.0, 0.0)
            return 'quit'
        if key == ESTOP_KEY:
            self.direction = (0.0, 0.0)
            self.mech = (0.0, 0.0)
            return 'estop'
        if key in STOP_KEYS:
            self.direction = (0.0, 0.0)
            self.mech = (0.0, 0.0)
        elif key in MECH_KEYS:
            self.mech = MECH_KEYS[key]
            self.last_mech_time = now
        elif key == SPEED_UP:
            self.scale = min(1.0, round(self.scale + self.scale_step, 3))
        elif key == SPEED_DOWN:
            self.scale = max(self.scale_step, round(self.scale - self.scale_step, 3))
        elif key in MOTION_KEYS:
            self.direction = MOTION_KEYS[key]
            self.last_key_time = now
        return None

    def command(self, now):
        """(linear, angular) to publish now; zero if the key went stale."""
        if self.last_key_time is None or now - self.last_key_time > self.key_timeout:
            self.direction = (0.0, 0.0)
        return (self.direction[0] * self.max_linear * self.scale,
                self.direction[1] * self.max_angular * self.scale)

    def mechanism(self, now, duty):
        """(drum, actuator) duty to publish now; zero if the key went stale."""
        if self.last_mech_time is None or now - self.last_mech_time > self.key_timeout:
            self.mech = (0.0, 0.0)
        return self.mech[0] * duty, self.mech[1] * duty
