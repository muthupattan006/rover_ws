"""Bench tool for the Arduino Mega 2560 bridge (no ROS needed). Stop base_controller first.

  ros2 run rover_hardware encoder_monitor --port /dev/ttyACM0
      Live encoder counts. Turn ONE wheel by hand exactly N turns, then Ctrl-C:
      with --turns N it prints counts per wheel revolution for every encoder
      (expected ~2786 for a 7-PPR OE-775 with 99.5:1 gearbox; LM & RM are disabled).

  ros2 run rover_hardware encoder_monitor --port /dev/ttyACM0 --spin-test 250
      WHEELS OFF THE GROUND. Drives left side, then right side forward at
      250/1000 duty for 2 s each and reports which encoders moved and their
      sign -> suggested encoder_signs / invert flags for motor_controller.yaml.
"""
import argparse
import sys
import time

from rover_hardware.mega_protocol import (FIRMWARE_NAMES, LEFT, NUM_ENCODERS, RIGHT, fmt_pwm,
                                          parse_line)

NAMES = ['LF', 'LM', 'LR', 'RF', 'RM', 'RR']


class Link:

    def __init__(self, port, baud):
        from rover_hardware.mega_driver import _open_serial
        self.ser = _open_serial(port, baud)
        self.buf = b''
        self.counts = None
        self.ident = None

    def send(self, text):
        self.ser.write(text.encode('ascii'))

    def poll(self, duration=0.05):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            chunk = self.ser.read(256)
            if not chunk:
                continue
            self.buf += chunk
            while b'\n' in self.buf:
                raw, self.buf = self.buf.split(b'\n', 1)
                msg = parse_line(raw.decode('ascii', errors='replace'))
                if msg and msg[0] == 'E':
                    self.counts = msg[2]
                elif msg and msg[0] in 'I!':
                    if msg[1].startswith(FIRMWARE_NAMES):
                        self.ident = msg[1]
                    print('\n[mega] %s %s' % (msg[0], msg[1]))

    def close(self):
        try:
            self.send('S\n')
        finally:
            self.ser.close()


def _connect(args):
    link = Link(args.port, args.baud)
    for _ in range(16):
        link.send('?\n')
        link.poll(0.25)
        if link.ident:
            break
    if not link.ident:
        link.close()
        sys.exit('No reply from mega_rover_bridge on %s' % args.port)
    link.send('S\n')
    link.send('R\n')
    link.poll(0.2)
    return link


def monitor(link, turns):
    print('Turn a wheel by hand. Ctrl-C to finish.\n' + '  '.join('%8s' % n for n in NAMES))
    try:
        while True:
            link.send('S\n')                  # keeps motors stopped and feeds the watchdog
            link.poll(0.2)
            if link.counts:
                print('\r' + '  '.join('%8d' % c for c in link.counts), end='', flush=True)
    except KeyboardInterrupt:
        pass
    print('\n\nFinal counts:', dict(zip(NAMES, link.counts or [])))
    if turns and link.counts:
        for name, c in zip(NAMES, link.counts):
            if abs(c) > 10:
                print('  %s: %.1f counts per wheel revolution' % (name, abs(c) / turns))


def spin_test(link, duty):
    ans = input('Spin test drives the motors at %d/1000. Wheels OFF the ground? '
                'Type YES: ' % duty)
    if ans.strip() != 'YES':
        print('aborted')
        return
    results = {}
    for side, (lcmd, rcmd) in (('left', (duty, 0)), ('right', (0, duty))):
        link.send('R\n')
        link.poll(0.2)
        start = list(link.counts or [0] * NUM_ENCODERS)
        end_t = time.monotonic() + 2.0
        while time.monotonic() < end_t:
            link.send(fmt_pwm(lcmd, rcmd))
            link.poll(0.05)
        link.send('S\n')
        link.poll(0.5)
        results[side] = [b - a for a, b in zip(start, link.counts or start)]
        print('%-5s side forward command -> %s' % (side, dict(zip(NAMES, results[side]))))
    signs = []
    for i, name in enumerate(NAMES):
        d = results['left' if i in LEFT else 'right'][i]
        other = results['right' if i in LEFT else 'left'][i]
        if abs(d) < 5:
            print('  %s: NO COUNTS (wiring / pull-ups / power?)' % name)
            signs.append(1)
        else:
            signs.append(1 if d > 0 else -1)
        if abs(other) > 5:
            print('  %s: moved when the OTHER side was driven -> encoder on wrong side/pins' % name)
    print('\nSuggested motor_controller.yaml: encoder_signs: %s' % signs)
    print('Check by eye: did each side roll FORWARD? If a side rolled backward, set '
          'invert_left/invert_right: true (and re-run).')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--port', required=True)
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--turns', type=float, default=0.0, help='wheel turns made by hand')
    ap.add_argument('--spin-test', type=int, default=0, metavar='DUTY',
                    help='permille duty (e.g. 250). Wheels off the ground!')
    args = ap.parse_args(argv)
    link = _connect(args)
    print('Connected:', link.ident)
    try:
        if args.spin_test:
            spin_test(link, max(1, min(600, args.spin_test)))
        else:
            monitor(link, args.turns)
    finally:
        link.close()


if __name__ == '__main__':
    main()
