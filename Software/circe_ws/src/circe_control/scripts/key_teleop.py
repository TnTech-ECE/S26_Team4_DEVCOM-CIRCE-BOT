#!/usr/bin/env python3
"""Drive CIRCE with the arrow keys: hold a key to move, let go to stop. Publishes /cmd_vel.

    ros2 run circe_control key_teleop.py                  # in a terminal (works over ssh)
    ros2 run circe_control key_teleop.py --ros-args -p speed:=0.2 -p turn:=0.6

Keys:   Up/Down = forward/back   Left/Right = turn in place   (w/a/s/d work too)
        + / -   = faster/slower   space = stop now   q or Ctrl-C = stop and quit

A terminal gives no key-release events, only the key auto-repeat (a first press, a
~0.25-0.6 s pause, then ~30 repeats/s). So a key counts as held for FIRST_HOLD after the
first press (bridges the pause), then for REPEAT_HOLD after each repeat: letting go
stops the rover within ~0.15 s. The driver halts by itself 0.3 s after /cmd_vel stops
(cmd_vel_timeout_sec), so a frozen or killed teleop, or a dropped ssh/cable, also stops it.

Only one key repeats at a time in a terminal, so there is no diagonal: drive and turn
separately. When idle it sends zeros for a moment and then goes quiet, so it does not
fight Nav2 (collision_monitor also publishes /cmd_vel) while you are not pressing keys.
"""

import os
import select
import signal
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist

RATE_HZ = 20.0
FIRST_HOLD = 0.6     # s a first press counts as held (covers the auto-repeat delay)
REPEAT_HOLD = 0.15   # s each auto-repeat extends the hold
IDLE_ZEROS = 0.5     # s of zero twists after a release, then silence
SPEED_STEP = 1.25
MAX_SPEED = 1.0      # m/s
MAX_TURN = 2.0       # rad/s

# (linear, angular) direction for each key. Arrow keys arrive as ESC [ A..D or ESC O A..D.
DIRECTIONS = {
    'up': (1, 0), 'down': (-1, 0), 'left': (0, 1), 'right': (0, -1),
}
ARROWS = {'A': 'up', 'B': 'down', 'C': 'right', 'D': 'left'}
LETTERS = {'w': 'up', 's': 'down', 'a': 'left', 'd': 'right'}

HELP = (
    '\r\nCIRCE arrow-key drive  (publishing /cmd_vel)\r\n'
    '  Up/Down  forward/back     Left/Right  turn in place     (w/a/s/d also work)\r\n'
    '  + / -    faster/slower    space       stop now          q / Ctrl-C  quit\r\n'
    '  Hold a key to move, let go to stop.\r\n\r\n')


def parse_keys(data):
    """Turn raw terminal bytes into a list of key names ('up', 'stop', 'quit', ...)."""
    keys = []
    i = 0
    while i < len(data):
        c = data[i]
        if c == '\x1b' and i + 2 < len(data) and data[i + 1] in '[O':
            keys.append(ARROWS.get(data[i + 2], 'other'))
            i += 3
            continue
        lower = c.lower()
        if lower in LETTERS:
            keys.append(LETTERS[lower])
        elif c == ' ':
            keys.append('stop')
        elif c in '+=':
            keys.append('faster')
        elif c in '-_':
            keys.append('slower')
        elif lower == 'q' or c in '\x03\x04':   # q, Ctrl-C, Ctrl-D
            keys.append('quit')
        i += 1
    return keys


class Hold:
    """Which direction key is held, inferred from press and auto-repeat timing."""

    def __init__(self):
        self.key = None
        self.until = 0.0

    def press(self, key, now):
        repeat = key == self.key and now < self.until
        self.key = key
        self.until = now + (REPEAT_HOLD if repeat else FIRST_HOLD)

    def release(self):
        self.key = None
        self.until = 0.0

    def current(self, now):
        if self.key is not None and now >= self.until:
            self.key = None
        return self.key


def _interrupt(*_):
    raise KeyboardInterrupt


def main():
    if not sys.stdin.isatty():
        sys.exit('key_teleop.py needs a terminal. Over ssh use:  ssh -t circe ...')

    rclpy.init(args=sys.argv)
    node = rclpy.create_node('key_teleop')
    speed = node.declare_parameter('speed', 0.3).value     # m/s
    turn = node.declare_parameter('turn', 0.8).value       # rad/s
    topic = node.declare_parameter('topic', '/cmd_vel').value
    pub = node.create_publisher(Twist, topic, 1)   # driver subscribes reliable, depth 1

    # A hang-up (ssh or cable dropped) must stop the rover, same as q.
    signal.signal(signal.SIGHUP, _interrupt)
    signal.signal(signal.SIGTERM, _interrupt)

    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    hold = Hold()
    period = 1.0 / RATE_HZ
    zeros_until = 0.0
    last_status = None

    def send(lin, ang):
        msg = Twist()
        msg.linear.x = float(lin)
        msg.angular.z = float(ang)
        pub.publish(msg)

    try:
        tty.setraw(fd)
        sys.stdout.write(HELP)
        next_tick = time.monotonic()
        while True:
            timeout = max(0.0, next_tick - time.monotonic())
            ready, _, _ = select.select([fd], [], [], timeout)
            now = time.monotonic()
            if ready:
                try:
                    data = os.read(fd, 64).decode('latin-1')
                except OSError:    # terminal hung up: ssh or cable gone
                    break
                if not data:       # stdin closed
                    break
                for key in parse_keys(data):
                    if key == 'quit':
                        raise KeyboardInterrupt
                    if key == 'stop':
                        hold.release()
                        zeros_until = now + IDLE_ZEROS
                        send(0, 0)
                    elif key == 'faster':
                        speed = min(speed * SPEED_STEP, MAX_SPEED)
                        turn = min(turn * SPEED_STEP, MAX_TURN)
                    elif key == 'slower':
                        speed /= SPEED_STEP
                        turn /= SPEED_STEP
                    elif key in DIRECTIONS:
                        hold.press(key, now)
            if now < next_tick:
                continue
            next_tick += period
            if next_tick < now:            # fell behind (laptop slept, etc.)
                next_tick = now + period

            key = hold.current(now)
            if key is not None:
                lin, ang = DIRECTIONS[key]
                send(lin * speed, ang * turn)
                zeros_until = now + IDLE_ZEROS
            elif now < zeros_until:
                send(0, 0)

            status = (f'speed {speed:.2f} m/s  turn {turn:.2f} rad/s   '
                      f'{(key or "stopped"):8s}'
                      + ('   (nothing subscribes to ' + topic + ': is the driver up?)'
                         if pub.get_subscription_count() == 0 else ''))
            if status != last_status:
                sys.stdout.write('\r\x1b[K' + status)
                sys.stdout.flush()
                last_status = status
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):
            send(0, 0)
            time.sleep(0.02)
        try:
            termios.tcsetattr(fd, termios.TCSADRAIN, saved)
            sys.stdout.write('\r\nStopped.\n')
        except (termios.error, OSError):   # terminal already gone
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
