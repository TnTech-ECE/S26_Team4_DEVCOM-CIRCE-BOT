#!/usr/bin/env python3
"""Un-stick a USB device after an e-stop and make sure its ROS driver publishes again.

    ros2 run circe_bringup usb_recover.py                 # the motor controller (rover)
    ros2 run circe_bringup usb_recover.py lidar
    ros2 run circe_bringup usb_recover.py --status        # USB state only, changes nothing
    ros2 run circe_bringup usb_recover.py --controller    # force the controller reset
    ros2 run circe_bringup usb_recover.py --check-only    # skip USB, just check/nudge ROS

Release the e-stop first: the motor controller has to be powered to come back.

1. Runs `sudo -n circe_usb_reset auto DEVICE` (one-time setup: sudo install_usb_reset.sh).
   That resets a stuck port, or a dead xHCI controller, and names every device it hit.
2. For DEVICE and every device the reset hit, waits for a fresh message on its topic.
3. If the device is back on USB but the topic stays silent for --nudge-after seconds, it
   stops that driver process. The bringup starts it with respawn=True, so it comes straight
   back on the new port. (The rover driver normally does this by itself: it exits when its
   data goes stale and respawns every ~1.5 s, 216 times after the 11-07 e-stop.)

The odom watchdog clears its error once /odometry/wheels is back. Nav2 goals stay cancelled:
send the mission again from CirceSoft.
Exit 0 when every checked topic is publishing again.
"""

import argparse
import os
import signal
import subprocess
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool

RESET = '/usr/local/sbin/circe_usb_reset'
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)

# topic proving the driver works, its /dev link, the driver executable, and whether stopping
# it is safe (respawn=True in the bringup). teensy_bridge and the RealSense node reconnect
# on their own, so they are only checked.
DEVICES = {
    'rover': dict(topic='/odometry/wheels', type=Odometry, qos=qos_profile_sensor_data,
                  dev='/dev/rover-control', proc='roverrobotics_driver', nudge=True),
    'lidar': dict(topic='/scan_raw', type=LaserScan, qos=qos_profile_sensor_data,
                  dev='/dev/rplidar', proc='sllidar_node', nudge=True),
    'teensy': dict(topic='/teensy/connected', type=Bool, qos=LATCHED,
                   dev='/dev/teensy', proc='teensy_bridge.py', nudge=False),
    'camera': dict(topic='/camera/camera/depth/image_rect_raw', type=Image,
                   qos=qos_profile_sensor_data, dev=None, proc='realsense2_camera_node',
                   nudge=False),
}


def run_reset(args):
    if not os.path.exists(RESET):
        sys.exit(f'{RESET} is not installed. One-time setup:\n  sudo '
                 f'{os.path.dirname(os.path.realpath(__file__))}/install_usb_reset.sh')
    mode = 'status' if args.status else 'controller' if args.controller else 'auto'
    cmd = ['sudo', '-n', RESET, mode, args.device] + (['--dry-run'] if args.dry_run else [])
    print('$', ' '.join(cmd), flush=True)
    proc = subprocess.run(cmd, capture_output=True, text=True)
    affected = set()
    for line in (proc.stdout + proc.stderr).splitlines():
        print('  ' + line)
        if line.startswith('affected:'):
            affected.update(line.split(':', 1)[1].split())
    if 'password is required' in proc.stderr:
        sys.exit('sudo asked for a password: run install_usb_reset.sh once with sudo.')
    return proc.returncode, affected


def find_procs(exe):
    """PIDs whose argv[0] or script is exactly `exe` (not wrappers, not this process)."""
    pids = []
    for pid in filter(str.isdigit, os.listdir('/proc')):
        if int(pid) == os.getpid():
            continue
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                argv = [a.decode(errors='replace') for a in f.read().split(b'\0') if a]
        except OSError:
            continue
        if argv and any(os.path.basename(a) == exe for a in argv[:2]):
            pids.append(int(pid))
    return pids


class Waiter(Node):

    def __init__(self, names):
        super().__init__('usb_recover')
        self.t0 = time.monotonic()
        self.seen = {}
        for n in names:
            d = DEVICES[n]
            self.create_subscription(d['type'], d['topic'],
                                     lambda m, n=n: self._got(n, m), d['qos'])

    def _got(self, name, msg):
        if name == 'teensy' and not msg.data:
            return                      # latched "disconnected"
        self.seen.setdefault(name, time.monotonic() - self.t0)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('device', nargs='?', default='rover', choices=sorted(DEVICES))
    ap.add_argument('--status', action='store_true', help='show USB state only')
    ap.add_argument('--controller', action='store_true', help='force the controller reset')
    ap.add_argument('--check-only', action='store_true', help='skip the USB reset')
    ap.add_argument('--dry-run', action='store_true', help='show the USB writes, do none')
    ap.add_argument('--timeout', type=float, default=30.0)
    ap.add_argument('--nudge-after', type=float, default=10.0)
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    names = {args.device}
    if not args.check_only:
        rc, affected = run_reset(args)
        if args.status or args.dry_run:
            return rc
        if rc == 2:
            print(f'{args.device} is not on USB. Release the e-stop / power the motor '
                  'controller, then run this again.')
            return 2
        # A controller reset whose devices the script could not name: check them all.
        names |= set(DEVICES) if 'unknown' in affected else affected & set(DEVICES)

    # Only check drivers that are part of the running bringup. Look for 3 s: a driver in its
    # respawn loop is gone for about 1 s between attempts.
    running = set()
    for _ in range(30):
        running |= {n for n in names if find_procs(DEVICES[n]['proc'])}
        if running == names:
            break
        time.sleep(0.1)
    for n in sorted(names - running):
        print(f'  {n}: driver {DEVICES[n]["proc"]} is not running (bringup not started, or '
              'that sensor is disabled); not checking its topic')
    if not running:
        return 0

    rclpy.init()
    node = Waiter(running)
    nudged = set()
    print(f'waiting for {", ".join(DEVICES[n]["topic"] for n in sorted(running))} ...',
          flush=True)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            el = time.monotonic() - node.t0
            if running <= node.seen.keys() or el > args.timeout:
                break
            for n in running - node.seen.keys() - nudged:
                d = DEVICES[n]
                if (d['nudge'] and el > args.nudge_after
                        and (d['dev'] is None or os.path.exists(d['dev']))):
                    pids = find_procs(d['proc'])
                    print(f'  {n}: {d["dev"]} is back but {d["topic"]} is silent; '
                          f'restarting {d["proc"]} (pid {pids}), launch respawns it',
                          flush=True)
                    for pid in pids:
                        try:
                            os.kill(pid, signal.SIGTERM)
                        except OSError:
                            pass
                    nudged.add(n)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    ok = True
    for n in sorted(running):
        if n in node.seen:
            print(f'  {n}: {DEVICES[n]["topic"]} publishing again '
                  f'({node.seen[n]:.1f} s){" after driver restart" if n in nudged else ""}')
        else:
            ok = False
            print(f'  {n}: {DEVICES[n]["topic"]} STILL SILENT after {args.timeout:.0f} s')
    if 'rover' in running and 'rover' in node.seen:
        print('Wheel odometry is back: the odom watchdog clears its error. Send the mission '
              'again from CirceSoft.')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
