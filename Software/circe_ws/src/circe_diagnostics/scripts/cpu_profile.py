#!/usr/bin/env python3
"""Per-node CPU breakdown of the running stack, for finding what to optimise.

    ros2 run circe_diagnostics cpu_profile.py              # 30 s sample
    ros2 run circe_diagnostics cpu_profile.py --seconds 60 --all

Reads /proc directly (no ROS, no deserialising), so it adds nothing to the load it
measures. Run it once the stack has settled, ideally while Nav2 is driving a goal.
Processes are named by their __node:= argument where launch passed one, else by the
executable. 100 % = one full core; the Pi 5 has 4.
"""

import argparse
import os
import time

TICKS = os.sysconf('SC_CLK_TCK')
CORES = os.cpu_count()


def _name(pid):
    try:
        with open(f'/proc/{pid}/cmdline', 'rb') as f:
            args = [a.decode(errors='replace') for a in f.read().split(b'\0') if a]
    except OSError:
        return None
    if not args:
        return None
    for a in args:
        if a.startswith('__node:='):
            return a.split(':=', 1)[1]
    # Python nodes run as `python3 /path/script.py`; name them by the script.
    # Electron (VS Code) rewrites argv into one space-joined string; use comm instead.
    if ' ' in args[0]:
        try:
            with open(f'/proc/{pid}/comm') as f:
                return f.read().strip()
        except OSError:
            return None
    exe = os.path.basename(args[0])
    if exe.startswith('python') and len(args) > 1:
        return os.path.basename(args[1])
    return exe


def _ticks(pid):
    try:
        with open(f'/proc/{pid}/stat') as f:
            fields = f.read().rsplit(')', 1)[1].split()
    except OSError:
        return None
    return int(fields[11]) + int(fields[12])    # utime + stime


def _system_busy():
    with open('/proc/stat') as f:
        vals = [int(v) for v in f.readline().split()[1:]]
    idle = vals[3] + vals[4]
    return sum(vals) - idle, sum(vals)


def _sample():
    out = {}
    for pid in os.listdir('/proc'):
        if pid.isdigit():
            t = _ticks(pid)
            if t is not None:
                out[pid] = t
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--seconds', type=float, default=30.0)
    ap.add_argument('--all', action='store_true',
                    help='List every process, not just the top 25')
    args = ap.parse_args()

    before, (busy0, total0) = _sample(), _system_busy()
    print(f'sampling {args.seconds:.0f} s ...', flush=True)
    time.sleep(args.seconds)
    after, (busy1, total1) = _sample(), _system_busy()

    per_name = {}
    for pid, t1 in after.items():
        t0 = before.get(pid)
        if t0 is None or t1 <= t0:
            continue
        name = _name(pid)
        if name is None:
            continue
        pct = (t1 - t0) / TICKS / args.seconds * 100.0
        per_name[name] = per_name.get(name, 0.0) + pct

    rows = sorted(per_name.items(), key=lambda kv: kv[1], reverse=True)
    if not args.all:
        rows = rows[:25]

    system = (busy1 - busy0) / max(total1 - total0, 1) * 100.0
    print(f'\n{"process / node":<40} {"% of 1 core":>12} {"% of Pi":>9}')
    print('-' * 63)
    for name, pct in rows:
        print(f'{name[:40]:<40} {pct:>12.1f} {pct / CORES:>9.1f}')
    print('-' * 63)
    print(f'{"whole system (all processes)":<40} {"":>12} {system:>9.1f}')


if __name__ == '__main__':
    main()
