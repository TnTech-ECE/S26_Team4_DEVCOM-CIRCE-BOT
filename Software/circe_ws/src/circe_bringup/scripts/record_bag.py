#!/usr/bin/env python3
"""Record a CIRCE run as a rosbag. Started by circe_bringup.launch.py (record_bag:=true,
the default); also runs by hand:

    ros2 run circe_bringup record_bag.py [--dir ~/circe_bags] [--max-total-gb 100]

What: every topic except camera images (sensor_msgs Image, CompressedImage and
CameraInfo). That keeps /rosout (every node's log), /tf, scans, maps, costmaps, Nav2
plans/feedback, odometry, IMU, diagnostics and all Teensy, spool and battery topics.
Topics that appear later (layers start one by one) are picked up as they come.

Depth (--depth true, the default): the D456 depth image and its camera_info are kept
(424x240 @ 5 Hz, about 0.5 MB/s compressed, ~2 GB/hour). Every other image and
camera_info topic is still dropped. View it as points with RViz/Foxglove DepthCloud, or
replay it through terrain_node to see what the costmaps were built from.

Where: <dir>/circe_NNNN_<YYYYmmdd_HHMMSS>/, MCAP with zstd_fast chunk compression, a new
file every --split-s seconds. NNNN counts up, so the order is right even when the Pi's
date is wrong (no RTC battery: before NTP sync the clock can be days behind). If the Pi
loses power, only the last file lacks its index; `mcap recover` rebuilds it.

Disk: before recording, deletes the oldest circe_NNNN_* folders until the total is under
--max-total-gb, and records nothing if less than --min-free-gb would be left free. Copy
a bag off the Pi to keep it.

Stops cleanly on Ctrl-C / launch shutdown (SIGINT goes straight to the recorder).
Replay: ros2 bag play <folder>; look: ros2 bag info <folder>, or open the .mcap files in
Foxglove / PlotJuggler.
"""

import argparse
import datetime
import os
from pathlib import Path
import re
import shutil
import sys

NAME = re.compile(r'^circe_(\d{4,})_')
EXCLUDED_TYPES = ['sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage',
                  'sensor_msgs/msg/CameraInfo']
# With --depth true: every topic ending in /image... or /camera_info except these two.
# rosbag2 matches with std::regex (ECMAScript), which has the (?!...) lookahead.
NON_DEPTH_IMAGES = '^(?!{depth}$|{info}$).*/(image[^/]*|camera_info)$'
GB = 1e9


def bags(root):
    """(number, path) of this script's bag folders, oldest first."""
    out = []
    for p in root.iterdir() if root.is_dir() else []:
        m = NAME.match(p.name)
        if m and p.is_dir() and not p.is_symlink():
            out.append((int(m.group(1)), p))
    return sorted(out)


def size(path):
    total = 0
    for dirpath, _, files in os.walk(path):
        for f in files:
            try:
                total += os.lstat(os.path.join(dirpath, f)).st_size
            except OSError:
                pass
    return total


def log(text):
    print(f'[record_bag] {text}', flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--dir', default='~/circe_bags')
    ap.add_argument('--max-total-gb', type=float, default=100.0)
    ap.add_argument('--min-free-gb', type=float, default=10.0)
    ap.add_argument('--split-s', type=int, default=300)
    ap.add_argument('--depth', type=lambda v: v.lower() in ('1', 'true', 'yes', 'on'),
                    default=True, help='also record the depth image + camera_info (true/false)')
    ap.add_argument('--depth-topic', default='/camera/camera/depth/image_rect_raw')
    args = ap.parse_args()

    root = Path(args.dir).expanduser()
    root.mkdir(parents=True, exist_ok=True)

    existing = bags(root)
    sizes = {p: size(p) for _, p in existing}
    total = sum(sizes.values())
    while existing and total > args.max_total_gb * GB:
        _, oldest = existing.pop(0)
        shutil.rmtree(oldest, ignore_errors=True)
        total -= sizes[oldest]
        log(f'deleted {oldest.name} ({sizes[oldest] / GB:.1f} GB) to stay under '
            f'{args.max_total_gb:g} GB')

    free = shutil.disk_usage(root).free
    if free < args.min_free_gb * GB:
        log(f'NOT RECORDING: only {free / GB:.1f} GB free on {root} (need '
            f'{args.min_free_gb:g} GB). Copy old bags off and delete them.')
        return 1

    number = existing[-1][0] + 1 if existing else 1
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    out = root / f'circe_{number:04d}_{stamp}'
    log(f'recording to {out} ({len(existing)} older bags, {total / GB:.1f} GB; '
        f'{free / GB:.0f} GB free)')

    if args.depth:
        info = args.depth_topic.rsplit('/', 1)[0] + '/camera_info'
        exclude = ['--exclude-topic-types', 'sensor_msgs/msg/CompressedImage',
                   '--exclude-regex', NON_DEPTH_IMAGES.format(depth=re.escape(args.depth_topic),
                                                              info=re.escape(info))]
        log(f'depth: recording {args.depth_topic} and {info}')
    else:
        exclude = ['--exclude-topic-types', *EXCLUDED_TYPES]

    cmd = ['ros2', 'bag', 'record', '--all-topics', *exclude,
           '--storage', 'mcap', '--storage-preset-profile', 'zstd_fast',
           '--max-bag-duration', str(args.split_s),
           '--output', str(out), '--log-level', 'warn', '--disable-keyboard-controls']
    # exec: the recorder becomes this process, so launch's SIGINT reaches it directly.
    os.execvp(cmd[0], cmd)


if __name__ == '__main__':
    sys.exit(main())
