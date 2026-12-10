#!/usr/bin/env python3
"""Block until named ROS graph signals are live, then exit. The launch sequencer.

    ros2 run circe_bringup wait_for.py --label base --timeout 60 \
        --tf true base_link lidar_link --topic true /odometry/wheels

Waits for actual output (not process start). Exits 0 when every enabled check passes;
on timeout exits 1 if --required is true, else 0.

    --topic ENABLED NAME          one message received (QoS mirrors the publisher)
    --changing ENABLED NAME       the topic's data changed --changes times (byte compare).
                                  For /robot_status: a driver that runs but does not read
                                  the motor controller publishes the same bytes forever
    --tf    ENABLED PARENT CHILD  transform resolvable
    --node  ENABLED NAME          node present in the graph
    --active ENABLED NAME         lifecycle node in the active state
    --resume ENABLED MANAGER      if every pending --active node has sat in "inactive" for
                                  --resume-after s, ask MANAGER (a nav2 lifecycle manager)
                                  to RESUME them; at most --resume-max times

ENABLED is a "true"/"false" string so disabled layers pass through immediately.

Why --resume: on the Pi, Nav2's lifecycle manager often aborts its own bringup right
after configuring the LAST server ("<node>/get_state service client:
async_send_request failed": the reply missed its ~2 s window while ~40 processes
start). Every server is then configured (inactive) but none is active, and the
costmaps never publish. It hit waypoint_follower and, after that was removed,
bt_navigator (2026-11-13, 3 of 4 full bringups). RESUME activates them; it is
what used to be sent by hand:
    ros2 service call /lifecycle_manager_navigation/manage_nodes \
        nav2_msgs/srv/ManageLifecycleNodes "{command: 2}"
A normal bringup activates each server within a second or two of configuring it,
so "inactive for --resume-after s" only happens after an abort.
"""

import argparse
import sys
import time

import rclpy
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer, TransformListener


def _enabled(text):
    """Interpret a launch-substituted boolean. Anything unrecognised is False."""
    return str(text).strip().lower() in ('1', 'true', 'yes', 'on')


class _Check:
    """One thing to wait for. `satisfied` latches true; `detail` explains the wait."""

    def __init__(self, description):
        self.description = description
        self.satisfied = False
        self.detail = 'not seen yet'

    def poll(self, node):
        raise NotImplementedError


class _TopicCheck(_Check):
    """Wait for an actual message, not merely for a publisher to exist."""

    def __init__(self, topic):
        super().__init__(f'message on {topic}')
        self.topic = topic
        self._sub = None
        self._seen = False
        self._raw = False       # subclasses: receive serialized bytes instead

    def poll(self, node):
        if self._seen:
            self.satisfied = True
            return

        if self._sub is None:
            try:
                infos = node.get_publishers_info_by_topic(self.topic)
            except Exception as exc:                      # invalid topic name
                self.detail = f'cannot query the graph: {exc}'
                return
            if not infos:
                self.detail = 'no publisher yet'
                return

            info = infos[0]
            try:
                msg_type = get_message(info.topic_type)
            except Exception:
                # Message package not installed: accept the live publisher.
                node.get_logger().warn(
                    f'{self.topic}: cannot import {info.topic_type}, '
                    'accepting the publisher itself as the signal')
                self._seen = True
                self.satisfied = True
                return

            self._sub = node.create_subscription(
                msg_type, self.topic, self._on_msg, self._mirror(info.qos_profile),
                raw=self._raw)
            self.detail = f'publisher up ({info.topic_type}), waiting for data'
            return

        self.detail = 'subscribed, waiting for data'

    @staticmethod
    def _mirror(publisher_qos):
        """Subscriber QoS compatible with this publisher (unknown -> best effort/volatile)."""
        reliability = publisher_qos.reliability
        if reliability not in (ReliabilityPolicy.RELIABLE, ReliabilityPolicy.BEST_EFFORT):
            reliability = ReliabilityPolicy.BEST_EFFORT

        durability = publisher_qos.durability
        if durability not in (DurabilityPolicy.VOLATILE, DurabilityPolicy.TRANSIENT_LOCAL):
            durability = DurabilityPolicy.VOLATILE

        return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                          reliability=reliability, durability=durability)

    def _on_msg(self, _msg):
        self._seen = True


class _ChangingCheck(_TopicCheck):
    """Wait until a topic's data actually changes, not just arrives.

    On 2026-11-21/22 the rover driver came up and passed the base gate while its
    /robot_status was frozen (it had stopped parsing the motor controller): /odometry/wheels
    still arrived, all zeros, so the old one-message check passed and "CIRCE IS UP" was
    printed over a blind rover. A healthy /robot_status changes every few messages even at
    rest (battery fields)."""

    def __init__(self, topic, changes):
        super().__init__(topic)
        self.description = f'{topic} changing'
        self._raw = True
        self._need = max(1, changes)
        self._last = None
        self._msgs = 0
        self._changes = 0

    def poll(self, node):
        super().poll(node)
        if self._sub is not None and not self._seen:
            if self._msgs == 0:
                self.detail = 'subscribed, waiting for data'
            else:
                self.detail = (f'{self._msgs} messages but only {self._changes}/{self._need} '
                               'changes: publishing the same data over and over')

    def _on_msg(self, data):
        self._msgs += 1
        if self._last is not None and data != self._last:
            self._changes += 1
            if self._changes >= self._need:
                self._seen = True
        self._last = data


class _TfCheck(_Check):
    """Wait for one edge of the TF tree."""

    def __init__(self, parent, child, buffer):
        super().__init__(f'transform {parent} -> {child}')
        self.parent = parent
        self.child = child
        self._buffer = buffer

    def poll(self, node):
        try:
            # Time() is the zero time, which tf2 reads as "the latest available".
            self.satisfied = self._buffer.can_transform(self.parent, self.child, Time())
        except Exception as exc:
            self.detail = f'lookup failed: {exc}'
            return
        if not self.satisfied:
            self.detail = 'edge not in the tree yet'


class _NodeCheck(_Check):
    """Wait for a node to appear in the graph (for nodes whose output is conditional)."""

    def __init__(self, name):
        super().__init__(f'node {name}')
        self.name = name.lstrip('/')

    def poll(self, node):
        self.satisfied = self.name in node.get_node_names()
        if not self.satisfied:
            self.detail = 'not in the graph yet'


class _ActiveCheck(_Check):
    """Wait for a lifecycle node to reach active. Its costmaps or topics can be up while
    the lifecycle manager has aborted the rest of the bringup."""

    def __init__(self, name):
        super().__init__(f'node {name} active')
        self.name = name.strip('/')
        self._client = None
        self._future = None
        # monotonic time it was first seen inactive (configured, not activated); for --resume
        self.inactive_since = None

    def poll(self, node):
        if self._client is None:
            self._client = node.create_client(GetState, f'/{self.name}/get_state')
        if self._future is None:
            if not self._client.service_is_ready():
                self.detail = 'no get_state service yet'
                return
            self._future = self._client.call_async(GetState.Request())
            return
        if not self._future.done():
            return
        result = self._future.result()
        self._future = None
        if result is None:
            self.detail = 'get_state call failed'
            return
        self.satisfied = result.current_state.id == State.PRIMARY_STATE_ACTIVE
        if result.current_state.id == State.PRIMARY_STATE_INACTIVE:
            if self.inactive_since is None:
                self.inactive_since = time.monotonic()
        else:
            self.inactive_since = None
        if not self.satisfied:
            self.detail = f'state is {result.current_state.label}'


class _Resumer:
    """--resume: ask a nav2 lifecycle manager to RESUME once its bringup has visibly
    aborted, i.e. every pending --active node has been inactive for `after` s."""

    def __init__(self, manager, after, max_tries):
        self.service = f'/{manager.strip("/")}/manage_nodes'
        self.after = after
        self.max_tries = max_tries
        self.tries = 0
        self._client = None
        self._future = None

    def poll(self, node, active_checks):
        logger = node.get_logger()
        if self._future is not None:
            if not self._future.done():
                return
            result = self._future.result()
            self._future = None
            ok = result is not None and result.success
            (logger.info if ok else logger.error)(
                f'{self.service} RESUME ' + ('succeeded' if ok else 'FAILED'))
            return
        if self.tries >= self.max_tries:
            return
        pending = [c for c in active_checks if not c.satisfied]
        now = time.monotonic()
        if not pending or not all(c.inactive_since is not None
                                  and now - c.inactive_since >= self.after
                                  for c in pending):
            return
        if self._client is None:
            self._client = node.create_client(ManageLifecycleNodes, self.service)
        if not self._client.service_is_ready():
            return
        self.tries += 1
        logger.warn(
            f'{", ".join(c.name for c in pending)} configured but not activated for '
            f'{self.after:.0f} s: the lifecycle manager aborted its bringup. Sending '
            f'RESUME to {self.service} (attempt {self.tries}/{self.max_tries}).')
        request = ManageLifecycleNodes.Request()
        request.command = ManageLifecycleNodes.Request.RESUME
        self._future = self._client.call_async(request)
        for c in pending:
            c.inactive_since = None        # the next attempt waits the full window again


def _build(args, node):
    checks = []
    needs_tf = any(_enabled(spec[0]) for spec in args.tf)
    buffer = None
    if needs_tf:
        buffer = Buffer()
        # Keep a reference so the listener isn't garbage collected.
        node._tf_listener = TransformListener(buffer, node, spin_thread=False)

    for enabled, topic in args.topic:
        if _enabled(enabled):
            checks.append(_TopicCheck(topic))
    for enabled, topic in args.changing:
        if _enabled(enabled):
            checks.append(_ChangingCheck(topic, args.changes))
    for enabled, parent, child in args.tf:
        if _enabled(enabled):
            checks.append(_TfCheck(parent, child, buffer))
    for enabled, name in args.node:
        if _enabled(enabled):
            checks.append(_NodeCheck(name))
    for enabled, name in args.active:
        if _enabled(enabled):
            checks.append(_ActiveCheck(name))
    return checks


def _report(logger, label, elapsed, timeout, checks, hint, failed):
    pending = [c for c in checks if not c.satisfied]
    done = [c for c in checks if c.satisfied]

    if not failed:
        logger.info(f'[{label}] still waiting after {elapsed:.0f}/{timeout:.0f} s: '
                    + ', '.join(f'{c.description} ({c.detail})' for c in pending))
        return

    lines = ['',
             '=' * 72,
             f' BRINGUP GATE "{label}" TIMED OUT after {timeout:.0f} s',
             '',
             ' NOT READY:']
    lines += [f'   - {c.description:<40} {c.detail}' for c in pending]
    if done:
        lines += ['', ' already up:']
        lines += [f'   - {c.description}' for c in done]
    if hint:
        lines += ['', ' ' + hint]
    lines += ['=' * 72, '']
    logger.error('\n'.join(lines))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--label', default='stage',
                        help='Name of the layer this gate guards, used in every log line')
    parser.add_argument('--timeout', type=float, default=45.0,
                        help='Seconds to wait before giving up')
    parser.add_argument('--required', default='true',
                        help='"true": exit non-zero on timeout, which stops the chain. '
                             '"false": warn and exit 0, letting the next layer start '
                             'anyway.')
    parser.add_argument('--poll', type=float, default=0.25,
                        help='Seconds between graph polls')
    parser.add_argument('--report-every', type=float, default=5.0,
                        help='Seconds between "still waiting" lines')
    parser.add_argument('--hint', default='',
                        help='Diagnostic printed on timeout, next to what is missing')
    parser.add_argument('--topic', nargs=2, action='append', default=[],
                        metavar=('ENABLED', 'NAME'))
    parser.add_argument('--changing', nargs=2, action='append', default=[],
                        metavar=('ENABLED', 'NAME'))
    parser.add_argument('--changes', type=int, default=5,
                        help='Data changes a --changing topic must show')
    parser.add_argument('--tf', nargs=3, action='append', default=[],
                        metavar=('ENABLED', 'PARENT', 'CHILD'))
    parser.add_argument('--node', nargs=2, action='append', default=[],
                        metavar=('ENABLED', 'NAME'))
    parser.add_argument('--active', nargs=2, action='append', default=[],
                        metavar=('ENABLED', 'NAME'))
    parser.add_argument('--resume', nargs=2, action='append', default=[],
                        metavar=('ENABLED', 'MANAGER'))
    parser.add_argument('--resume-after', type=float, default=10.0,
                        help='Seconds every pending --active node must sit inactive first')
    parser.add_argument('--resume-max', type=int, default=2,
                        help='RESUME requests sent at most')

    # Strip --ros-args before argparse.
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])

    rclpy.init(args=sys.argv)
    node = Node('wait_for')
    logger = node.get_logger()

    checks = _build(args, node)
    active_checks = [c for c in checks if isinstance(c, _ActiveCheck)]
    resumers = [_Resumer(manager, args.resume_after, args.resume_max)
                for enabled, manager in args.resume if _enabled(enabled)]
    if not checks:
        logger.info(f'[{args.label}] nothing to wait for (every check disabled)')
        node.destroy_node()
        rclpy.shutdown()
        return 0

    logger.info(f'[{args.label}] waiting for: '
                + ', '.join(c.description for c in checks))

    executor = SingleThreadedExecutor()
    executor.add_node(node)

    started = time.monotonic()
    deadline = started + args.timeout
    next_report = started + args.report_every
    ready = False
    timed_out = False

    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=args.poll)
            for check in checks:
                if not check.satisfied:
                    check.poll(node)
            for resumer in resumers:
                resumer.poll(node, active_checks)

            if all(c.satisfied for c in checks):
                ready = True
                logger.info(f'[{args.label}] ready in {time.monotonic() - started:.1f} s')
                break

            now = time.monotonic()
            if now >= deadline:
                timed_out = True
                _report(logger, args.label, now - started, args.timeout,
                        checks, args.hint, failed=True)
                break
            if now >= next_report:
                _report(logger, args.label, now - started, args.timeout,
                        checks, args.hint, failed=False)
                next_report = now + args.report_every
    except (KeyboardInterrupt, ExternalShutdownException):
        return 130
    finally:
        executor.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if ready:
        return 0

    # Interrupted (Ctrl-C) is not success; don't let the next layer start.
    if not timed_out:
        logger.warn(f'[{args.label}] interrupted before its checks passed')
        return 130

    return 1 if _enabled(args.required) else 0


if __name__ == '__main__':
    sys.exit(main())
