"""
Waypoint commands -> Nav2 goals.

Mission is the logic, with no ROS in it: it holds the waypoint queue, cuts each
waypoint into legs Nav2 can plan, and tracks progress. Nav2Runner connects it to the
NavigateToPose action.

Why legs: the global costmap is a 30 m rolling window, so a goal more than about 15 m
away is off the map and Nav2 rejects it. The leg splitting and the early handoff come
from circe_nav/scripts/cable_mission.py.
"""

import collections
import math
import time
from typing import NamedTuple


# Same numbers as NavigationStatus in CirceBot2CirceSoft.proto (the tests check this).
IDLE, FOLLOWING_PATH, MOVING_TO_WAYPOINT, DESTINATION_REACHED, STOPPED, FAILED = range(6)
READY = 6   # waypoints are loaded; nothing moves until start()
ACTIVE = (FOLLOWING_PATH, MOVING_TO_WAYPOINT)

# action_msgs/GoalStatus
GOAL_SUCCEEDED, GOAL_CANCELED, GOAL_ABORTED = 4, 5, 6
_GOAL_NAMES = {GOAL_SUCCEEDED: 'SUCCEEDED', GOAL_CANCELED: 'CANCELED', GOAL_ABORTED: 'ABORTED'}


class NavSnapshot(NamedTuple):
    status: int = IDLE
    path_id: int = 0
    reached_id: int = 0             # last waypoint reached in this mission
    target_id: int = 0              # waypoint being driven to
    waypoints_remaining: int = 0
    distance_remaining_m: float = 0.0
    eta_s: float = 0.0
    recoveries: int = 0
    navigation_time_s: float = 0.0
    failure_reason: str = ''
    loaded_path_id: int = 0         # path waiting for start() (READY), else 0
    loaded_count: int = 0           # number of waypoints in it


IDLE_SNAPSHOT = NavSnapshot()


def finite(value, default=0.0):
    """Return value if it is a real number, else default (Nav2 can report inf)."""
    if isinstance(value, (int, float)) and math.isfinite(value):
        return value
    return default


def split(x0, y0, x1, y1, leg_max):
    """Whole legs of at most leg_max metres from (x0, y0) to (x1, y1)."""
    d = math.hypot(x1 - x0, y1 - y0)
    n = max(1, math.ceil(d / leg_max))
    return [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(1, n + 1)]


class _Leg:
    __slots__ = ('seq', 'x', 'y', 'accepted')

    def __init__(self, seq, x, y):
        self.seq, self.x, self.y, self.accepted = seq, x, y, False


class Mission:
    """
    Drive a list of waypoints, one Nav2 goal (leg) at a time.

    The owner supplies four callbacks and reports back what Nav2 said:

        send_goal(seq, x, y)   start a goal; answer with on_accepted() then on_result()
        cancel_goal(seq)       cancel one goal this mission sent
        cancel_all()           cancel every goal on the action server, whoever sent it
        server_ready()         True once Nav2 can take goals

    A new goal is never preceded by a cancel: Nav2 preempts the running goal by itself,
    and a cancel that is still in flight would take the new goal down with it. For the
    same reason nothing is sent while a cancel is pending.
    """

    def __init__(self, send_goal, cancel_goal, cancel_all, server_ready,
                 leg_max=10.0, handoff=3.0, server_timeout_s=5.0, pose_timeout_s=5.0,
                 cancel_timeout_s=3.0, stop_holdoff_s=0.5, clock=time.monotonic, log=None):
        self._send_goal = send_goal
        self._cancel_goal = cancel_goal
        self._cancel_all = cancel_all
        self._server_ready = server_ready
        self.leg_max = float(leg_max)
        self.handoff = float(handoff)
        self._server_timeout = server_timeout_s
        self._pose_timeout = pose_timeout_s
        self._cancel_timeout = cancel_timeout_s
        self._stop_holdoff = stop_holdoff_s
        self._clock = clock
        self._log = log or (lambda text: None)

        self.status = IDLE
        self.path_id = 0
        self.reached_id = 0
        self.failure_reason = ''

        self._loaded = None                     # (status, path_id, waypoints) waiting for start()
        self._waypoints = collections.deque()   # (id, x, y); [0] is the target
        self._legs = []                         # (x, y) still to send for the target
        self._planned = False                   # legs were cut for the target
        self._active = None                     # the _Leg Nav2 is driving
        self._seq = 0                           # goal counter; old results are ignored
        self._goals = {}                        # seq -> accepted, until its result arrives
        self._doomed = set()                    # goals being canceled
        self._hold_until = 0.0
        self._cancel_deadline = 0.0
        self._t_start = None
        self._t_end = None
        self._t_wait = 0.0
        self._here = None
        self._distance = 0.0
        self._eta = 0.0
        self._leg_recoveries = 0
        self._recoveries_base = 0

    # ---- commands ------------------------------------------------------------------

    def load_path(self, path_id, waypoints):
        """Hold `waypoints`, a list of (waypoint_id, x, y), until start(). Returns (ok, reason)."""
        return self._load(FOLLOWING_PATH, path_id, waypoints)

    def load_single(self, waypoint_id, x, y):
        """Hold one waypoint until start(). Returns (ok, reason)."""
        return self._load(MOVING_TO_WAYPOINT, 0, [(waypoint_id, x, y)])

    def start_path(self, path_id, waypoints):
        """Load and start at once (the old behaviour; kept for tests and scripts)."""
        self._loaded = None
        self._begin(FOLLOWING_PATH, path_id, waypoints)

    def start_single(self, waypoint_id, x, y):
        """Load and start one waypoint at once (the old behaviour)."""
        self._loaded = None
        self._begin(MOVING_TO_WAYPOINT, 0, [(waypoint_id, x, y)])

    def _load(self, status, path_id, waypoints):
        if self.status in ACTIVE:
            return False, 'already driving: stop first, then load a new path'
        try:
            waypoints = tuple((int(i), float(x), float(y)) for i, x, y in waypoints)
        except (TypeError, ValueError):
            return False, 'bad waypoint'
        if not waypoints:
            return False, 'no waypoints'
        bad = [i for i, x, y in waypoints if not (math.isfinite(x) and math.isfinite(y))]
        if bad:
            return False, f'waypoint {bad[0]} has no valid position'
        if self._loaded == (status, int(path_id), waypoints):
            return True, ''                 # the same upload again: nothing changes
        self._loaded = (status, int(path_id), waypoints)
        self.status = READY
        self.path_id, self.reached_id, self.failure_reason = int(path_id), 0, ''
        self._t_start = self._t_end = None
        self._log('loaded path %d, %d waypoint(s); waiting for start' % (int(path_id), len(waypoints)))
        return True, ''

    def start(self, path_id=0):
        """Begin driving what is loaded. path_id 0 = whatever is loaded. Returns (ok, reason)."""
        if self.status in ACTIVE:
            return True, ''                 # start repeated while already driving: harmless
        if self._loaded is None or self.status != READY:
            return False, 'no waypoints loaded'
        status, loaded_id, waypoints = self._loaded
        if path_id and path_id != loaded_id:
            return False, 'path %d is loaded, not %d' % (loaded_id, path_id)
        self._loaded = None
        self._begin(status, loaded_id, waypoints)
        return (True, '') if self.status in ACTIVE else (False, self.failure_reason)

    def stop(self, reason=''):
        """Cancel everything Nav2 is doing, including goals from other tools (RViz)."""
        now = self._clock()
        if self.status in ACTIVE:
            self._t_end = now
        self._loaded = None
        self._clear()
        self._doomed.update(self._goals)
        self._cancel_all()
        self._hold_until = now + max(self._stop_holdoff, 0.0)
        self._cancel_deadline = now + self._cancel_timeout
        self.status = STOPPED
        self.failure_reason = reason or 'stopped by CirceSoft'
        self._log(f'STOP: {self.failure_reason}')

    def _begin(self, status, path_id, waypoints):
        waypoints = [(int(i), float(x), float(y)) for i, x, y in waypoints]
        now = self._clock()
        # The running goal is left alone here; Nav2 preempts it when the first new leg
        # arrives. Bumping the counter makes its result a stale one.
        self._clear()
        self.path_id = int(path_id)
        self.reached_id = 0
        self.failure_reason = ''
        self._t_start, self._t_end, self._t_wait = now, None, now
        self._recoveries_base = 0
        bad = [i for i, x, y in waypoints if not (math.isfinite(x) and math.isfinite(y))]
        if bad:
            self._fail(f'waypoint {bad[0]} has no valid position')
            return
        if not waypoints:
            # An empty path replaces the current one with nothing: stay here.
            self._cancel_own()
            self.status, self._t_end = DESTINATION_REACHED, now
            return
        self.status = status
        self._waypoints.extend(waypoints)
        self._log('new mission: path %d, %d waypoint(s), first is %d at (%.2f, %.2f)'
                  % (self.path_id, len(waypoints), *waypoints[0]))

    def _clear(self):
        self._seq += 1
        self._active = None
        self._waypoints.clear()
        self._legs = []
        self._planned = False
        self._distance = self._eta = 0.0
        self._leg_recoveries = 0

    def _cancel_own(self):
        """Cancel the goals this mission still has running in Nav2."""
        for seq, accepted in self._goals.items():
            if seq not in self._doomed:
                self._doomed.add(seq)
                if accepted:
                    self._cancel_goal(seq)
        self._cancel_deadline = self._clock() + self._cancel_timeout

    def _fail(self, reason):
        if self.status in ACTIVE or self._t_end is None:
            self._t_end = self._clock()
        self._clear()
        self._cancel_own()
        self.status = FAILED
        self.failure_reason = reason
        self._log(f'navigation FAILED: {reason}')

    # ---- what Nav2 said ------------------------------------------------------------

    def on_accepted(self, seq, accepted, reason=''):
        if seq not in self._goals:
            return
        if not accepted:
            del self._goals[seq]
            self._doomed.discard(seq)
            if self._active is not None and self._active.seq == seq:
                self._fail('Nav2 did not take the goal for waypoint %d%s'
                           % (self._waypoints[0][0], f': {reason}' if reason else ''))
            return
        self._goals[seq] = True
        if seq in self._doomed:
            self._cancel_goal(seq)       # it was stopped before Nav2 had answered
        elif self._active is not None and self._active.seq == seq:
            self._active.accepted = True

    def on_feedback(self, seq, distance_remaining, eta_s, recoveries):
        leg = self._active
        if leg is None or leg.seq != seq:
            return
        distance = max(0.0, finite(distance_remaining))
        eta = max(0.0, finite(eta_s))
        self._leg_recoveries = max(0, int(recoveries))
        # Nav2 reports 0 until it has a path; the straight line is always a lower bound.
        if self._here is not None:
            distance = max(distance, math.hypot(leg.x - self._here[0], leg.y - self._here[1]))
        total = distance + self._rest_length(leg)
        self._eta = eta * total / distance if distance > 0.05 and eta > 0.0 else 0.0
        self._distance = total

    def on_result(self, seq, status, error_msg=''):
        self._goals.pop(seq, None)
        self._doomed.discard(seq)
        leg = self._active
        if leg is None or leg.seq != seq or self.status not in ACTIVE:
            return                      # a goal we preempted or stopped
        now = self._clock()
        self._recoveries_base += self._leg_recoveries
        self._leg_recoveries = 0
        self._active = None
        self._t_wait = now
        target = self._waypoints[0][0]
        if status == GOAL_SUCCEEDED:
            if self._legs:
                return                  # the next leg goes out on the next tick
            self._waypoints.popleft()
            self.reached_id = target
            self._planned = False
            self._log(f'reached waypoint {target}')
            if not self._waypoints:
                self.status, self._t_end = DESTINATION_REACHED, now
                self._distance = self._eta = 0.0
                self._log('destination reached')
            return
        if status == GOAL_CANCELED:
            self._t_end = now
            self._clear()
            self.status = STOPPED
            self.failure_reason = 'the Nav2 goal was canceled outside CirceSoft'
            self._log(self.failure_reason)
            return
        name = _GOAL_NAMES.get(status, f'status {status}')
        self._fail(f'Nav2 {name} on the way to waypoint {target}'
                   + (f': {error_msg}' if error_msg else ''))

    # ---- driving loop --------------------------------------------------------------

    def tick(self, here):
        """Call a few times a second. `here` is the robot (x, y) in the goal frame, or None."""
        now = self._clock()
        self._here = here
        if self._doomed and now > self._cancel_deadline:
            self._doomed.clear()        # the cancel never answered; stop waiting for it
        if self.status not in ACTIVE:
            return
        blocked = bool(self._doomed) or now < self._hold_until

        if self._active is not None:
            # Hand off early so the rover does not stop between legs. Never on the last
            # leg: a waypoint counts as reached only when Nav2 says it arrived.
            leg = self._active
            if (self._legs and self.handoff > 0.0 and leg.accepted and here is not None
                    and not blocked and self._server_ready()
                    and math.hypot(here[0] - leg.x, here[1] - leg.y) <= self.handoff):
                self._recoveries_base += self._leg_recoveries
                self._leg_recoveries = 0
                self._send_next()
            return

        if blocked:
            self._t_wait = now
            return
        if not self._server_ready():
            if now - self._t_wait > self._server_timeout:
                self._fail('Nav2 is not running (no navigate_to_pose action server)')
            return
        if not self._planned:
            if here is None:
                if now - self._t_wait > self._pose_timeout:
                    self._fail('no robot position in the goal frame (is SLAM running?)')
                return
            _, x, y = self._waypoints[0]
            self._legs = split(here[0], here[1], x, y, self.leg_max)
            self._planned = True
        self._send_next()

    def _send_next(self):
        x, y = self._legs.pop(0)
        self._seq += 1
        self._active = _Leg(self._seq, x, y)
        self._goals[self._seq] = False
        self._log('goal %d -> (%.2f, %.2f) for waypoint %d%s'
                  % (self._seq, x, y, self._waypoints[0][0],
                     f', {len(self._legs)} more leg(s)' if self._legs else ''))
        self._send_goal(self._seq, x, y)

    def _rest_length(self, leg):
        """Metres from the end of `leg` through the legs not sent yet."""
        total, x, y = 0.0, leg.x, leg.y
        for nx, ny in self._legs:
            total += math.hypot(nx - x, ny - y)
            x, y = nx, ny
        return total

    # ---- reporting -----------------------------------------------------------------

    @property
    def active(self):
        return self.status in ACTIVE

    def snapshot(self):
        active = self.status in ACTIVE
        if self._t_start is None:
            elapsed = 0.0
        else:
            elapsed = (self._clock() if self._t_end is None else self._t_end) - self._t_start
        return NavSnapshot(
            status=self.status,
            path_id=self.path_id,
            reached_id=self.reached_id,
            target_id=self._waypoints[0][0] if active else 0,
            waypoints_remaining=len(self._waypoints) if active else 0,
            distance_remaining_m=self._distance if active else 0.0,
            eta_s=self._eta if active else 0.0,
            recoveries=self._recoveries_base + self._leg_recoveries,
            navigation_time_s=max(0.0, elapsed),
            failure_reason=self.failure_reason,
            loaded_path_id=self._loaded[1] if self._loaded else 0,
            loaded_count=len(self._loaded[2]) if self._loaded else 0,
        )


class Nav2Runner:
    """A Mission connected to Nav2's NavigateToPose action server."""

    def __init__(self, node, action_name='navigate_to_pose', goal_frame='map', log=None,
                 **mission_args):
        from action_msgs.srv import CancelGoal
        from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
        from rclpy.action import ActionClient

        self._node = node
        # Nav2 result error number -> name, e.g. 208 -> 'planner NO_VALID_PATH' (the same
        # table circe_diagnostics' health monitor builds).
        self._error_names = {}
        for action, server in ((ComputePathToPose, 'planner'), (FollowPath, 'controller')):
            for name in dir(type(action.Result)):       # constants live on the metaclass
                if name.isupper() and not name.startswith('_') and name != 'NONE':
                    self._error_names[getattr(action.Result, name)] = f'{server} {name}'
        self._goal_type = NavigateToPose.Goal
        self._cancel_request = CancelGoal.Request
        self.goal_frame = goal_frame
        self._client = ActionClient(node, NavigateToPose, action_name)
        # An empty request (zero goal id, zero stamp) cancels every goal on the server.
        self._cancel_client = node.create_client(
            CancelGoal, f'{action_name}/_action/cancel_goal')
        self._handles = {}
        self.mission = Mission(
            self._send, self._cancel, self._cancel_all, self._client.server_is_ready,
            log=log or node.get_logger().info, **mission_args)

    def ready(self):
        """True once the navigate_to_pose action server is up."""
        return self._client.server_is_ready()

    def _send(self, seq, x, y):
        goal = self._goal_type()
        goal.pose.header.frame_id = self.goal_frame
        # Zero stamp = use the latest transform.
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.w = 1.0
        future = self._client.send_goal_async(
            goal, feedback_callback=lambda msg, s=seq: self._feedback(s, msg))
        future.add_done_callback(lambda f, s=seq: self._accepted(f, s))

    def _accepted(self, future, seq):
        try:
            handle = future.result()
        except Exception as exc:                            # noqa: BLE001
            self.mission.on_accepted(seq, False, str(exc))
            return
        if handle is None or not handle.accepted:
            self.mission.on_accepted(seq, False, 'rejected')
            return
        self._handles[seq] = handle
        handle.get_result_async().add_done_callback(lambda f, s=seq: self._result(f, s))
        self.mission.on_accepted(seq, True)

    def _result(self, future, seq):
        self._handles.pop(seq, None)
        try:
            response = future.result()
            status = response.status
            text = getattr(response.result, 'error_msg', '')
            code = getattr(response.result, 'error_code', 0)
            if not text and code:
                text = self._error_names.get(code, f'Nav2 error code {code}')
        except Exception as exc:                            # noqa: BLE001
            status, text = GOAL_ABORTED, f'no result ({exc})'
        self.mission.on_result(seq, status, text)

    def _feedback(self, seq, msg):
        fb = msg.feedback
        eta = fb.estimated_time_remaining
        self.mission.on_feedback(
            seq, fb.distance_remaining, eta.sec + eta.nanosec * 1e-9, fb.number_of_recoveries)

    def _cancel(self, seq):
        handle = self._handles.get(seq)
        if handle is not None:
            handle.cancel_goal_async()

    def _cancel_all(self):
        if self._cancel_client.service_is_ready():
            self._cancel_client.call_async(self._cancel_request())
        else:
            for handle in list(self._handles.values()):
                handle.cancel_goal_async()
