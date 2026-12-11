#!/usr/bin/env python3
"""Mission driver: the only node that turns goals into Nav2 legs and runs the cable spool.

Goals come from two places:

  * CirceSoft, through circe_comm, on the action server `cable_mission/navigate`
    (nav2_msgs/NavigateThroughPoses). A goto is one pose, a path is several. One mission
    at a time: a new goal while one runs is rejected (CirceSoft stops first). The rover
    does not drive home afterwards.
  * RViz "2D Goal Pose" on /mission_goal (geometry_msgs/PoseStamped): one waypoint. The
    rover stops there; it drives home afterwards only if return_home is set (default off
    since 2026-12-03). Or scripted:

    ros2 topic pub --once /mission_goal geometry_msgs/msg/PoseStamped \\
      '{header: {frame_id: odom}, pose: {position: {x: 100.0, y: 0.0}}}'
    ros2 run circe_nav cable_mission.py --ros-args -p auto_start:=true \\
      -p target_x:=100.0 -p target_y:=0.0

Legs: the global costmap only reaches +/-15 m, so each waypoint further than leg_max is
cut into legs on a straight line, measured from where the rover is when it starts for that
waypoint. The next leg of the same waypoint is sent handoff_distance early so the rover
does not stop; a waypoint itself is only reached when Nav2 says it arrived. Action goals
are driven in their own frame (CirceSoft: map); /mission_goal goals are frozen into
outbound_frame (odom) so SLAM corrections don't move them; home is in home_frame (map).
Needs SmacPlanner2D (NavFn failed most legs).

Cable spool (spool_cmd_topic, /spool/cmd, std_msgs/Bool -> teensy_bridge -> Teensy). This
node is its only publisher. ON once a goal is running -- one of this node's missions, or a
goal sent straight to Nav2 (RViz "Nav2 Goal", seen on spool_watch_actions) -- AND the cable
exit point is moving (spool_start_speed). It then stays on through pauses (leg handoffs,
recoveries) until no goal is running. OFF also on e-stop (estop_topics; the hardware e-stop
only reaches the Pi as odom_watchdog's /odom_watchdog/estop), a stale cable reading, or at the
cable reserve (a mission that reaches it is aborted). Published only on a change, latched,
so a restarted teensy_bridge gets the current state. A Teensy stall is re-armed
spool_stall_rearms times per mission, spool_rearm_delay apart; one more aborts the
mission, so the rover does not drag the tether behind a dead drum. Ctrl-C sends false.
The drum speed itself is set on the Teensy from teensy_bridge's odometry feed.

Rover speed vs the drum (2026-12-03), via Nav2's speed limit (speed_limit_topic,
nav2_msgs/SpeedLimit, absolute m/s). When the Teensy reports the drum LAGGING (angle error past
its warning level, well before a stall) or a stall: the rover is held at a crawl
(spool_pause_speed) for spool_pause_s (longer while the drum is still lagging, up to
spool_pause_max_s) so the drum catches up, then resumes at spool_resume_speed and ramps up at
spool_ramp_rate, but never past the speed the drum kept up with: the drum speed measured when it
started lagging x spool_cap_margin, turned into rover speed with the current wound radius and the
payout ratio (spool_payout_ratio). Each new lag lowers that cap further. Only a real stall counts
toward spool_stall_rearms (and the mission abort). The cap resets when the goals end.
"""

import math
import sys
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from circe_msgs.msg import SpoolStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_action_status_default)
from rclpy.signals import SignalHandlerOptions
from nav2_msgs.msg import SpeedLimit
from std_msgs.msg import Bool, Float32
from tf2_ros import Buffer, TransformListener

STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_CANCELED: 'CANCELED',
          GoalStatus.STATUS_ABORTED: 'ABORTED'}
# A goal in one of these still has the rover driving (CANCELING: until it has stopped).
ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)
ODOM_STALE_S = 0.5


def split(x0, y0, x1, y1, leg_max):
    """Whole legs of at most leg_max metres from (x0,y0) to (x1,y1)."""
    d = math.hypot(x1 - x0, y1 - y0)
    n = max(1, math.ceil(d / leg_max))
    return [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(1, n + 1)]


def exit_speed(vx, vy, wz, offset_x):
    """Ground speed of the cable exit point, offset_x ahead of base_link (< 0 = behind).

    A skid-steer rover turning in place still swings its rear sideways at wz * offset_x,
    and the cable is laid wherever that point goes. Same formula as teensy_bridge.
    """
    return math.hypot(vx, vy + wz * offset_x)


def _finite(v, default=0.0):
    return v if isinstance(v, (int, float)) and math.isfinite(v) else default


class CableMission(Node):

    def __init__(self):
        super().__init__('cable_mission')
        self.declare_parameter('goal_topic', '/mission_goal')
        # CirceSoft (circe_comm) goals. Relative, so /cable_mission/navigate by default.
        self.declare_parameter('action_name', 'cable_mission/navigate')
        # Frame for action goals that arrive without one.
        self.declare_parameter('action_frame', 'map')
        # Global costmap half-width (15 m) minus handoff_distance, with margin.
        self.declare_parameter('leg_max', 10.0)
        # Send the next leg this far out so the rover doesn't stop; 0 = full arrival.
        self.declare_parameter('handoff_distance', 3.0)
        # /mission_goal only; action (CirceSoft) missions never drive home. Off by default
        # (2026-12-03): the rover stops at the goal.
        self.declare_parameter('return_home', False)
        self.declare_parameter('outbound_frame', 'odom')
        self.declare_parameter('home_frame', 'map')
        # Don't lay cable along an unplanned route.
        self.declare_parameter('stop_on_failure', True)
        self.declare_parameter('auto_start', False)
        self.declare_parameter('target_x', 0.0)
        self.declare_parameter('target_y', 0.0)
        # Spool start/stop (see module docstring). '' = never touch the spool.
        self.declare_parameter('spool_cmd_topic', '/spool/cmd')
        # Nav2 actions whose goals, from any sender, run the spool.
        self.declare_parameter('spool_watch_actions', ['navigate_to_pose', 'navigate_through_poses'])
        self.declare_parameter('odom_topic', '/odometry/filtered')
        # Cable exit point: the drum, 0.159 m behind base_link (circe_cable_spool.urdf.xacro).
        self.declare_parameter('spool_offset_x', -0.159)
        # Exit-point speed (m/s) that switches the spool on once a goal is running.
        self.declare_parameter('spool_start_speed', 0.05)
        self.declare_parameter('cable_remaining_topic', '/spool/cable_remaining')
        # Metres never paid out; a mission that reaches it is aborted.
        self.declare_parameter('cable_reserve', 1.0)
        # Older cable reading = can't tell what is left: spool off (the mission goes on).
        self.declare_parameter('cable_stale_s', 3.0)
        # Latched Bools, true = stopped. /odom_watchdog/estop is the hardware e-stop (it cuts
        # the motor controller, and odom_watchdog sees /odometry/wheels stop). The Teensy
        # e-stop (/teensy/estop) was removed 2026-12-03.
        self.declare_parameter('estop_topics', ['/soft_estop/status', '/odom_watchdog/estop'])
        self.declare_parameter('spool_status_topic', '/spool/status')
        self.declare_parameter('spool_stall_rearms', 3)
        self.declare_parameter('spool_rearm_delay', 2.0)
        # Abort a leg whose remaining path (Nav2 feedback distance_remaining) has grown this
        # much (m) above the shortest it was on that leg: the rover is driving away from its
        # goal. Field run 2026-12-02 (bag circe_0032): with the goal behind it, the rover was
        # told to make a slow U-turn the skid-steer never made on grass, and it drove a 7 m
        # arc away for 115 s; the progress checker never tripped because it kept moving.
        # 0 = off.
        self.declare_parameter('away_abort_m', 2.0)
        # Rover speed governed by the drum (see the module docstring). '' = off.
        self.declare_parameter('speed_limit_topic', '/speed_limit')
        self.declare_parameter('spool_pause_speed', 0.01)    # m/s, "stopped" (0 = no limit in Nav2)
        self.declare_parameter('spool_pause_s', 1.5)
        self.declare_parameter('spool_pause_max_s', 6.0)
        self.declare_parameter('spool_resume_speed', 0.08)   # m/s
        self.declare_parameter('spool_ramp_rate', 0.03)      # m/s per s
        self.declare_parameter('spool_cap_margin', 0.85)
        self.declare_parameter('spool_min_cap', 0.06)        # m/s, never cap the rover lower
        # Drum surface speed / rover speed: teensy_bridge spool_payout_gain 1.07 x firmware
        # OVERSPEED 1.03.
        self.declare_parameter('spool_payout_ratio', 1.10)
        # Firmware MAX_SPOOL_RAD_S: the drum never turns faster.
        self.declare_parameter('spool_max_rad_s', 15.7)
        # Lags with the rover already at its crawl (cap at spool_min_cap / spool_resume_speed)
        # before the mission is aborted like a stall: the drum can't follow at any speed.
        self.declare_parameter('spool_lag_abort', 6)

        g = lambda n: self.get_parameter(n).value        # noqa: E731
        self.leg_max = float(g('leg_max'))
        self.handoff = float(g('handoff_distance'))
        self.out_frame = g('outbound_frame')
        self.home_frame = g('home_frame')
        self.action_frame = g('action_frame')
        self.return_home_topic = bool(g('return_home'))
        self.stop_on_failure = bool(g('stop_on_failure'))
        self.spool_offset_x = float(g('spool_offset_x'))
        self.spool_start_speed = float(g('spool_start_speed'))
        self.cable_reserve = float(g('cable_reserve'))
        self.cable_stale_s = float(g('cable_stale_s'))
        self.stall_rearms = int(g('spool_stall_rearms'))
        self.rearm_delay = float(g('spool_rearm_delay'))
        self.away_abort_m = float(g('away_abort_m'))
        self.lag_abort = int(g('spool_lag_abort'))
        self.lag_floor = 0                # lags while the cap was already at the crawl
        self.gov = {k: float(g(k)) for k in (
            'spool_pause_speed', 'spool_pause_s', 'spool_pause_max_s', 'spool_resume_speed',
            'spool_ramp_rate', 'spool_cap_margin', 'spool_min_cap', 'spool_payout_ratio',
            'spool_max_rad_s')}
        limit_topic = str(g('speed_limit_topic'))
        self.limit_pub = (self.create_publisher(SpeedLimit, limit_topic, 10)
                          if limit_topic else None)
        self.limit_sent = None            # (limit m/s or 0 = none, monotonic time sent)
        self.gov_mode = 'free'            # free | pause | ramp
        self.gov_until = 0.0              # pause: earliest end; ramp: start time
        self.gov_pause_start = 0.0
        self.gov_w_ok = None              # drum rad/s that kept up (learned at lag onset)
        self.lagging = False
        self.spool_meas = None            # (monotonic, measured rad/s, target rad/s, radius m)

        self.buf = Buffer()
        self.tl = TransformListener(self.buf, self)
        self.ac = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.goal_topic = str(g('goal_topic'))
        self.create_subscription(PoseStamped, self.goal_topic, self._on_goal, 1)

        # Mission state. Changed only from the default (mutually exclusive) callback group:
        # the action server's callbacks hand their requests over through _req_*.
        self.waypoints = []       # [(x, y)] in self.frame
        self.wp_i = 0             # index of the waypoint being driven to
        self.frame = self.out_frame
        self.return_home = False
        self.queue = []           # legs still to send for waypoint wp_i: (x, y, frame, label)
        self.done = []
        self.active = None        # (x, y, frame, label)
        self.goal_handle = None
        self.seq = 0              # goal generation, so preempted results are ignored
        self.phase = 'idle'
        self.home_pose = None
        self.failed = False
        self.fail_code = 0
        self.fail_msg = ''
        self.stop = False
        self.exit_code = 0
        self.t_start = None
        self.leg_fb = None        # (distance, eta_s, recoveries) of the active leg
        self.leg_min = None       # shortest distance_remaining seen on the active leg
        self.recoveries = 0       # from finished legs

        # Action (CirceSoft) mission.
        self.action = None        # ServerGoalHandle of the running action mission
        self.action_done = None   # threading.Event set by _finish
        self.action_result = None  # (status, error_code, error_msg)
        self._req_lock = threading.Lock()
        self._req_goal = None     # (goal_handle, event) waiting for _tick to start it
        self._req_cancel = False
        self._busy = False        # read by the goal callback (another thread)
        ActionServer(self, NavigateThroughPoses, str(g('action_name')),
                     execute_callback=self._execute, goal_callback=self._goal_cb,
                     cancel_callback=self._cancel_cb, callback_group=ReentrantCallbackGroup())

        # auto_start runs one mission and exits; launched mode stays up for the next goal.
        self.one_shot = bool(g('auto_start'))

        # Spool: latched, so a teensy_bridge started (or restarted) later gets the state.
        spool_topic = str(g('spool_cmd_topic'))
        self.spool_pub = (self.create_publisher(
            Bool, spool_topic, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            if spool_topic else None)
        self.spool_on = None              # last state published; None = nothing yet
        self.nav_goals = {}               # action -> {goal uuid: status}
        self.nav_ended = {}               # goal uuid -> terminal status name, for the log
        self.odom = None                  # (monotonic time, exit-point speed)
        self.cable = None                 # (monotonic time, metres left)
        self.estop = {}                   # topic -> bool
        self.stall = False                # last /spool/status stall flag
        self.stalls = 0                   # stalls in this run of the spool
        self.rearm_at = None              # monotonic time to re-arm after a stall
        self.rearmed_at = None            # monotonic time of the last re-arm
        self.spool_blocked = ''           # reason the spool stays off until goals end
        if self.spool_pub is not None:
            for action in g('spool_watch_actions'):
                self.create_subscription(
                    GoalStatusArray, '%s/_action/status' % action.rstrip('/'),
                    lambda m, a=action: self._on_nav_status(a, m),
                    qos_profile_action_status_default)
            self.create_subscription(Odometry, g('odom_topic'), self._on_odom, 10)
            self.create_subscription(Float32, g('cable_remaining_topic'), self._on_cable, 10)
            self.create_subscription(SpoolStatus, g('spool_status_topic'), self._on_spool_status, 10)
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            for topic in g('estop_topics'):
                self.create_subscription(
                    Bool, topic, lambda m, t=topic: self.estop.__setitem__(t, bool(m.data)),
                    latched)
        self.create_timer(0.1, self._tick)

        self.get_logger().info(
            'cable_mission ready: CirceSoft goals on %s, RViz goals on %s. Legs <= %.1f m, '
            'handoff at %.1f m. Spool: %s'
            % (g('action_name'), self.goal_topic, self.leg_max, self.handoff,
               ('%s on once moving >= %.2f m/s (exit point %.3f m from base_link); reserve '
                '%.1f m; %d stall re-arms' % (spool_topic, self.spool_start_speed,
                                             self.spool_offset_x, self.cable_reserve,
                                             self.stall_rearms))
               if spool_topic else 'off'))
        # Started from _tick once TF arrives; the buffer is still empty here, so starting
        # now always failed with "no transform".
        self.pending = ((float(g('target_x')), float(g('target_y')))
                        if bool(g('auto_start')) else None)

    # ---- geometry ------------------------------------------------------------

    def _here(self, frame):
        try:
            t = self.buf.lookup_transform(frame, 'base_link', rclpy.time.Time())
            return (t.transform.translation.x, t.transform.translation.y)
        except Exception:
            return None

    def _to_frame(self, msg, frame):
        """Convert an incoming goal into `frame`, once, at arrival."""
        if msg.header.frame_id in ('', frame):
            return (msg.pose.position.x, msg.pose.position.y)
        try:
            t = self.buf.lookup_transform(
                frame, msg.header.frame_id, rclpy.time.Time()).transform
            q = t.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z))
            x, y = msg.pose.position.x, msg.pose.position.y
            return (t.translation.x + x * math.cos(yaw) - y * math.sin(yaw),
                    t.translation.y + x * math.sin(yaw) + y * math.cos(yaw))
        except Exception as exc:                        # noqa: BLE001
            self.get_logger().error(
                'cannot convert goal from `%s` to `%s`: %s'
                % (msg.header.frame_id, frame, exc))
            return None

    # ---- cable spool ---------------------------------------------------------

    def _on_nav_status(self, action, msg):
        prev = self.nav_goals.get(action, {})
        now = {bytes(st.goal_info.goal_id.uuid): st.status for st in msg.status_list}
        for uid, status in now.items():
            if status in STATUS and prev.get(uid) not in STATUS:
                self.nav_ended[uid] = '%s %s' % (action, STATUS[status])
        self.nav_goals[action] = now
        self._update_spool()

    def _on_odom(self, msg):
        t = msg.twist.twist
        self.odom = (time.monotonic(),
                     exit_speed(t.linear.x, t.linear.y, t.angular.z, self.spool_offset_x))

    def _on_cable(self, msg):
        self.cable = (time.monotonic(), float(msg.data))

    def _on_spool_status(self, msg):
        self.spool_meas = (time.monotonic(), float(msg.measured_rad_s),
                           float(msg.target_rad_s), float(msg.radius_m))
        lag_prev, self.lagging = self.lagging, bool(getattr(msg, 'lagging', False))
        if self.lagging and not lag_prev and self.spool_on:
            # The drum speed it still managed is the most it can follow.
            cap = self._rover_cap()
            floor = max(self.gov['spool_min_cap'], self.gov['spool_resume_speed']) + 1e-3
            at_floor = self.gov_w_ok is not None and cap is not None and cap <= floor
            self._spool_slowdown('drum LAGGING (measured %.2f rad/s, target %.2f)'
                                 % (msg.measured_rad_s, msg.target_rad_s),
                                 # A drum that is turning but slower than asked shows its
                                 # limit; one at ~0 is jammed/snagged, not a speed limit.
                                 learn_w=(msg.measured_rad_s
                                          if abs(msg.measured_rad_s)
                                          >= 0.3 * abs(msg.target_rad_s) else None))
            if at_floor:
                self.lag_floor += 1
                if self.lag_abort > 0 and self.lag_floor >= self.lag_abort:
                    self.spool_blocked = ('drum lagged %d times even at %.2f m/s'
                                          % (self.lag_floor, floor))
                    self.get_logger().error(
                        '%s: it cannot follow the rover. Check the drum, the stepper driver '
                        'and whether the tether is snagged' % self.spool_blocked)
                    if self.phase in ('outbound', 'home'):
                        self._fail_mission('%s; stopped so the rover does not drag the tether'
                                           % self.spool_blocked)
                    self._update_spool()
        prev, self.stall = self.stall, bool(msg.stall)
        if not self.stall or not self.spool_on or self.rearm_at is not None:
            return
        # A new stall: the flag came on, or it is still on well after a re-arm (status is
        # 5 Hz, so a re-arm that stalls again at once may never show the flag off).
        now = time.monotonic()
        if prev and (self.rearmed_at is None or now - self.rearmed_at < 1.0):
            return
        self.rearmed_at = None
        self.stalls += 1
        # Held until the re-arm has had a second to get the drum going.
        self._spool_slowdown('drum STALLED (measured %.2f rad/s, target %.2f)'
                             % (msg.measured_rad_s, msg.target_rad_s),
                             hold=self.rearm_delay + 1.0,
                             # A stall reads ~0 rad/s; learn from the target only if no lag
                             # was seen first (a lag usually comes before and sets the cap).
                             learn_w=(0.7 * msg.target_rad_s if self.gov_w_ok is None
                                      else None))
        if self.stalls <= self.stall_rearms:
            self.rearm_at = time.monotonic() + self.rearm_delay
            self.get_logger().warn(
                'spool STALL %d of %d allowed: re-arming in %.1f s (measured %.2f rad/s, '
                'target %.2f)' % (self.stalls, self.stall_rearms, self.rearm_delay,
                                  msg.measured_rad_s, msg.target_rad_s))
            return
        self.spool_blocked = 'spool stalled %d times' % self.stalls
        self.get_logger().error(
            '%s: leaving it off. Check the drum, the encoder and whether the tether is '
            'snagged' % self.spool_blocked)
        if self.phase in ('outbound', 'home'):
            self._fail_mission('%s; stopped so the rover does not drag the tether'
                               % self.spool_blocked)
        self._update_spool()

    # ---- rover speed vs the drum ------------------------------------------------

    def _spool_slowdown(self, why, hold=None, learn_w=None):
        """Hold the rover at a crawl, learn the drum speed that kept up, then ramp back."""
        now = time.monotonic()
        g = self.gov
        if learn_w is not None:
            w = abs(learn_w) * g['spool_cap_margin']
            self.gov_w_ok = w if self.gov_w_ok is None else min(self.gov_w_ok, w)
        if self.gov_mode != 'pause':
            self.gov_pause_start = now
            self.gov_until = 0.0
        self.gov_mode = 'pause'
        hold = g['spool_pause_s'] if hold is None else hold
        self.gov_until = max(self.gov_until, now + hold)
        cap = self._rover_cap()
        self.get_logger().warn(
            '%s: stopping the rover %.1f s, then resuming at %.2f m/s%s'
            % (why, hold, g['spool_resume_speed'],
               ' up to %.2f m/s' % cap if cap is not None else ''))

    def _rover_cap(self):
        """Rover speed (m/s) the drum can follow at the current radius; None = no limit."""
        g = self.gov
        if self.spool_meas is None or self.spool_meas[3] <= 0.0:
            return None
        r = self.spool_meas[3]
        w = g['spool_max_rad_s'] if self.gov_w_ok is None else min(self.gov_w_ok,
                                                                    g['spool_max_rad_s'])
        return max(g['spool_min_cap'], w * r / g['spool_payout_ratio'])

    def _govern(self):
        """Publish the Nav2 speed limit for the current governor state."""
        if self.limit_pub is None:
            return
        now = time.monotonic()
        g = self.gov
        busy = self.phase in ('outbound', 'home') or bool(self._active_goals())
        if not busy:
            self.gov_mode, self.gov_w_ok, self.lag_floor = 'free', None, 0
        limit = None
        if self.gov_mode == 'pause':
            held = now - self.gov_pause_start
            if now < self.gov_until or (self.lagging and held < g['spool_pause_max_s']):
                limit = g['spool_pause_speed']
            elif self.lagging and self.spool_on and not self.spool_blocked:
                # Rover held still for spool_pause_max_s and the drum never caught up: jammed
                # or not turning at all. (With the rover stopped the error stops growing, so
                # the Teensy's own stall would never trip.)
                limit = g['spool_pause_speed']
                self.spool_blocked = ('drum did not catch up in %.0f s with the rover stopped'
                                      % held)
                self.get_logger().error('%s: check the drum, the stepper driver and the tether'
                                        % self.spool_blocked)
                if self.phase in ('outbound', 'home'):
                    self._fail_mission('%s; stopped so the rover does not drag the tether'
                                       % self.spool_blocked)
                self._update_spool()
            else:
                self.gov_mode, self.gov_until = 'ramp', now
                self.get_logger().info('spool caught up: resuming the rover slowly')
        if self.gov_mode == 'ramp':
            cap = self._rover_cap()
            limit = g['spool_resume_speed'] + g['spool_ramp_rate'] * (now - self.gov_until)
            if cap is not None:
                limit = min(limit, max(cap, g['spool_resume_speed']))
            if cap is None and limit >= 0.5:
                self.gov_mode, limit = 'free', None
        if self.gov_mode == 'free' and self.gov_w_ok is not None:
            limit = self._rover_cap()
        if limit is None:
            # The drum's own ceiling, once it is below what Nav2 would drive anyway.
            cap = self._rover_cap() if busy else None
            limit = cap if cap is not None and cap < 0.5 else None
        value = 0.0 if limit is None else round(max(limit, 0.01), 3)
        if (self.limit_sent is not None and self.limit_sent[0] == value
                and now - self.limit_sent[1] < 1.0):
            return
        changed = self.limit_sent is None or self.limit_sent[0] != value
        self.limit_sent = (value, now)
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = False
        msg.speed_limit = value
        self.limit_pub.publish(msg)
        if changed and (value == 0.0 or self.gov_mode != 'ramp'):
            self.get_logger().info('rover speed limit: %s' % ('none' if value == 0.0 else
                                                              '%.2f m/s' % value))

    def _active_goals(self):
        return [(a, s) for a, goals in self.nav_goals.items() for s in goals.values()
                if s in ACTIVE]

    def _cable_left(self):
        if self.cable is None or time.monotonic() - self.cable[0] > self.cable_stale_s:
            return None
        return self.cable[1]

    def _speed(self):
        if self.odom is None or time.monotonic() - self.odom[0] > ODOM_STALE_S:
            return 0.0
        return self.odom[1]

    def _update_spool(self):
        """Publish /spool/cmd when the wanted state changes (and re-arm after a stall)."""
        if self.spool_pub is None:
            return
        active = self._active_goals()
        mission = self.phase in ('outbound', 'home')
        busy = mission or bool(active)
        left = self._cable_left()
        if not busy:
            self.stalls, self.rearm_at, self.rearmed_at, self.spool_blocked = 0, None, None, ''
        if mission and left is not None and left <= self.cable_reserve:
            self._fail_mission('cable reserve reached (%.1f m left)' % left)
            mission, busy = False, bool(active)
        why_off = ('no goal running' if not busy else
                   'e-stop (%s)' % ', '.join(t for t, on in sorted(self.estop.items()) if on)
                   if any(self.estop.values()) else
                   'no cable reading' if left is None else
                   'cable reserve' if left <= self.cable_reserve else
                   self.spool_blocked or None)
        if why_off:
            want = False
        else:
            want = bool(self.spool_on) or self._speed() >= self.spool_start_speed
        if want and self.rearm_at is not None and time.monotonic() >= self.rearm_at:
            self.rearm_at = None
            self.rearmed_at = time.monotonic()
            self.spool_pub.publish(Bool(data=True))
            self.get_logger().info('spool RE-ARM after stall %d' % self.stalls)
        if want == self.spool_on:
            return
        if self.spool_on is None and not want:
            self.spool_on = False
            self.spool_pub.publish(Bool(data=False))
            return
        self.spool_on = want
        self.rearm_at = None
        self.spool_pub.publish(Bool(data=want))
        topic = self.get_parameter('spool_cmd_topic').value
        if want:
            what = ('mission %s' % self.phase) if mission else ('%s goal' % active[0][0])
            self.get_logger().info('spool START (%s true): %s, moving at %.2f m/s'
                                   % (topic, what, self._speed()))
        else:
            ended = ', '.join(sorted(set(self.nav_ended.values())))
            self.get_logger().info('spool STOP (%s false): %s'
                                   % (topic, why_off + (' (%s)' % ended if ended else '')))
        self.nav_ended.clear()

    def stop_spool(self):
        """Best-effort stop on shutdown."""
        if self.spool_pub is not None and self.spool_on is not False:
            self.spool_pub.publish(Bool(data=False))
            self.spool_on = False
            self.get_logger().info('spool STOP: cable_mission shutting down')

    # ---- action server (CirceSoft via circe_comm) ----------------------------
    # These run on the reentrant group, in other threads: they only hand requests to
    # _tick, which owns the mission state.

    def _goal_cb(self, goal):
        if self._busy:
            self.get_logger().warn('action goal REJECTED: a mission is running (stop it first)')
            return GoalResponse.REJECT
        if not goal.poses:
            self.get_logger().warn('action goal REJECTED: no poses')
            return GoalResponse.REJECT
        for p in goal.poses:
            if not (math.isfinite(p.pose.position.x) and math.isfinite(p.pose.position.y)):
                self.get_logger().warn('action goal REJECTED: a pose has no valid position')
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_cb(self, goal_handle):
        with self._req_lock:
            self._req_cancel = True
        return CancelResponse.ACCEPT

    def _execute(self, goal_handle):
        done = threading.Event()
        with self._req_lock:
            self._req_goal = (goal_handle, done)
        while not done.wait(0.5):
            if not rclpy.ok():
                break
        status, code, text = self.action_result or ('abort', 0, 'cable_mission shut down')
        if status == 'succeed':
            goal_handle.succeed()
        elif status == 'canceled' and goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return NavigateThroughPoses.Result(error_code=int(code), error_msg=text)

    def _take_requests(self):
        with self._req_lock:
            req, self._req_goal = self._req_goal, None
            cancel, self._req_cancel = self._req_cancel, False
        if cancel and self.action is not None and self.phase in ('outbound', 'home'):
            self.get_logger().info('mission CANCELED by the action client')
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
            self.seq += 1                 # its result is now stale
            self.queue, self.active = [], None
            self.action_result = ('canceled', 0, 'canceled')
            self._finish(1)
        if req is None:
            return
        gh, done = req
        if self.phase in ('outbound', 'home'):
            self.action_result = ('abort', 0, 'a mission is already running')
            done.set()
            return
        pts = []
        for p in gh.request.poses:
            xy = self._to_frame(p, self.action_frame)
            if xy is None:
                self.action_result = ('abort', 0, 'cannot convert a waypoint from `%s` to `%s`'
                                      % (p.header.frame_id, self.action_frame))
                done.set()
                return
            pts.append(xy)
        self.action, self.action_done, self.action_result = gh, done, None
        if not self._start(pts, self.action_frame, return_home=False):
            self.action_result = ('abort', 0, 'no robot position in `%s`' % self.action_frame)
            self._end_action()

    def _end_action(self):
        if self.action_done is not None:
            if self.action_result is None:
                self.action_result = (('succeed', 0, '') if self.exit_code == 0 else
                                      ('abort', self.fail_code, self.fail_msg or 'mission failed'))
            self.action_done.set()
        self.action = self.action_done = None

    def _publish_feedback(self):
        if self.action is None or self.phase != 'outbound':
            return
        here = self._here(self.frame)
        fb = NavigateThroughPoses.Feedback()
        if here is not None:
            fb.current_pose.header.frame_id = self.frame
            fb.current_pose.pose.position.x, fb.current_pose.pose.position.y = here
        # Distance: rest of the active leg (Nav2 says 0 until it has a plan, so never less
        # than the straight line), then the legs and waypoints still to come.
        dist, eta, rec = self.leg_fb or (0.0, 0.0, 0)
        leg = 0.0
        x = y = None
        if self.active is not None:
            x, y = self.active[0], self.active[1]
            leg = max(dist, math.hypot(x - here[0], y - here[1]) if here else 0.0)
        elif here is not None:
            x, y = here
        rest = 0.0
        for nx, ny in [(q[0], q[1]) for q in self.queue] + self.waypoints[self.wp_i + 1:]:
            if x is not None:
                rest += math.hypot(nx - x, ny - y)
            x, y = nx, ny
        total = leg + rest
        fb.distance_remaining = float(total)
        eta = eta * total / leg if leg > 0.05 and eta > 0.0 else 0.0
        fb.estimated_time_remaining.sec = int(eta)
        fb.estimated_time_remaining.nanosec = int((eta % 1.0) * 1e9)
        nav = time.monotonic() - self.t_start if self.t_start else 0.0
        fb.navigation_time.sec = int(nav)
        fb.navigation_time.nanosec = int((nav % 1.0) * 1e9)
        fb.number_of_recoveries = int(self.recoveries + rec)
        fb.number_of_poses_remaining = max(0, len(self.waypoints) - self.wp_i)
        self.action.publish_feedback(fb)

    # ---- mission -------------------------------------------------------------

    def _on_goal(self, msg):
        if self.phase in ('outbound', 'home'):
            self.get_logger().warn('mission already running; ignoring new goal')
            return
        xy = self._to_frame(msg, self.out_frame)
        if xy is None:
            return
        if msg.header.frame_id not in ('', self.out_frame):
            self.get_logger().info(
                'goal arrived in `%s`, frozen into `%s` at (%.1f, %.1f)'
                % (msg.header.frame_id, self.out_frame, xy[0], xy[1]))
        self._start([xy], self.out_frame, self.return_home_topic)

    def _start(self, points, frame, return_home):
        here = self._here(frame)
        if here is None:
            self.get_logger().error('no transform %s -> base_link yet' % frame)
            return False
        # Home is where the mission starts, not the map origin.
        self.home_pose = self._here(self.home_frame) if return_home else None
        if return_home and self.home_pose is None:
            self.get_logger().error(
                'no transform %s -> base_link; cannot record home' % self.home_frame)
            return False
        self.waypoints, self.wp_i, self.frame = list(points), 0, frame
        self.return_home = return_home
        self.phase = 'outbound'
        self._busy = True
        self.done = []
        self.failed = False
        self.fail_code, self.fail_msg = 0, ''
        self.exit_code = 0
        self.t_start = time.monotonic()
        self.recoveries, self.leg_fb = 0, None
        self.get_logger().info(
            'mission (%s): %d waypoint(s) in `%s`, from (%.1f, %.1f): %s%s'
            % ('CirceSoft' if self.action is not None else self.goal_topic, len(points), frame,
               here[0], here[1], ' '.join('(%.1f, %.1f)' % p for p in points),
               '; home recorded at %s (%.2f, %.2f)' % (self.home_frame, *self.home_pose)
               if return_home else ''))
        self._plan_waypoint(here)
        self._update_spool()
        self._send()
        return True

    def _plan_waypoint(self, here):
        """Cut the legs from `here` to waypoint wp_i."""
        tx, ty = self.waypoints[self.wp_i]
        pts = split(here[0], here[1], tx, ty, self.leg_max)
        n = self.wp_i + 1
        self.queue = [(x, y, self.frame, 'WP%d-%d/%d' % (n, i + 1, len(pts)))
                      for i, (x, y) in enumerate(pts)]
        self.get_logger().info(
            'waypoint %d of %d: %.1f m to (%.1f, %.1f), %d leg(s)'
            % (n, len(self.waypoints), math.hypot(tx - here[0], ty - here[1]), tx, ty,
               len(pts)))

    def _plan_home(self):
        here = self._here(self.home_frame)
        if here is None:
            self.get_logger().error('no transform %s -> base_link' % self.home_frame)
            return False
        hx, hy = self.home_pose
        pts = split(here[0], here[1], hx, hy, self.leg_max)
        self.queue = [(x, y, self.home_frame, 'HOME-%d' % (i + 1))
                      for i, (x, y) in enumerate(pts)]
        self.phase = 'home'
        self.get_logger().info(
            'return from %s (%.1f, %.1f) to (%.1f, %.1f): %d legs'
            % (self.home_frame, here[0], here[1], hx, hy, len(pts)))
        return True

    def _send(self):
        x, y, frame, label = self.queue.pop(0)
        if self.leg_fb is not None:
            self.recoveries += self.leg_fb[2]
        self.leg_fb = None
        self.leg_min = None
        self.active = (x, y, frame, label)
        self.seq += 1
        seq = self.seq
        if not self.ac.wait_for_server(timeout_sec=15.0):
            self.get_logger().error('navigate_to_pose not available')
            self.fail_msg = 'Nav2 is not running (no navigate_to_pose action server)'
            self._finish(1)
            return
        goal = NavigateToPose.Goal()
        p = PoseStamped()
        p.header.frame_id = frame
        # Zero stamp = latest transform.
        p.header.stamp = rclpy.time.Time().to_msg()
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.w = 1.0
        goal.pose = p
        self.get_logger().info('%s -> (%.1f, %.1f) in `%s`' % (label, x, y, frame))
        self.ac.send_goal_async(
            goal, feedback_callback=lambda m, s=seq: self._feedback(m, s)).add_done_callback(
            lambda f, s=seq: self._accepted(f, s))

    def _feedback(self, msg, seq):
        if seq != self.seq:
            return
        fb = msg.feedback
        eta = fb.estimated_time_remaining
        self.leg_fb = (max(0.0, _finite(fb.distance_remaining)),
                       max(0.0, _finite(eta.sec + eta.nanosec * 1e-9)),
                       int(fb.number_of_recoveries))
        # 0 until the first plan exists.
        if self.leg_fb[0] > 0.0:
            self.leg_min = (self.leg_fb[0] if self.leg_min is None
                            else min(self.leg_min, self.leg_fb[0]))

    def _accepted(self, fut, seq):
        if seq != self.seq:
            return
        label = self.active[3] if self.active else '?'
        try:
            h = fut.result()
        except Exception as exc:                        # noqa: BLE001
            self.get_logger().error('send failed: %s' % exc)
            self._leg_failed(label, 'SEND FAILED', 0, str(exc))
            return
        if not h.accepted:
            self.get_logger().error('%s REJECTED' % label)
            self._leg_failed(label, 'REJECTED', 0, 'Nav2 rejected the goal')
            return
        self.goal_handle = h
        h.get_result_async().add_done_callback(lambda f, s=seq: self._result(f, s))

    def _result(self, fut, seq):
        # Stale seq = a leg we preempted; not a failure.
        if seq != self.seq:
            return
        code, text = 0, ''
        try:
            res = fut.result()
            st = STATUS.get(res.status, 'status %d' % res.status)
            code = int(getattr(res.result, 'error_code', 0))
            text = str(getattr(res.result, 'error_msg', ''))
        except Exception as exc:                        # noqa: BLE001
            st = 'NO RESULT (%s)' % exc
        label = self.active[3] if self.active else '?'
        if st == 'SUCCEEDED':
            self.done.append((label, st))
            try:
                self.get_logger().info('%s -> %s' % (label, st))
            except Exception:                               # noqa: BLE001
                print('%s -> %s' % (label, st), flush=True)
            self.active = None
            return
        if st == 'CANCELED':
            text = text or 'the Nav2 goal was canceled outside CirceSoft'
        self._leg_failed(label, st, code, text)

    def _leg_failed(self, label, st, code, text):
        self.done.append((label, st))
        try:
            self.get_logger().error('%s -> %s%s' % (label, st, (': ' + text) if text else ''))
        except Exception:                               # noqa: BLE001
            print('%s -> %s' % (label, st), flush=True)
        self.failed = True
        self.fail_code = code
        self.fail_msg = 'Nav2 %s on the way to waypoint %d%s' % (
            st, self.wp_i + 1, (': ' + text) if text else '')
        self.active = None

    def _fail_mission(self, reason):
        """Abort the running mission now (spool reserve or stall)."""
        if self.phase not in ('outbound', 'home'):
            return
        self.get_logger().error('mission ABORTED: %s' % reason)
        if self.goal_handle is not None and self.active is not None:
            self.goal_handle.cancel_goal_async()
        self.seq += 1
        self.queue, self.active = [], None
        self.fail_code, self.fail_msg = 0, reason
        self._finish(1)

    def _check_away(self):
        """Cancel the active leg if the rover keeps getting further from its goal."""
        if (self.away_abort_m <= 0.0 or self.active is None or self.leg_fb is None
                or self.leg_min is None):
            return False
        dist = self.leg_fb[0]
        if dist <= self.leg_min + self.away_abort_m:
            return False
        label = self.active[3]
        text = ('moving away from the goal: %.1f m of path left, was %.1f m; stopped'
                % (dist, self.leg_min))
        self.seq += 1                     # the cancel's result is ours, not a failure report
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self._leg_failed(label, 'ABORTED', 0, text)
        return True

    # ---- driving loop --------------------------------------------------------

    def _tick(self):
        self._take_requests()
        self._update_spool()
        self._govern()
        if self.pending is not None:
            if self._here(self.out_frame) is None or (
                    self.return_home_topic and self._here(self.home_frame) is None):
                return
            tx, ty = self.pending
            self.pending = None
            self._start([(tx, ty)], self.out_frame, self.return_home_topic)
            return
        if self.stop or self.phase in ('idle', 'finished'):
            return
        if self.failed and self.stop_on_failure:
            self.get_logger().error(
                'stopping: a leg failed and stop_on_failure is set. A goal sent straight '
                'to Nav2 meanwhile (RViz "Nav2 Goal") replaces the leg, which then reads '
                'ABORTED.')
            self._finish(1)
            return
        self._publish_feedback()
        if self._check_away():
            return

        # Hand off early so the rover never stops between legs. The queue only holds the
        # current waypoint's legs, so a waypoint itself always needs a full arrival.
        if self.active is not None and self.queue and self.handoff > 0.0:
            x, y, frame, label = self.active
            here = self._here(frame)
            if here is not None and math.hypot(here[0] - x, here[1] - y) <= self.handoff:
                self.get_logger().info(
                    '%s within %.1f m; handing off early' % (label, self.handoff))
                self.done.append((label, 'HANDED OFF'))
                self._send()
            return

        if self.active is not None:
            return
        if self.queue:
            self._send()
            return
        if self.phase == 'outbound':
            if not self.failed:
                self.get_logger().info('reached waypoint %d of %d'
                                       % (self.wp_i + 1, len(self.waypoints)))
            self.wp_i += 1
            if self.wp_i < len(self.waypoints):
                here = self._here(self.frame)
                if here is None:
                    self.fail_msg = 'no robot position in `%s`' % self.frame
                    self._finish(1)
                    return
                self._plan_waypoint(here)
                self._send()
                return
            if not self.return_home:
                self._finish(1 if self.failed else 0)
                return
            if not self._plan_home():
                self._finish(1)
                return
            self._send()
            return
        self._finish(1 if self.failed else 0)

    def _finish(self, code):
        ok = sum(1 for _, st in self.done if st in ('SUCCEEDED', 'HANDED OFF'))
        print('\n===== CABLE MISSION =====', flush=True)
        for lbl, st in self.done:
            print('  %-10s %s' % (lbl, st), flush=True)
        print('  %d of %d legs ok%s' % (ok, len(self.done),
                                        ('; ' + self.fail_msg) if code and self.fail_msg
                                        else ''), flush=True)
        here = self._here(self.home_frame)
        if here is not None and self.home_pose is not None and self.return_home:
            print('  final %s (%.2f, %.2f), home was (%.2f, %.2f) -> %.2f m'
                  % (self.home_frame, here[0], here[1],
                     self.home_pose[0], self.home_pose[1],
                     math.hypot(here[0] - self.home_pose[0],
                                here[1] - self.home_pose[1])), flush=True)
        self.phase = 'finished'
        self.exit_code = code
        self.queue, self.active = [], None
        self._busy = False
        self._end_action()
        self._update_spool()      # stops it unless another Nav2 goal is still active

        # One-shot (auto_start) runs exit with the code. Launched, stay up for the next goal
        # even after a failure: exiting left nothing on /mission_goal, so every later
        # "2D Goal Pose" went nowhere.
        if self.one_shot:
            self.stop = True
        else:
            self.get_logger().info(
                'mission %s; listening for the next goal'
                % ('complete' if code == 0 else 'stopped'))


def main():
    # Our own Ctrl-C handling: rclpy's would shut the context down before the spool stop
    # below could be published.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = CableMission()
    # Multi-threaded so the action server's execute callback can wait for the mission
    # while the timer and the Nav2 callbacks keep running.
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    code = 0
    try:
        while rclpy.ok() and not node.stop:
            executor.spin_once(timeout_sec=0.2)
        code = node.exit_code
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.stop_spool()
            if node.action_done is not None:
                node.action_result = ('abort', 0, 'cable_mission shut down')
                node.action_done.set()
            executor.spin_once(timeout_sec=0.1)
        except Exception:                                   # noqa: BLE001
            pass
        executor.shutdown(timeout_sec=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
