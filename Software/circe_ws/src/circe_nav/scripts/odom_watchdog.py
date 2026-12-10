#!/usr/bin/env python3
"""Freeze the EKF and cancel Nav2 when wheel odometry stops.

    ros2 launch circe_nav localization.launch.py          # started with the EKF
    ros2 run circe_nav odom_watchdog.py

Why: the e-stop cuts the motor controller's power, so the rover driver's /odometry/wheels
stops while the IMU keeps running. robot_localization has no "stop when an input goes
quiet" option: it keeps predicting from its last velocity AND acceleration. On 2026-11-07 a
stuck 0.19 m/s^2 carried the pose about 9 km in 5 minutes, SLAM's map grew to 15896x8668
and the Pi stalled. teensy_bridge also reads /odometry/filtered for the cable spool.

When /odometry/wheels has been silent for `timeout_s`:
  1. Publish the last good pose to /set_pose. robot_localization resets to that pose with
     every velocity and acceleration at zero (true: the motors have no power). While the
     wheels stay silent, repeat it if /odometry/filtered creeps above `drift_mps`.
  2. Cancel every goal on the `cancel_actions` (if `cancel_nav`), and any goal accepted later
     while the wheels are still silent. Otherwise releasing the e-stop lets the rover drive
     off on its old goal by itself. circe_comm reports the cancel to CirceSoft.
  3. Report ERROR on /diagnostics ("odom_watchdog: Wheel odometry", under Localization/EKF).
  4. Publish true on `estop_topic` (/odom_watchdog/estop, latched Bool). The hardware e-stop
     is wired to the motor controller only, so this is the only e-stop signal the Pi gets.
     cable_mission (the only /spool/cmd publisher) lists it in estop_topics and switches
     the cable spool off at once, whether or not the Nav2 cancel went through.
Wheel odometry back for `recover_s` -> OK again and false on `estop_topic`. Nothing is
resumed automatically.

Wheel odometry that keeps arriving but is not real trips it too (same actions, ERROR
names the reason). On 2026-11-21/22 the rover driver stopped parsing the motor
controller: /robot_status froze byte for byte, /odometry/wheels read exactly 0 with fresh
stamps, the EKF and SLAM held the rover at (0, 0) and two goals ended in a spin. The
driver now exits on its own when that happens (librover protocol_zero_2); these checks are
the second line of defence, for that and for anything else that leaves the feedback dead:
  frozen    the rover is commanded on `cmd_topic` for `frozen_status_s` and the whole
            time `status_topic` (/robot_status) arrives byte-identical. Driven motors
            change rpm and current, so that is dead feedback. NOT judged at rest: a
            healthy rover standing still only changes battery voltage (0.1 V steps) and
            motor-driver temperatures (1 C steps), which can sit still for many seconds
            (2026-11-22 16:21, bench: up to 9 s; two false trips before this rule).
            Armed after the first change, so a sim without the topic is unaffected.
            Clears when it changes again steadily for `recover_s`.
  mismatch  for `mismatch_s` the rover is commanded on `cmd_topic`, it turns faster than
            `imu_turn_rad_s`, and the wheels claim to be standing still. The turn rate is
            /odometry/filtered's, which by default IS the IMU's (localization_ekf.yaml
            fuses yaw rate from the IMU only) and costs nothing extra; a 100 Hz /imu/data
            subscription costs ~8% of a core in Python. Set `imu_topic` (localization.launch
            does, for fuse_wheel_yaw:=true, where the EKF rate leans on the wheels).
            Clears once the wheels report motion for `recover_s`, after a driver restart
            (wheel odometry silent and back), or by calling ~/reset (std_srvs/Trigger).

Waits for the first wheel message before it can trip, so a slow driver start is not a fault.
Times staleness on the steady clock (the Pi's wall clock steps at NTP sync after power loss),
or on /clock under use_sim_time.
"""

import math

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from diagnostic_updater import Updater
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_action_status_default, qos_profile_sensor_data)
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32MultiArray
from std_srvs.srv import Trigger

WAITING, OK, LOST = 'waiting', 'ok', 'lost'
SILENT, FROZEN, MISMATCH = 'silent', 'frozen', 'mismatch'   # why it is LOST
_REASON_TEXT = {
    SILENT: 'wheel odometry silent (e-stop or motor controller gone)',
    FROZEN: 'motor driver status frozen (driver not reading the motor controller)',
    MISMATCH: 'IMU turning while the wheels report standing still (wheel feedback dead)',
}
_STILL_VX = 0.01            # m/s: wheels "standing still" below these
_STILL_WZ = 0.05            # rad/s
_CMD_VX = 0.02              # m/s: rover "commanded" above these
_CMD_WZ = 0.05              # rad/s
_ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)
_MIN_POSE_VAR = 1e-6        # robot_localization dislikes an all-zero pose covariance


class OdomWatchdog(Node):

    def __init__(self):
        super().__init__('odom_watchdog')
        p = self.declare_parameter
        wheel_topic = p('wheel_topic', '/odometry/wheels').value
        filtered_topic = p('filtered_topic', '/odometry/filtered').value
        set_pose_topic = p('set_pose_topic', '/set_pose').value
        # Latched true while tripped (assumed e-stop); cable_mission stops the spool on it.
        estop_topic = p('estop_topic', '/odom_watchdog/estop').value
        # 15 Hz driver: 0.5 s is about 7 missed messages.
        self.timeout_s = float(p('timeout_s', 0.5).value)
        self.recover_s = float(p('recover_s', 0.5).value)
        self.drift_mps = float(p('drift_mps', 0.05).value)
        # A pose counts as good only if a wheel message arrived this recently.
        self.fresh_s = float(p('fresh_s', 0.2).value)
        self.cancel_nav = bool(p('cancel_nav', True).value)
        actions = list(p('cancel_actions', ['/navigate_to_pose',
                                            '/navigate_through_poses']).value)
        # Dead-feedback checks (see the module docstring). An empty topic turns one off.
        status_topic = p('status_topic', '/robot_status').value
        imu_topic = p('imu_topic', '').value   # '' = turn rate from filtered_topic
        cmd_topic = p('cmd_topic', '/cmd_vel').value
        self.frozen_status_s = float(p('frozen_status_s', 2.0).value)
        self.mismatch_s = float(p('mismatch_s', 1.0).value)
        self.imu_turn_rad_s = float(p('imu_turn_rad_s', 0.3).value)

        sim = self.get_parameter('use_sim_time').value
        self.clock = self.get_clock() if sim else Clock(clock_type=ClockType.STEADY_TIME)

        self.state = WAITING
        self.last_wheel = None      # clock time of the last wheel message
        self.fresh_since = None     # LOST: start of the current unbroken run of messages
        self.lost_at = None
        self.good = None            # last /odometry/filtered while wheels were fresh
        self.last_reset = None
        self.freezes = self.cancels = self.trips = 0
        self.reason = None          # SILENT / FROZEN / MISMATCH while LOST
        self.wheel_twist = (0.0, 0.0)   # last wheel (vx, wz)
        self.wheel_moving_since = None
        # /robot_status: raw bytes of the last message, when it last arrived and changed.
        self.status_last = None
        self.status_msg_at = None
        self.status_changed_at = None   # None until the first change: check not armed
        self.status_changing_since = None
        self.imu_wz = 0.0
        self.imu_at = None
        self.cmd = (0.0, 0.0)
        self.cmd_at = None
        self.cmd_since = None       # start of the current run of nonzero commands
        self.mismatch_since = None

        self.set_pose = self.create_publisher(PoseWithCovarianceStamped, set_pose_topic, 1)
        self.estop_pub = self.create_publisher(
            Bool, estop_topic, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                          durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.estop_pub.publish(Bool(data=False))
        self.create_subscription(Odometry, wheel_topic, self._on_wheel, qos_profile_sensor_data)
        self.create_subscription(Odometry, filtered_topic, self._on_filtered,
                                 qos_profile_sensor_data)
        # Best effort subscriptions match either kind of publisher.
        if status_topic:
            self.create_subscription(Float32MultiArray, status_topic, self._on_status_raw,
                                     qos_profile_sensor_data, raw=True)
        self.rate_from_imu = bool(imu_topic)
        if imu_topic:
            self.create_subscription(Imu, imu_topic, self._on_imu, qos_profile_sensor_data)
        if cmd_topic:
            self.create_subscription(Twist, cmd_topic, self._on_cmd, qos_profile_sensor_data)
        self.create_service(Trigger, '~/reset', self._on_reset)
        self.cancel_clients = {}
        for action in actions:
            action = action.rstrip('/')
            self.cancel_clients[action] = self.create_client(
                CancelGoal, f'{action}/_action/cancel_goal')
            self.create_subscription(
                GoalStatusArray, f'{action}/_action/status',
                lambda msg, a=action: self._on_status(a, msg),
                qos_profile_action_status_default)

        self.updater = Updater(self, period=1.0)
        self.updater.setHardwareID('wheel odometry')
        self.updater.add('Wheel odometry', self._diagnose)
        self.create_timer(0.1, self._check, clock=self.clock)
        self.get_logger().info(
            f'watching {wheel_topic}: silent > {self.timeout_s:.2f} s -> freeze EKF via '
            f'{set_pose_topic}' + (f', cancel {", ".join(self.cancel_clients)}'
                                   if self.cancel_nav else ' (Nav2 cancel off)'))

    def _now(self):
        return self.clock.now().nanoseconds * 1e-9

    def _age(self, now):
        return now - self.last_wheel if self.last_wheel is not None else math.inf

    # ---- inputs --------------------------------------------------------------------

    def _on_wheel(self, msg):
        now = self._now()
        if self.state == LOST and (self.fresh_since is None or self._age(now) > self.timeout_s):
            self.fresh_since = now
        self.last_wheel = now
        vx, wz = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        self.wheel_twist = (vx, wz)
        if abs(vx) < _STILL_VX and abs(wz) < _STILL_WZ:
            self.wheel_moving_since = None
        elif self.wheel_moving_since is None:
            self.wheel_moving_since = now
        if self.state == WAITING:
            self.state = OK
            self.get_logger().info('wheel odometry received; watchdog armed')
            self.updater.force_update()

    def _on_filtered(self, msg):
        now = self._now()
        if not self.rate_from_imu:
            self._turn_rate(now, msg.twist.twist.angular.z)
        if self.state == OK and self._age(now) <= self.fresh_s:
            self.good = msg
            return
        # Only a silent outage leaves the EKF extrapolating; with live (if dead-looking)
        # wheel odometry it is held by that input, and once the wheels report real motion
        # (a mismatch clearing) the EKF moving is correct.
        if self.state != LOST or self.reason != SILENT:
            return
        speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        if speed > self.drift_mps and now - self.last_reset > 1.0:
            self.get_logger().warn(f'EKF still moving at {speed:.2f} m/s; freezing again')
            self._freeze(now)

    def _on_status_raw(self, data):
        now = self._now()
        self.status_msg_at = now
        if data == self.status_last:
            return
        if self.status_last is not None:        # a real change, not the first message
            if self.status_changed_at is None or now - self.status_changed_at > 0.5:
                self.status_changing_since = now
            self.status_changed_at = now
        self.status_last = data

    def _on_imu(self, msg):
        self._turn_rate(self._now(), msg.angular_velocity.z)

    def _turn_rate(self, now, wz):
        # ~0.2 s low-pass, so one noisy sample neither trips nor resets the mismatch timer.
        dt = now - self.imu_at if self.imu_at is not None else 1.0
        a = 1.0 - math.exp(-max(dt, 0.0) / 0.2)
        self.imu_wz += a * (wz - self.imu_wz)
        self.imu_at = now

    def _on_cmd(self, msg):
        now = self._now()
        self.cmd = (msg.linear.x, msg.angular.z)
        moving = abs(self.cmd[0]) > _CMD_VX or abs(self.cmd[1]) > _CMD_WZ
        if not moving:
            self.cmd_since = None
        elif self.cmd_since is None or self.cmd_at is None or now - self.cmd_at > 0.5:
            self.cmd_since = now
        self.cmd_at = now

    def _on_reset(self, _req, res):
        if self.state == LOST and self.reason == MISMATCH:
            self._recover(self._now(), 'cleared by ~/reset')
            res.success, res.message = True, 'mismatch trip cleared'
        else:
            res.success = False
            res.message = (f'nothing to clear (state {self.state}, reason {self.reason}); '
                           '~/reset clears only a mismatch trip, the others clear by themselves')
        return res

    def _on_status(self, action, msg):
        if self.state != LOST or not self.cancel_nav:
            return
        if any(s.status in _ACTIVE for s in msg.status_list):
            self.get_logger().warn(f'goal active on {action} while wheel odometry is lost; '
                                   'cancelling')
            self._cancel(action)

    # ---- the check -------------------------------------------------------------------

    def _check(self):
        now = self._now()
        if self.state == OK:
            if self._age(now) > self.timeout_s:
                self._trip(now, SILENT, f'wheel odometry silent for {self._age(now):.2f} s '
                                        '(e-stop or motor controller gone)')
            elif self._status_frozen(now):
                self._trip(now, FROZEN, (
                    f'commanded for {self._commanded_for(now):.1f} s ({self.cmd[0]:+.2f} m/s, '
                    f'{self.cmd[1]:+.2f} rad/s) but /robot_status has not changed for '
                    f'{now - self.status_changed_at:.1f} s: the motor driver is not reading '
                    'the motor controller, so wheel odometry is not real'))
            elif self._mismatch(now):
                vx, wz = self.wheel_twist
                self._trip(now, MISMATCH, (
                    f'commanded ({self.cmd[0]:+.2f} m/s, {self.cmd[1]:+.2f} rad/s) and the rover '
                    f'turns at {self.imu_wz:+.2f} rad/s for {self.mismatch_s:.1f} s, but the '
                    f'wheels report ({vx:+.2f} m/s, {wz:+.2f} rad/s): wheel feedback is dead'))
            return
        if self.state != LOST:
            return

        wheels_fresh = self._age(now) <= self.timeout_s
        if self.reason != SILENT and not wheels_fresh:
            # The driver exited (it does on stale frames) or the power went: from here it
            # is a plain outage, and fresh wheel odometry from the new driver ends it.
            self.reason, self.fresh_since = SILENT, None
            self.get_logger().warn('wheel odometry now silent too (driver restarting?); '
                                   'waiting for it to come back')
            self.updater.force_update()
            return
        if self.reason == SILENT:
            if (self.fresh_since is not None and wheels_fresh
                    and now - self.fresh_since >= self.recover_s):
                self._recover(now, f'wheel odometry back after {now - self.lost_at:.1f} s')
        elif self.reason == FROZEN:
            if (wheels_fresh and self.status_changing_since is not None
                    and now - self.status_changed_at < 0.5
                    and now - self.status_changing_since >= self.recover_s):
                self._recover(now, f'/robot_status changing again after '
                                   f'{now - self.lost_at:.1f} s')
        elif self.reason == MISMATCH:
            if (wheels_fresh and self.wheel_moving_since is not None
                    and now - self.wheel_moving_since >= self.recover_s):
                self._recover(now, 'wheel odometry reports motion again')

    def _commanded_for(self, now):
        """Seconds the rover has been commanded to move without a break (0 if not now)."""
        if self.cmd_since is None or self.cmd_at is None or now - self.cmd_at > 0.5:
            return 0.0
        return now - self.cmd_since

    def _status_frozen(self, now):
        # Commanded through the last frozen_status_s and no change in that time. Also
        # catches a freeze that starts mid-drive.
        return (self.status_changed_at is not None and self.status_msg_at is not None
                and now - self.status_msg_at < 0.5
                and self._commanded_for(now) >= self.frozen_status_s
                and now - self.status_changed_at > self.frozen_status_s)

    def _mismatch(self, now):
        vx, wz = self.wheel_twist
        bad = (self.cmd_at is not None and now - self.cmd_at < 0.5
               and (abs(self.cmd[0]) > _CMD_VX or abs(self.cmd[1]) > _CMD_WZ)
               and self.imu_at is not None and now - self.imu_at < 0.5
               and abs(self.imu_wz) > self.imu_turn_rad_s
               and abs(vx) < _STILL_VX and abs(wz) < _STILL_WZ)
        if not bad:
            self.mismatch_since = None
            return False
        if self.mismatch_since is None:
            self.mismatch_since = now
        return now - self.mismatch_since >= self.mismatch_s

    def _trip(self, now, reason, text):
        self.state, self.reason, self.lost_at, self.fresh_since = LOST, reason, now, None
        self.trips += 1
        self.get_logger().error(
            f'{text}: freezing the EKF' +
            (' and cancelling Nav2 goals' if self.cancel_nav else ''))
        self.estop_pub.publish(Bool(data=True))
        self._freeze(now)
        if self.cancel_nav:
            for action in self.cancel_clients:
                self._cancel(action)
        self.updater.force_update()

    def _recover(self, now, why):
        self.state, self.reason = OK, None
        # Re-arm the dead-feedback checks from scratch.
        self.mismatch_since = None
        self.status_changed_at = self.status_changing_since = None
        self.estop_pub.publish(Bool(data=False))
        self.get_logger().info(
            f'{why}; EKF running normally. Nav2 goals stay cancelled: send the mission again.')
        self.updater.force_update()

    # ---- actions -----------------------------------------------------------------------

    def _freeze(self, now):
        self.last_reset = now
        if self.good is None:
            self.get_logger().warn('no good EKF pose yet; cannot freeze (is the EKF running?)')
            return
        out = PoseWithCovarianceStamped()
        out.header.frame_id = self.good.header.frame_id
        out.header.stamp = self.get_clock().now().to_msg()
        out.pose.pose = self.good.pose.pose
        cov = list(self.good.pose.covariance)
        for i in range(6):
            cov[i * 7] = max(cov[i * 7], _MIN_POSE_VAR)
        out.pose.covariance = cov
        self.set_pose.publish(out)
        self.freezes += 1
        pos = out.pose.pose.position
        self.get_logger().info(f'EKF frozen at ({pos.x:.2f}, {pos.y:.2f}) in '
                               f'{out.header.frame_id}, velocity zeroed')

    def _cancel(self, action):
        client = self.cancel_clients[action]
        if not client.service_is_ready():
            self.get_logger().warn(f'{action} cancel service not available (Nav2 not up?)')
            return
        self.cancels += 1
        # Zero goal id and zero stamp: cancel every goal on this action server.
        client.call_async(CancelGoal.Request()).add_done_callback(
            lambda f, a=action: self._cancelled(a, f))

    def _cancelled(self, action, future):
        try:
            res = future.result()
        except Exception as exc:                            # noqa: BLE001
            self.get_logger().warn(f'{action} cancel failed: {exc}')
            return
        n = len(res.goals_canceling)
        if n:
            self.get_logger().warn(f'{action}: cancelled {n} goal(s)')

    # ---- diagnostics -------------------------------------------------------------------

    def _diagnose(self, stat):
        now = self._now()
        age = self._age(now)
        if self.state == WAITING:
            stat.summary(stat.WARN, 'no wheel odometry yet')
        elif self.state == OK:
            stat.summary(stat.OK, f'receiving (last {age * 1000:.0f} ms ago)')
        else:
            what = ('EKF frozen, spool stopped'
                    + (', Nav2 goals cancelled' if self.cancel_nav else ''))
            stat.summary(stat.ERROR,
                         f'{_REASON_TEXT[self.reason]} for {now - self.lost_at:.0f} s: {what}')
        stat.add('state', self.state)
        stat.add('reason', self.reason or '-')
        stat.add('robot_status_unchanged_s',
                 'not armed' if self.status_changed_at is None
                 else f'{now - self.status_changed_at:.2f}')
        stat.add('age_s', 'never' if math.isinf(age) else f'{age:.2f}')
        stat.add('timeout_s', f'{self.timeout_s:.2f}')
        stat.add('trips', str(self.trips))
        stat.add('ekf_freezes', str(self.freezes))
        stat.add('cancel_requests', str(self.cancels))
        if self.good is not None:
            pos = self.good.pose.pose.position
            stat.add('last_good_pose', f'({pos.x:.2f}, {pos.y:.2f}) {self.good.header.frame_id}')
        return stat


def main():
    rclpy.init()
    node = OdomWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
