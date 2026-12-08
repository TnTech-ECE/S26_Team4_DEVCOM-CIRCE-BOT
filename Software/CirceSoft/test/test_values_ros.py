"""circebot_values_ros without ROS: commands in, telemetry out, through a fake RosIO."""

import math

from circe_comm import nav
from circe_comm.circebot_values_ros import (cable_status, CableController, legacy_error_for,
                                            pick_battery, RobotState, RosRobot, want_cable)
from circe_comm.errors import ActiveError, ERROR, WARN
from circe_comm.pb import down, up
import pytest


class Clock:

    def __init__(self):
        self.t = 50.0

    def __call__(self):
        return self.t


class FakeIO:
    """Stands in for RosIO: records what would have gone to ROS and answers every command."""

    def __init__(self):
        self.calls = []
        self.result = (True, '')          # what the rover says to load / start / stop

    def load_path(self, p, report):
        self.calls.append(('path', p.path_id, [w.waypoint_id for w in p.waypoints]))
        report(*self.result)

    def load_next(self, w, report):
        self.calls.append(('next', w.waypoint_id, w.x_m, w.y_m))
        report(*self.result)

    def start(self, path_id, report):
        self.calls.append(('start', path_id))
        report(*self.result)

    def publish_gps_reference(self, g):
        self.calls.append(('gps', g.valid))

    def publish_stop(self, reason, report=None):
        self.calls.append(('stop', reason))
        if report is not None:
            report(True, '')


def make(clock=None, **args):
    clock = clock or Clock()
    state = RobotState(clock=clock)
    io = FakeIO()
    return RosRobot(io, state, **args), state, io, clock


def healthy(clock=None, **args):
    robot, state, io, clock = make(clock, **args)
    state.set_pose(1.0, 2.0, 0.1, 0.0, 0.0, 0.0, 1.0, 'map')
    return robot, state, io, clock


def telemetry(robot):
    m = up.CirceBot2CirceSoft()
    robot.fill_telemetry(m)
    return m


def facing(yaw):
    """Quaternion (x, y, z, w) for a yaw angle."""
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


def error(code, name='X', severity=ERROR, message=''):
    return ActiveError(code, name, severity, 'check', message, 0.0)


def command(fill):
    msg = down.CirceSoft2CirceBot()
    fill(msg)
    return msg


# ---- commands ---------------------------------------------------------------------

def set_next(m, wp_id, x, y):
    m.next_position.waypoint_id, m.next_position.x_m, m.next_position.y_m = wp_id, x, y


def set_path(m, path_id=3, ids=(10, 11)):
    m.planned_path.path_id = path_id
    for i, x in zip(ids, range(1, 10)):
        w = m.planned_path.waypoints.add()
        w.waypoint_id, w.x_m, w.y_m = i, float(x), 0.0


def test_waypoints_are_loaded_and_start_is_passed_on():
    robot, _, io, _ = make()
    robot.handle_command(command(lambda m: set_next(m, 7, 2.0, 0.0)))
    robot.handle_command(command(set_path))
    robot.handle_command(command(lambda m: setattr(m.start, 'path_id', 3)))
    robot.handle_command(command(lambda m: setattr(m.stop, 'reason', 'operator')))
    robot.handle_command(command(lambda m: setattr(m.gps_position, 'valid', True)))
    assert io.calls == [('next', 7, 2.0, 0.0), ('path', 3, [10, 11]), ('start', 3),
                        ('stop', 'operator'), ('gps', True)]


def test_every_decision_is_reported_back_in_telemetry():
    robot, _, io, _ = healthy()
    msg = command(lambda m: set_path(m, 3))
    msg.sequence_number = 41
    robot.handle_command(msg)
    c = telemetry(robot).last_command
    assert (c.command_sequence, c.command, c.accepted, c.reason) == (41, 'planned_path', True, '')

    io.result = (False, 'e-stop is engaged')
    msg = command(lambda m: setattr(m.start, 'path_id', 3))
    msg.sequence_number = 42
    robot.handle_command(msg)
    c = telemetry(robot).last_command
    assert (c.command_sequence, c.command, c.accepted, c.reason) == (
        42, 'start', False, 'e-stop is engaged')


def test_no_command_yet_means_no_last_command():
    robot, _, _, _ = healthy()
    assert not telemetry(robot).HasField('last_command')


def test_cable_command_from_circesoft_is_ignored():
    robot, _, io, _ = make()
    for action in (down.CABLE_DISPENSE, down.CABLE_NOT_DISPENSE):
        robot.handle_command(command(lambda m, a=action: setattr(m.cable_dispense, 'action', a)))
    assert io.calls == []


def test_empty_heartbeat_does_nothing():
    robot, _, io, _ = healthy()
    robot.handle_command(command(lambda m: None))
    assert io.calls == [] and not telemetry(robot).HasField('last_command')


def test_a_plain_ack_does_nothing():
    robot, _, io, _ = make()
    robot.handle_command(command(lambda m: setattr(m, 'is_telemetry_ack', True)))
    assert io.calls == []


# ---- single rules -----------------------------------------------------------------

def test_battery_reports_the_emptiest_usable_pack():
    nan = float('nan')
    assert pick_battery([(80.0, 16.1, True, True), (62.0, 15.4, True, True)]) == (62.0, 15.4, True)
    packs = [(10.0, 14.0, False, True),     # not present
             (15.0, 14.2, True, False),     # stale
             (nan, nan, True, True),        # BMS has no data
             (71.0, 15.9, True, True)]
    assert pick_battery(packs) == (71.0, 15.9, True)
    assert pick_battery([]) == (0.0, 0.0, False)          # no reading is not 0 %
    assert pick_battery([(104.0, 16.8, True, True)])[0] == 100.0


@pytest.mark.parametrize('cable_m, fresh, cmd, estop, expected', [
    (50.0, False, True, False, up.CABLE_STATUS_UNKNOWN),      # no reading
    (50.0, True, None, False, up.CABLE_NOT_DISPENSING),       # never commanded
    (50.0, True, False, False, up.CABLE_NOT_DISPENSING),
    (50.0, True, True, False, up.CABLE_DISPENSING),
    (50.0, True, True, True, up.CABLE_DISPENSE_FAULT),        # e-stop disables the spool
    (0.0, True, True, False, up.CABLE_DISPENSE_FAULT),        # empty
])
def test_cable_status(cable_m, fresh, cmd, estop, expected):
    assert cable_status(cable_m, fresh, cmd, estop) == expected


@pytest.mark.parametrize('code, expected', [
    (0x32, up.ERROR_MOTOR_FAILURE), (0x51, up.ERROR_NAVIGATION_FAILED),
    (0x70, up.ERROR_COMMUNICATION_FAILURE), (0x90, up.ERROR_CABLE_DISPENSER),
    (0xA0, up.ERROR_LOW_BATTERY), (0xB0, up.ERROR_GPS_UNAVAILABLE),
    (0x14, up.ERROR_UNKNOWN), (0x80, up.ERROR_UNKNOWN),
])
def test_circe_code_maps_to_the_short_enum_by_subsystem(code, expected):
    assert legacy_error_for(code) == expected


# ---- the short error_code -----------------------------------------------------------

def test_no_problem_is_error_none():
    robot, _, _, _ = healthy()
    assert robot.error() == (up.ERROR_NONE, '')


def test_missing_or_stale_position_comes_first():
    robot, state, _, clock = make(stale_s=1.0)
    state.set_value('errors', (error(0x14),))
    code, text = robot.error()
    assert code == up.ERROR_UNKNOWN and 'Waiting' in text
    state.set_pose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 'map')
    clock.t += 3.2
    code, text = robot.error()
    assert code == up.ERROR_UNKNOWN and '3.2 s' in text


def test_silent_ground_station_is_a_communication_failure():
    robot, state, _, clock = healthy(link_timeout_s=2.0)
    assert robot.error()[0] == up.ERROR_NONE              # never connected: not judged
    robot.link_alive()
    clock.t += 2.5
    state.set_pose(1.0, 2.0, 0.1, 0.0, 0.0, 0.0, 1.0, 'map')
    assert robot.error()[0] == up.ERROR_COMMUNICATION_FAILURE


def test_failed_navigation_beats_diagnostics():
    robot, state, _, _ = healthy()
    state.set_value('errors', (error(0x14),))
    failed = nav.NavSnapshot(status=nav.FAILED, failure_reason='Nav2 ABORTED: no path')
    state.set_value('nav', failed)
    assert robot.error() == (up.ERROR_NAVIGATION_FAILED, 'Nav2 ABORTED: no path')


def test_worst_error_from_the_health_monitor():
    robot, state, _, _ = healthy()
    lidar = error(0x14, 'LIDAR_RAW_NO_DATA', message='no messages on /scan_raw')
    state.set_value('errors', (lidar, error(0x62, 'HOST_HOT', WARN)))
    assert robot.error() == (
        up.ERROR_UNKNOWN, '[0x14] LIDAR_RAW_NO_DATA: no messages on /scan_raw')


def test_warnings_alone_do_not_raise_the_short_error():
    robot, state, _, _ = healthy()
    state.set_value('errors', (error(0x62, 'HOST_HOT', WARN), error(0x90, 'CABLE_LOW', WARN)))
    assert robot.error() == (up.ERROR_NONE, '')


def test_plain_readings_are_the_last_resort():
    robot, state, _, _ = healthy(battery_low=20.0)
    state.set_battery(0, 0.12, 13.6, True)
    assert robot.error()[0] == up.ERROR_LOW_BATTERY
    state.set_battery(0, float('nan'), float('nan'), True)  # no reading is not an empty battery
    assert robot.error()[0] == up.ERROR_NONE
    state.set_value('gps_enabled', True)
    assert robot.error()[0] == up.ERROR_GPS_UNAVAILABLE
    state.set_value('cable', 0.0)
    assert robot.error()[0] == up.ERROR_CABLE_DISPENSER


# ---- the whole message -------------------------------------------------------------

def test_fresh_start_says_waiting_and_marks_readings_invalid():
    robot, _, _, _ = make()
    m = telemetry(robot)
    assert m.error_code == up.ERROR_UNKNOWN and 'Waiting' in m.error_message
    assert not m.battery_valid and not m.cable_valid
    assert m.cable_dispense_status == up.CABLE_STATUS_UNKNOWN
    assert m.diagnostics_level == up.DIAG_STALE
    assert not m.gps_status.gps_enabled
    assert m.navigation_status == up.NAVIGATION_IDLE


def test_pose_velocity_and_heading():
    robot, state, _, clock = make()
    state.set_pose(3.0, -1.5, 0.2, *facing(math.pi / 2), 'map')      # facing +y
    state.set_velocity(0.4, 0.0, 0.0)                                 # driving forward

    m = telemetry(robot)
    assert (m.current_position.x_m, m.current_position.y_m, m.current_position.z_m) == (
        3.0, -1.5, 0.2)
    assert m.heading_deg == pytest.approx(0.0)
    assert (m.current_velocity.vx_mps, m.current_velocity.vy_mps) == pytest.approx((0.0, 0.4))
    assert m.error_code == up.ERROR_NONE

    clock.t += 5.0                                                     # EKF and TF stopped
    m = telemetry(robot)
    assert m.current_velocity.vy_mps == 0.0
    assert m.error_code == up.ERROR_UNKNOWN and 'No robot position' in m.error_message


def test_battery_cable_and_estop():
    robot, state, _, clock = healthy()
    state.set_battery(0, 0.82, 16.2, True)
    state.set_battery(1, 0.64, 15.5, True)
    state.set_value('cable', 41.5)
    state.set_value('cable_cmd', True)

    m = telemetry(robot)
    assert m.battery_valid and m.battery_percent == pytest.approx(64.0)
    assert m.battery_voltage_v == pytest.approx(15.5)
    assert m.cable_valid and m.cable_remaining_m == pytest.approx(41.5)
    assert m.cable_dispense_status == up.CABLE_DISPENSING
    assert not m.estop_active

    state.set_value('teensy_estop', True)
    m = telemetry(robot)
    assert m.estop_active and m.cable_dispense_status == up.CABLE_DISPENSE_FAULT

    clock.t += 4.0                                                     # the Teensy went quiet
    state.set_pose(1.0, 2.0, 0.1, 0.0, 0.0, 0.0, 1.0, 'map')
    m = telemetry(robot)
    assert not m.battery_valid and not m.cable_valid
    assert m.cable_dispense_status == up.CABLE_STATUS_UNKNOWN


def test_gps_follows_the_switch():
    robot, state, _, _ = healthy()
    state.set_fix(36.1, -85.2, 301.0, True)
    state.set_value('errors', (error(0xB1, 'GPS_LOW_SATELLITES', WARN),
                               error(0x90, 'CABLE_LOW', WARN)))

    m = telemetry(robot)                     # switch state unknown, default off
    assert not m.gps_status.gps_enabled and not m.gps_status.gps_fix_valid
    assert [e.code for e in m.active_errors] == [0x90]
    assert m.circe_error_code == 0x90

    state.set_value('gps_enabled', True)
    m = telemetry(robot)
    assert m.gps_status.gps_enabled and m.gps_status.gps_fix_valid
    assert (m.gps_status.latitude_deg, m.gps_status.longitude_deg) == (36.1, -85.2)
    assert [e.code for e in m.active_errors] == [0xB1, 0x90]

    state.set_fix(float('nan'), float('nan'), float('nan'), False)     # fix lost
    m = telemetry(robot)
    assert not m.gps_status.gps_fix_valid
    assert m.gps_status.latitude_deg == 36.1                           # last good, not NaN

    robot_on, state_on, _, _ = healthy(gps_enabled_default=True)       # --gps-on
    assert telemetry(robot_on).gps_status.gps_enabled


def test_errors_and_navigation_progress():
    robot, state, _, _ = healthy()
    state.set_value('diag_level', 2)
    state.set_value('errors', (
        error(0x14, 'LIDAR_RAW_NO_DATA', ERROR, 'no messages on /scan_raw'),
        error(0x62, 'HOST_HOT', WARN, '91 C')))
    state.set_value('nav', nav.NavSnapshot(
        status=nav.FOLLOWING_PATH, path_id=3, reached_id=1, target_id=2,
        waypoints_remaining=3, distance_remaining_m=12.5, eta_s=float('inf'),
        recoveries=2, navigation_time_s=40.0))

    m = telemetry(robot)

    assert m.circe_error_code == 0x14
    assert m.diagnostics_level == up.DIAG_ERROR
    first = m.active_errors[0]
    assert (first.code, first.name, first.severity, first.source, first.message) == (
        0x14, 'LIDAR_RAW_NO_DATA', up.DIAG_ERROR, 'check', 'no messages on /scan_raw')
    assert m.active_errors[1].severity == up.DIAG_WARN
    assert (m.navigation_status, m.active_path_id, m.current_waypoint_id) == (
        up.NAVIGATION_FOLLOWING_PATH, 3, 1)
    p = m.nav_progress
    assert (p.target_waypoint_id, p.waypoints_remaining, p.recoveries) == (2, 3, 2)
    assert p.distance_remaining_m == 12.5 and p.navigation_time_s == 40.0
    assert p.eta_s == 0.0                                    # inf would break JSON readers


def test_message_survives_the_wire():
    robot, state, _, _ = healthy()
    state.set_battery(0, 0.5, 15.0, True)
    state.set_value('errors', (error(0x14, 'LIDAR_RAW_NO_DATA'),))
    sent = telemetry(robot)
    received = up.CirceBot2CirceSoft()
    received.ParseFromString(sent.SerializeToString())
    assert received == sent


def test_summary_is_one_line():
    robot, state, _, _ = healthy()
    state.set_battery(0, 0.5, 15.0, True)
    text = robot.summary()
    assert '\n' not in text and 'batt=50.0%' in text and 'nav=IDLE' in text


# ---- the robot decides about the cable --------------------------------------------------

def decide(**kw):
    args = dict(active=True, speed_mps=0.3, estop=False, cable_fresh=True, cable_left_m=50.0,
                was_on=False, reserve_m=1.0)
    args.update(kw)
    return want_cable(**args)


def test_cable_is_laid_only_while_driving():
    assert decide()
    assert not decide(active=False)                              # nothing to drive
    assert not decide(speed_mps=0.0)                             # armed, not moving yet
    assert decide(speed_mps=0.0, was_on=True)                    # short pause: stays on
    assert not decide(active=False, was_on=True)                 # mission over: off at once


@pytest.mark.parametrize('change', [
    dict(estop=True, was_on=True),
    dict(cable_fresh=False, was_on=True),                        # cannot tell how much is left
    dict(cable_left_m=1.0, was_on=True),                         # only the reserve is left
    dict(cable_left_m=0.2)])
def test_cable_stops_when_it_is_not_safe_or_not_there(change):
    assert not decide(**change)


def test_controller_says_off_first_then_on_change_and_refreshes_while_on():
    clock = Clock()
    c = CableController(reserve_m=1.0, refresh_s=1.0, clock=clock)
    idle = dict(active=False, speed_mps=0.0, estop=False, cable_fresh=True, cable_left_m=50.0)
    drive = dict(active=True, speed_mps=0.3, estop=False, cable_fresh=True, cable_left_m=50.0)
    assert c.update(**idle) == (True, False)                     # first: switch the spool off
    assert c.update(**idle) == (False, False)
    assert c.update(**drive) == (True, True)
    clock.t += 0.5
    assert c.update(**drive) == (False, True)
    clock.t += 0.6
    assert c.update(**drive) == (True, True)                     # refresh
    assert c.update(**idle) == (True, False)


def test_controller_stops_a_mission_that_reaches_the_reserve():
    c = CableController(reserve_m=2.0)
    assert c.reserve_reached(True, True, 2.0)
    assert not c.reserve_reached(True, True, 2.5)
    assert not c.reserve_reached(False, True, 0.0)               # not driving
    assert not c.reserve_reached(True, False, 0.0)               # no reading: do not guess


# ---- loaded waypoints, GPS "last known" ---------------------------------------------------

def test_loaded_path_is_in_telemetry():
    robot, state, _, _ = healthy()
    state.set_value('nav', nav.NavSnapshot(status=nav.READY, path_id=3, loaded_path_id=3, loaded_count=2))
    m = telemetry(robot)
    assert (m.navigation_status, m.loaded_path_id, m.loaded_waypoint_count) == (up.NAVIGATION_READY, 3, 2)


def test_gps_keeps_the_last_known_position_and_its_age():
    robot, state, _, clock = healthy(gps_enabled_default=True)
    g = telemetry(robot).gps_status
    assert not g.gps_ever_fixed and g.gps_fix_age_s == 0.0       # 0, 0 means nothing yet

    state.set_fix(36.1, -85.2, 301.0, True)
    g = telemetry(robot).gps_status
    assert g.gps_ever_fixed and g.gps_fix_valid and g.gps_fix_age_s == 0.0

    clock.t += 12.0
    state.set_pose(1.0, 2.0, 0.1, 0.0, 0.0, 0.0, 1.0, 'map')
    state.set_fix(float('nan'), float('nan'), float('nan'), False)   # fix lost
    g = telemetry(robot).gps_status
    assert g.gps_ever_fixed and not g.gps_fix_valid
    assert (g.latitude_deg, g.longitude_deg) == (36.1, -85.2)
    assert g.gps_fix_age_s == pytest.approx(12.0)
