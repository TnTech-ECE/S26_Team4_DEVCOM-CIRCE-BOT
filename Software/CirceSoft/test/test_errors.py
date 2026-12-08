"""Diagnostics statuses -> active CIRCE error codes."""

from circe_comm.errors import ERROR, ErrorTracker, OK, WARN


class Clock:

    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def report(tracker, name, level, code, message='', error_name=None):
    values = {'Error code': f'0x{code:02X}'}
    if error_name:
        values['Error name'] = error_name
    tracker.update(f'circe_health_monitor: {name}', level, message, values)


def test_warn_and_error_are_active_ok_is_not():
    tracker = ErrorTracker(clock=Clock())
    report(tracker, 'Lidar raw scan', ERROR, 0x14, '[0x14] no messages on /scan_raw',
           'LIDAR_RAW_NO_DATA')
    report(tracker, 'Camera', OK, 0x22, 'stable')
    report(tracker, 'Host temperature', WARN, 0x62, '[0x62] 91 C', 'HOST_HOT')

    active = tracker.active()

    assert [(e.code, e.name, e.severity) for e in active] == [
        (0x14, 'LIDAR_RAW_NO_DATA', ERROR), (0x62, 'HOST_HOT', WARN)]
    assert active[0].source == 'Lidar raw scan'            # node prefix removed
    assert active[0].message == 'no messages on /scan_raw'  # code prefix removed


def test_status_that_recovers_is_removed():
    tracker = ErrorTracker(clock=Clock())
    report(tracker, 'Lidar raw scan', ERROR, 0x14)
    report(tracker, 'Lidar raw scan', OK, 0x12)
    assert tracker.active() == ()
    report(tracker, 'Lidar raw scan', ERROR, 0x14)
    report(tracker, 'Lidar raw scan', OK, 0x00)
    assert tracker.active() == ()


def test_statuses_without_a_code_are_ignored():
    tracker = ErrorTracker(clock=Clock())
    tracker.update('ekf_filter_node: odometry/filtered', ERROR, 'No events recorded', {})
    tracker.update('other', ERROR, 'bad code', {'Error code': 'zz'})
    assert tracker.active() == ()


def test_level_arrives_as_a_byte_from_rclpy():
    tracker = ErrorTracker(clock=Clock())
    report(tracker, 'Lidar raw scan', b'\x02', 0x14)
    assert tracker.active()[0].severity == ERROR


def test_silent_check_expires():
    clock = Clock()
    tracker = ErrorTracker(timeout_s=5.0, clock=clock)
    report(tracker, 'Lidar raw scan', ERROR, 0x14)
    clock.t += 4.0
    assert len(tracker.active()) == 1
    clock.t += 2.0
    assert tracker.active() == ()


def test_worst_first_then_newest():
    clock = Clock()
    tracker = ErrorTracker(clock=clock)
    report(tracker, 'Host temperature', WARN, 0x62)
    clock.t += 1.0
    report(tracker, 'Odometry', ERROR, 0x43)
    clock.t += 1.0
    report(tracker, 'Lidar raw scan', ERROR, 0x14)
    clock.t += 1.0
    report(tracker, 'Odometry', ERROR, 0x43)        # same code again: not newer
    assert [e.code for e in tracker.active()] == [0x14, 0x43, 0x62]


def test_gps_codes_hidden_when_gps_is_off():
    tracker = ErrorTracker(clock=Clock())
    report(tracker, 'Teensy GPS', ERROR, 0xB0)
    report(tracker, 'Teensy cable', WARN, 0x90)
    assert [e.code for e in tracker.active(gps_enabled=False)] == [0x90]
    assert [e.code for e in tracker.active(gps_enabled=True)] == [0xB0, 0x90]


def test_name_comes_from_the_registry_when_the_status_has_none():
    tracker = ErrorTracker(clock=Clock())
    report(tracker, 'Teensy link', ERROR, 0x70)
    report(tracker, 'Mystery', ERROR, 0xFE)
    names = {e.code: e.name for e in tracker.active()}
    assert names[0x70] == 'TEENSY_DISCONNECTED'
    assert names[0xFE] == 'UNKNOWN_0xFE'
