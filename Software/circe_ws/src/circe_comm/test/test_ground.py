"""The CirceSoft ground station in ground/: typed commands and the dashboard."""

import importlib
import logging
from pathlib import Path
import re
import sys

from circe_comm.pb import down, up
import pytest

# The ground station is plain scripts in ground/, imported by name like the program does.
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'ground'))
ground = importlib.import_module('circesoft_comm')
keyboard = importlib.import_module('circesoft_keyboard')

ANSI = re.compile(r'\x1b\[[0-9;]*m')


@pytest.fixture(autouse=True)
def propagate_logs():
    """
    Let caplog see these loggers.

    ROS's launch_testing pytest plugin makes new loggers stop propagating; the real
    program never imports it.
    """
    loggers = [logging.getLogger(n) for n in ('circesoft_keyboard', 'circesoft_comm')]
    saved = [lg.propagate for lg in loggers]
    for lg in loggers:
        lg.propagate = True
    yield
    for lg, value in zip(loggers, saved):
        lg.propagate = value


def plain(text):
    return ANSI.sub('', text)


def typed(source, line):
    """Type one line; return the command message that would go out next."""
    source.on_operator_line(line)
    msg = down.CirceSoft2CirceBot()
    desc = source.next_command(msg)
    return desc, msg


# ---- typed commands ---------------------------------------------------------------

def test_goto_and_short_form():
    src = keyboard.create(None)
    desc, msg = typed(src, 'goto 2 -1.5 7')
    assert msg.WhichOneof('command') == 'next_position'
    w = msg.next_position
    assert (w.waypoint_id, w.x_m, w.y_m) == (7, 2.0, -1.5)
    assert desc == 'load waypoint 7 at (2.00, -1.50)'
    _, msg = typed(src, 'g 1 1')
    _, msg2 = typed(src, 'g 1 2')
    assert msg2.next_position.waypoint_id == msg.next_position.waypoint_id + 1   # new ids


def test_path_gets_ids_1_to_n():
    src = keyboard.create(None)
    _, msg = typed(src, 'path 2 0 2 2 0 2')
    p = msg.planned_path
    assert [(w.waypoint_id, w.x_m, w.y_m) for w in p.waypoints] == [
        (1, 2.0, 0.0), (2, 2.0, 2.0), (3, 0.0, 2.0)]
    assert p.destination_waypoint_id == 3
    _, msg2 = typed(src, 'p 1 1')
    assert msg2.planned_path.path_id == p.path_id + 1


class Clock:

    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def numbered(seq):
    """An empty downlink message with its sequence number, as the send loop makes it."""
    m = down.CirceSoft2CirceBot()
    m.sequence_number = seq
    return m


def robot_says(status=up.NAVIGATION_IDLE, loaded_id=0, count=0, command='', seq=0, accepted=True,
               reason=''):
    t = up.CirceBot2CirceSoft()
    t.navigation_status, t.loaded_path_id, t.loaded_waypoint_count = status, loaded_id, count
    if command:
        c = t.last_command
        c.command, c.command_sequence, c.accepted, c.reason = command, seq, accepted, reason
    return t


def test_between_commands_the_message_is_an_empty_heartbeat():
    src = keyboard.create(None)
    msg = numbered(5)
    assert src.next_command(msg) is None
    assert msg.WhichOneof('command') is None and msg.sequence_number == 5


def test_there_is_no_cable_command(caplog):
    src = keyboard.create(None)
    src.on_operator_line('cable on')
    assert 'lays cable by itself' in caplog.text
    assert src.next_command(down.CirceSoft2CirceBot()) is None


def test_goto_and_path_only_load_and_the_load_is_resent_until_confirmed():
    clock = Clock()
    src = keyboard.KeyboardCommandSource(clock)
    src.on_operator_line('path 2 0 2 2')
    first = numbered(10)
    desc = src.next_command(first)
    assert first.WhichOneof('command') == 'planned_path' and desc.startswith('load path')
    path_id = first.planned_path.path_id

    quiet = numbered(11)
    src.next_command(quiet)
    assert quiet.WhichOneof('command') is None                  # not again straight away
    clock.t += 0.6
    again = numbered(12)
    assert src.next_command(again) is None                      # re-sent without a log line
    assert again.WhichOneof('command') == 'planned_path' and again.planned_path.path_id == path_id

    src.on_telemetry(robot_says(up.NAVIGATION_READY, path_id, 2, 'planned_path', seq=12))
    clock.t += 0.6
    after = numbered(13)
    src.next_command(after)
    assert after.WhichOneof('command') is None                  # confirmed: no more re-sends


def test_start_is_refused_until_the_robot_holds_the_waypoints(caplog):
    src = keyboard.KeyboardCommandSource(Clock())
    src.on_operator_line('start')
    assert 'no telemetry' in caplog.text

    src.on_telemetry(robot_says(up.NAVIGATION_IDLE))
    src.on_operator_line('start')
    assert 'nothing is loaded on the robot (it is IDLE)' in caplog.text
    assert src.next_command(numbered(1)) is None

    src.on_operator_line('goto 3 4')
    src.next_command(numbered(2))
    src.on_operator_line('start')
    assert 'has not confirmed' in caplog.text                   # the load is still unconfirmed


def test_start_goes_out_once_the_load_is_confirmed():
    src = keyboard.KeyboardCommandSource(Clock())
    src.on_operator_line('path 2 0 2 2 0 2')
    first = numbered(20)
    src.next_command(first)
    path_id = first.planned_path.path_id
    src.on_telemetry(robot_says(up.NAVIGATION_READY, path_id, 3, 'planned_path', seq=20))

    desc, msg = typed(src, 'start')
    assert desc == 'START path %d' % path_id
    assert msg.WhichOneof('command') == 'start' and msg.start.path_id == path_id
    _, msg = typed(src, 'start 99')                             # an explicit id goes out as typed
    assert msg.start.path_id == 99


def test_single_waypoint_start_asks_for_whatever_is_loaded():
    src = keyboard.KeyboardCommandSource(Clock())
    src.on_operator_line('goto 3 4')
    src.next_command(numbered(5))
    src.on_telemetry(robot_says(up.NAVIGATION_READY, 0, 1, 'next_position', seq=5))
    _, msg = typed(src, 'start')
    assert msg.WhichOneof('command') == 'start' and msg.start.path_id == 0


def test_a_refusal_from_the_robot_is_shown_and_ends_the_resending(caplog):
    clock = Clock()
    src = keyboard.KeyboardCommandSource(clock)
    src.on_operator_line('goto 3 4')
    src.next_command(numbered(7))
    src.on_telemetry(robot_says(up.NAVIGATION_FOLLOWING_PATH, 0, 0, 'next_position', seq=7,
                                accepted=False, reason='already driving: stop first'))
    assert 'Robot refused the load: already driving' in caplog.text
    clock.t += 1.0
    after = numbered(8)
    src.next_command(after)
    assert after.WhichOneof('command') is None


def test_a_refused_start_is_shown(caplog):
    src = keyboard.KeyboardCommandSource(Clock())
    src.on_operator_line('goto 3 4')
    src.next_command(numbered(1))
    src.on_telemetry(robot_says(up.NAVIGATION_READY, 0, 1, 'next_position', seq=1))
    src.on_operator_line('start')
    src.next_command(numbered(9))
    src.on_telemetry(robot_says(up.NAVIGATION_READY, 0, 1, 'start', seq=9, accepted=False,
                                reason='e-stop is engaged'))
    assert 'Robot refused start: e-stop is engaged' in caplog.text


def test_a_load_that_is_never_confirmed_is_given_up(caplog):
    clock = Clock()
    src = keyboard.KeyboardCommandSource(clock)
    src.on_operator_line('goto 3 4')
    src.next_command(numbered(1))
    clock.t += keyboard.CONFIRM_S + 1
    src.on_telemetry(robot_says())
    assert 'did not confirm' in caplog.text


def test_stop_cancels_a_load_that_is_still_being_confirmed():
    src = keyboard.KeyboardCommandSource(Clock())
    src.on_operator_line('goto 3 4')
    src.on_operator_line('stop')
    msg = numbered(1)
    src.next_command(msg)
    assert msg.WhichOneof('command') == 'stop'
    later = numbered(2)
    src.next_command(later)
    assert later.WhichOneof('command') is None


def test_stop_jumps_the_queue():
    src = keyboard.create(None)
    src.on_operator_line('goto 1 1')
    src.on_operator_line('goto 2 2')
    desc, msg = typed(src, 'stop rover too close')
    assert msg.WhichOneof('command') == 'stop' and msg.stop.reason == 'rover too close'
    after = down.CirceSoft2CirceBot()
    assert src.next_command(after) is None          # the queued gotos were dropped
    assert after.WhichOneof('command') is None


def test_gps_reference():
    src = keyboard.create(None)
    _, msg = typed(src, 'gps 36.1 -85.2 300')
    g = msg.gps_position
    assert (g.latitude_deg, g.longitude_deg, g.altitude_m, g.valid) == (36.1, -85.2, 300.0, True)
    _, msg = typed(src, 'gps off')
    assert not msg.gps_position.valid


@pytest.mark.parametrize('line', [
    'goto 1', 'goto a b', 'goto 1 2 0', 'goto nan 1', 'path 1 2 3', 'path',
    'cable on', 'start now', 'start 1 2', 'gps 200 0', 'gps', 'fly 1 2'])
def test_bad_input_sends_nothing(line, caplog):
    src = keyboard.create(None)
    src.on_operator_line(line)
    msg = down.CirceSoft2CirceBot()
    assert src.next_command(msg) is None
    assert msg.WhichOneof('command') is None
    assert 'Not sent' in caplog.text


# ---- the prompt line ----------------------------------------------------------------

def feed(prompt, keys):
    lines = []
    for ch in keys:
        line = prompt.feed(ch)
        if line is not None:
            lines.append(line)
    return lines


def test_prompt_editing():
    prompt = ground.PromptLine()
    assert feed(prompt, 'goto 2 0\r') == ['goto 2 0']
    assert feed(prompt, 'stpo\x7f\x7fop\n') == ['stop']          # Backspace
    assert feed(prompt, 'junk\x15start\r') == ['start']     # Ctrl-U
    assert feed(prompt, 'junk\x1bgoto 1 1\r') == ['goto 1 1']     # Esc clears
    assert feed(prompt, 'go\x1b[A\x1b[Dto 3 3\r') == ['goto 3 3']  # Linux arrow keys ignored
    assert feed(prompt, 'go\xe0Hto 4 4\r') == ['goto 4 4']        # Windows arrow key ignored


def test_console_sends_to_the_live_connection_only(caplog):
    console = ground.Console(keyboard.HELP, dashboard=False)
    console.submit('goto 1 1')                                    # not connected
    assert 'Not connected' in caplog.text
    src = keyboard.create(None)
    console.source = src
    for ch in 'goto 5 6\r':
        console.on_key(ch)
    msg = down.CirceSoft2CirceBot()
    src.next_command(msg)
    assert (msg.next_position.x_m, msg.next_position.y_m) == (5.0, 6.0)


# ---- the dashboard --------------------------------------------------------------------

class Stats(ground.Stats):

    def __init__(self, msg):
        super().__init__()
        self.last = msg


def full_message():
    m = up.CirceBot2CirceSoft()
    m.current_position.x_m, m.current_position.y_m = 3.25, -1.5
    m.current_velocity.vx_mps, m.current_velocity.vy_mps = 0.3, 0.4
    m.battery_valid, m.battery_percent, m.battery_voltage_v = True, 64.0, 15.5
    m.cable_valid, m.cable_remaining_m = True, 41.5
    m.navigation_status = up.NAVIGATION_FOLLOWING_PATH
    m.active_path_id, m.current_waypoint_id = 3, 1
    p = m.nav_progress
    p.target_waypoint_id, p.waypoints_remaining = 2, 2
    p.distance_remaining_m, p.eta_s, p.navigation_time_s, p.recoveries = 12.5, 75.0, 40.0, 1
    m.diagnostics_level = up.DIAG_ERROR
    errors = ((0x14, 'LIDAR_RAW_NO_DATA', up.DIAG_ERROR), (0x62, 'HOST_HOT', up.DIAG_WARN),
              (0x90, 'CABLE_LOW', up.DIAG_WARN), (0x23, 'CAMERA_RATE_LOW', up.DIAG_WARN),
              (0x31, 'MOTOR_RATE_LOW', up.DIAG_WARN))
    for code, name, sev in errors:
        e = m.active_errors.add()
        e.code, e.name, e.severity, e.source, e.message = code, name, sev, 'check', 'x' * 120
    m.error_code = up.ERROR_UNKNOWN
    m.error_message = '[0x14] LIDAR_RAW_NO_DATA: ' + 'y' * 100
    m.estop_active = True
    return m


def render(msg, console=None):
    events = ['12:00:00 TX [goto (2.00, 0.00) as waypoint 101]']
    lines = ground.render_dashboard(Stats(msg), events, 10.0, None, console)
    return [plain(line) for line in lines]


def test_dashboard_shows_the_new_data():
    text = '\n'.join(render(full_message()))
    assert '64.0%  15.5 V' in text
    assert '41.5 m left' in text
    assert 'SPEED 0.50 m/s' in text
    assert 'next wp 2' in text and '(2 to go)' in text
    assert '12.5 m left' in text and 'ETA 1:15' in text and 'recoveries 1' in text
    assert 'E-STOP    ● ENGAGED' in text
    assert 'HEALTH    ● ERROR  5 active' in text
    assert '[0x14] LIDAR_RAW_NO_DATA' in text
    assert '... and 1 more' in text                        # only 4 listed
    assert 'GPS       ● OFF' in text                        # switched off for this run


def test_no_reading_is_shown_as_no_data_not_zero():
    m = full_message()
    m.battery_valid = m.cable_valid = False
    text = '\n'.join(render(m))
    assert 'BATTERY   no data' in text and 'CABLE     no data' in text


def test_failure_reason_is_shown():
    m = full_message()
    m.navigation_status = up.NAVIGATION_FAILED
    m.nav_progress.failure_reason = 'Nav2 ABORTED on the way to waypoint 2: planner NO_VALID_PATH'
    assert any(line.startswith(' REASON    Nav2 ABORTED') for line in render(m))


def test_lines_fit_and_the_prompt_is_last():
    console = ground.Console(keyboard.HELP, dashboard=True)
    console.prompt.text = 'goto 2 0'
    lines = render(full_message(), console)
    assert max(len(line) for line in lines) <= ground.WIDTH
    assert lines[-1] == ' > goto 2 0'
    assert lines[-2].startswith(' COMMANDS  goto X Y')


def test_dashboard_before_any_telemetry():
    lines = render(None)
    assert any('Waiting for telemetry' in line for line in lines)


def test_dashboard_shows_loaded_waypoints_and_how_to_start():
    m = full_message()
    m.navigation_status = up.NAVIGATION_READY
    m.loaded_path_id, m.loaded_waypoint_count = 4, 3
    text = '\n'.join(render(m))
    assert 'NAV       READY' in text
    assert 'LOADED    path 4, 3 waypoint(s)  -  type start to go' in text


def test_dashboard_shows_why_a_command_was_refused():
    m = full_message()
    c = m.last_command
    c.command, c.accepted, c.reason = 'start', False, 'e-stop is engaged'
    assert any(line.startswith(' LAST CMD  start REFUSED: e-stop is engaged') for line in render(m))
    c.command, c.accepted, c.reason = 'planned_path', True, ''
    assert any(line.startswith(' LAST CMD  planned_path accepted') for line in render(m))


def test_dashboard_shows_the_last_known_gps_position_when_the_fix_is_lost():
    m = full_message()
    g = m.gps_status
    g.gps_enabled, g.gps_fix_valid, g.gps_ever_fixed, g.gps_fix_age_s = True, False, True, 75.0
    g.latitude_deg, g.longitude_deg = 36.1, -85.2
    text = '\n'.join(render(m))
    assert 'NO FIX' in text and 'last known 36.10000, -85.20000 (1:15 ago)' in text


def test_link_lines_show_loss_and_latency_against_the_spec():
    m = full_message()
    m.downlink_received, m.downlink_missing = 90, 10
    st = Stats(m)
    st.total_rx, st.total_missing = 99, 1
    for rtt in [4.0] * 98 + [30.0, 40.0]:
        st.lat_sum += rtt
        st.lat_n += 1
        st.total_lat_sum += rtt
        st.total_lat_n += 1
        st.rtt_window.append(rtt)
        st.rtt_max = max(st.rtt_max, rtt)
    text = '\n'.join(plain(line) for line in ground.render_dashboard(st, [], 10.0))
    assert 'uplink missing 1 (1.00%)' in text and '>=1%' in text
    assert 'downlink rx 90  missing 10 (10.00%)' in text
    assert 'RTT p99 30.0 ms  max 40.0 ms' in text


def test_percentile():
    assert ground.percentile([], 99) is None
    assert ground.percentile([5.0], 99) == 5.0
    assert ground.percentile(list(range(1, 101)), 99) == 99
    assert ground.percentile(list(range(1, 101)), 50) == 50


# ---- what the web front end reads ---------------------------------------------------------

def test_current_values_follow_what_the_robot_does_not_what_was_sent():
    storage = importlib.import_module('circesoft_storage')
    m = up.CirceBot2CirceSoft()
    m.cable_dispense_status = up.CABLE_DISPENSING
    m.navigation_status = up.NAVIGATION_READY
    m.loaded_path_id, m.loaded_waypoint_count = 4, 3
    m.gps_status.gps_ever_fixed = True
    m.gps_status.latitude_deg = 36.1
    values = storage.to_current_values(m)
    assert values['cableDispenseStatus'] and values['cableDispenseCommand']
    assert values['ReadyToStart'] and values['NavigationStatus'] == 'READY'
    assert (values['LoadedPathId'], values['LoadedWaypointCount']) == (4, 3)
    assert values['GpsEverFixed'] and values['GpsLatitude'] == 36.1
    assert values['X_ECI'] == 0.0 and 'SequenceNum' in values                 # the old keys stay


def test_message_rate_to_the_robot_defaults_to_twice_the_spec_minimum():
    # circesoft_comm.py builds its argument parser under __main__, so read the default from the source
    text = Path(ground.__file__).read_text()
    assert 'default=20.0, help="message rate to the robot (spec: >=10)"' in text


def test_ctrl_c_typed_at_the_prompt_quits_instead_of_being_swallowed():
    # On Windows the keyboard reader receives Ctrl-C as the character \x03, not as a signal.
    quits = []
    console = ground.Console('help', dashboard=False)
    console.on_quit = lambda: quits.append(True)
    console.prompt.text = 'goto 1'
    console.on_key('\x03')
    assert quits == [True] and console.prompt.text == 'goto 1'


# ---- 2026-11-21: start short form, link watchdog, link stats file ------------------------

def test_start_short_form_is_go():
    src = keyboard.KeyboardCommandSource(Clock())
    src.on_operator_line('goto 3 4')
    src.next_command(numbered(5))
    src.on_telemetry(robot_says(up.NAVIGATION_READY, 0, 1, 'next_position', seq=5))
    _, msg = typed(src, 'go')
    assert msg.WhichOneof('command') == 'start'
    _, msg = typed(src, 's')
    assert msg.WhichOneof('command') == 'stop'


def test_dashboard_says_disconnected_when_the_robot_goes_quiet():
    import time
    st = Stats(full_message())
    st.last_rx = time.monotonic()
    header = plain(ground.render_dashboard(st, [], 10.0, None, None)[0])
    assert 'CONNECTED' in header and 'DISCONNECTED' not in header
    st.last_rx = time.monotonic() - 5.0          # e.g. the Ethernet cable was pulled
    header = plain(ground.render_dashboard(st, [], 10.0, None, None)[0])
    assert 'DISCONNECTED 5s' in header


def test_watchdog_drops_a_quiet_link():
    import asyncio
    import time
    st = Stats(None)
    st.last_rx = time.monotonic() - 10.0
    with pytest.raises(ConnectionError, match='Connection lost: nothing from CirceBot'):
        asyncio.run(ground.watchdog_loop(st, 3.0))


def _telemetry(dl_rx, dl_missing):
    m = up.CirceBot2CirceSoft()
    m.downlink_received, m.downlink_missing = dl_rx, dl_missing
    return m


def _connected(dl_first):
    import time
    st = Stats(None)
    st.dl_first = dl_first
    st.last_rx = time.monotonic()
    return st


def test_link_stats_count_downlink_per_interval_across_reconnects():
    # CirceBot's downlink counters run from robot start-up, across reconnects. A row must only
    # count what arrived during its own interval, including the first row after a reconnect.
    holder = {'st': None}
    log = ground.IntervalLogger('unused.csv', 60.0, holder, 20.0)
    col = {name: i for i, name in enumerate(log.COLUMNS)}

    def row():
        r = log._row()
        return r[col['link_up']], r[col['downlink_rx']], r[col['downlink_missing']]

    st = _connected((500, 2))                     # robot already had 500 commands from earlier
    holder['st'] = st
    assert row()[1:] == (0, 0)                    # connected, no telemetry yet
    st.last, st.total_rx = _telemetry(520, 2), 20
    assert row() == (1, 20, 0)
    st.last, st.total_rx = _telemetry(560, 3), 60
    assert row() == (1, 40, 1)

    holder['st'] = None                           # cable pulled
    assert row() == (0, 0, 0)

    st = _connected((600, 3))                     # reconnected; counters kept counting
    st.last, st.total_rx = _telemetry(623, 3), 23
    holder['st'] = st
    assert row() == (1, 23, 0)                    # not 623 (robot total) or 63 (since last row)
