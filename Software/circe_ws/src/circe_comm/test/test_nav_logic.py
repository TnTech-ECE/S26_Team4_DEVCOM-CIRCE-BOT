"""Mission: waypoints -> one cable_mission goal, without ROS."""

from circe_comm import nav
from circe_comm.nav import GOAL_ABORTED, GOAL_CANCELED, GOAL_SUCCEEDED, Mission
from circe_comm.pb import up
import pytest


class Clock:

    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


class FakeNav2:
    """Records what the mission asked cable_mission to do."""

    def __init__(self):
        self.sent = []          # (seq, [(x, y), ...])
        self.canceled = []      # seq
        self.cancel_all_calls = 0
        self.ready = True

    def send(self, seq, points):
        self.sent.append((seq, list(points)))

    def cancel(self, seq):
        self.canceled.append(seq)

    def cancel_all(self):
        self.cancel_all_calls += 1


def make(**args):
    nav2, clock = FakeNav2(), Clock()
    mission = Mission(nav2.send, nav2.cancel, nav2.cancel_all, lambda: nav2.ready,
                      clock=clock, **args)
    return mission, nav2, clock


def arrive(mission, nav2):
    """Nav2 accepts and completes the newest goal."""
    seq = nav2.sent[-1][0]
    mission.on_accepted(seq, True)
    mission.on_result(seq, GOAL_SUCCEEDED)


def test_status_numbers_match_the_proto():
    assert nav.IDLE == up.NAVIGATION_IDLE
    assert nav.FOLLOWING_PATH == up.NAVIGATION_FOLLOWING_PATH
    assert nav.MOVING_TO_WAYPOINT == up.NAVIGATION_MOVING_TO_WAYPOINT
    assert nav.DESTINATION_REACHED == up.NAVIGATION_DESTINATION_REACHED
    assert nav.STOPPED == up.NAVIGATION_STOPPED
    assert nav.FAILED == up.NAVIGATION_FAILED
    assert nav.READY == up.NAVIGATION_READY


def test_single_waypoint():
    mission, nav2, _ = make()
    assert mission.snapshot() == nav.IDLE_SNAPSHOT

    mission.start_single(7, 3.0, 4.0)
    mission.tick((0.0, 0.0))

    assert nav2.sent == [(nav2.sent[0][0], [(3.0, 4.0)])]
    snap = mission.snapshot()
    assert (snap.status, snap.path_id, snap.target_id, snap.waypoints_remaining) == (
        nav.MOVING_TO_WAYPOINT, 0, 7, 1)
    assert snap.reached_id == 0

    arrive(mission, nav2)

    snap = mission.snapshot()
    assert (snap.status, snap.reached_id, snap.target_id, snap.waypoints_remaining) == (
        nav.DESTINATION_REACHED, 7, 0, 0)
    mission.tick((3.0, 4.0))
    assert len(nav2.sent) == 1                      # nothing more to send


def test_path_is_one_goal_and_reports_the_ids_from_the_command_in_order():
    mission, nav2, _ = make()
    mission.start_path(5, [(10, 2.0, 0.0), (20, 2.0, 2.0), (30, 0.0, 2.0)])
    mission.tick((0.0, 0.0))
    assert len(nav2.sent) == 1
    seq, points = nav2.sent[0]
    assert points == [(2.0, 0.0), (2.0, 2.0), (0.0, 2.0)]
    mission.on_accepted(seq, True)
    snap = mission.snapshot()
    assert (snap.status, snap.path_id, snap.target_id, snap.waypoints_remaining) == (
        nav.FOLLOWING_PATH, 5, 10, 3)

    reached = []
    for left in (3, 2, 1):
        mission.on_feedback(seq, 1.0, 1.0, 0, poses_remaining=left)
        mission.tick((0.0, 0.0))
        reached.append(mission.snapshot().reached_id)
    assert reached == [0, 10, 20]
    assert mission.snapshot().target_id == 30
    assert mission.snapshot().waypoints_remaining == 1

    mission.on_result(seq, GOAL_SUCCEEDED)
    snap = mission.snapshot()
    assert (snap.status, snap.reached_id, snap.waypoints_remaining) == (
        nav.DESTINATION_REACHED, 30, 0)
    assert len(nav2.sent) == 1
    assert nav2.canceled == [] and nav2.cancel_all_calls == 0


def test_success_without_feedback_still_reaches_every_waypoint():
    mission, nav2, _ = make()
    mission.start_path(5, [(10, 2.0, 0.0), (20, 2.0, 2.0)])
    mission.tick((0.0, 0.0))
    arrive(mission, nav2)
    snap = mission.snapshot()
    assert (snap.status, snap.reached_id) == (nav.DESTINATION_REACHED, 20)


def test_far_waypoint_is_sent_whole_cable_mission_cuts_the_legs():
    mission, nav2, _ = make()
    mission.start_single(1, 25.0, 0.0)
    mission.tick((0.0, 0.0))
    assert nav2.sent[0][1] == [(25.0, 0.0)]
    mission.on_accepted(nav2.sent[0][0], True)
    for x in (4.0, 15.0, 24.9):
        mission.tick((x, 0.0))
    assert len(nav2.sent) == 1                      # no legs, no handoff here
    assert mission.snapshot().status == nav.MOVING_TO_WAYPOINT


def test_abort_fails_the_mission_and_drops_the_rest():
    mission, nav2, _ = make()
    mission.start_path(1, [(1, 2.0, 0.0), (2, 4.0, 0.0)])
    mission.tick((0.0, 0.0))
    seq = nav2.sent[0][0]
    mission.on_accepted(seq, True)
    mission.on_result(seq, GOAL_ABORTED,
                      'Nav2 ABORTED on the way to waypoint 1: Failed to make progress')

    snap = mission.snapshot()
    assert snap.status == nav.FAILED
    assert snap.failure_reason == 'Nav2 ABORTED on the way to waypoint 1: Failed to make progress'
    assert snap.waypoints_remaining == 0
    mission.tick((0.0, 0.0))
    assert len(nav2.sent) == 1


def test_stop_cancels_everything_and_ignores_the_late_result():
    mission, nav2, clock = make()
    mission.start_single(1, 5.0, 0.0)
    mission.tick((0.0, 0.0))
    seq = nav2.sent[0][0]
    mission.on_accepted(seq, True)

    mission.stop('operator')

    assert nav2.cancel_all_calls == 1
    snap = mission.snapshot()
    assert (snap.status, snap.failure_reason) == (nav.STOPPED, 'operator')
    mission.on_result(seq, GOAL_CANCELED)
    assert mission.snapshot().status == nav.STOPPED


def test_new_goal_waits_for_a_pending_cancel():
    mission, nav2, clock = make(stop_holdoff_s=0.5, cancel_timeout_s=3.0)
    mission.start_single(1, 5.0, 0.0)
    mission.tick((0.0, 0.0))
    seq = nav2.sent[0][0]
    mission.on_accepted(seq, True)
    mission.stop()

    mission.start_single(2, 1.0, 1.0)
    clock.t += 1.0                                  # past the hold-off, cancel unanswered
    mission.tick((0.0, 0.0))
    assert len(nav2.sent) == 1                      # a goal sent now would be canceled too

    mission.on_result(seq, GOAL_CANCELED)
    mission.tick((0.0, 0.0))
    assert len(nav2.sent) == 2 and nav2.sent[1][1] == [(1.0, 1.0)]
    assert mission.snapshot().status == nav.MOVING_TO_WAYPOINT


def test_cancel_that_never_answers_does_not_block_forever():
    mission, nav2, clock = make(cancel_timeout_s=3.0)
    mission.start_single(1, 5.0, 0.0)
    mission.tick((0.0, 0.0))
    mission.on_accepted(nav2.sent[0][0], True)
    mission.stop()
    mission.start_single(2, 1.0, 1.0)
    clock.t += 3.5
    mission.tick((0.0, 0.0))
    mission.tick((0.0, 0.0))
    assert len(nav2.sent) == 2


def test_stop_before_nav2_answered_cancels_on_acceptance():
    mission, nav2, _ = make()
    mission.start_single(1, 5.0, 0.0)
    mission.tick((0.0, 0.0))
    seq = nav2.sent[0][0]
    mission.stop()
    assert nav2.canceled == []
    mission.on_accepted(seq, True)
    assert nav2.canceled == [seq]


def test_new_command_preempts_without_a_cancel():
    mission, nav2, _ = make()
    mission.start_path(1, [(1, 5.0, 0.0), (2, 5.0, 5.0)])
    mission.tick((0.0, 0.0))
    old = nav2.sent[0][0]
    mission.on_accepted(old, True)

    mission.start_single(100, 2.0, 2.0)
    mission.tick((1.0, 0.0))

    assert nav2.canceled == [] and nav2.cancel_all_calls == 0
    assert nav2.sent[-1][1] == [(2.0, 2.0)]
    mission.on_result(old, GOAL_ABORTED)            # Nav2 dropping the old goal
    snap = mission.snapshot()
    assert (snap.status, snap.target_id, snap.path_id) == (nav.MOVING_TO_WAYPOINT, 100, 0)


def test_no_nav2_fails_after_the_timeout():
    mission, nav2, clock = make(server_timeout_s=5.0)
    nav2.ready = False
    mission.start_single(1, 5.0, 0.0)
    mission.tick((0.0, 0.0))
    clock.t += 4.0
    mission.tick((0.0, 0.0))
    assert mission.snapshot().status == nav.MOVING_TO_WAYPOINT
    clock.t += 2.0
    mission.tick((0.0, 0.0))
    assert mission.snapshot().status == nav.FAILED
    assert 'cable_mission is not running' in mission.snapshot().failure_reason
    assert nav2.sent == []


def test_no_position_fails_after_the_timeout():
    mission, nav2, clock = make(pose_timeout_s=5.0)
    mission.start_single(1, 5.0, 0.0)
    mission.tick(None)
    clock.t += 6.0
    mission.tick(None)
    assert mission.snapshot().status == nav.FAILED
    assert 'no robot position' in mission.snapshot().failure_reason


def test_failing_to_start_cancels_the_mission_it_replaced():
    mission, nav2, clock = make(pose_timeout_s=5.0)
    mission.start_single(1, 5.0, 0.0)
    mission.tick((0.0, 0.0))
    old = nav2.sent[0][0]
    mission.on_accepted(old, True)

    mission.start_single(2, 8.0, 0.0)       # replaces it, but the position is lost
    clock.t += 6.0
    mission.tick(None)
    mission.tick(None)

    assert mission.snapshot().status == nav.FAILED
    assert nav2.canceled == [old]           # the rover must not keep driving the old goal


def test_rejected_goal_fails():
    mission, nav2, _ = make()
    mission.start_single(4, 5.0, 0.0)
    mission.tick((0.0, 0.0))
    mission.on_accepted(nav2.sent[0][0], False, 'rejected')
    snap = mission.snapshot()
    assert snap.status == nav.FAILED
    assert snap.failure_reason == 'cable_mission did not take the goal for waypoint 4: rejected'


def test_goal_canceled_by_someone_else_is_stopped():
    mission, nav2, _ = make()
    mission.start_single(1, 5.0, 0.0)
    mission.tick((0.0, 0.0))
    seq = nav2.sent[0][0]
    mission.on_accepted(seq, True)
    mission.on_result(seq, GOAL_CANCELED)
    assert mission.snapshot().status == nav.STOPPED
    assert 'outside CirceSoft' in mission.snapshot().failure_reason


def test_empty_path_stops_here():
    mission, nav2, _ = make()
    mission.start_single(1, 5.0, 0.0)
    mission.tick((0.0, 0.0))
    seq = nav2.sent[0][0]
    mission.on_accepted(seq, True)
    mission.start_path(9, [])
    assert mission.snapshot().status == nav.DESTINATION_REACHED
    assert nav2.canceled == [seq]


def test_waypoint_without_a_position_is_refused():
    mission, nav2, _ = make()
    mission.start_path(1, [(1, 1.0, 0.0), (2, float('nan'), 0.0)])
    mission.tick((0.0, 0.0))
    assert mission.snapshot().status == nav.FAILED
    assert 'waypoint 2' in mission.snapshot().failure_reason
    assert nav2.sent == []


def test_progress_comes_from_cable_mission():
    mission, nav2, clock = make()
    mission.start_path(2, [(1, 10.0, 0.0), (2, 30.0, 0.0)])
    mission.tick((0.0, 0.0))
    seq = nav2.sent[0][0]
    mission.on_accepted(seq, True)
    clock.t += 4.0
    mission.tick((2.0, 0.0))

    # cable_mission's distance already covers every leg and waypoint still to come.
    mission.on_feedback(seq, distance_remaining=28.5, eta_s=57.0, recoveries=1, poses_remaining=2)
    snap = mission.snapshot()
    assert snap.distance_remaining_m == pytest.approx(28.5)
    assert snap.eta_s == pytest.approx(57.0)
    assert snap.recoveries == 1
    assert snap.navigation_time_s == pytest.approx(4.0)

    # Never less than the straight line to the target.
    mission.on_feedback(seq, distance_remaining=0.0, eta_s=0.0, recoveries=1, poses_remaining=2)
    assert mission.snapshot().distance_remaining_m == pytest.approx(8.0)
    assert mission.snapshot().eta_s == 0.0

    mission.on_feedback(seq, 1.0, 1.0, 9, poses_remaining=1)
    assert mission.snapshot().reached_id == 1
    mission.on_feedback(seq + 99, 1.0, 1.0, 50, poses_remaining=0)   # not our goal
    assert mission.snapshot().recoveries == 9
    assert mission.snapshot().reached_id == 1


def test_failure_text_from_cable_mission_is_kept():
    mission, nav2, _ = make()
    mission.start_single(3, 40.0, 0.0)
    mission.tick((0.0, 0.0))
    seq = nav2.sent[0][0]
    mission.on_accepted(seq, True)
    mission.on_result(seq, GOAL_ABORTED, 'cable reserve reached (0.9 m left)')
    snap = mission.snapshot()
    assert (snap.status, snap.failure_reason) == (nav.FAILED, 'cable reserve reached (0.9 m left)')

    mission.start_single(4, 1.0, 0.0)
    mission.tick((0.0, 0.0))
    seq = nav2.sent[-1][0]
    mission.on_accepted(seq, True)
    mission.on_result(seq, GOAL_ABORTED)
    assert mission.snapshot().failure_reason == 'cable_mission ABORTED on the way to waypoint 4'


# ---- load first, start later ------------------------------------------------------------

def test_loaded_waypoints_wait_for_start():
    mission, nav2, clock = make()
    assert mission.load_path(5, [(1, 2.0, 0.0), (2, 2.0, 2.0)]) == (True, '')
    snap = mission.snapshot()
    assert (snap.status, snap.loaded_path_id, snap.loaded_count) == (nav.READY, 5, 2)
    for _ in range(3):
        clock.t += 10.0
        mission.tick((0.0, 0.0))
    assert nav2.sent == []                              # nothing moves before start
    assert mission.snapshot().navigation_time_s == 0.0  # the clock starts at start

    assert mission.start(5) == (True, '')
    mission.tick((0.0, 0.0))
    snap = mission.snapshot()
    assert nav2.sent[0][1] == [(2.0, 0.0), (2.0, 2.0)]
    assert (snap.status, snap.path_id, snap.loaded_path_id, snap.loaded_count) == (nav.FOLLOWING_PATH, 5, 0, 0)


def test_loading_the_same_thing_again_changes_nothing():
    mission, _, _ = make()
    assert mission.load_single(7, 3.0, 4.0) == (True, '')
    assert mission.load_single(7, 3.0, 4.0) == (True, '')
    assert mission.snapshot().loaded_count == 1


def test_start_is_refused_without_a_load_or_with_the_wrong_path():
    mission, nav2, _ = make()
    assert mission.start() == (False, 'no waypoints loaded')
    mission.load_path(5, [(1, 1.0, 1.0)])
    assert mission.start(9) == (False, 'path 5 is loaded, not 9')
    assert mission.snapshot().status == nav.READY       # still waiting, still loaded
    assert mission.start(0)[0]                          # 0 = whatever is loaded
    mission.tick((0.0, 0.0))
    assert len(nav2.sent) == 1


def test_start_again_while_driving_is_harmless_but_a_new_load_is_refused():
    mission, nav2, _ = make()
    mission.load_path(5, [(1, 1.0, 1.0)])
    mission.start()
    mission.tick((0.0, 0.0))
    assert mission.start() == (True, '')
    ok, why = mission.load_path(6, [(1, 9.0, 9.0)])
    assert not ok and 'stop first' in why
    assert mission.snapshot().path_id == 5 and len(nav2.sent) == 1


def test_stop_forgets_the_loaded_path():
    mission, _, _ = make()
    mission.load_single(7, 3.0, 4.0)
    mission.stop('operator')
    assert mission.snapshot().loaded_count == 0
    assert mission.start() == (False, 'no waypoints loaded')


@pytest.mark.parametrize('waypoints', [[], [(1, float('nan'), 0.0)], [(1, 0.0, float('inf'))]])
def test_bad_loads_are_refused_and_keep_what_was_loaded(waypoints):
    mission, _, _ = make()
    mission.load_single(7, 3.0, 4.0)
    ok, _ = mission.load_path(2, waypoints)
    assert not ok
    assert mission.snapshot().loaded_path_id == 0 and mission.snapshot().loaded_count == 1
