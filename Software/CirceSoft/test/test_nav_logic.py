"""Mission: waypoints -> Nav2 goals, without ROS."""

from circe_comm import nav
from circe_comm.nav import GOAL_ABORTED, GOAL_CANCELED, GOAL_SUCCEEDED, Mission, split
from circe_comm.pb import up
import pytest


class Clock:

    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


class FakeNav2:
    """Records what the mission asked Nav2 to do."""

    def __init__(self):
        self.sent = []          # (seq, x, y)
        self.canceled = []      # seq
        self.cancel_all_calls = 0
        self.ready = True

    def send(self, seq, x, y):
        self.sent.append((seq, x, y))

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


def test_split_keeps_every_leg_within_the_limit():
    assert split(0, 0, 4, 3, 10.0) == [(4, 3)]
    legs = split(0, 0, 25, 0, 10.0)
    assert legs == pytest.approx([(25 / 3, 0), (50 / 3, 0), (25, 0)])
    assert split(2, 2, 2, 2, 10.0) == [(2, 2)]      # already there: still one goal


def test_single_waypoint():
    mission, nav2, _ = make()
    assert mission.snapshot() == nav.IDLE_SNAPSHOT

    mission.start_single(7, 3.0, 4.0)
    mission.tick((0.0, 0.0))

    assert nav2.sent == [(nav2.sent[0][0], 3.0, 4.0)]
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


def test_path_reports_the_ids_from_the_command_in_order():
    mission, nav2, _ = make()
    mission.start_path(5, [(10, 2.0, 0.0), (20, 2.0, 2.0), (30, 0.0, 2.0)])
    reached = []
    here = (0.0, 0.0)
    for _ in range(3):
        mission.tick(here)
        assert mission.snapshot().status == nav.FOLLOWING_PATH
        assert mission.snapshot().path_id == 5
        here = nav2.sent[-1][1:]
        # Next to the waypoint is not "reached": only Nav2's result counts.
        mission.on_accepted(nav2.sent[-1][0], True)
        mission.tick(here)
        assert mission.snapshot().reached_id == (reached[-1] if reached else 0)
        mission.on_result(nav2.sent[-1][0], GOAL_SUCCEEDED)
        reached.append(mission.snapshot().reached_id)

    assert reached == [10, 20, 30]
    assert [goal[1:] for goal in nav2.sent] == [(2.0, 0.0), (2.0, 2.0), (0.0, 2.0)]
    assert mission.snapshot().status == nav.DESTINATION_REACHED
    assert nav2.canceled == [] and nav2.cancel_all_calls == 0


def test_far_waypoint_is_driven_in_legs_with_early_handoff():
    mission, nav2, _ = make(leg_max=10.0, handoff=3.0)
    mission.start_single(1, 25.0, 0.0)
    mission.tick((0.0, 0.0))
    first = nav2.sent[0]
    assert first[1:] == pytest.approx((25 / 3, 0.0))
    mission.on_accepted(first[0], True)

    mission.tick((4.0, 0.0))                        # more than 3 m from the leg end
    assert len(nav2.sent) == 1
    mission.tick((6.0, 0.0))                        # within 3 m: next leg goes out now
    assert len(nav2.sent) == 2
    assert nav2.canceled == []                      # Nav2 preempts; we never cancel
    mission.on_result(first[0], GOAL_ABORTED)       # the preempted leg: not a failure
    assert mission.snapshot().status == nav.MOVING_TO_WAYPOINT

    mission.on_accepted(nav2.sent[1][0], True)
    mission.tick((15.0, 0.0))
    assert len(nav2.sent) == 3 and nav2.sent[2][1:] == pytest.approx((25.0, 0.0))
    mission.on_accepted(nav2.sent[2][0], True)
    mission.tick((24.9, 0.0))                       # last leg: no handoff, wait for Nav2
    assert mission.snapshot().status == nav.MOVING_TO_WAYPOINT
    assert mission.snapshot().reached_id == 0
    mission.on_result(nav2.sent[2][0], GOAL_SUCCEEDED)
    assert mission.snapshot().status == nav.DESTINATION_REACHED
    assert mission.snapshot().reached_id == 1


def test_abort_fails_the_mission_and_drops_the_rest():
    mission, nav2, _ = make()
    mission.start_path(1, [(1, 2.0, 0.0), (2, 4.0, 0.0)])
    mission.tick((0.0, 0.0))
    seq = nav2.sent[0][0]
    mission.on_accepted(seq, True)
    mission.on_result(seq, GOAL_ABORTED, 'Failed to make progress')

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
    assert len(nav2.sent) == 2 and nav2.sent[1][1:] == (1.0, 1.0)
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
    assert nav2.sent[-1][1:] == (2.0, 2.0)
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
    assert 'Nav2 is not running' in mission.snapshot().failure_reason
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
    assert snap.failure_reason == 'Nav2 did not take the goal for waypoint 4: rejected'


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


def test_progress_counts_the_legs_still_to_come():
    mission, nav2, clock = make(leg_max=10.0, handoff=3.0)
    mission.start_single(1, 30.0, 0.0)              # three 10 m legs
    mission.tick((0.0, 0.0))
    seq = nav2.sent[0][0]
    mission.on_accepted(seq, True)
    clock.t += 4.0
    mission.tick((2.0, 0.0))

    mission.on_feedback(seq, distance_remaining=8.5, eta_s=17.0, recoveries=1)

    snap = mission.snapshot()
    assert snap.distance_remaining_m == pytest.approx(28.5)
    assert snap.eta_s == pytest.approx(57.0)        # same speed over the whole distance
    assert snap.recoveries == 1
    assert snap.navigation_time_s == pytest.approx(4.0)

    # Nav2 says 0 until it has planned: fall back to the straight line.
    mission.on_feedback(seq, distance_remaining=0.0, eta_s=0.0, recoveries=1)
    assert mission.snapshot().distance_remaining_m == pytest.approx(28.0)
    assert mission.snapshot().eta_s == 0.0

    # Recoveries add up across legs.
    mission.tick((8.0, 0.0))                        # handoff to leg 2
    second = nav2.sent[1][0]
    mission.on_accepted(second, True)
    mission.on_feedback(second, distance_remaining=12.0, eta_s=0.0, recoveries=2)
    assert mission.snapshot().recoveries == 3
    assert mission.snapshot().distance_remaining_m == pytest.approx(22.0)

    mission.on_feedback(seq, distance_remaining=1.0, eta_s=1.0, recoveries=9)   # stale goal
    assert mission.snapshot().recoveries == 3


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
    assert nav2.sent[0][1:] == (2.0, 0.0)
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
