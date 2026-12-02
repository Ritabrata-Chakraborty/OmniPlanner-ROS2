"""Path tracker core: joining, corner speed, closed-loop tracking and obstacle braking."""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/omniplanner_cmu/scripts"))

import path_tracking as Track  # noqa: E402


def line(a, b, step=0.5):
    a, b = np.asarray(a, float), np.asarray(b, float)
    n = int(np.ceil(np.linalg.norm(b - a) / step)) + 1
    return a + np.linspace(0, 1, n)[:, None] * (b - a)


def heading(points):
    d = np.diff(points, axis=0)
    yaw = np.arctan2(d[:, 1], d[:, 0])
    return np.r_[yaw, yaw[-1]]


def fly(tracker, p, seconds, tau=0.35, events=()):
    """First-order velocity response (time constant tau) at 50 Hz; returns the trace."""
    v, yaw, trace = np.zeros(3), 0.0, []
    events = list(events)
    for k in range(int(seconds * 50)):
        if events and k >= events[0][0] * 50:
            _, points = events.pop(0)
            tracker.on_path(points, heading(points), p)
        cmd, rate = tracker.command(p, yaw)
        v += (cmd - v) * 0.02 / tau
        p = p + v * 0.02
        yaw += rate * 0.02
        trace.append(p)
    return np.array(trace)


def deviation(trace, points):
    dense = np.concatenate([line(a, b, 0.02) for a, b in zip(points, points[1:])])
    return np.array([np.linalg.norm(dense - p, axis=1).min() for p in trace])


def test_corner_is_not_cut_and_goal_is_reached():
    points = np.concatenate([line([0, 0, 1.5], [5, 0, 1.5]), line([5, 0.5, 1.5], [5, 5, 1.5])])
    tracker = Track.PathTracker(Track.Limits())
    assert tracker.on_path(points, heading(points), points[0]) == "new"
    trace = fly(tracker, points[0].copy(), 20)
    assert deviation(trace, points).max() < 0.25
    assert np.linalg.norm(trace[-1] - points[-1]) < 0.1


def test_new_path_is_joined_not_jumped_to():
    first = line([0, 0, 1.5], [5, 0, 1.5])
    second = line([5, 0, 1.5], [5, 5, 1.5])
    tracker = Track.PathTracker(Track.Limits())
    tracker.on_path(first, heading(first), first[0])
    trace = fly(tracker, first[0].copy(), 20, events=[(2.6, second)])
    assert deviation(trace, np.concatenate([first, second[1:]])).max() < 0.25
    assert np.linalg.norm(trace[-1] - second[-1]) < 0.1


def test_moving_target_is_ignored_and_other_single_pose_is_a_goal():
    points = line([0, 0, 1.5], [5, 0, 1.5])
    tracker = Track.PathTracker(Track.Limits())
    tracker.on_path(points, heading(points), points[0])
    assert tracker.on_path(points[6:7], np.zeros(1), points[0]) == "target"
    assert tracker.on_path(np.array([[0.0, 3.0, 1.5]]), np.zeros(1), points[0]) == "new"
    trace = fly(tracker, points[0].copy(), 10)
    assert np.linalg.norm(trace[-1] - [0, 3, 1.5]) < 0.1


def test_steep_descent_does_not_overshoot():
    points = np.concatenate([line([0, 0, 2.0], [1, 0, 0.5]), line([1.5, 0, 0.5], [4, 0, 0.5])])
    tracker = Track.PathTracker(Track.Limits())
    tracker.on_path(points, heading(points), points[0])
    trace = fly(tracker, points[0].copy(), 15)
    assert trace[:, 2].min() > 0.35


def test_hover_on_one_pose():
    tracker = Track.PathTracker(Track.Limits())
    p = np.array([1.0, 1.0, 1.0])
    tracker.on_path(p[None], np.zeros(1), p)
    trace = fly(tracker, p + 0.3, 10)
    assert np.linalg.norm(trace[-1] - p) < 0.05


def test_guard_brakes_ahead_but_not_beside():
    lim = Track.Limits()
    v = np.array([1.5, 0.0, 0.0])
    assert Track.guard(v, np.empty((0, 3)), lim)[1] is False
    assert Track.guard(v, np.array([[0.0, 0.4, 0.0]]), lim)[1] is False
    slowed, limited = Track.guard(v, np.array([[0.8, 0.0, 0.0]]), lim)
    assert limited and 0.0 < slowed[0] < 1.1
    assert abs(Track.guard(v, np.array([[0.32, 0.0, 0.0]]), lim)[0][0]) < 1e-6
    down, limited = Track.guard(np.array([1.0, 0.0, -0.5]), np.array([[0.0, 0.0, -0.4]]), lim)
    assert limited and 0.0 <= down[2] < 0.1 and down[0] > 0.9


def test_guard_never_blocks_leaving_an_obstacle():
    lim = Track.Limits()
    grid = np.linspace(-2, 2, 41)
    ceiling = np.array([[x, y, 0.2] for x in grid for y in grid])
    away = Track.guard(np.array([0.5, 0.0, -0.5]), ceiling, lim)[0]
    assert away[2] < -0.3 and away[0] > 0.2
    along = Track.guard(np.array([1.0, 0.0, 0.3]), ceiling, lim)[0]
    assert along[0] > 0.2 and along[2] < 0.0
    wall = np.array([[x, 0.4, z] for x in grid for z in grid])
    assert np.allclose(Track.guard(np.array([1.5, 0.0, 0.0]), wall, lim)[0], [1.5, 0.0, 0.0])


def test_turn_in_place_and_missed_waypoint_at_the_end():
    points = line([0, 0, 1.5], [3, 0, 1.5])
    tracker = Track.PathTracker(Track.Limits())
    tracker.on_path(points, heading(points), points[0])
    p = fly(tracker, points[0].copy(), 10)[-1]
    assert tracker.on_path(points[-1:], np.zeros(1), p) == "target"
    tracker.on_path(points[-1:], np.array([1.5]), p)
    assert tracker.command(p, 0.0)[1] > 0.5
    tracker = Track.PathTracker(Track.Limits())
    tracker.on_path(points, heading(points), points[0])
    p = fly(tracker, points[0].copy(), 10)[-1]
    assert tracker.on_path(points[2:3], np.zeros(1), p) == "new"
    assert np.linalg.norm(fly(tracker, p, 8)[-1] - points[2]) < 0.1


def test_ground_seen_only_at_45_degrees_still_stops_the_descent():
    ring = np.array([[0.5 * np.cos(a), 0.5 * np.sin(a), -0.45] for a in np.linspace(0, 6, 30)])
    down = Track.guard(np.array([0.5, 0.0, -0.8]), ring, Track.Limits())[0]
    assert abs(down[2]) < 0.1


def test_wall_below_and_beside_does_not_stop_sideways_motion():
    wall = np.array([[x, 0.4, z] for x in np.linspace(-2, 2, 41) for z in np.linspace(-1.2, 0, 13)])
    v = Track.guard(np.array([1.0, 0.0, 0.0]), wall, Track.Limits())[0]
    assert np.allclose(v, [1.0, 0.0, 0.0])


def test_config_names_are_tracker_limits():
    import config as Config

    names = {f for f in Track.Limits.__dataclass_fields__}
    assert set(Config.FOLLOWER) <= names


def test_guard_allows_for_delay_and_climbs_back():
    lim = Track.Limits()
    floor = np.array([[x, y, 0.0] for x in np.linspace(-1, 1, 21) for y in np.linspace(-1, 1, 21)])
    floor = floor[np.hypot(floor[:, 0], floor[:, 1]) > 0.1]
    z, vz, queue = 2.0, 0.0, [np.array([0.0, 0.0, -1.0])] * 8  # 0.16 s old commands
    for _ in range(400):
        seen = floor - [0.0, 0.0, z]
        seen = seen[-seen[:, 2] <= np.hypot(seen[:, 0], seen[:, 1]) + 1e-9]  # 45 deg
        queue.append(Track.guard(np.array([0.0, 0.0, -1.0]), seen, lim)[0])
        vz += (queue.pop(0)[2] - vz) * 0.02 / 0.35
        z += vz * 0.02
        assert z > 0.38
    low = floor - [0.0, 0.0, 0.25]
    low = low[-low[:, 2] <= np.hypot(low[:, 0], low[:, 1])]
    assert Track.guard(np.array([0.0, 0.0, -0.5]), low, lim)[0][2] > 0.1


def test_four_quarter_turns_sent_as_centimetre_paths():
    tracker = Track.PathTracker(Track.Limits())
    p, yaw, v, rng = np.array([8.0, 0.0, 0.6]), 0.0, np.zeros(3), np.random.default_rng(0)
    for k in range(1, 5):
        goal = float(Track.wrap(k * np.pi / 2))
        tracker.on_path(np.array([p, [8.0, 0.0, 0.6]]), np.array([yaw, goal]), p)
        for _ in range(200):
            velocity, rate = tracker.command(p, yaw)
            v += (velocity - v) * 0.02 / 0.35
            p = p + v * 0.02 + rng.normal(0, 0.001, 3)
            yaw += rate * 0.02
        assert abs(Track.wrap(yaw - goal)) < 0.1
