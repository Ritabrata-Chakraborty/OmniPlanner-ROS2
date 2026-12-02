"""Pure helpers of the executor (needs the ROS 2 Python packages; skipped without them)."""

import math

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("planner_msgs")

from omniplanner_spine import executor as Exe  # noqa: E402


def test_thin_path_keeps_spacing_and_last_point():
    path = [(x * 0.5, 0.0, 1.5) for x in range(21)]  # 0..10 m every 0.5 m
    thin = Exe.thin_path(path, 2.0)
    assert thin[-1] == path[-1]
    gaps = [math.dist(a[:2], b[:2]) for a, b in zip(thin, thin[1:])]
    assert all(g >= 1.0 for g in gaps)
    assert len(thin) <= 6
    assert Exe.thin_path([]) == []
    assert Exe.thin_path([(1.0, 2.0, 3.0)]) == [(1.0, 2.0, 3.0)]


def test_yaw_quaternion_round_trip_and_wrap():
    class Q:
        pass

    for yaw in (-3.0, -0.5, 0.0, 1.2, 3.1):
        q = Q()
        q.x, q.y, q.z, q.w = Exe.quaternion_of_yaw(yaw)
        assert Exe.yaw_of_quaternion(q) == pytest.approx(yaw)

    assert Exe.wrap_angle(3 * math.pi / 2) == pytest.approx(-math.pi / 2)
    assert Exe.wrap_angle(-math.pi) == pytest.approx(-math.pi)


def test_only_exploration_changes_the_held_height(monkeypatch):
    motion = Exe.Executor.__new__(Exe.Executor)
    motion.cfg = {"step_timeout_s": 10.0, "goal_reached_m": 0.5, "stall_s": 60.0}
    motion.pose = {"x": 0.0, "y": 0.0, "z": 1.2, "yaw": 0.0}
    motion.speed_mps = motion.distance_m = 0.0
    motion.volume_m3, motion.launch_log, motion.hold_z_m = 0.0, None, None
    motion.node = motion.bound_client = motion.auto_client = None
    sent = []
    motion.send_waypoint = lambda x, y, z, yaw: sent.append(z) or True
    motion.stop = lambda: True
    motion.now_s = lambda: 0.0
    motion.spin_until = lambda is_done, timeout_s: True
    motion.call = lambda *_: type("R", (), {"success": True})()
    monkeypatch.setattr(Exe.Region, "set_planner_bound", lambda *_: {"service_success": True})

    motion.update_hold_height()
    motion.pose["z"] = 1.0  # tracking error, not a commanded height
    motion.goto([(0.0, 0.0, 1.2), (3.0, 0.0, 1.2)], (3.0, 0.0))
    motion.look_around()
    assert set(sent) == {1.2}

    motion.pose["z"] = 2.1
    assert motion.explore(None)["height_m"] == 2.1
    motion.pose["z"] = 1.9
    sent.clear()
    motion.goto([(0.0, 0.0, 2.1), (3.0, 0.0, 2.1)], (3.0, 0.0))
    motion.look_around()
    assert set(sent) == {2.1}
