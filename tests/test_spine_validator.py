"""Validator tests on synthetic occupancy grids (no ROS, no network)."""

import numpy as np
import pytest

pytest.importorskip("networkx")

from omniplanner_spine.memory import Memory  # noqa: E402
from omniplanner_spine.validator import GridMap, Validator, check_schema  # noqa: E402

RES = 0.1
POSE = {"x": 2.0, "y": 2.0, "z": 1.5, "yaw": 0.0}


def make_grid() -> GridMap:
    """10 m x 10 m map at origin (0, 0): free except a wall at x=5 (gap at y 8-10), unknown top."""
    grid = np.zeros((100, 100), dtype=np.int8)
    grid[:, 49:52] = 100  # wall x in [4.9, 5.2)
    grid[:20, 49:52] = 0  # gap at y < 2 m
    grid[:, 0] = 100  # west boundary wall
    grid[85:, :] = -1  # unknown strip y >= 8.5
    return GridMap(grid, 0.0, 0.0, RES)


def make_validator(path=None) -> Validator:
    validator = Validator(0.6, path)
    validator.set_grid(make_grid())
    return validator


def memory_with_region() -> Memory:
    memory = Memory(3.0)
    memory.add_region((2.0, 2.0), "visited", 0)
    memory.observe_pose(2.0, 2.0, 1.5, 0.0, 0)
    return memory


def goto(x, y) -> dict:
    return {"action": "goto_xy", "x": x, "y": y, "notes": []}


def test_schema_rejects_bad_arguments():
    assert check_schema(goto(1.0, 2.0)) == []
    assert check_schema({"action": "fly"})
    assert check_schema({"action": "goto_xy", "x": None, "y": 1.0})
    assert check_schema({"action": "goto_xy", "x": float("nan"), "y": 1.0})
    assert check_schema({"action": "explore_area", "rect_world_m": [0, 0, 1, 1]})
    assert check_schema({"action": "explore_area", "rect_world_m": [5, 0, 1, 4]})
    assert check_schema({"action": "answer", "answer": ""})
    assert check_schema({"action": "clarify", "question": None})
    assert check_schema({"action": "look_around", "notes": [{"node": 1, "note": "x"}]})
    assert check_schema({"action": "explore_full", "notes": []}) == []


def test_goto_in_free_space_is_valid_and_uses_path():
    path = [(2.0, 2.0, 1.5), (3.0, 3.0, 1.5)]
    validator = make_validator(lambda x, y, z: path[:1] + [(x, y, z)])
    result = validator.check(goto(3.0, 3.0), POSE, memory_with_region())
    assert result.is_valid
    assert result.path[-1] == (3.0, 3.0, 1.5)


def test_goto_inside_wall_rejected_with_nearest_free_reachable_point():
    result = make_validator().check(goto(5.0, 5.0), POSE, memory_with_region())
    assert not result.is_valid
    assert "wall" in result.errors[0]
    assert result.suggestion_xy is not None
    assert make_grid().is_goal_ok(*result.suggestion_xy, 0.6)
    assert "nearest free reachable point" in result.feedback
    assert "r1" in result.feedback


def test_goto_in_unknown_rejected_suggests_explore_area():
    result = make_validator().check(goto(3.0, 9.5), POSE, memory_with_region())
    assert not result.is_valid
    assert "explore_area" in result.errors[0]


def test_goto_clearance_enforced():
    # 0.4 m east of the wall: free cell but closer than 0.6 m to it
    result = make_validator().check(goto(5.6, 5.0), POSE, memory_with_region())
    assert not result.is_valid
    assert "0.60" in result.errors[0]
    assert make_validator().check(goto(6.2, 5.0), POSE, memory_with_region()).is_valid


def test_goto_outside_extent_rejected():
    result = make_validator().check(goto(50.0, 5.0), POSE, memory_with_region())
    assert not result.is_valid
    assert "outside the map extent" in result.errors[0]


def test_goto_without_planner_path_rejected():
    result = make_validator(lambda x, y, z: []).check(goto(3.0, 3.0), POSE, memory_with_region())
    assert not result.is_valid
    assert "no collision-free path" in result.errors[0]


def test_goto_path_ending_short_rejected():
    validator = make_validator(lambda x, y, z: [(2.0, 2.0, 1.5), (2.5, 2.0, 1.5)])
    result = validator.check(goto(7.0, 3.0), POSE, memory_with_region())
    assert not result.is_valid
    assert "short" in result.errors[0]


def test_explore_area_extent_and_overlap_warning():
    memory = memory_with_region()
    validator = make_validator()
    inside = {"action": "explore_area", "rect_world_m": [1.0, 1.0, 4.0, 4.0], "notes": []}
    assert validator.check(inside, POSE, memory).is_valid

    outside = dict(inside, rect_world_m=[1.0, 1.0, 40.0, 4.0])
    assert not validator.check(outside, POSE, memory).is_valid

    memory.mark_area([0.5, 0.5, 4.5, 4.5], "complete", 1)
    result = validator.check(inside, POSE, memory)
    assert result.is_valid
    assert result.warnings


def test_note_must_reference_existing_node():
    memory = memory_with_region()
    action = {"action": "look_around", "notes": [{"node": "red_box_9", "note": "x"}]}
    result = make_validator().check(action, POSE, memory)
    assert not result.is_valid
    assert "red_box_9" in result.errors[0]

    action["notes"][0]["node"] = "r1"
    assert make_validator().check(action, POSE, memory).is_valid


def test_line_is_free_blocked_by_wall_and_open_through_gap():
    grid = make_grid()
    assert not grid.is_line_free((2.0, 5.0), (8.0, 5.0))
    assert grid.is_line_free((2.0, 1.0), (8.0, 1.0))
    assert grid.is_line_free((2.0, 5.0), (4.0, 5.0))


def test_answer_nodes_must_be_objects_in_memory():
    memory = memory_with_region()
    memory.update_objects([{"name": "red_box_1", "x": 1.0, "y": 1.0, "color": "red"}], 1)
    action = {"action": "answer", "answer": "there", "answer_nodes": ["red_box_1"]}
    assert make_validator().check(action, POSE, memory).is_valid
    for name in ("red_box_2", "r1"):
        assert not make_validator().check(dict(action, answer_nodes=[name]), POSE, memory).is_valid
