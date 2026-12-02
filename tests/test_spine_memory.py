"""Memory graph tests: regions, keyframes, objects from detections, notes, serialisation."""

import json

import pytest

pytest.importorskip("networkx")

from omniplanner_spine.memory import Memory  # noqa: E402

DETECTION = {"name": "purple_box_1", "color": "purple", "x": 11.5, "y": 0.1, "z": 0.3,
             "size_m": 0.6, "lidar_support_points": 120, "confidence": 0.9, "first_seen_s": 4.0}


def test_waypoint_reuse_and_edges():
    memory = Memory(3.0)
    first = memory.add_waypoint((0.0, 0.0), 1)
    assert memory.add_waypoint((0.3, 0.0), 1) == first
    second = memory.add_waypoint((6.0, 0.0), 2)
    assert (first, second) == ("region_1", "region_2")
    assert memory.to_dict()["region_connections"] == [["region_1", "region_2"]]


def test_edges_only_where_line_is_free():
    memory = Memory(3.0, lambda a, b: a[0] * b[0] > 0)  # free only on the same side of x = 0
    memory.add_waypoint((-4.0, 0.0), 1)
    memory.add_waypoint((4.0, 0.0), 2)
    assert memory.to_dict()["region_connections"] == []


def test_keyframes_every_three_metres():
    memory = Memory(3.0)

    for i in range(0, 101):
        memory.observe_pose(i * 0.1, 0.0, 1.5, 0.0, 1)

    regions = memory.to_dict()["regions"]
    assert len(regions) == 4  # x = 0, 3, 6, 9
    assert memory.to_dict()["robot"]["region"] == "region_4"


def test_objects_come_from_detections_with_support_and_connection():
    memory = Memory(3.0)
    memory.observe_pose(8.0, 0.0, 1.5, 0.0, 1)
    assert memory.update_objects([DETECTION], 2) == ["purple_box_1"]
    assert memory.update_objects([dict(DETECTION, x=11.6)], 3) == []

    data = memory.to_dict()
    obj = data["objects"][0]
    assert obj["coords"] == [11.6, 0.1]
    assert obj["lidar_support_points"] == 120
    assert obj["first_seen_step"] == 2
    assert obj["seen_from"] == ["region_1"]
    assert data["object_connections"] == [["purple_box_1", "region_1"]]


def test_notes_and_explored_areas():
    memory = Memory(3.0)
    memory.observe_pose(0.0, 0.0, 1.5, 0.0, 1)
    memory.add_note("region_1", "start of the corridor")
    memory.mark_area([0, 0, 5, 5], "complete", 1)
    data = memory.to_dict()
    assert data["regions"][0]["notes"] == ["start of the corridor"]
    assert data["explored_areas"] == [{"rect_world_m": [0.0, 0.0, 5.0, 5.0],
                                       "status": "complete", "step": 1}]


def test_serialisation_round_trip(tmp_path):
    memory = Memory(3.0)
    memory.observe_pose(0.0, 0.0, 1.5, 0.0, 1)
    memory.add_waypoint((5.0, 0.0), 1)
    memory.update_objects([DETECTION], 2)
    memory.add_note("purple_box_1", "seen from the east")
    memory.mark_area([0, 0, 5, 5], "timeout", 2)
    path = tmp_path / "memory" / "step_2.json"
    memory.save(path)

    saved = json.loads(path.read_text())
    assert saved == memory.to_dict()
    assert Memory.from_dict(saved).to_dict() == saved
    assert saved["frame"].startswith("world: x east, y north")
