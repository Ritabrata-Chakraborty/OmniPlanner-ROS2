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
    assert (first, second) == ("r1", "r2")
    assert memory.to_dict()["region_connections"] == [["r1", "r2"]]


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
    assert memory.to_dict()["robot"]["region"] == "r4"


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
    assert obj["seen_from"] == ["r1"]
    assert data["object_connections"] == [["purple_box_1", "r1"]]


def test_notes_and_explored_areas():
    memory = Memory(3.0)
    memory.observe_pose(0.0, 0.0, 1.5, 0.0, 1)
    memory.add_note("r1", "start of the corridor")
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


def observe(memory, name, confidence=None, **values):
    det = dict({"name": name, "x": 5.0, "y": 0.0, "z": 0.3}, **values)
    if confidence is not None:
        det["confidence"] = confidence
    return memory.update_objects([det], 1)


def test_no_new_region_near_an_old_one_except_behind_a_wall():
    memory = Memory(4.0)
    for x in [i * 0.2 for i in range(0, 101)] + [20 - i * 0.2 for i in range(0, 101)]:
        memory.observe_pose(x, 0.3 * (x % 1), 1.5, 0.0, 1)  # there and back
    assert len(memory.nodes_of("region")) <= 6
    walled = Memory(4.0, lambda a, b: a[1] * b[1] > 0)
    walled.add_region((0.0, 1.0), "visited", 1)
    assert walled.add_region((0.0, -1.0), "visited", 1) == "r2"


def test_similar_objects_at_one_place_keep_the_higher_confidence():
    memory = Memory(4.0)
    assert observe(memory, "a", 0.6, color="red") == ["a"]
    assert observe(memory, "b", 0.9, color="red", x=5.4) == []
    assert observe(memory, "c", 0.5, color="red", x=4.8) == []
    (obj,) = memory.to_dict()["objects"]
    assert (obj["name"], obj["coords"], obj["confidence"]) == ("a", [5.4, 0.0], 0.9)
    observe(memory, "b", 0.95, color="red", x=5.3)  # the merged name stays merged
    (obj,) = memory.to_dict()["objects"]
    assert obj["coords"] == [5.3, 0.0]


def test_without_confidence_the_later_one_is_kept():
    memory = Memory(4.0)
    observe(memory, "a", color="red")
    observe(memory, "b", color="red", x=5.5)
    (obj,) = memory.to_dict()["objects"]
    assert obj["coords"] == [5.5, 0.0]


@pytest.mark.parametrize("first, second", [
    ({"color": "red"}, {"color": "blue"}),
    ({"class": "box"}, {"class": "shelf"}),
    ({"contents": ["cup"]}, {"contents": ["book"]}),
    ({"embedding": [1.0, 0.0]}, {"embedding": [0.0, 1.0]}),
    ({"z": 0.3}, {"z": 2.0})])
def test_different_values_at_one_place_are_both_kept(first, second):
    memory = Memory(4.0)
    observe(memory, "a", 0.9, **first)
    observe(memory, "b", 0.9, **second)
    assert len(memory.nodes_of("object")) == 2


def test_similar_embeddings_merge():
    memory = Memory(4.0)
    observe(memory, "a", 0.5, embedding=[1.0, 0.0])
    observe(memory, "b", 0.6, embedding=[0.99, 0.05])
    assert len(memory.nodes_of("object")) == 1


def test_prompt_form_is_compact_and_complete():
    memory = Memory(4.0)
    for x in range(0, 200):
        memory.observe_pose(float(x), 0.0, 1.5, 0.0, 1)
    observe(memory, "a", 0.5, embedding=[1.0] * 64, color="red")
    memory.add_note("r1", "start")
    prompt, full = memory.to_prompt(), memory.to_dict()
    assert len(json.dumps(prompt)) < 0.6 * len(json.dumps(full))
    assert set(prompt["regions"]) == {r["name"] for r in full["regions"]}
    assert prompt["objects"][0]["color"] == "red" and "embedding" not in prompt["objects"][0]
    assert prompt["region_notes"] == {"r1": ["start"]}
