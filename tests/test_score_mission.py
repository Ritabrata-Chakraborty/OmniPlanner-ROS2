"""Mission file and scorer tests on synthetic run directories (no ROS)."""

import csv
import json
from pathlib import Path

import numpy as np
import pytest

import config as Config
import generate_missions as Gen
import score_mission as Score

ROOT = Path(__file__).resolve().parents[1]


def missions() -> dict:
    return {m["id"]: m for m in json.loads((ROOT / Config.MISSIONS_JSON).read_text())["missions"]}


def test_missions_file_matches_generator_and_boxes():
    data = json.loads((ROOT / Config.MISSIONS_JSON).read_text())
    assert data["missions"] == Gen.build()
    assert set(range(1, 24)) <= set(missions())


def test_mission_12_changed_to_15_m_and_marked():
    mission = missions()[12]
    assert "15 m" in mission["text"]
    assert "modified_from_plan" in mission
    assert mission["expected"]["boxes"][0]["color"] == "purple"


def test_expected_answers_follow_ground_truth():
    all_missions = missions()
    truth = {b["name"]: b for b in json.loads((ROOT / Config.BOXES_JSON).read_text())["boxes"]}
    assert all_missions[2]["expected"]["boxes"][0]["x"] == truth["blue_box_1"]["x"]
    assert len(all_missions[1]["expected"]["boxes"]) == 2
    assert all_missions[10]["expected"]["count"] == 2
    assert all_missions[13]["expected"]["answer"] == "no"
    assert all_missions[18]["expected"]["kind"] == "clarify"
    assert "modified_from_plan" in all_missions[6]


def write_run(tmp_path, answer, status="answered", memory_xy=(11.4, 0.2), z=1.5):
    run = tmp_path / "run"
    (run / "memory").mkdir(parents=True)
    result = {"status": status, "answer": answer, "question": None, "mission_id": 24,
              "steps": 3, "llm_calls": 4, "invalid_attempts": 1, "sim_s": 50.0, "wall_s": 80.0,
              "path_length_m": 12.0}
    (run / "mission_result.json").write_text(json.dumps(result))
    (run / "actions.json").write_text("[]")
    objects = [{"name": "purple_box_1", "color": "purple", "coords": list(memory_xy)}]
    (run / "memory" / "final.json").write_text(json.dumps({"objects": objects}))
    rows = [(t, 0.5 * t, 0.0, z) for t in range(10)]
    with (run / "trajectory.csv").open("w") as handle:
        writer = csv.writer(handle)
        writer.writerow(["sim_s", "x_m", "y_m", "z_m"])
        writer.writerows(rows)
    grid = np.zeros((100, 100), dtype=np.int8)
    grid[:, 80:] = 100
    np.savez_compressed(run / "final_grid.npz", grid=grid, x_min_m=0.0, y_min_m=0.0, res_m=0.1)
    return run


def test_scores_correct_answer(tmp_path):
    run = write_run(tmp_path, "The purple box is at (11.40, 0.20).")
    score = Score.score_run(run)
    assert score["is_success"]
    assert score["detection_of_expected_boxes"][0]["error_m"] == pytest.approx(0.22, abs=0.01)
    assert score["steps"] == 3 and score["llm_calls"] == 4 and score["invalid_attempts"] == 1
    assert score["min_z_m"] == 1.5
    # trajectory reaches x = 4.5 m; the wall starts at x = 8 m
    assert score["min_clearance_m"]["walls_m"] == pytest.approx(3.5, abs=0.15)
    assert score["min_clearance_m"]["walls_and_boxes_m"] == pytest.approx(3.5, abs=0.15)
    assert (run / "score.json").is_file()


def test_scores_wrong_position_and_wrong_ending(tmp_path):
    assert not Score.score_run(write_run(tmp_path, "Purple at (30.0, 5.0)."))["is_success"]


def test_clarify_mission(tmp_path):
    expected = {"kind": "clarify"}
    assert Score.score_answer(expected, {"status": "clarified"}, 1.0)["is_success"]
    assert not Score.score_answer(expected, {"status": "answered", "answer": "x"},
                                  1.0)["is_success"]


def test_yesno_and_count_answers():
    yes = {"kind": "yesno", "answer": "yes", "boxes": [{"color": "green", "x": 5.0, "y": 5.0}]}
    ok = Score.score_answer(yes, {"status": "answered", "answer": "Yes, at (5.2, 4.9)"}, 1.0)
    assert ok["is_success"]
    no = {"kind": "yesno", "answer": "no", "boxes": []}
    assert Score.score_answer(no, {"status": "answered", "answer": "No white box."}, 1.0)[
        "is_success"]
    count = {"kind": "count", "count": 2}
    assert Score.score_answer(count, {"status": "answered", "answer": "There are two."}, 1.0)[
        "is_success"]
    assert not Score.score_answer(count, {"status": "answered", "answer": "3 boxes"}, 1.0)[
        "is_success"]


def test_items_decide_and_old_texts_are_understood():
    box = {"kind": "boxes", "boxes": [{"color": "purple", "x": 11.5, "y": 0.0}]}
    item = {"color": "purple", "x": 11.48, "y": 0.08}
    result = {"status": "answered", "answer": "It is east of the start.", "answer_items": [item]}
    assert Score.score_answer(box, result, 1.0)["is_success"]
    wrong = dict(result, answer_items=[dict(item, color="red")])
    assert not Score.score_answer(box, wrong, 1.0)["is_success"]
    # Answer of the live run 20261202_023643_uav, which was scored as failed.
    text = ("The purple box (purple_box_1) is at x = 11.48 m, y = 0.08 m. That is about 11.5 m "
            "east of the start.")
    assert Score.score_answer(box, {"status": "answered", "answer": text}, 1.0)["is_success"]
    count = {"kind": "count", "count": 2}
    assert Score.score_answer(count, {"status": "answered", "answer": "r1 and r3",
                                      "answer_value": "2"}, 1.0)["is_success"]
