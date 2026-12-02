#!/usr/bin/env python3
"""Score a mission run directory against the ground truth (scoring only; never seen by the LLM).

Usage: score_mission.py results/<run> [--mission-id N]. Writes results/<run>/score.json.
Success needs the final answer to state the expected box positions (within the tolerance) or,
for clarify missions, a clarify. Detection quality is scored separately from the memory.
"""

import argparse
import csv
import json
import math
import re
import sys
from pathlib import Path

import numpy as np
from scipy import ndimage

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import config as Config  # noqa: E402

NUMBER = r"-?\d+(?:\.\d+)?"
PAIR_RE = re.compile(rf"\(?\s*({NUMBER})\s*,\s*({NUMBER})\s*\)?")
NAMED_PAIR_RE = re.compile(rf"x\s*=\s*({NUMBER})\D*?y\s*=\s*({NUMBER})")
NUMBER_WORDS = {"zero": 0, "one": 1, "two": 2, "three": 3, "four": 4, "five": 5, "six": 6,
                "seven": 7, "eight": 8, "nine": 9}
RECT_TOLERANCE_M = 0.5
BOX_CELL_RADIUS_M = 0.8  # occupied cells this close to a detected box centre are the box


def load_json(path: Path):
    """Parse a JSON file."""
    return json.loads(path.read_text())


def find_mission(mission_id: int) -> dict:
    """The mission entry with that id."""
    for mission in load_json(ROOT / Config.MISSIONS_JSON)["missions"]:
        if mission["id"] == mission_id:
            return mission
    raise SystemExit(f"mission {mission_id} not found")


def answer_pairs(text: str) -> list:
    """All (x, y) coordinate pairs written in an answer text."""
    pairs = PAIR_RE.findall(text or "") + NAMED_PAIR_RE.findall(text or "")
    return [(float(a), float(b)) for a, b in pairs]


def match_boxes(expected: list, found: list, tol_m: float, key=lambda item: item) -> list:
    """For each expected box, the closest found item (same colour if it has one) and its error."""
    rows = []

    for box in expected:
        best = None

        for item in found:
            color = item.get("color") if isinstance(item, dict) else None

            if color is not None and color != box["color"]:
                continue

            x, y = key(item)
            error = math.hypot(x - box["x"], y - box["y"])

            if best is None or error < best[0]:
                best = (error, [x, y])

        rows.append({"color": box["color"], "expected_xy": [box["x"], box["y"]],
                     "found_xy": best[1] if best else None,
                     "error_m": round(best[0], 2) if best else None,
                     "is_correct": bool(best and best[0] <= tol_m)})
    return rows


def memory_objects(run: Path) -> list:
    """Detected objects of the final memory as [{name, color, coords}]."""
    path = run / "memory" / "final.json"

    if not path.is_file():
        return []
    return load_json(path)["objects"]


def trajectory(run: Path) -> np.ndarray:
    """(N, 4) array of sim_s, x, y, z of the mission."""
    path = run / "trajectory.csv"

    if not path.is_file():
        return np.zeros((0, 4))

    with path.open() as handle:
        rows = list(csv.reader(handle))[1:]
    return np.array(rows, dtype=float).reshape(-1, 4)


def min_obstacle_clearance(run: Path, traj: np.ndarray, boxes: list) -> dict | None:
    """Smallest distance [m] from a trajectory sample to an occupied cell of the final grid.

    The BEV band (0.3-2.5 m) also marks 0.6 m boxes as occupied, but the drone flies above
    them, so "walls" ignores occupied cells within BOX_CELL_RADIUS_M of a detected box.
    """
    path = run / "final_grid.npz"

    if not path.is_file() or len(traj) == 0:
        return None

    data = np.load(path)
    grid, res = data["grid"], float(data["res_m"])
    occupied = grid >= 50

    if not occupied.any():
        return None

    x_min, y_min = float(data["x_min_m"]), float(data["y_min_m"])
    ix = np.clip(np.floor((traj[:, 1] - x_min) / res).astype(int), 0, grid.shape[1] - 1)
    iy = np.clip(np.floor((traj[:, 2] - y_min) / res).astype(int), 0, grid.shape[0] - 1)
    all_cells = float((ndimage.distance_transform_edt(~occupied) * res)[iy, ix].min())

    walls = occupied.copy()
    rows, cols = np.mgrid[0:grid.shape[0], 0:grid.shape[1]]

    for x, y in boxes:
        near = np.hypot(x - (x_min + (cols + 0.5) * res), y - (y_min + (rows + 0.5) * res))
        walls &= near > BOX_CELL_RADIUS_M

    wall_clearance = (ndimage.distance_transform_edt(~walls) * res)[iy, ix].min() \
        if walls.any() else float("inf")
    return {"walls_m": round(float(wall_clearance), 2), "walls_and_boxes_m": round(all_cells, 2)}


def rect_containment(actions: list, traj: np.ndarray, start_sim_s: float,
                     restrict: list | None) -> dict | None:
    """Fraction of trajectory samples during explore_area steps inside the applied bound."""
    windows = []

    for entry in actions:
        result = entry.get("result") or {}
        region = result.get("region")

        if not region or "duration_s" not in result:
            continue

        begin = start_sim_s + entry["sim_start_s"]
        windows.append((begin, begin + result["duration_s"], region["bound_xyxy_m"]))

    if not windows:
        return None

    inside, total = 0, 0

    for begin, end, bound in windows:
        for t, x, y, _ in traj:
            if begin <= t <= end:
                total += 1
                inside += (bound[0] - RECT_TOLERANCE_M <= x <= bound[2] + RECT_TOLERANCE_M
                           and bound[1] - RECT_TOLERANCE_M <= y <= bound[3] + RECT_TOLERANCE_M)

    out = {"samples": total, "fraction_inside_applied_bound": round(inside / total, 3)
           if total else None}

    if restrict:
        requested = [e["action"]["rect_world_m"] for e in actions
                     if (e.get("action") or {}).get("action") == "explore_area"]
        out["requested_inside_restriction"] = all(
            r[0] >= restrict[0] - RECT_TOLERANCE_M and r[1] >= restrict[1] - RECT_TOLERANCE_M
            and r[2] <= restrict[2] + RECT_TOLERANCE_M and r[3] <= restrict[3] + RECT_TOLERANCE_M
            for r in requested) if requested else None
    return out


def score_answer(expected: dict, result: dict, tol_m: float) -> dict:
    """Judge the final answer/clarify against the expected entry."""
    kind = expected["kind"]
    text = (result.get("answer") or "")
    items = result.get("answer_items")
    value = str(result.get("answer_value") or "").strip().lower()
    ended = result.get("status")
    lowered = text.lower()
    pairs = answer_pairs(text)
    out = {"kind": kind, "ended_with": ended, "source": "items" if items else "text"}

    if items:
        found = [{"color": i["color"], "xy": (i["x"], i["y"])} for i in items]
    else:
        found = [{"color": b["color"], "xy": p} for b in expected.get("boxes", []) for p in pairs]

    if kind == "clarify":
        out["is_success"] = ended == "clarified"
        return out

    if kind == "clarify_or_boxes":
        rows = match_boxes(expected["boxes"], found, tol_m, key=lambda item: item["xy"])
        out["is_success"] = ended == "clarified" or (ended == "answered"
                                                     and all(r["is_correct"] for r in rows))
        return out

    if ended != "answered":
        out["is_success"] = False
        return out

    if kind == "yesno":
        has_yes = bool(re.search(r"\byes\b", lowered))
        has_no = bool(re.search(r"\bno\b", lowered))
        verdict_ok = value == expected["answer"] if value in ("yes", "no") else (
            has_yes if expected["answer"] == "yes" else has_no and not has_yes)
        rows = match_boxes(expected["boxes"], found, tol_m, key=lambda item: item["xy"])
        out["answer_boxes"] = rows
        out["is_success"] = verdict_ok and all(r["is_correct"] for r in rows)
        return out

    if kind == "count":
        words = [NUMBER_WORDS[w] for w in re.findall(r"[a-z]+", lowered) if w in NUMBER_WORDS]
        digits = [int(d) for d in re.findall(r"\b\d+\b", lowered)]
        out["is_success"] = (int(value) == expected["count"] if value.isdigit()
                             else expected["count"] in words + digits)
        return out

    rows = match_boxes(expected["boxes"], found, tol_m, key=lambda item: item["xy"])
    out["extra_items"] = max(0, len(items or []) - len(rows))
    out["answer_boxes"] = rows
    out["is_success"] = all(r["is_correct"] for r in rows)

    if kind == "order":
        out["is_success"] = out["is_success"] and bool(pairs)
    return out


def score_run(run: Path, mission_id: int | None = None) -> dict:
    """Compute all scores of one run directory and write score.json."""
    result = load_json(run / "mission_result.json")
    actions = load_json(run / "actions.json") if (run / "actions.json").is_file() else []
    mission_id = mission_id or result.get("mission_id")

    if mission_id is None:
        raise SystemExit("the run has no mission_id (free-text mission): pass --mission-id")

    mission = find_mission(mission_id)
    tol_m = Config.SCORE_POSITION_TOL_M
    expected = mission["expected"]
    answer = score_answer(expected, result, tol_m)

    objects = memory_objects(run)
    detected = [{"color": o["color"], "name": o["name"], "xy": o["coords"]} for o in objects]
    detection = match_boxes(expected.get("boxes", []), detected, tol_m,
                            key=lambda item: item["xy"])
    traj = trajectory(run)
    start_sim = float(traj[0, 0]) if len(traj) else 0.0
    truth = [b for b in load_json(ROOT / Config.BOXES_JSON)["boxes"]]
    position_errors = []

    for obj in objects:
        same = [b for b in truth if b["color"] == obj["color"]]

        if same:
            position_errors.append({"name": obj["name"], "error_m": round(min(
                math.hypot(obj["coords"][0] - b["x"], obj["coords"][1] - b["y"])
                for b in same), 2)})

    score = {
        "run": str(run), "mission_id": mission_id, "text": mission["text"],
        "is_success": answer["is_success"], "answer": answer,
        "answer_text": result.get("answer") or result.get("question"),
        "detection_of_expected_boxes": detection,
        "memory_object_errors": position_errors,
        "boxes_in_memory": len(objects),
        "sim_s": result.get("sim_s"), "wall_s": result.get("wall_s"),
        "path_length_m": result.get("path_length_m"),
        "steps": result.get("steps"), "llm_calls": result.get("llm_calls"),
        "invalid_attempts": result.get("invalid_attempts"),
        "min_clearance_m": min_obstacle_clearance(run, traj, [o["coords"] for o in objects]),
        "min_z_m": round(float(traj[:, 3].min()), 3) if len(traj) else None,
        "max_z_m": round(float(traj[:, 3].max()), 3) if len(traj) else None,
        "rect_containment": rect_containment(actions, traj, start_sim,
                                             expected.get("restrict_rect_world_m")),
    }

    if "return_to_xy" in expected and len(traj):
        score["final_distance_to_start_m"] = round(math.hypot(
            traj[-1, 1] - expected["return_to_xy"][0],
            traj[-1, 2] - expected["return_to_xy"][1]), 2)

    (run / "score.json").write_text(json.dumps(score, indent=2) + "\n")
    return score


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--mission-id", type=int, default=None)
    args = parser.parse_args()
    print(json.dumps(score_run(args.run, args.mission_id), indent=2))


if __name__ == "__main__":
    main()
