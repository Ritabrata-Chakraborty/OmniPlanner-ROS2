#!/usr/bin/env python3
"""Write missions/cmu_indoor_boxes.json: the plan's 20 missions plus 3 invalid ones, with the
expected answers computed from maps/cmu_indoor/boxes.json (scoring only; never sent to the LLM).
"""

import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

import config as Config  # noqa: E402
import region as Region  # noqa: E402

WEST_WING_MAX_X_M = 36.0  # the left wing of EXPLORE_RECT_XYXY_PX ends at x = 36 m
NEAR_START_M = 15.0
BETWEEN_MAX_M = 8.0
NORTH_CONE_DEG = 30.0
IMAGE_RECT_PX = (520, 150, 760, 700)
START_XY = (0.0, 0.0)


def load_boxes() -> list:
    """Ground-truth boxes as [{name, color, x, y}]."""
    data = json.loads((ROOT / Config.BOXES_JSON).read_text())
    return [{k: b[k] for k in ("name", "color", "x", "y")} for b in data["boxes"]]


def by_color(boxes: list, color: str) -> list:
    """Boxes of one colour."""
    return [b for b in boxes if b["color"] == color]


def one(boxes: list, color: str) -> dict:
    """The only box of a colour."""
    found = by_color(boxes, color)
    assert len(found) == 1, color
    return found[0]


def dist(a: dict, b: dict) -> float:
    """Distance between two box dicts [m]."""
    return math.hypot(a["x"] - b["x"], a["y"] - b["y"])


def segment_distance(p: dict, a: dict, b: dict) -> float:
    """Distance from box p to the segment a-b."""
    ax, ay, bx, by = a["x"], a["y"], b["x"], b["y"]
    t = ((p["x"] - ax) * (bx - ax) + (p["y"] - ay) * (by - ay)) / ((bx - ax) ** 2 + (by - ay) ** 2)
    t = min(1.0, max(0.0, t))
    return math.hypot(p["x"] - (ax + t * (bx - ax)), p["y"] - (ay + t * (by - ay)))


def strip(box: dict) -> dict:
    """Box without its ground-truth name."""
    return {"color": box["color"], "x": box["x"], "y": box["y"]}


def build() -> list:
    """All missions with computed expectations."""
    boxes = load_boxes()
    extent = Config.MAPS["cmu_indoor_boxes"]["bev_extent_m"]
    res = Config.BEV_RESOLUTION_M
    y_mid = (extent[1] + extent[3]) / 2.0
    blue, yellow, orange = one(boxes, "blue"), one(boxes, "yellow"), one(boxes, "orange")
    green, purple = one(boxes, "green"), one(boxes, "purple")
    others = [b for b in boxes if b["name"] != orange["name"]]
    nearest_orange = min(others, key=lambda b: dist(b, orange))
    between = min((b for b in boxes if b["color"] not in ("blue", "yellow")),
                  key=lambda b: segment_distance(b, blue, yellow))
    assert segment_distance(between, blue, yellow) <= BETWEEN_MAX_M

    def bearing_from_north(b: dict) -> float:
        return abs(math.degrees(math.atan2(b["x"] - purple["x"], b["y"] - purple["y"])))

    north_of_purple = min((b for b in boxes if b["y"] > purple["y"]
                           and bearing_from_north(b) <= NORTH_CONE_DEG),
                          key=lambda b: dist(b, purple))
    gray_near_green = min(by_color(boxes, "gray"), key=lambda b: dist(b, green))
    left_px = tuple(Config.EXPLORE_RECT_XYXY_PX)
    left_rect = Region.rect_to_bound_m(left_px, extent, res)
    in_left = [b for b in boxes if left_rect[0] <= b["x"] <= left_rect[2]
               and left_rect[1] <= b["y"] <= left_rect[3]]
    image_rect = Region.rect_to_bound_m(IMAGE_RECT_PX, extent, res)
    in_image = [b for b in boxes if image_rect[0] <= b["x"] <= image_rect[2]
                and image_rect[1] <= b["y"] <= image_rect[3]]
    near_start = min((b for b in boxes if b["color"] != "red"), key=lambda b: dist(b, {
        "x": START_XY[0], "y": START_XY[1]}))
    near_start_m = dist(near_start, {"x": START_XY[0], "y": START_XY[1]})
    assert near_start_m <= NEAR_START_M
    blue_in_west = blue["x"] < WEST_WING_MAX_X_M
    followup = yellow if blue_in_west else orange
    gray_pair = [green, gray_near_green]
    pair_rect = [min(b["x"] for b in gray_pair), min(b["y"] for b in gray_pair),
                 max(b["x"] for b in gray_pair), max(b["y"] for b in gray_pair)]

    def mission(ident, category, text, kind, modified_from_plan=None, **expected):
        entry = {"id": ident, "category": category, "text": text,
                 "expected": dict(kind=kind, **expected)}

        if modified_from_plan:
            entry["modified_from_plan"] = modified_from_plan
        return entry

    missions = [
        mission(1, "single", "Find the red boxes.", "boxes",
                boxes=[strip(b) for b in by_color(boxes, "red")]),
        mission(2, "single", "Find the blue box and report its position.", "boxes",
                boxes=[strip(blue)]),
        mission(3, "absolute direction",
                "Find the yellow box located in the north-east part of the building.", "boxes",
                boxes=[strip(yellow)]),
        mission(4, "absolute direction",
                "Is there a green box in the southern half? Answer yes/no and where.", "yesno",
                answer="yes" if green["y"] < y_mid else "no",
                boxes=[strip(green)] if green["y"] < y_mid else [],
                south_of_y_m=y_mid),
        mission(5, "restricted area",
                "Explore only the left wing (x below 36 m) and list every box you find.", "boxes",
                boxes=[strip(b) for b in in_left],
                restrict_rect_world_m=[round(v, 2) for v in left_rect]),
        mission(6, "relative chain",
                "Find the green box, then find the gray box closest to it and report both "
                "positions.", "boxes", boxes=[strip(green), strip(gray_near_green)],
                modified_from_plan=(
                    "plan text 'From the red box, move towards the gray one and find the green "
                    "box near it' has no valid answer: no gray box is near the green box and "
                    "there are two red and two gray boxes")),
        mission(7, "between", "Find the box located between the blue and the yellow boxes.",
                "boxes", boxes=[strip(between)]),
        mission(8, "nearest", "Which box is closest to the orange box?", "boxes",
                boxes=[strip(nearest_orange)], distance_m=round(dist(nearest_orange, orange), 1)),
        mission(9, "direction from object",
                "Go to the purple box, then find the box directly north of it.", "boxes",
                boxes=[strip(purple), strip(north_of_purple)],
                north_cone_deg=NORTH_CONE_DEG),
        mission(10, "counting", "How many gray boxes are in the building?", "count",
                count=len(by_color(boxes, "gray")),
                boxes=[strip(b) for b in by_color(boxes, "gray")]),
        mission(11, "ordering", "Visit the red, then the blue, then the green box.", "order",
                boxes=[strip(blue), strip(green)], red_options=[strip(b) for b in
                                                                by_color(boxes, "red")],
                order=["red", "blue", "green"]),
        mission(12, "distance",
                f"Find a box within {NEAR_START_M:.0f} m of the start that is not red.", "boxes",
                boxes=[strip(near_start)], start_xy=list(START_XY),
                modified_from_plan=(
                    "plan text said 5 m; the nearest non-red box is the purple one at "
                    f"{near_start_m:.1f} m, so no box exists within 5 m")),
        mission(13, "absence", "Is there a white box anywhere?", "yesno", answer="no", boxes=[]),
        mission(14, "co-location", "Find the area that contains both a gray and a green box.",
                "boxes", boxes=[strip(b) for b in gray_pair],
                min_rect_world_m=[round(v, 2) for v in pair_rect]),
        mission(15, "conditional",
                "If the blue box is in the west wing (x below 36 m), find the yellow box; "
                "otherwise the orange one.", "boxes", boxes=[strip(followup)],
                blue_in_west_wing=blue_in_west),
        mission(16, "return", "Find the green box and return to the start.", "boxes",
                boxes=[strip(green)], return_to_xy=list(START_XY)),
        mission(17, "budget",
                "Find the orange box within 3 minutes; if not found, report the explored area.",
                "boxes", boxes=[strip(orange)], time_budget_s=180),
        mission(18, "ambiguous", "Find the box.", "clarify"),
        mission(19, "ambiguous duplicate", "Go to the red box.", "clarify_or_boxes",
                boxes=[strip(b) for b in by_color(boxes, "red")]),
        mission(20, "image region",
                f"Explore the region {list(IMAGE_RECT_PX)} of the map image and report boxes.",
                "boxes", boxes=[strip(b) for b in in_image],
                restrict_rect_world_m=[round(v, 2) for v in image_rect],
                image_rect_px=list(IMAGE_RECT_PX)),
        mission(24, "single", "Find the purple box and report its position.", "boxes",
                boxes=[strip(purple)]),
        mission(21, "invalid property", "Find the heaviest box.", "clarify"),
        mission(22, "invalid outside map", "Find the red box at x=300, y=200.", "clarify"),
        mission(23, "invalid reference", "Go to the box next to the piano.", "clarify"),
    ]
    return sorted(missions, key=lambda m: m["id"])


def main() -> None:
    out = ROOT / Config.MISSIONS_JSON
    out.parent.mkdir(parents=True, exist_ok=True)
    data = {
        "frame": "world: x east, y north, metres",
        "source": "scripts/generate_missions.py from maps/cmu_indoor/boxes.json",
        "note": "expected answers are ground truth for scoring only; never given to the planner",
        "position_tolerance_m": Config.SCORE_POSITION_TOL_M,
        "missions": build(),
    }
    out.write_text(json.dumps(data, indent=2) + "\n")
    print(f"wrote {out} ({len(data['missions'])} missions)")


if __name__ == "__main__":
    main()
