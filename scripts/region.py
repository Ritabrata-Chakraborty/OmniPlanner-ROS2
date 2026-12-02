#!/usr/bin/env python3
"""BEV pixel <-> world conversion and the exploration-rectangle -> planner-bound computation.

Image convention: u (column) rightwards = +x, v (row) downwards = -y, origin at (xmin, ymax).
"""

Rect = tuple[float, float, float, float]


def image_size_px(extent_m: Rect, res_m: float) -> tuple[int, int]:
    """Return (width, height) in px of the BEV image for an (xmin, ymin, xmax, ymax) extent."""
    xmin, ymin, xmax, ymax = extent_m
    return round((xmax - xmin) / res_m), round((ymax - ymin) / res_m)


def world_to_px(x_m: float, y_m: float, extent_m: Rect, res_m: float) -> tuple[float, float]:
    """Convert world (x, y) to image (u, v)."""
    return (x_m - extent_m[0]) / res_m, (extent_m[3] - y_m) / res_m


def px_to_world(u: float, v: float, extent_m: Rect, res_m: float) -> tuple[float, float]:
    """Convert image (u, v) to world (x, y)."""
    return extent_m[0] + u * res_m, extent_m[3] - v * res_m


def check_rect(rect: Rect, size_px: tuple[int, int]) -> None:
    """Raise ValueError unless x1 < x2, y1 < y2 and the rect lies inside the image."""
    x1, y1, x2, y2 = rect
    width, height = size_px

    if not (x1 < x2 and y1 < y2):
        raise ValueError(f"rect {rect} needs x1 < x2 and y1 < y2")

    if x1 < 0 or y1 < 0 or x2 > width or y2 > height:
        raise ValueError(f"rect {rect} is outside the {width}x{height} px image")


def extend_rect(rect: Rect, robot_px: tuple[float, float], margin_px: float,
                size_px: tuple[int, int]) -> Rect:
    """Grow the rect per axis to contain robot +- margin, then clip it to the image."""
    x1, y1, x2, y2 = rect
    u, v = robot_px
    width, height = size_px

    x1 = min(x1, u - margin_px)
    y1 = min(y1, v - margin_px)
    x2 = max(x2, u + margin_px)
    y2 = max(y2, v + margin_px)
    return max(x1, 0.0), max(y1, 0.0), min(x2, float(width)), min(y2, float(height))


def rect_to_bound_m(rect: Rect, extent_m: Rect, res_m: float) -> Rect:
    """Convert a px rect to the world (xmin, ymin, xmax, ymax); v grows downwards."""
    x_min, y_max = px_to_world(rect[0], rect[1], extent_m, res_m)
    x_max, y_min = px_to_world(rect[2], rect[3], extent_m, res_m)
    return x_min, y_min, x_max, y_max


def plan_region(rect: Rect, robot_xy_m: tuple[float, float], extent_m: Rect, res_m: float,
                margin_m: float) -> dict:
    """Return the requested and applied px rects and the world bound for a robot position."""
    size = image_size_px(extent_m, res_m)
    check_rect(rect, size)

    robot_px = world_to_px(*robot_xy_m, extent_m, res_m)
    applied = extend_rect(rect, robot_px, margin_m / res_m, size)
    return {
        "requested_px": list(rect),
        "applied_px": list(applied),
        "robot_px": list(robot_px),
        "bound_xyxy_m": list(rect_to_bound_m(applied, extent_m, res_m)),
    }


def bound_dict(bound) -> dict:
    """A planner_msgs/PlanningBound as plain lists."""
    return {"use_z_val": bound.use_z_val,
            "min_xyz_m": [bound.min_val.x, bound.min_val.y, bound.min_val.z],
            "max_xyz_m": [bound.max_val.x, bound.max_val.y, bound.max_val.z]}


def set_planner_bound(node, client, bound_xyxy_m: Rect | None, timeout_s: float = 10.0) -> dict:
    """Set the planner's exploration bound through /gbplanner/set_global_bound.

    bound_xyxy_m None resets the bound to the default. Otherwise only x and y change: the
    service takes min z only with use_z_val and max z only without it, so the current z is
    re-sent with use_z_val=False. Returns a record with service_success, bound_before,
    request and bound_after (or an error string).
    """
    import rclpy
    from planner_msgs.srv import PlannerSetGlobalBound

    def call(request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_s)
        return future.result()

    record: dict = {"service_success": False}
    current = call(PlannerSetGlobalBound.Request(get_current_bound=True))

    if current is None:
        record["error"] = "get_current_bound call timed out"
        return record

    record["bound_before"] = bound_dict(current.bound_ret)

    if bound_xyxy_m is None:
        response = call(PlannerSetGlobalBound.Request(reset_to_default=True))
    else:
        request = PlannerSetGlobalBound.Request()
        request.bound.use_z_val = False
        request.bound.min_val.x, request.bound.min_val.y = bound_xyxy_m[0], bound_xyxy_m[1]
        request.bound.max_val.x, request.bound.max_val.y = bound_xyxy_m[2], bound_xyxy_m[3]
        request.bound.min_val.z = current.bound_ret.min_val.z
        request.bound.max_val.z = current.bound_ret.max_val.z
        record["request"] = bound_dict(request.bound)
        response = call(request)

    if response is None:
        record["error"] = "set bound call timed out"
    else:
        record["service_success"] = bool(response.success)
        record["bound_after"] = bound_dict(response.bound_ret)
    return record
