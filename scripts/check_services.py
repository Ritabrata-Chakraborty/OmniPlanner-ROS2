#!/usr/bin/env python3
"""Check the UAV planning services of a running mission; called by run_demo.py."""

import json
import math
from pathlib import Path

import rclpy
from planner_msgs.msg import Graph
from planner_msgs.srv import (PlannerGoToWaypoint, PlannerHoming, PlannerSetGlobalBound,
                              PlannerStringTrigger)
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from std_srvs.srv import Trigger


def run_checks(node: Node, output: Path, target: tuple[float, float, float]) -> bool:
    """Call stop, bounds, homing, go-to-waypoint and graph save/load; write output as JSON."""
    results = {"purpose": "service_checks_not_execution_or_paper_reproduction", "checks": {}}

    def call(kind, name, request):
        client = node.create_client(kind, name)
        try:
            if not client.wait_for_service(timeout_sec=15):
                raise RuntimeError(f"Service unavailable: {name}")

            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=45)
            if not future.done():
                raise RuntimeError(f"Service timed out: {name}")
            return future.result()
        finally:
            node.destroy_client(client)

    def record(name, operation):
        try:
            results["checks"][name] = operation()
        except Exception as error:
            results["checks"][name] = {"passed": False, "error": str(error)}
        output.write_text(json.dumps(results, indent=2) + "\n")

    def stop():
        reply = call(Trigger, "/planner_control_interface/std_srvs/stop", Trigger.Request())
        return {"passed": reply.success, "message": reply.message}

    def bounds():
        request = PlannerSetGlobalBound.Request()
        request.get_current_bound = True
        reply = call(PlannerSetGlobalBound, "/gbplanner/set_global_bound", request)
        lo = reply.bound_ret.min_val
        hi = reply.bound_ret.max_val
        valid = all(math.isfinite(a) and math.isfinite(b) and a < b
                    for a, b in zip((lo.x, lo.y, lo.z), (hi.x, hi.y, hi.z)))
        return {"passed": reply.success and valid, "min": [lo.x, lo.y, lo.z],
                "max": [hi.x, hi.y, hi.z]}

    def graph_io():
        path = output.parent / "global_graph.cdr"
        request = PlannerStringTrigger.Request(message=str(path.resolve()))
        saved = call(PlannerStringTrigger, "/gbplanner/save_graph", request)
        graph = deserialize_message(path.read_bytes(), Graph)
        loaded = call(PlannerStringTrigger, "/gbplanner/load_graph", request)
        return {"passed": saved.success and loaded.success and len(graph.vertices) > 1,
                "vertices": len(graph.vertices), "edges": len(graph.edges),
                "bytes": path.stat().st_size,
                "limitation": "load response checked; graph equality not yet checked"}

    def path_check(is_homing: bool):
        if is_homing:
            request = PlannerHoming.Request()
            request.header.frame_id = "world"
            reply = call(PlannerHoming, "/gbplanner/homing", request)
        else:
            request = PlannerGoToWaypoint.Request()
            request.check_collision = True
            request.waypoint.header.frame_id = "world"
            p = request.waypoint.pose.position
            p.x, p.y, p.z = target
            request.waypoint.pose.orientation.w = 1.0
            reply = call(PlannerGoToWaypoint, "/gbplanner/go_to_waypoint", request)

        points = [(p.position.x, p.position.y, p.position.z) for p in reply.path]
        is_finite = all(all(math.isfinite(v) for v in point) for point in points)
        error = math.dist(points[-1], target) if points else None
        return {"passed": len(points) > 1 and is_finite and error < 1.0,
                "pose_count": len(points), "target_error_m": error,
                "path": points, "executed": False}

    record("stop", stop)
    record("global_bounds", bounds)
    record("homing_plan", lambda: path_check(True))
    record("point_navigation_plan", lambda: path_check(False))
    record("graph_save_load", graph_io)
    return all(check["passed"] for check in results["checks"].values())
