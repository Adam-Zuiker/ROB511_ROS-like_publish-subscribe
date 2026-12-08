"""End to end over TCP: publish /map, call /plan_path, receive /path. Needs `make run` in another terminal."""

import math
import time

from planning_support import (Report, TestFailure, bfs_path, cell_center_oracle, check_path, grid_from_rows,
                              plan_args, poses_to_cells)
from rosbridge_client import Rosbridge


def test_runtime_publish_map_then_plan_path_and_receive_path():
    report = Report("end to end over 127.0.0.1:9095",
                    "if the in-process tests pass but this fails, the wiring is the problem: map_store.register / "
                    "MapStore.send (is the published map stored?), the /plan_path registration in "
                    "services/__init__.py, the broker routing /path to subscribers, or protocol.py / connection.py")
    rows = ["......",
            ".####.",
            ".#..#.",
            ".#.##.",
            "......"]
    grid = grid_from_rows(rows, resolution=0.25, origin_x=100.0, origin_y=-50.0)
    info, data = grid["info"], grid["data"]
    start, goal = (2, 2), (0, 0)
    args = plan_args(cell_center_oracle(start, info), cell_center_oracle(goal, info))
    report.add(["  map (resolution 0.25, origin (100, -50), y grows downward):"]
               + [f"    y{y}  {row}" for y, row in enumerate(rows)])

    try:
        ros = Rosbridge()
    except OSError as error:
        raise TestFailure(f"FAILED could not connect to the runtime on 127.0.0.1:9095 ({error}).\n"
                          "Start `make run` in another terminal, then run this test again.") from None
    with ros:
        ros.subscribe("/path", "nav_msgs/Path")
        ros.advertise("/map", "nav_msgs/OccupancyGrid")
        ros.publish("/map", grid)
        deadline = time.monotonic() + 5.0
        attempts = 0
        while True:
            attempts += 1
            reply = ros.call_service("/plan_path", args)
            if reply.get("result") is True or time.monotonic() > deadline:
                break
            time.sleep(0.1)
        succeeded = report.check(reply.get("result") is True,
                                 f"/plan_path succeeds after publishing /map ({attempts} attempts over 5 s)",
                                 [f"last reply: {reply}",
                                  "-> was the map stored? (MapStore.send / validate_map), or is the start/goal "
                                  "check or a_star failing? the in-process tests narrow it down"])
        if not succeeded:
            report.finish()
        plan = reply["values"]["plan"]
        try:
            published = ros.next_message("/path", timeout=5)
        except TimeoutError:
            published = None
        report.check(published is not None, "a /path message arrives after the successful plan",
                     ["nothing on /path within 5 s -> broker.publish('/path', plan) in the handler, or broker routing"])
        if published is not None:
            report.check(published == plan, "the /path message equals the returned plan",
                         [f"/path cells {poses_to_cells(published, info)}", f"plan cells {poses_to_cells(plan, info)}"])

    cells = poses_to_cells(plan, info)
    if not report.check(isinstance(cells, list), "plan.poses is a list of PoseStamped-like poses", [str(cells)]):
        report.finish()
    off_center = [f"pose {i} at ({p['pose']['position']['x']}, {p['pose']['position']['y']})"
                  for i, p in enumerate(plan["poses"])
                  if not all(math.isclose(a, b) for a, b in zip(
                      (p["pose"]["position"]["x"], p["pose"]["position"]["y"]), cell_center_oracle(cells[i], info)))]
    report.check(not off_center, "every pose is at a cell center",
                 off_center[:3] + ["-> planner.cell_to_world (+ 0.5) with a non-zero origin and resolution 0.25"])
    check_path(report, f"the planned cells from {start} to {goal} are a shortest valid path", cells, start, goal,
               info, data)
    if bfs_path(start, goal, info, data) is None:
        report.check(False, "test setup: the test map should have a route", [])
    report.finish()
