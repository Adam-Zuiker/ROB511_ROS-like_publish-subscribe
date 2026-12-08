"""The /plan_path handler called in-process with a fake broker. No runtime needed."""

import math

from planning_support import (Crash, FakeBroker, Report, attempt, bfs_moves, cell_center_oracle, describe_cell,
                              grid_from_rows, map_publication, oracle_free, path_problems, plan_args, poses_to_cells,
                              world_to_cell_oracle)

import map_store
import planner

SPEC_ROWS = ["..#.",
             "....",
             "...."]


def make_handler(rows=None, **grid_kwargs):
    broker, store = FakeBroker(), map_store.MapStore()
    grid = None
    if rows is not None:
        grid = grid_from_rows(rows, **grid_kwargs)
        store.send(map_publication(grid))
        if store.get() is None:
            raise AssertionError("test setup: MapStore rejected a valid map (see the test_map_store failures)")
    return planner.make_plan_path_handler(broker, store), broker, grid


def summarize(reply, info):
    if isinstance(reply, Crash):
        return repr(reply)
    values, ok, text = reply
    if ok is True and isinstance(values, dict) and "plan" in values:
        return f"result True, path cells {poses_to_cells(values['plan'], info)}"
    return f"result {ok!r}, status {text!r}, values {values!r}"


def test_plan_path_handler_returns_cell_centers_and_publishes_same_path():
    report = Report("/plan_path handler on success",
                    "planner.make_plan_path_handler (world_to_cell on start/goal, a_star, _cell_pose, "
                    "broker.publish('/path', plan) once, return {'plan': plan}) and planner.cell_to_world; if the "
                    "geometry or a_star tests fail too, fix those first")
    handler, broker, grid = make_handler(SPEC_ROWS, resolution=0.5, origin_x=-1.0, origin_y=2.0)
    info, data = grid["info"], grid["data"]
    report.add(["  map: 4 wide x 3 tall, resolution 0.5, origin (-1, 2), cell (2, 0) is a wall; start world "
                "(-0.99, 2.01) is cell (0, 0), goal world (0.49, 3.49) is cell (2, 2)"])
    reply = attempt(handler, plan_args((-0.99, 2.01), (0.49, 3.49)))
    ok = not isinstance(reply, Crash) and reply[1] is True and isinstance(reply[0], dict) and "plan" in reply[0]
    if not report.check(ok, "plan from cell (0, 0) to cell (2, 2) succeeds", [f"got {summarize(reply, info)}"]):
        report.finish()
    plan = reply[0]["plan"]
    header = plan.get("header") if isinstance(plan, dict) else None
    report.check(isinstance(header, dict) and header.get("frame_id") == "map", "plan.header.frame_id is 'map'",
                 [f"got header {header!r}"])

    cells = poses_to_cells(plan, info)
    if not report.check(isinstance(cells, list), "plan.poses is a list of PoseStamped-like poses", [str(cells)]):
        report.finish()
    off_center, bad_pose = [], []
    for index, stamped in enumerate(plan["poses"]):
        position, orientation = stamped["pose"]["position"], stamped["pose"].get("orientation")
        cx, cy = cell_center_oracle(world_to_cell_oracle(position["x"], position["y"], info), info)
        if not (math.isclose(position["x"], cx) and math.isclose(position["y"], cy)):
            off_center.append(f"pose {index} at ({position['x']}, {position['y']}), center of its cell is ({cx}, {cy})")
        if position.get("z") != 0.0 or orientation != {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}:
            bad_pose.append(f"pose {index}: z = {position.get('z')!r}, orientation {orientation!r}")
    report.check(not off_center, "every pose is at its cell's center",
                 off_center[:3] + ["-> look at planner.cell_to_world (+ 0.5) and _cell_pose"])
    report.check(not bad_pose, "every pose has z = 0 and identity orientation (w = 1)",
                 bad_pose[:3] + ["-> look at planner._cell_pose"])

    problems = path_problems(cells, (0, 0), (2, 2), info, data)
    report.check(not problems, f"the cells {cells} form a valid path from (0, 0) to (2, 2)",
                 problems + ["-> if start/goal are wrong, look at world_to_cell in the handler; otherwise a_star"])
    best = bfs_moves((0, 0), (2, 2), info, data)
    report.check(len(cells) - 1 == best, f"the path takes the minimum {best} moves",
                 [f"it takes {len(cells) - 1} moves"])

    publishes = [topic for topic, _ in broker.published]
    report.check(publishes == ["/path"], "a successful plan publishes exactly once, on /path",
                 [f"publications: {publishes}"])
    report.check(bool(broker.published) and broker.published[0][1] == plan, "the /path message equals the plan",
                 [f"/path cells {poses_to_cells(broker.published[0][1], info) if broker.published else None}"])

    again = attempt(handler, plan_args((-0.99, 2.01), (0.49, 3.49)))
    report.check(not isinstance(again, Crash) and again[0] == reply[0],
                 "planning the same request again gives the same plan", [f"second reply {summarize(again, info)}"])
    report.check(len(broker.published) == 2, "the second plan publishes /path again",
                 [f"{len(broker.published)} publications in total"])
    same = attempt(handler, plan_args((-0.75, 2.25), (-0.75, 2.25)))
    report.check(not isinstance(same, Crash) and same[1] is True and "plan" in same[0]
                 and len(same[0]["plan"].get("poses", [])) == 1,
                 "start == goal gives exactly one pose", [f"got {summarize(same, info)}"])
    report.finish()


def test_plan_path_handler_fails_cleanly_without_publishing():
    report = Report("/plan_path handler on failures",
                    "planner.make_plan_path_handler: the no-map check, _pose_xy validation, the is_free checks on "
                    "BOTH start and goal, 'if not path_cells', and publishing /path only after success. If "
                    "test_geometry or test_a_star also fail, fix those first: this handler calls them")
    handler, broker, _ = make_handler()
    reply = attempt(handler, plan_args((0.5, 0.5), (1.5, 0.5)))
    report.check(not isinstance(reply, Crash) and reply[1] is False, "fails before any map has arrived",
                 [f"got {summarize(reply, None) if isinstance(reply, Crash) else reply!r}",
                  "-> the 'store.get() is None' check"])

    rows = ["S.#..",
            "..#?.",
            "..###",
            "...#G"]
    handler, broker, grid = make_handler(rows, resolution=2.0, origin_x=10.0, origin_y=-4.0)
    info = grid["info"]
    report.add(["  map (resolution 2, origin (10, -4), y grows downward; # is 100, ? is -1):"]
               + [f"    y{y}  {row}" for y, row in enumerate(rows)])
    center = lambda x, y: (10.0 + (x + 0.5) * 2.0, -4.0 + (y + 0.5) * 2.0)
    goal_ok = plan_args(center(0, 0), center(1, 0))["goal"]
    failures = [
        ("start on a 100 cell (2, 0)", plan_args(center(2, 0), center(0, 0)), "is_free(start_cell) check"),
        ("goal on a 100 cell (2, 1)", plan_args(center(0, 0), center(2, 1)), "is_free(goal_cell) check"),
        ("goal on a -1 unknown cell (3, 1)", plan_args(center(0, 0), center(3, 1)), "is_free: 0 <= occupancy"),
        ("goal left of the map, world x 9.99", plan_args(center(0, 0), (9.99, -3.0)), "world_to_cell floor / in_bounds"),
        ("goal past the far edge, world y 4.0", plan_args(center(0, 0), (11.0, 4.0)), "in_bounds: y < height"),
        ("start below the map, world y -4.01", plan_args((11.0, -4.01), center(0, 0)), "world_to_cell floor / in_bounds"),
        ("goal (4, 3) is walled off", plan_args(center(0, 0), center(4, 3)), "a_star returning None / 'if not path_cells'"),
        ("args is a list", [1, 2], "the isinstance(args, dict) check"),
        ("args has no start", {"goal": goal_ok}, "_pose_xy(start)"),
        ("start has no pose", {"start": {"header": {}}, "goal": goal_ok}, "_pose_xy: pose must be an object"),
        ("goal x is the string \"11\"", {"start": plan_args(center(0, 0), center(1, 0))["start"],
                                         "goal": {"pose": {"position": {"x": "11", "y": -3.0}}}}, "_pose_xy numeric check"),
        ("goal y is true", {"start": plan_args(center(0, 0), center(1, 0))["start"],
                            "goal": {"pose": {"position": {"x": 11.0, "y": True}}}}, "_pose_xy: bool excluded"),
        ("start x is NaN", {"start": {"pose": {"position": {"x": float("nan"), "y": -3.0}}}, "goal": goal_ok},
         "_pose_xy isfinite check"),
    ]
    for reason, args, culprit in failures:
        before = len(broker.published)
        reply = attempt(handler, args)
        if isinstance(reply, Crash):
            report.check(False, f"fails: {reason}", [f"crashed instead of returning result False: {reply!r}",
                                                     f"-> {culprit}"])
            continue
        detail = [f"got {summarize(reply, info)}"]
        if len(broker.published) != before:
            detail.append("and it published /path")
        cells = poses_to_cells(reply[0]["plan"], info) if reply[1] is True and "plan" in reply[0] else None
        crossed = [cell for cell in cells if not oracle_free(cell, info, grid["data"])] if isinstance(cells, list) else []
        if crossed:
            detail.append(f"-> the returned path goes through {describe_cell(crossed[0], info, grid['data'])}: "
                          f"is_free / neighbors (see the test_geometry failures)")
        detail.append(f"-> {culprit}")
        report.check(reply[1] is False and len(broker.published) == before, f"fails: {reason}", detail)

    reply = attempt(handler, plan_args(center(0, 0), center(1, 2)))
    report.check(not isinstance(reply, Crash) and reply[1] is True,
                 "after those failures, a valid plan (0, 0) -> (1, 2) on the same map still succeeds",
                 [f"got {summarize(reply, info)}"])
    report.finish()
