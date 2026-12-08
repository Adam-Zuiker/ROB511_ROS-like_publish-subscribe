"""Direct tests of the grid geometry helpers in src/planner.py. No runtime needed."""

import math

from planning_support import Crash, Report, attempt, make_info

import planner

SPEC_INFO = make_info(4, 3, resolution=0.5, origin_x=-1.0, origin_y=2.0)


def close_pair(got, expected):
    return (isinstance(got, tuple) and len(got) == 2
            and math.isclose(got[0], expected[0], abs_tol=1e-9) and math.isclose(got[1], expected[1], abs_tol=1e-9))


def test_world_to_cell_floors_with_offset_origin_and_half_meter_cells():
    report = Report("planner.world_to_cell", "planner.world_to_cell: math.floor((x - origin.x) / resolution), same "
                                             "for y. If only the negative rows fail it is int()/round() instead of "
                                             "floor; if every row fails check the origin and resolution")
    cases = [
        ((-0.75, 2.25), (0, 0), "center of cell (0, 0)"),
        ((-1.0, 2.0), (0, 0), "exactly on the origin"),
        ((-0.5, 2.5), (1, 1), "exactly on a cell corner"),
        ((-0.51, 2.49), (0, 0), "just below a cell edge"),
        ((0.99, 3.49), (3, 2), "inside the last cell"),
        ((0.25, 3.25), (2, 2), "the spec's goal"),
        ((1.0, 3.5), (4, 3), "exactly on the far edge (outside)"),
        ((-1.01, 1.99), (-1, -1), "just left of and below the origin (negative)"),
        ((-2.2, 0.9), (-3, -3), "further outside (negative)"),
    ]
    for (x, y), expected, why in cases:
        got = attempt(planner.world_to_cell, x, y, SPEC_INFO)
        report.check(got == expected, f"world_to_cell({x}, {y}) -> {expected}   [{why}]", [f"got {got!r}"])
    info = make_info(5, 5, resolution=2.0, origin_x=3.0, origin_y=-4.0)
    got = attempt(planner.world_to_cell, 8.9, -3.9, info)
    report.check(got == (2, 0), "world_to_cell(8.9, -3.9) -> (2, 0)   [origin (3, -4), resolution 2]",
                 [f"got {got!r}"])
    report.add(["  (all rows use origin (-1, 2) and resolution 0.5 unless noted)"])
    report.finish()


def test_cell_to_world_returns_center_of_cell():
    report = Report("planner.cell_to_world", "planner.cell_to_world: origin.x + (cell_x + 0.5) * resolution, same "
                                             "for y. An error of 0.25 here means the + 0.5 is missing")
    for cell, expected in [((0, 0), (-0.75, 2.25)), ((3, 2), (0.75, 3.25)), ((2, 1), (0.25, 2.75)),
                           ((-1, 0), (-1.25, 2.25))]:
        got = attempt(planner.cell_to_world, cell, SPEC_INFO)
        detail = [f"got {got!r}"]
        if isinstance(got, tuple) and len(got) == 2:
            detail.append(f"off by ({got[0] - expected[0]:+g}, {got[1] - expected[1]:+g})")
        report.check(close_pair(got, expected), f"cell_to_world({cell}) -> {expected}", detail)
    for x in range(4):
        for y in range(3):
            world = attempt(planner.cell_to_world, (x, y), SPEC_INFO)
            back = world if isinstance(world, Crash) else attempt(planner.world_to_cell, *world, SPEC_INFO)
            if back != (x, y):
                report.check(False, f"cell ({x}, {y}) -> world -> cell returns ({x}, {y})",
                             [f"world {world!r} -> cell {back!r}"])
    report.add(["  (origin (-1, 2), resolution 0.5)"])
    report.finish()


def test_in_bounds_rejects_negative_and_edge_indices():
    report = Report("planner.in_bounds", "planner.in_bounds: 0 <= x < width and 0 <= y < height (strict < on the "
                                         "far edges, x paired with width and y with height)")
    for cell in [(0, 0), (3, 0), (0, 2), (3, 2), (1, 1)]:
        got = attempt(planner.in_bounds, cell, SPEC_INFO)
        report.check(got is True, f"in_bounds({cell}) -> True   [inside a 4 wide x 3 tall map]", [f"got {got!r}"])
    for cell in [(-1, 0), (0, -1), (4, 0), (0, 3), (4, 3), (-1, -1), (3, 3), (4, 2)]:
        got = attempt(planner.in_bounds, cell, SPEC_INFO)
        report.check(got is False, f"in_bounds({cell}) -> False  [outside a 4 wide x 3 tall map]", [f"got {got!r}"])
    report.finish()


def test_is_free_threshold_and_row_major_indexing():
    report = Report("planner.is_free", "planner.is_free: out of bounds -> False; occupancy = data[y * width + x]; "
                                       "free exactly when 0 <= occupancy < 50. Wrong only at 49/50/-1 -> threshold; "
                                       "wrong at several x/y -> the index formula")
    info = make_info(3, 2)
    data = [0, 49, 50,
            1, 100, -1]
    expected = {(0, 0): (True, "data[0] = 0"), (1, 0): (True, "data[1] = 49"), (2, 0): (False, "data[2] = 50"),
                (0, 1): (True, "data[3] = 1"), (1, 1): (False, "data[4] = 100"), (2, 1): (False, "data[5] = -1")}
    for cell, (free, why) in expected.items():
        got = attempt(planner.is_free, cell, info, data)
        report.check(got is free, f"is_free({cell}) -> {free}   [{why}, 3 wide x 2 tall]", [f"got {got!r}"])
    for cell in [(3, 0), (-1, 1), (0, 2), (0, -1)]:
        got = attempt(planner.is_free, cell, info, data)
        report.check(got is False, f"is_free({cell}) -> False  [outside the map]", [f"got {got!r}"])
    wide = make_info(4, 2)
    wide_data = [0, 100, 0, 0,
                 0, 0, 0, 100]
    for cell, free, why in [((1, 0), False, "data[1] = 100"), ((0, 1), True, "data[4] = 0"),
                            ((3, 1), False, "data[7] = 100"), ((3, 0), True, "data[3] = 0")]:
        got = attempt(planner.is_free, cell, wide, wide_data)
        report.check(got is free, f"is_free({cell}) -> {free}   [{why}, 4 wide x 2 tall]", [f"got {got!r}"])
    report.finish()


def test_neighbors_are_four_connected_free_and_in_bounds():
    report = Report("planner.neighbors", "planner.neighbors: exactly (x, y-1), (x, y+1), (x-1, y), (x+1, y), each "
                                         "kept only if is_free (if is_free tests fail too, fix is_free first)")
    info = make_info(3, 3)
    open_data = [0] * 9
    walled = [0, 100, 0,
              -1, 0, 50,
              0, 0, 0]
    cases = [
        ((1, 1), open_data, [(0, 1), (1, 0), (1, 2), (2, 1)], "center of an open 3x3"),
        ((0, 0), open_data, [(0, 1), (1, 0)], "corner (0, 0) of an open 3x3"),
        ((2, 2), open_data, [(1, 2), (2, 1)], "corner (2, 2) of an open 3x3"),
        ((1, 0), open_data, [(0, 0), (1, 1), (2, 0)], "edge (1, 0) of an open 3x3"),
        ((1, 1), walled, [(1, 2)], "north = 100, west = -1, east = 50 are blocked"),
        ((0, 0), walled, [], "boxed in by (1, 0) = 100 and (0, 1) = -1"),
    ]
    for cell, data, expected, why in cases:
        got = attempt(planner.neighbors, cell, info, data)
        detail = [f"got {got!r}"]
        if isinstance(got, list):
            extra = sorted(set(got) - set(expected))
            missing = sorted(set(expected) - set(got))
            if extra:
                detail.append(f"should not include {extra}")
            if missing:
                detail.append(f"is missing {missing}")
            if len(got) != len(set(got)):
                detail.append("lists a cell twice")
        ok = isinstance(got, list) and sorted(got) == expected
        report.check(ok, f"neighbors({cell}) -> {expected} in any order   [{why}]", detail)
    report.finish()


def test_manhattan_distance_sums_absolute_axis_differences():
    report = Report("planner.manhattan_distance",
                    "planner.manhattan_distance: abs(x1 - x2) + abs(y1 - y2)")
    cases = [(((0, 0), (0, 0)), 0), (((1, 2), (4, -2)), 7), (((4, -2), (1, 2)), 7),
             (((-3, 5), (2, 1)), 9), (((0, 0), (0, 6)), 6), (((5, 0), (0, 0)), 5)]
    for (a, b), expected in cases:
        got = attempt(planner.manhattan_distance, a, b)
        report.check(got == expected, f"manhattan_distance({a}, {b}) -> {expected}", [f"got {got!r}"])
    report.finish()
