"""Direct tests of planner.a_star(). No runtime needed."""

import random

from planning_support import Report, attempt, check_path, find_char, grid_from_rows, oracle_free

import planner

LOOK_AT = ("planner.a_star and calculate_path (the -> lines above name the likely part); if the geometry or heap "
           "tests also fail, fix those first, since a_star depends on neighbors, is_free and heap_sort")


def plan_case(report, rows, label, start=None, goal=None, expected=None, size=0):
    grid = grid_from_rows(rows)
    start = start if start is not None else find_char(rows, "S")
    goal = goal if goal is not None else find_char(rows, "G")
    path = attempt(planner.a_star, start, goal, grid["info"], grid["data"])
    return check_path(report, f"{label}, start {start} -> goal {goal}", path, start, goal,
                      grid["info"], grid["data"], expected, size)


def test_a_star_start_equals_goal_and_adjacent_goal():
    report = Report("a_star trivial cases", "a_star's start == goal shortcut and calculate_path (start and goal "
                                            "included, in order start -> goal); otherwise " + LOOK_AT)
    rows = ["...", "...", "..."]
    plan_case(report, rows, "start == goal returns [start]", (1, 1), (1, 1), [(1, 1)])
    plan_case(report, rows, "adjacent goal to the east", (0, 0), (1, 0), [(0, 0), (1, 0)])
    plan_case(report, rows, "adjacent goal to the north (y - 1)", (2, 2), (2, 1), [(2, 2), (2, 1)])
    plan_case(report, rows, "two moves in a straight line", (0, 1), (2, 1), [(0, 1), (1, 1), (2, 1)])
    report.finish()


def test_a_star_detours_around_wall_with_minimum_moves():
    report = Report("a_star wall detour", LOOK_AT)
    rows = ["S....",
            "####.",
            "G...."]
    expected = [(0, 0), (1, 0), (2, 0), (3, 0), (4, 0), (4, 1), (4, 2), (3, 2), (2, 2), (1, 2), (0, 2)]
    plan_case(report, rows, "the only shortest route goes through the gap at (4, 1)", expected=expected)
    report.finish()


def test_a_star_escapes_cup_where_heuristic_points_the_wrong_way():
    report = Report("a_star cup escape", LOOK_AT)
    rows = ["...G...",
            ".#####.",
            ".#...#.",
            ".#.S.#.",
            ".#...#.",
            ".##.##.",
            "......."]
    plan_case(report, rows, "escape the cup through (3, 5): 15 moves")
    report.finish()


def test_a_star_returns_none_when_goal_is_sealed_off_by_walls_or_unknown():
    report = Report("a_star unreachable goals", "a path through a blocked cell means is_free / neighbors lets it "
                                                "through; a crash or hang means the loop does not end when the "
                                                "frontier runs out (a_star must return None)")
    walled = [".....",
              ".###.",
              ".#G#.",
              ".###.",
              "S...."]
    plan_case(report, walled, "goal enclosed by 100s")
    plan_case(report, ["S.???",
                       "..?G?",
                       "..???"], "goal enclosed by -1 (unknown) cells")
    plan_case(report, walled, "start enclosed by walls", start=(2, 2), goal=(0, 0))
    plan_case(report, ["S.#..",
                       "..#.G",
                       "..#.."], "a full wall column splits the map")
    report.finish()


def test_a_star_matches_bfs_on_random_maps():
    report = Report("a_star on 300 random maps", LOOK_AT)
    rng = random.Random(511)
    for trial in range(300):
        width, height = rng.randint(2, 12), rng.randint(2, 12)
        density = rng.choice([0.0, 0.1, 0.25, 0.35, 0.45])
        rows = ["".join("#" if rng.random() < density else "." for _ in range(width)) for _ in range(height)]
        grid = grid_from_rows(rows)
        free = [(x, y) for y in range(height) for x in range(width) if oracle_free((x, y), grid["info"], grid["data"])]
        if not free:
            continue
        start, goal = rng.choice(free), rng.choice(free)
        plan_case(report, rows, f"trial {trial} ({width}x{height})", start, goal, size=width * height)
    report.finish()
