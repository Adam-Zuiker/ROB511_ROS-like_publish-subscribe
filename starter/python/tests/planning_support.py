"""Shared helpers for the planning tests. Not a test file itself (name does not start with test_).

Everything here is deliberately independent of src/planner.py, so a bug in the
planner cannot also corrupt the reference answers the tests compare against.

Failure output: a test collects its checks in a Report, which prints a table of
every case (so a pattern is visible), a "where to look" line, and for paths a
drawing of the path on the map. Failed checks print without a Python traceback;
a crash inside src/ prints its traceback plus the src/ line that raised.
"""

from __future__ import annotations

import logging
import math
import sys
import traceback
from collections import Counter, deque
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

SRC = Path(__file__).resolve().parent.parent / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

Cell = Tuple[int, int]

FREE_CHARS = {".": 0, "S": 0, "G": 0}
BLOCKED_CHARS = {"#": 100, "?": -1}
MAX_REPORT_LINES = 56


# -- failure reporting ----------------------------------------------------------------

class TestFailure(AssertionError):
    """A failed check. Printed as its message only, without a traceback."""


def where_in_src(tb: Any) -> str:
    prefix = str(SRC) + "/"
    frames = [f for f in traceback.extract_tb(tb) if str(Path(f.filename).resolve()).startswith(prefix)]
    if not frames:
        return ""
    frame = frames[-1]
    return f"src/{str(Path(frame.filename).resolve())[len(prefix):]} line {frame.lineno}, in {frame.name}()"


def _excepthook(kind: type, error: BaseException, tb: Any) -> None:
    if isinstance(error, TestFailure):
        print(str(error), flush=True)
        return
    traceback.print_exception(kind, error, tb, file=sys.stdout)
    where = where_in_src(tb)
    print(f"\nCRASH (not a failed check): {kind.__name__}: {error}", flush=True)
    if where:
        print(f"  raised in {where}", flush=True)


sys.excepthook = _excepthook
logging.getLogger().addHandler(logging.NullHandler())


class Crash:
    """What attempt() returns when the call raised: never equal to a real result."""

    def __init__(self, error: BaseException) -> None:
        self.error = error
        self.where = where_in_src(error.__traceback__)

    def __eq__(self, other: object) -> bool:
        return False

    __hash__ = object.__hash__

    def __repr__(self) -> str:
        text = f"CRASHED {type(self.error).__name__}: {self.error}"
        return f"{text} (at {self.where})" if self.where else text


def attempt(function: Callable[..., Any], *args: Any, **kwargs: Any) -> Any:
    try:
        return function(*args, **kwargs)
    except Exception as error:
        return Crash(error)


class Report:
    """Collects checks for one test; finish() raises TestFailure if any failed."""

    def __init__(self, title: str, look_at: str = "") -> None:
        self.title = title
        self.look_at = look_at
        self.rows: List[Tuple[bool, str, List[str], int, List[str]]] = []
        self.extra: List[str] = []

    def check(self, ok: Any, text: str, detail: Sequence[str] = (), size: int = 0,
              drawing: Sequence[str] = ()) -> bool:
        self.rows.append((bool(ok), text, list(detail), size, list(drawing)))
        return bool(ok)

    def add(self, lines: Sequence[str]) -> None:
        self.extra.extend(lines)

    @property
    def failed(self) -> int:
        return sum(1 for ok, *_ in self.rows if not ok)

    def finish(self) -> None:
        if not self.failed:
            return
        failing = [row for row in self.rows if not row[0]]
        lines = [f"FAILED {self.title}: {len(failing)} of {len(self.rows)} checks failed", ""]
        if len(self.rows) <= 20:
            shown = self.rows
        else:
            shown = sorted(failing, key=lambda row: row[3])[:6]
            lines.append(f"  showing the {len(shown)} smallest failing cases of {len(failing)}; "
                         f"{len(self.rows) - len(failing)} other cases passed")
        for ok, text, detail, _, _ in shown:
            lines.append(f"  {'ok  ' if ok else 'FAIL'}  {text}")
            if not ok:
                lines.extend(f"          {line}" for line in detail)
        drawing = next((row[4] for row in shown if not row[0] and row[4]), [])
        for block in (drawing, self.extra):
            if block:
                lines.append("")
                lines.extend(block)
        footer = [""]
        if self.look_at:
            footer.append(f"WHERE TO LOOK: {self.look_at}")
        if len(lines) + len(footer) > MAX_REPORT_LINES:
            keep = MAX_REPORT_LINES - len(footer) - 1
            lines = lines[:keep] + [f"  ... ({len(lines) - keep} more lines cut)"]
        raise TestFailure("\n".join(lines + footer))


def first_difference(expected: Sequence[Any], got: Any) -> str:
    if isinstance(got, Crash):
        return repr(got)
    if not isinstance(got, (list, tuple)):
        return f"expected a list, got {type(got).__name__}: {got!r}"
    for index, (a, b) in enumerate(zip(expected, got)):
        if a != b:
            return f"first difference at index {index}: expected {a!r}, got {b!r}"
    if len(expected) != len(got):
        return f"expected {len(expected)} items, got {len(got)}"
    return "no difference"


def multiset_difference(expected: Sequence[Any], got: Sequence[Any]) -> str:
    want, have = Counter(expected), Counter(got)
    missing, extra = list((want - have).elements()), list((have - want).elements())
    parts = ([f"missing {missing}"] if missing else []) + ([f"extra {extra}"] if extra else [])
    return ", ".join(parts)


def heap_violation(values: Sequence[Any]) -> str:
    for index in range(1, len(values)):
        parent = (index - 1) // 2
        if values[parent] > values[index]:
            return (f"heap[{parent}]={values[parent]!r} is larger than its child heap[{index}]={values[index]!r} "
                    f"(children of i are 2i+1 and 2i+2)")
    return ""


def is_min_heap(values: Sequence[Any]) -> bool:
    return not heap_violation(values)


# -- maps ------------------------------------------------------------------------------

def make_info(width: int, height: int, resolution: float = 1.0,
              origin_x: float = 0.0, origin_y: float = 0.0) -> Dict[str, Any]:
    return {
        "resolution": resolution,
        "width": width,
        "height": height,
        "origin": {
            "position": {"x": origin_x, "y": origin_y, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        },
    }


def grid_from_rows(rows: Sequence[str], resolution: float = 1.0,
                   origin_x: float = 0.0, origin_y: float = 0.0) -> Dict[str, Any]:
    """rows[y][x] is cell (x, y). '.', 'S', 'G' are free; '#' is 100; '?' is -1 (unknown)."""
    codes = {**FREE_CHARS, **BLOCKED_CHARS}
    width = len(rows[0])
    if any(len(row) != width for row in rows):
        raise ValueError("grid_from_rows: ragged rows")
    data = [codes[ch] for row in rows for ch in row]
    return {"header": {"frame_id": "map"},
            "info": make_info(width, len(rows), resolution, origin_x, origin_y),
            "data": data}


def find_char(rows: Sequence[str], ch: str) -> Cell:
    for y, row in enumerate(rows):
        if ch in row:
            return row.index(ch), y
    raise ValueError(f"{ch!r} not in grid")


def oracle_in_bounds(cell: Cell, info: Dict[str, Any]) -> bool:
    x, y = cell
    return 0 <= x < info["width"] and 0 <= y < info["height"]


def oracle_free(cell: Cell, info: Dict[str, Any], data: List[int]) -> bool:
    if not oracle_in_bounds(cell, info):
        return False
    x, y = cell
    return 0 <= data[y * info["width"] + x] < 50


def bfs_path(start: Cell, goal: Cell, info: Dict[str, Any], data: List[int]) -> Optional[List[Cell]]:
    """One shortest 4-connected path from start to goal, or None if unreachable."""
    if not (oracle_free(start, info, data) and oracle_free(goal, info, data)):
        return None
    came_from: Dict[Cell, Optional[Cell]] = {start: None}
    queue = deque([start])
    while queue:
        cell = queue.popleft()
        if cell == goal:
            path = [cell]
            while came_from[path[-1]] is not None:
                path.append(came_from[path[-1]])
            return path[::-1]
        x, y = cell
        for nxt in ((x, y - 1), (x, y + 1), (x - 1, y), (x + 1, y)):
            if nxt not in came_from and oracle_free(nxt, info, data):
                came_from[nxt] = cell
                queue.append(nxt)
    return None


def bfs_moves(start: Cell, goal: Cell, info: Dict[str, Any], data: List[int]) -> Optional[int]:
    """Minimum number of 4-connected moves from start to goal, or None if unreachable."""
    path = bfs_path(start, goal, info, data)
    return None if path is None else len(path) - 1


def path_problems(path: Any, start: Cell, goal: Cell,
                  info: Dict[str, Any], data: List[int]) -> List[str]:
    """Every way `path` breaks the spec's path rules; an empty list means it is valid.

    Optimality (minimum moves) is checked separately against bfs_moves().
    """
    if isinstance(path, Crash):
        return [repr(path)]
    if not path:
        return [f"path is empty or None: {path!r}"]
    problems: List[str] = []
    if path[0] != start:
        problems.append(f"path starts at {path[0]}, expected start {start}")
    if path[-1] != goal:
        problems.append(f"path ends at {path[-1]}, expected goal {goal}")
    for index, cell in enumerate(path):
        if not oracle_free(cell, info, data):
            problems.append(f"path[{index}]={cell} is out of bounds or blocked")
    for index, (a, b) in enumerate(zip(path, path[1:])):
        if abs(a[0] - b[0]) + abs(a[1] - b[1]) != 1:
            problems.append(f"step {index}: {a} -> {b} is not a single 4-connected move")
    return problems


def describe_cell(cell: Cell, info: Dict[str, Any], data: List[int]) -> str:
    if not oracle_in_bounds(cell, info):
        return f"{cell} is outside the {info['width']}x{info['height']} map"
    value = data[cell[1] * info["width"] + cell[0]]
    kind = "free" if 0 <= value < 50 else "unknown, so blocked" if value < 0 else "blocked"
    return f"{cell} has occupancy {value} ({kind})"


def draw_grid(info: Dict[str, Any], data: List[int], path: Any = None,
              start: Optional[Cell] = None, goal: Optional[Cell] = None) -> List[str]:
    """The map as text, y growing downward. Path cells show their step number mod 10."""
    width, height = info["width"], info["height"]
    canvas = [["." if 0 <= data[y * width + x] < 50 else "?" if data[y * width + x] < 0 else "#"
               for x in range(width)] for y in range(height)]
    if isinstance(path, list):
        seen = set()
        for index, cell in enumerate(path):
            if not (isinstance(cell, tuple) and len(cell) == 2 and oracle_in_bounds(cell, info)):
                continue
            x, y = cell
            if cell in seen:
                canvas[y][x] = "*"
            elif not oracle_free(cell, info, data):
                canvas[y][x] = "!"
            else:
                canvas[y][x] = str(index % 10)
            seen.add(cell)
    for cell, mark in ((start, "S"), (goal, "G")):
        if cell is not None and oracle_in_bounds(cell, info) and canvas[cell[1]][cell[0]] in ".#?":
            canvas[cell[1]][cell[0]] = mark
    lines = ["     x " + "".join(str(x % 10) for x in range(width))]
    lines += [f"  y{y:<2}  " + "".join(row) for y, row in enumerate(canvas)]
    return lines


def side_by_side(left: List[str], right: List[str], left_title: str, right_title: str) -> List[str]:
    width = max(len(line) for line in left + [left_title]) + 4
    rows = [(left_title, right_title)] + list(zip(left, right))
    return ["  " + a.ljust(width) + b for a, b in rows]


GRID_LEGEND = ("  legend: 0-9 = path step number mod 10 (0 should be the start), S/G = start/goal when "
               "not on the path, * = visited twice, ! = path on a blocked cell, # wall, ? unknown, . free; "
               "y grows downward")


def diagnose_path(path: Any, start: Cell, goal: Cell, info: Dict[str, Any], data: List[int]) -> List[str]:
    """Symptom -> likely cause lines for a path that a_star returned."""
    best = bfs_path(start, goal, info, data)
    if isinstance(path, Crash):
        where = path.where or "the traceback"
        return [f"the crash is in {where}: fix that first (if it is in heap.py, test_heap shows the same bug)"]
    if path is None:
        if best is None:
            return []
        return [f"a_star returned None, but a {len(best) - 1}-move route exists: free cells are being "
                f"rejected (is_free / in_bounds / neighbors), or the search loop stops early or misses the goal check"]
    if not isinstance(path, list) or not path:
        return [f"a_star returned {path!r}: expected a non-empty list of (x, y) cells, or None"]
    notes: List[str] = []
    if best is None:
        notes.append("a_star found a path, but no route exists: blocked or outside cells are being let through "
                     "(is_free threshold or index, in_bounds, neighbors)")
    if path[0] == goal and path[-1] == start and start != goal:
        notes.append("the path is backwards (goal ... start): calculate_path does not reverse it")
    else:
        if path[0] != start:
            hint = (" - it begins next to the start, so calculate_path stops one cell early"
                    if abs(path[0][0] - start[0]) + abs(path[0][1] - start[1]) == 1 else "")
            notes.append(f"the path starts at {path[0]}, not the start {start}{hint}")
        if path[-1] != goal:
            notes.append(f"the path ends at {path[-1]}, not the goal {goal}")
    for index, cell in enumerate(path):
        if not oracle_free(cell, info, data):
            notes.append(f"path[{index}]: {describe_cell(cell, info, data)}: look at is_free (0 <= occupancy < 50, "
                         f"index y * width + x), in_bounds, neighbors")
            break
    for index, (a, b) in enumerate(zip(path, path[1:])):
        dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
        if dx == 1 and dy == 1:
            notes.append(f"step {index} {a} -> {b} is diagonal: neighbors offers a non-4-connected move")
            break
        if dx + dy == 0:
            notes.append(f"step {index} repeats cell {a}: calculate_path or the previous_cell links")
            break
        if dx + dy > 1:
            notes.append(f"step {index} {a} -> {b} jumps {dx + dy} cells: calculate_path or the previous_cell links")
            break
    if not notes and best is not None and len(path) > len(best):
        notes.append(f"the path is valid but takes {len(path) - 1} moves, the minimum is {len(best) - 1}: look at how "
                     f"the frontier minimum is chosen (heap_sort order, taking sorted[0]), f = g + h, "
                     f"manhattan_distance, the g-score update (g + 1, keep the smaller), and the stale-entry skip")
    return notes


def check_path(report: Report, label: str, path: Any, start: Cell, goal: Cell, info: Dict[str, Any],
               data: List[int], expected: Optional[List[Cell]] = None, size: int = 0) -> bool:
    """One report row for a_star's answer, with a drawing of the first failure."""
    best = bfs_path(start, goal, info, data)
    if best is None:
        ok = path is None
        why = "None (no route exists)"
    elif isinstance(path, list) and not path_problems(path, start, goal, info, data):
        ok = len(path) == len(best) and (expected is None or path == expected)
        why = f"a valid {len(best) - 1}-move path" + (f": {expected}" if expected else "")
    else:
        ok = False
        why = f"a valid {len(best) - 1}-move path"
    if ok:
        return report.check(True, label, size=size)
    got = repr(path) if isinstance(path, Crash) or path is None or len(repr(path)) <= 90 else f"{len(path)}-cell list"
    detail = [f"expected {why}", f"got      {got}"]
    detail += [f"-> {note}" for note in diagnose_path(path, start, goal, info, data)]
    if expected is not None and isinstance(path, list) and not diagnose_path(path, start, goal, info, data):
        detail.append(f"-> {first_difference(expected, path)} (a different shortest route than the only one possible)")
    drawing: List[str] = []
    if info["height"] <= 14 and not isinstance(path, Crash):
        left = draw_grid(info, data, path if isinstance(path, list) else None, start, goal)
        right = draw_grid(info, data, best, start, goal)
        drawing = [f"  {label}:"] + side_by_side(left, right, "your path", "a shortest path") + [GRID_LEGEND]
    return report.check(False, label, detail, size=size, drawing=drawing)


# -- requests and fakes ------------------------------------------------------------------

def pose(x: float, y: float) -> Dict[str, Any]:
    return {"header": {"frame_id": "map"},
            "pose": {"position": {"x": x, "y": y, "z": 0.0},
                     "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}}}


def plan_args(start_xy: Tuple[float, float], goal_xy: Tuple[float, float]) -> Dict[str, Any]:
    return {"start": pose(*start_xy), "goal": pose(*goal_xy), "tolerance": 0.0}


def world_to_cell_oracle(x: float, y: float, info: Dict[str, Any]) -> Cell:
    origin = info["origin"]["position"]
    return (math.floor((x - origin["x"]) / info["resolution"]),
            math.floor((y - origin["y"]) / info["resolution"]))


def cell_center_oracle(cell: Cell, info: Dict[str, Any]) -> Tuple[float, float]:
    origin = info["origin"]["position"]
    return (origin["x"] + (cell[0] + 0.5) * info["resolution"],
            origin["y"] + (cell[1] + 0.5) * info["resolution"])


def poses_to_cells(plan: Any, info: Dict[str, Any]) -> Any:
    """The cells a Path-like plan visits, or a string saying why it cannot be read."""
    try:
        return [world_to_cell_oracle(p["pose"]["position"]["x"], p["pose"]["position"]["y"], info)
                for p in plan["poses"]]
    except (KeyError, TypeError) as error:
        return f"unreadable plan ({type(error).__name__}: {error})"


class FakeBroker:
    """Stands in for broker.Broker: records every publish instead of routing it."""

    def __init__(self) -> None:
        self.published: List[Tuple[str, Any]] = []

    def publish(self, topic: str, msg: Any, *args: Any, **kwargs: Any) -> None:
        self.published.append((topic, msg))


def map_publication(grid: Any) -> Dict[str, Any]:
    return {"op": "publish", "topic": "/map", "msg": grid}
