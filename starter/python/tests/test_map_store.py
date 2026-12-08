"""Direct tests of src/map_store.py: validate_map() and MapStore. No runtime needed."""

import copy

from planning_support import Crash, Report, attempt, grid_from_rows, map_publication

import map_store

SPEC_MAP = {"header": {"frame_id": "map"},
            "info": {"resolution": 0.5, "width": 4, "height": 3,
                     "origin": {"position": {"x": -1.0, "y": 2.0, "z": 0.0},
                                "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}}},
            "data": [0, 0, 100, 0, 0, 0, 0, 0, 0, 0, 0, 0]}


def broken(change):
    grid = copy.deepcopy(SPEC_MAP)
    change(grid)
    return grid


def test_validate_map_accepts_spec_example_and_edge_values():
    report = Report("map_store.validate_map accepting valid maps",
                    "map_store.validate_map and its helpers integer() / number() / object_field(): a check that is "
                    "too strict (e.g. rejecting int resolution, negative origin, or occupancy -1/127)")
    grid = copy.deepcopy(SPEC_MAP)
    result = attempt(map_store.validate_map, grid)
    report.check(result is grid, "the spec's example map is accepted and returned unchanged (same object)",
                 [f"got {result!r}" if isinstance(result, Crash) else "returned a different object"])
    edge = grid_from_rows(["?#.", "..."], resolution=1, origin_x=-5, origin_y=-7.5)
    edge["data"][2] = 127
    result = attempt(map_store.validate_map, edge)
    report.check(result is edge, "int resolution 1, origin (-5, -7.5), occupancies -1, 100, 127 are valid",
                 [f"got {result!r}"])
    single = grid_from_rows(["."], resolution=0.01)
    result = attempt(map_store.validate_map, single)
    report.check(result is single, "a 1x1 map with resolution 0.01 is valid", [f"got {result!r}"])
    report.finish()


def test_validate_map_rejects_each_malformed_field():
    report = Report("map_store.validate_map rejecting malformed maps",
                    "the helper named on each FAIL row: integer() (bool excluded, positive means > 0), number() "
                    "(finite, positive), object_field(), and validate_map's data checks (list, exact length "
                    "width * height, every entry an integer)")
    cases = [
        ("msg is not an object", [1, 2, 3], "object_field(msg)"),
        ("msg is None", None, "object_field(msg)"),
        ("missing header", broken(lambda g: g.pop("header")), "object_field(header)"),
        ("header is a string", broken(lambda g: g.update(header="map")), "object_field(header)"),
        ("missing info", broken(lambda g: g.pop("info")), "object_field(info)"),
        ("resolution 0", broken(lambda g: g["info"].update(resolution=0)), "number(resolution, positive)"),
        ("resolution -0.5", broken(lambda g: g["info"].update(resolution=-0.5)), "number(resolution, positive)"),
        ("resolution \"0.5\"", broken(lambda g: g["info"].update(resolution="0.5")), "number(resolution)"),
        ("resolution true", broken(lambda g: g["info"].update(resolution=True)), "number(): bool excluded"),
        ("resolution inf", broken(lambda g: g["info"].update(resolution=float("inf"))), "number(): isfinite"),
        ("resolution nan", broken(lambda g: g["info"].update(resolution=float("nan"))), "number(): isfinite"),
        ("width 0 (data still 12 long)", broken(lambda g: g["info"].update(width=0)), "integer(width, positive)"),
        ("width 0 with empty data", broken(lambda g: (g["info"].update(width=0), g.update(data=[]))),
         "integer(width, positive): must be > 0, not >= 0"),
        ("height 0 with empty data", broken(lambda g: (g["info"].update(height=0), g.update(data=[]))),
         "integer(height, positive): must be > 0, not >= 0"),
        ("width 4.0 (a float)", broken(lambda g: g["info"].update(width=4.0)), "integer(width)"),
        ("width true", broken(lambda g: g["info"].update(width=True)), "integer(): bool excluded"),
        ("height -3", broken(lambda g: g["info"].update(height=-3)), "integer(height, positive)"),
        ("height missing", broken(lambda g: g["info"].pop("height")), "integer(height)"),
        ("origin missing", broken(lambda g: g["info"].pop("origin")), "object_field(info.origin)"),
        ("origin.position missing", broken(lambda g: g["info"]["origin"].pop("position")),
         "object_field(info.origin.position)"),
        ("origin.position.x \"-1\"", broken(lambda g: g["info"]["origin"]["position"].update(x="-1")),
         "number(position.x)"),
        ("origin.position.y missing", broken(lambda g: g["info"]["origin"]["position"].pop("y")),
         "number(position.y)"),
        ("data missing", broken(lambda g: g.pop("data")), "validate_map: data must be a list"),
        ("data is a string", broken(lambda g: g.update(data="000")), "validate_map: data must be a list"),
        ("data one entry short", broken(lambda g: g["data"].pop()), "validate_map: len(data) != width * height"),
        ("data one entry long", broken(lambda g: g["data"].append(0)), "validate_map: len(data) != width * height"),
        ("data[5] = 0.5", broken(lambda g: g["data"].__setitem__(5, 0.5)), "integer(data[i])"),
        ("data[11] = false", broken(lambda g: g["data"].__setitem__(11, False)), "integer(): bool excluded"),
        ("data[0] = \"0\"", broken(lambda g: g["data"].__setitem__(0, "0")), "integer(data[i])"),
        ("data[3] = null", broken(lambda g: g["data"].__setitem__(3, None)), "integer(data[i])"),
    ]
    for reason, grid, culprit in cases:
        result = attempt(map_store.validate_map, grid)
        raised_value_error = isinstance(result, Crash) and isinstance(result.error, ValueError)
        if raised_value_error:
            report.check(True, f"rejects: {reason}")
        elif isinstance(result, Crash):
            report.check(False, f"rejects: {reason}",
                         [f"raised {type(result.error).__name__} instead of ValueError: {result.error}",
                          f"-> check {culprit}"])
        else:
            report.check(False, f"rejects: {reason}", [f"was ACCEPTED -> check {culprit}"])
    report.finish()


def test_map_store_keeps_latest_valid_map_and_ignores_bad_or_unrelated_messages():
    report = Report("map_store.MapStore",
                    "MapStore.send: ignore anything but op 'publish' on topic '/map'; validate_map the msg; on "
                    "ValueError keep the old map; otherwise REPLACE the stored map. MapStore.get returns it")
    store = map_store.MapStore()
    first = copy.deepcopy(SPEC_MAP)
    second = grid_from_rows(["...", "#.."], resolution=0.25, origin_x=3.0)
    other = grid_from_rows(["..", ".."])

    def describe(value):
        if value is None:
            return "None"
        if value == first:
            return "the first map (4x3)"
        if value == second:
            return "the second map (3x2)"
        if value == other:
            return "the 2x2 map sent on another topic or op"
        return repr(value)[:80]

    steps = [
        ("a new MapStore holds no map", None, None),
        ("valid /map publication is stored", map_publication(first), first),
        ("invalid /map (width 0) is ignored", map_publication(broken(lambda g: g["info"].update(width=0))), first),
        ("/map publish without msg is ignored", {"op": "publish", "topic": "/map"}, first),
        ("valid map on /not_map is ignored", {"op": "publish", "topic": "/not_map", "msg": other}, first),
        ("op 'status' on /map is ignored", {"op": "status", "topic": "/map", "msg": other}, first),
        ("a later valid /map replaces the stored one", map_publication(second), second),
    ]
    for label, message, expected in steps:
        sent = None if message is None else attempt(store.send, message)
        got = attempt(store.get)
        if isinstance(sent, Crash):
            report.check(False, label, [f"send() crashed: {sent!r}"])
        else:
            report.check(got == expected, label, [f"store.get() should be {describe(expected)}",
                                                  f"store.get() is        {describe(got)}"])
    report.add(["  (the steps run in order on one MapStore)"])
    report.finish()
