"""Direct tests of src/heap.py and src/services/heap_service.py. No runtime needed."""

import random

from planning_support import (Crash, Report, attempt, first_difference, heap_violation, is_min_heap,
                              multiset_difference)

import heap
from services import heap_service


def random_lists(seed, count=200, max_len=40):
    rng = random.Random(seed)
    cases = [[], [7], [2, 2, 2, 2], list(range(10)), list(range(10, 0, -1)), [0.5, -0.5, 0, -3, 3.25]]
    for _ in range(count):
        length = rng.randint(0, max_len)
        if rng.random() < 0.5:
            cases.append([rng.randint(-20, 20) for _ in range(length)])
        else:
            cases.append([round(rng.uniform(-100, 100), 2) for _ in range(length)])
    return cases


def in_place_case(report, function, label, values, args, expected):
    got = list(values)
    result = attempt(function, got, *args)
    if isinstance(result, Crash):
        return report.check(False, label, [repr(result)])
    return report.check(got == expected, label, [f"expected {expected}", f"got      {got}",
                                                 first_difference(expected, got)])


def test_sift_up_bubbles_new_minimum_to_root_and_stops_early():
    report = Report("heap.sift_up", "heap.sift_up: compare heap[index] with heap[_parent(index)] using <, swap, "
                                    "move index to the parent, stop at the root (index 0); _parent(i) = (i - 1) // 2")
    cases = [
        ([1, 3, 5, 7, 9, 6, 0], 6, [0, 3, 1, 7, 9, 6, 5], "0 at a leaf must rise to the root"),
        ([1, 3, 5, 7, 9, 6, 4], 6, [1, 3, 4, 7, 9, 6, 5], "4 rises one level, then stops under 1"),
        ([5, 8, 9, 2], 3, [2, 5, 9, 8], "2 at index 3 rises through index 1 to the root"),
        ([1, 3, 2, 4], 3, [1, 3, 2, 4], "4 is not smaller than its parent 3, so nothing moves"),
        ([4, 8, 9], 0, [4, 8, 9], "sift_up at the root never moves anything"),
        ([3, 3], 1, [3, 3], "an equal value stays put"),
    ]
    for values, index, expected, why in cases:
        in_place_case(report, heap.sift_up, f"sift_up({values}, {index}): {why}", values, (index,), expected)
    report.finish()


def test_sift_down_swaps_with_smaller_child_and_honors_size():
    report = Report("heap.sift_down", "heap.sift_down: children are 2i+1 and 2i+2; both must be < size; swap with "
                                      "the SMALLER child; stop when not larger than it; size defaults to len(heap)")
    cases = [
        ([9, 2, 1, 5, 6, 3, 4], 0, None, [1, 2, 3, 5, 6, 9, 4], "9 follows the smaller child down two levels"),
        ([9, 1, 2, 0, 0], 0, 3, [1, 9, 2, 0, 0], "size=3: indices 3 and 4 are outside the heap"),
        ([5, 3, 1], 0, 2, [3, 5, 1], "size=2: the right child at index 2 is outside the heap"),
        ([1, 5, 3], 0, None, [1, 5, 3], "a root smaller than both children stays"),
        ([6, 2, 5, 1, 3], 1, None, [6, 1, 5, 2, 3], "sift_down from index 1 only touches its subtree"),
        ([4, 7], 0, None, [4, 7], "only a left child, already larger"),
        ([7, 4], 0, None, [4, 7], "only a left child, smaller: swap"),
    ]
    for values, index, size, expected, why in cases:
        args = (index,) if size is None else (index, size)
        in_place_case(report, heap.sift_down, f"sift_down({values}, {', '.join(map(str, args))}): {why}",
                      values, args, expected)
    report.finish()


def test_heapify_builds_valid_heap_and_preserves_values():
    report = Report("heap.heapify", "heap.heapify: copy the input, call sift_down(heap, i, n) for i from n // 2 - 1 "
                                    "DOWN to 0; or heap.sift_down itself")
    for items in random_lists(seed=1):
        original = list(items)
        result = attempt(heap.heapify, items)
        problems = []
        if isinstance(result, Crash):
            problems.append(repr(result))
        else:
            if items != original:
                problems.append(f"the input list was changed to {items}")
            if result is items:
                problems.append("returned the input list itself instead of a new list")
            if heap_violation(result):
                problems.append(heap_violation(result))
            if sorted(result) != sorted(original):
                problems.append(f"values changed: {multiset_difference(original, result)}")
        report.check(not problems, f"heapify({original})", [f"got {result}"] + problems, size=len(original))
    report.finish()


def test_heap_push_then_pop_returns_ascending_order():
    report = Report("heap.heap_push / heap.heap_pop",
                    "heap_push: append then sift_up(len - 1); heap_pop: save heap[0], pop the last item, "
                    "move it to index 0, sift_down(heap, 0); or the sift functions themselves")
    for items in random_lists(seed=2, count=100):
        h, problems = [], []
        for item in items:
            result = attempt(heap.heap_push, h, item)
            if isinstance(result, Crash) or heap_violation(h):
                problems.append(f"after pushing {item}: heap is {h}; " + (repr(result) if isinstance(result, Crash)
                                                                            else heap_violation(h)))
                break
        if not problems and sorted(h) != sorted(items):
            problems.append(f"after all pushes the heap holds different values: {multiset_difference(items, h)}")
        popped = []
        while not problems and h:
            before = list(h)
            value = attempt(heap.heap_pop, h)
            if isinstance(value, Crash):
                problems.append(f"popping from {before}: {value!r}")
                break
            popped.append(value)
            if heap_violation(h):
                problems.append(f"after popping {value!r} from {before}: {heap_violation(h)}")
        if not problems and popped != sorted(items):
            problems.append(f"popped {popped}; {first_difference(sorted(items), popped)}")
        report.check(not problems, f"push each of {items}, then pop until empty", problems, size=len(items))
    report.finish()


def test_heap_pop_on_empty_heap_raises_index_error():
    report = Report("heap.heap_pop edge cases", "heap.heap_pop: raise IndexError when empty; a 1-item heap must "
                                                "become [] (only move the last item to the root if items remain)")
    result = attempt(heap.heap_pop, [])
    raised = isinstance(result, Crash) and isinstance(result.error, IndexError)
    report.check(raised, "heap_pop([]) raises IndexError", [f"got {result!r}"])
    single = [42]
    result = attempt(heap.heap_pop, single)
    report.check(result == 42 and single == [], "heap_pop([42]) returns 42 and leaves []",
                 [f"returned {result!r}, heap is now {single}"])
    pair = [1, 5]
    result = attempt(heap.heap_pop, pair)
    report.check(result == 1 and pair == [5], "heap_pop([1, 5]) returns 1 and leaves [5]",
                 [f"returned {result!r}, heap is now {pair}"])
    report.finish()


def test_heap_sort_matches_sorted_and_leaves_input_untouched():
    report = Report("heap.heap_sort", "heap.heap_sort: heapify, then heap_pop until empty; if heapify/push/pop "
                                      "tests also fail, start there")
    for items in random_lists(seed=3):
        original = list(items)
        result = attempt(heap.heap_sort, items)
        problems = []
        if items != original:
            problems.append(f"the input list was changed to {items}")
        if result != sorted(original):
            problems.append(f"got {result}; {first_difference(sorted(original), result)}")
        report.check(not problems, f"heap_sort({original})", problems, size=len(original))
    report.finish()


def test_heap_sort_orders_priority_cell_tuples_like_the_planner_uses():
    report = Report("heap.heap_sort on (priority, cell) tuples",
                    "heap comparisons (< and >) in sift_up / sift_down: tuples compare priority first, then cell")
    frontier = [(5, (0, 0)), (3, (2, 1)), (3, (1, 4)), (7, (0, 1)), (3, (1, 2)), (4, (9, 9))]
    result = attempt(heap.heap_sort, frontier)
    report.check(result == sorted(frontier), f"heap_sort({frontier})",
                 [f"expected {sorted(frontier)}", f"got      {result}", first_difference(sorted(frontier), result)])
    rng = random.Random(4)
    for _ in range(100):
        entries = [(rng.randint(0, 6), (rng.randint(0, 4), rng.randint(0, 4))) for _ in range(rng.randint(1, 25))]
        result = attempt(heap.heap_sort, entries)
        report.check(result == sorted(entries), f"heap_sort({entries})",
                     [f"got {result}", first_difference(sorted(entries), result)], size=len(entries))
    report.finish()


def test_heap_services_return_results_and_reject_bad_input():
    report = Report("/heapify and /heap_sort handlers",
                    "services/heap_service.py: _extract_numbers (key name, list check, bool excluded), "
                    "_heapify_handler uses 'values' -> {'heap'}, _heap_sort_handler uses 'numbers' -> {'sorted'}")
    reply = attempt(heap_service._heapify_handler, {"values": [5, -1, 3.5, 2, 2]})
    ok = (not isinstance(reply, Crash) and reply[1] is True and isinstance(reply[0].get("heap"), list)
          and is_min_heap(reply[0]["heap"]) and sorted(reply[0]["heap"]) == [-1, 2, 2, 3.5, 5])
    report.check(ok, "/heapify {'values': [5, -1, 3.5, 2, 2]} -> result true, a min-heap of the same values",
                 [f"got {reply!r}"])
    for numbers, expected in [([3, -1, 2.5, 3], [-1, 2.5, 3, 3]), ([], [])]:
        reply = attempt(heap_service._heap_sort_handler, {"numbers": numbers})
        ok = not isinstance(reply, Crash) and reply[1] is True and reply[0] == {"sorted": expected}
        report.check(ok, f"/heap_sort {{'numbers': {numbers}}} -> result true, sorted {expected}", [f"got {reply!r}"])
    bad_cases = [
        (heap_service._heapify_handler, {"numbers": [1, 2]}, "/heapify needs the key 'values'"),
        (heap_service._heapify_handler, {"values": [1, True]}, "/heapify rejects a bool"),
        (heap_service._heap_sort_handler, {"values": [1, 2]}, "/heap_sort needs the key 'numbers'"),
        (heap_service._heap_sort_handler, {"numbers": [1, "2"]}, "/heap_sort rejects a string"),
        (heap_service._heap_sort_handler, {"numbers": [1, False]}, "/heap_sort rejects a bool"),
        (heap_service._heap_sort_handler, {"numbers": None}, "/heap_sort rejects null"),
        (heap_service._heap_sort_handler, {"numbers": {"a": 1}}, "/heap_sort rejects an object"),
        (heap_service._heap_sort_handler, [3, 1, 2], "/heap_sort rejects args that are not an object"),
        (heap_service._heap_sort_handler, None, "/heap_sort rejects null args"),
    ]
    for handler, args, why in bad_cases:
        reply = attempt(handler, args)
        ok = not isinstance(reply, Crash) and reply[1] is False
        report.check(ok, f"{why}: args {args!r} -> result false", [f"got {reply!r}"])
    report.finish()
