"""
Collision-free routes for a carried piece.

Pure geometry with no ROS dependency, so it can be tested on any machine.

Coordinates are in squares: (file, rank) with square centers on integers,
so a1 = (0, 0) and h8 = (7, 7).  Routes stay between the rank 1 and rank 8
center lines and do not pass outside the h-file, where the gantry has little
or no travel.  They may use the half square left of the a-file beside ranks
2-4 and 6-7 only: the gantry cannot reach left of the board at a5 (or a1, a8).
Captured pieces leave the board to the left of a7.

The route never comes closer than half a square to the center of another
piece.  It runs on a half-square grid (centers, edge midpoints, corners)
using only 0, 45 and 90 degree segments.  The stepper driver ramps X and Y
separately, so other angles would bow while accelerating.

A route always exists: the lines between squares are half a square from
every center and connect the whole board.
"""

import heapq
from typing import Iterable, List, Set, Tuple

Square = Tuple[int, int]
Point = Tuple[float, float]

# Grid nodes are in half squares: 2*file, 2*rank.  -1 and 15 are board edges.
_LO, _HI = -1, 15
_BOTTOM, _TOP = 0, 14     # rank 1 and rank 8 centers
_H_FILE = 14
# Heights at which the gantry can go half a square left of the a-file
_LEFT_OK = frozenset((2, 3, 4, 5, 6, 10, 11, 12))
_EXIT = (_LO, 12)         # left edge of the board beside a7
_CLEARANCE = 1.0          # half squares
_TURN_COST = 0.5          # each turn is a stop, so prefer fewer of them
_DIRECTIONS = ((1, 0), (-1, 0), (0, 1), (0, -1),
               (1, 1), (1, -1), (-1, 1), (-1, -1))


def segment_distance(a: Point, b: Point, p: Point) -> float:
    """Shortest distance from point p to the segment a-b."""
    abx, aby = b[0] - a[0], b[1] - a[1]
    length_sq = abx * abx + aby * aby
    t = 0.0
    if length_sq:
        t = ((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / length_sq
        t = max(0.0, min(1.0, t))
    dx = a[0] + t * abx - p[0]
    dy = a[1] + t * aby - p[1]
    return (dx * dx + dy * dy) ** 0.5


def _build_steps():
    """For every grid node: the steps from it, and the squares blocking each."""
    table = {}
    for x in range(_LO, _HI + 1):
        for y in range(_BOTTOM, _TOP + 1):
            if x < 0 and y not in _LEFT_OK:
                continue
            steps = table[(x, y)] = []
            for step in _DIRECTIONS:
                nxt = (x + step[0], y + step[1])
                if not (_LO <= nxt[0] <= _HI and _BOTTOM <= nxt[1] <= _TOP):
                    continue
                if nxt[0] < 0 and nxt[1] not in _LEFT_OK:
                    continue
                blockers = frozenset(
                    (f, r) for f in range(8) for r in range(8)
                    if segment_distance((x, y), nxt, (2 * f, 2 * r))
                    < _CLEARANCE - 1e-9)
                length = (step[0] ** 2 + step[1] ** 2) ** 0.5
                steps.append((step, nxt, length, blockers))
    return table


_STEPS = _build_steps()


def route_to_square(src: Square, dst: Square,
                    occupied: Iterable[Square],
                    avoid: Iterable[Point] = ()) -> List[Point]:
    """Waypoints from src to dst, including both ends.

    `avoid` lists pieces that are not on a square center, such as one pushed
    into a corner.
    """
    goal = (2 * dst[0], 2 * dst[1])
    return _search(src, occupied, lambda node: node == goal, _H_FILE, avoid)


def snap(point: Point, occupied: Iterable[Square]) -> Point:
    """The nearest routing point to `point` that is not another piece's center."""
    blocked = {(2 * f, 2 * r) for f, r in occupied}
    x, y = 2 * point[0], 2 * point[1]
    node = min((n for n in _STEPS if n[0] <= _H_FILE and n not in blocked),
               key=lambda n: (n[0] - x) ** 2 + (n[1] - y) ** 2)
    return node[0] / 2.0, node[1] / 2.0


def shove_corner(square: Square, occupied: Iterable[Square],
                 attacker: Square, dst: Square) -> Point:
    """The corner of `square` to push a captured piece into.

    Only corners the gantry can reach (not below rank 1, above rank 8, past
    the h-file, or left of the a-file where it cannot go).  Prefers one that leaves a route from `attacker` to `dst`
    (they differ from `square` for en passant), then the fewest neighboring
    pieces, then the corner farthest from the attacker.
    """
    others = set(occupied) - {square, attacker}
    f, r = square
    corners = [(f + df, r + dr) for df in (-0.5, 0.5) for dr in (-0.5, 0.5)
               if f + df <= 7 and 0 <= r + dr <= 7
               and (f + df >= 0 or round(2 * (r + dr)) in _LEFT_OK)]

    def cost(c):
        near = sum(abs(o[0] - c[0]) == 0.5 and abs(o[1] - c[1]) == 0.5
                   for o in others)
        far = (c[0] - attacker[0]) ** 2 + (c[1] - attacker[1]) ** 2
        try:
            route_to_square(attacker, dst, others, [c])
            shut_in = False
        except ValueError:
            shut_in = True
        return shut_in, near, -far

    return min(corners, key=cost)


def route_to_left_exit(src: Square,
                       occupied: Iterable[Square]) -> List[Point]:
    """Waypoints from src to the left edge of the board beside a7."""
    return _search(src, occupied, lambda node: node == _EXIT, _H_FILE)


def _search(src: Square, occupied: Iterable[Square], is_goal,
            max_x: int, avoid: Iterable[Point] = ()) -> List[Point]:
    loose = [(2 * f, 2 * r) for f, r in avoid]
    blocked: Set[Square] = set(occupied) - {src}
    start = (round(2 * src[0]), round(2 * src[1]))

    # State is (node, incoming direction) so that turns can be charged.
    queue = [(0.0, start, (0, 0), [start])]
    best = {(start, (0, 0)): 0.0}

    while queue:
        cost, node, heading, path = heapq.heappop(queue)
        if is_goal(node):
            return _to_waypoints(path)
        if cost > best[(node, heading)]:
            continue

        for step, nxt, length, blockers in _STEPS[node]:
            if nxt[0] > max_x or not blocked.isdisjoint(blockers):
                continue
            if any(segment_distance(node, nxt, p) < _CLEARANCE - 1e-9
                   for p in loose):
                continue
            new_cost = cost + length
            if heading not in ((0, 0), step):
                new_cost += _TURN_COST
            if new_cost < best.get((nxt, step), float('inf')):
                best[(nxt, step)] = new_cost
                heapq.heappush(queue, (new_cost, nxt, step, path + [nxt]))

    # Only reachable if the destination itself is in `occupied`.
    raise ValueError(f'No route from {src}')


def _to_waypoints(path) -> List[Point]:
    """Drop points in the middle of straight runs and convert to squares."""
    keep = [path[0]]
    for prev, node, nxt in zip(path, path[1:], path[2:]):
        if (node[0] - prev[0], node[1] - prev[1]) != \
                (nxt[0] - node[0], nxt[1] - node[1]):
            keep.append(node)
    if len(path) > 1:
        keep.append(path[-1])
    return [(x / 2.0, y / 2.0) for x, y in keep]
