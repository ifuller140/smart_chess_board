"""
Where to pick a move back up after the gantry failed part way through it.

Pure logic with no ROS dependency. Coordinates are in squares, as in routing.py.

A move is a list of legs, one per piece the gantry drags.
"""

from dataclasses import dataclass
from typing import Dict, FrozenSet, List, Optional, Set, Tuple

Square = Tuple[int, int]
Point = Tuple[float, float]

_AT_SQUARE = 0.25    # a piece this close to a center is still on it
_SEEN_WITHIN = 0.75  # a changed square this close to a point accounts for it


@dataclass(frozen=True)
class Leg:
    kind: str                       # 'move', 'shove' or 'exit'
    src: Square
    dst: Point                      # exit: the drop point, off the board
    others: FrozenSet[Square] = frozenset()   # pieces to route around
    aside: Tuple[Point, ...] = ()             # pieces pushed into corners


def _distance(a: Point, b: Point) -> float:
    return max(abs(a[0] - b[0]), abs(a[1] - b[1]))


def resume_point(
    legs: List[Leg],
    index: int,
    loose: Optional[Point],
    changed: Set[Square],
    scores: Dict[Square, float],
) -> Tuple[int, Optional[Point]]:
    """Decide where to restart.

    index:   the leg that failed
    loose:   where the gantry was when it stopped dragging that leg's piece,
             or None if it had not picked it up
    changed: squares that differ from the photo taken before the move

    Returns (leg to restart at, point to pick its piece up from). A point of
    None means the piece is still on the leg's source square.
    """
    if not changed:
        return 0, None          # nothing has moved: do the whole move
    if loose is None:
        return index, None

    leg = legs[index]
    if leg.kind == 'shove':
        return index, loose     # too small a shift for the camera to judge

    if _distance(loose, leg.src) <= _AT_SQUARE and leg.src not in changed:
        return index, None
    if loose[0] < 0:
        return index, loose     # off the board, where the camera can't see

    if any(_distance(loose, sq) <= _SEEN_WITHIN for sq in changed):
        return index, loose

    # The camera sees nothing where the gantry stopped. Look for the piece on
    # a changed square that the move itself does not account for.
    expected = {one.src for one in legs}
    expected |= {(int(one.dst[0]), int(one.dst[1]))
                 for one in legs if one.kind == 'move'}
    strays = changed - expected
    if strays:
        return index, max(strays, key=lambda sq: scores.get(sq, 0.0))
    return index, loose
