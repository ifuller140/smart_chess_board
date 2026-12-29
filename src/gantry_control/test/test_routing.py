import random

import pytest

from gantry_control.routing import (route_off_right_edge, route_to_square,
                                    segment_distance, shove_corner)

ALL = [(f, r) for f in range(8) for r in range(8)]


def assert_clear(route, occupied, max_x=7):
    for a, b in zip(route, route[1:]):
        for piece in occupied:
            assert segment_distance(a, b, piece) >= 0.5 - 1e-9, (a, b, piece)
        dx, dy = abs(b[0] - a[0]), abs(b[1] - a[1])
        assert dx == 0 or dy == 0 or dx == dy, 'only 0/45/90 degree segments'
        for x, y in (a, b):
            assert -0.5 <= x <= max_x and 0 <= y <= 7, 'out of bounds'


@pytest.mark.parametrize('src', [(1, 0), (6, 0), (1, 7), (6, 7)])
def test_knights_leave_the_start_position(src):
    start = [(f, r) for f, r in ALL if r in (0, 1, 6, 7)]
    step = 1 if src[1] == 0 else -1
    for df in (-1, 1):
        dst = (src[0] + df, src[1] + 2 * step)
        occupied = [s for s in start if s != src]
        route = route_to_square(src, dst, occupied)
        assert route[0] == src and route[-1] == dst
        assert_clear(route, occupied)


def test_open_line_is_one_straight_move():
    assert route_to_square((4, 1), (4, 3), []) == [(4, 1), (4, 3)]
    assert route_to_square((2, 0), (5, 3), []) == [(2, 0), (5, 3)]


def test_crowded_boards():
    rng = random.Random(1)
    for _ in range(2000):
        src, dst, *others = rng.sample(ALL, rng.randint(2, 32))
        assert_clear(route_to_square(src, dst, others), others)
        route = route_off_right_edge(src, others)
        assert route[-1][0] == 7.5
        assert_clear(route, others, max_x=7.5)


def test_capture_routes_around_the_shoved_piece():
    rng = random.Random(2)
    shut_in = 0
    for _ in range(2000):
        src, dst, *others = rng.sample(ALL, rng.randint(2, 32))
        corner = shove_corner(dst, others + [src, dst], src, dst)
        assert abs(corner[0] - dst[0]) == abs(corner[1] - dst[1]) == 0.5
        assert -0.5 <= corner[0] <= 7 and 0 <= corner[1] <= 7
        try:
            route = route_to_square(src, dst, others, [corner])
        except ValueError:
            shut_in += 1
            continue
        assert route[0] == src and route[-1] == dst
        assert_clear(route, others + [corner])
    assert shut_in < 20
