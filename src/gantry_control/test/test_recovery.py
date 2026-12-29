from gantry_control.recovery import Leg, resume_point
from gantry_control.routing import route_to_square, snap

E7_E5 = [Leg('move', (4, 6), (4, 4))]


def test_nothing_changed_restarts_the_move():
    assert resume_point(E7_E5, 0, (4.0, 5.0), set(), {}) == (0, None)


def test_failed_before_pickup_restarts_that_leg():
    castle = [Leg('move', (4, 7), (6, 7)), Leg('move', (7, 7), (5, 7))]
    assert resume_point(castle, 1, None, {(4, 7), (6, 7)}, {}) == (1, None)


def test_stranded_piece_is_picked_up_where_it_stopped():
    changed = {(4, 6), (4, 5)}
    assert resume_point(E7_E5, 0, (4.0, 5.0), changed, {}) == (0, (4.0, 5.0))


def test_piece_seen_elsewhere_wins_over_the_step_count():
    changed = {(4, 6), (2, 2)}
    assert resume_point(E7_E5, 0, (6.0, 5.0), changed, {(2, 2): 40}) == (0, (2, 2))


def test_snap_avoids_occupied_centers_and_board_edges():
    assert snap((4.1, 4.9), set()) == (4.0, 5.0)
    assert snap((4.1, 4.9), {(4, 5)}) != (4.0, 5.0)
    assert snap((9.0, -2.0), set()) == (7.0, 0.0)


def test_route_from_a_half_square():
    route = route_to_square((3.5, 4.5), (4, 4), set())
    assert route[0] == (3.5, 4.5) and route[-1] == (4.0, 4.0)
