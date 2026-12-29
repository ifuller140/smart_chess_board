#!/usr/bin/env python3
"""
Motion Planner Node — converts UCI chess moves into gantry sequences.

Receives commands on /motion/command as "UCI FEN" strings.
Uses the FEN to understand the full board position and execute
the correct multi-step sequence for:
  - Normal moves (pick-and-place with corner-based obstacle routing)
  - Captures (remove captured piece to graveyard first)
  - Castling (move king, then rook)
  - En passant (remove captured pawn, then move attacker)
  - Pawn promotion (move pawn, publish PROMOTION_WAIT if computer promotes)

Coordinate System:
  Origin (0,0): bottom-left corner (from player's perspective)
  +X = RIGHTWARD (toward h-file, toward X limit switch)
  +Y = BACKWARD / UPWARD (toward rank 8 / black's side)

  a-file (col 0): X = board_origin_x_mm
  h-file (col 7): X = board_origin_x_mm + 7 * square_size_x_mm
  rank 1 (row 0): Y = board_origin_y_mm
  rank 8 (row 7): Y = board_origin_y_mm + 7 * square_size_y_mm

Graveyard Routing (capture routing):
  Captured pieces are routed via a safe corridor outside the board
  to a graveyard zone, one slot per captured piece.
  Routing: source → off the h-file edge → safe_x → graveyard Y → slot X → drop.

Corner-Based Obstacle Routing:
  A carried piece never passes closer than half a square to another
  piece's center. See gantry_control/routing.py.

Recovery:
  When a move fails, the leg that failed and where its piece was left are
  remembered. /motion/resume finishes the move from there, using the camera's
  list of changed squares (see gantry_control/recovery.py).

Topics:
  Subscribes: /motion/command   (String) — "UCI FEN" move command
  Subscribes: /motion/resume    (String) — JSON {uci, fen, changed, scores}
  Subscribes: /motion/cancel    (Bool)   — True to stop the current move
  Subscribes: /gantry/pose      (Point)  — where the carriage is
  Subscribes: /motion/abort     (Bool)   — True to cancel in-progress move
  Publishes:  /motion/done      (Bool)   — True on success, False on failure

Action Client:
  /gantry/move (chess_interfaces/action/MoveGantry) — move gantry to XY

Service Clients:
  /servo/engage  (Trigger) — lower magnet to board
  /servo/release (Trigger) — raise magnet clear of board
"""

import json
import threading
from typing import List, Optional, Tuple

import chess
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from chess_interfaces.action import MoveGantry
from gantry_control.recovery import Leg, resume_point
from gantry_control.routing import (route_off_right_edge, route_to_square,
                                    shove_corner, snap)

# ─────────────────────────────────────────────────────────────────────────────
# Column letter → 0-indexed column number
# ─────────────────────────────────────────────────────────────────────────────
COL_MAP = {'a': 0, 'b': 1, 'c': 2, 'd': 3, 'e': 4, 'f': 5, 'g': 6, 'h': 7}


# ─────────────────────────────────────────────────────────────────────────────
# Graveyard Manager
# ─────────────────────────────────────────────────────────────────────────────

class GraveyardManager:
    """
    Tracks available slots in the graveyard zone (off the right side of the board).

    origin_x_mm is the clear lane the gantry drives up to reach a row; the
    slots are all to its left.  Each row fills from the far (left) end, so a
    carried piece never passes through a filled slot.
    """

    def __init__(
        self,
        origin_x_mm: float = 230.0,   # X of the lane right of the slots
        origin_y_mm: float = 215.0,   # Y of graveyard row (above rank 8)
        slot_spacing_mm: float = 22.0,
        cols: int = 8,
        row_spacing_mm: float = 21.0,  # 4 rows fit in y travel
    ):
        self._origin_x   = origin_x_mm
        self._origin_y   = origin_y_mm
        self._spacing    = slot_spacing_mm
        self._cols       = cols
        self._row_spacing = row_spacing_mm
        self._next_slot  = 0

    def reset(self):
        self._next_slot = 0

    def get_next_slot(self) -> Tuple[float, float]:
        """
        Get the (x_mm, y_mm) of the next available graveyard slot.
        Slots fill left to right across each row, then move to the next
        row (increasing Y).
        """
        slot = self._next_slot
        self._next_slot += 1
        row = slot // self._cols
        col = slot % self._cols
        x = self._origin_x - (self._cols - col) * self._spacing
        y = self._origin_y + row * self._row_spacing
        return x, y

    @property
    def slots_used(self) -> int:
        return self._next_slot


# ─────────────────────────────────────────────────────────────────────────────
# Motion Planner Node
# ─────────────────────────────────────────────────────────────────────────────

class MotionPlannerNode(Node):

    def __init__(self):
        super().__init__('motion_planner_node')

        # ── Parameters ─────────────────────────────────────────────────────
        # Coordinate system: origin at bottom-left (player's perspective)
        # +X = rightward toward h-file / X limit switch
        # +Y = backward toward rank 8 / camera tower
        self.declare_parameter('square_size_x_mm', 25.0)    # file to file
        self.declare_parameter('square_size_y_mm', 25.0)    # rank to rank
        self.declare_parameter('board_origin_x_mm', 20.0)   # X of a1 center
        self.declare_parameter('board_origin_y_mm', 20.0)   # Y of a1 center
        self.declare_parameter('move_speed_mm_s', 50.0)

        # Safe routing corridor: X coordinate RIGHT of h-file (outside board)
        # Used to route captures out of the board without touching any pieces
        self.declare_parameter('board_edge_safe_x_mm', 230.0)

        # Graveyard: zone where captured pieces are deposited
        self.declare_parameter('graveyard_origin_x_mm', 230.0)
        self.declare_parameter('graveyard_origin_y_mm', 215.0)
        self.declare_parameter('graveyard_slot_spacing_mm', 22.0)
        self.declare_parameter('graveyard_cols', 8)

        # True: captured pieces are pushed into a corner of their square, and a
        # person takes them off (game_manager_node waits for that).
        # False: the gantry carries them to the graveyard.
        self.declare_parameter('manual_captures', True)

        self.sq_x        = self.get_parameter('square_size_x_mm').value
        self.sq_y        = self.get_parameter('square_size_y_mm').value
        self.origin_x    = self.get_parameter('board_origin_x_mm').value
        self.origin_y    = self.get_parameter('board_origin_y_mm').value
        self.move_speed  = self.get_parameter('move_speed_mm_s').value
        self.edge_x      = self.get_parameter('board_edge_safe_x_mm').value
        self.manual_captures = self.get_parameter('manual_captures').value

        self._graveyard = GraveyardManager(
            origin_x_mm    = self.get_parameter('graveyard_origin_x_mm').value,
            origin_y_mm    = self.get_parameter('graveyard_origin_y_mm').value,
            slot_spacing_mm= self.get_parameter('graveyard_slot_spacing_mm').value,
            cols           = self.get_parameter('graveyard_cols').value,
        )

        # Live-reconfigure: without this, values pushed via SetParameters
        # (e.g. board calibration from the Chess OS UI) only update ROS's
        # parameter-server bookkeeping — this node's own cached attributes
        # (used by every coordinate calculation) stayed frozen at whatever
        # was read at startup until the process was restarted.
        self.add_on_set_parameters_callback(self._on_params_changed)

        # ── Publishers ──────────────────────────────────────────────────────
        self._done_pub  = self.create_publisher(Bool, '/motion/done', 10)

        # ── Abort flag (set by /motion/abort subscription) ──────────────────
        self._abort_requested = False
        self._goal_handle = None     # gantry goal in progress
        self._pose = None            # (x_mm, y_mm)

        # The last move's legs and how far it got, for /motion/resume
        self._record = None

        # A move runs inside _command_cb and waits there for replies. They
        # need their own callback group (and more than one thread) to arrive.
        io = ReentrantCallbackGroup()

        # ── Action client ───────────────────────────────────────────────────
        self._gantry_client = ActionClient(self, MoveGantry, '/gantry/move', callback_group=io)

        # ── Service clients ─────────────────────────────────────────────────
        self._servo_engage  = self.create_client(Trigger, '/servo/engage', callback_group=io)
        self._servo_release = self.create_client(Trigger, '/servo/release', callback_group=io)

        # ── Subscriptions ────────────────────────────────────────────────
        # Format: "UCI FEN"  e.g.  "e2e4 rnbqkbnr/.../w KQkq - 0 1"
        self.create_subscription(String, '/motion/command', self._command_cb, 10)
        self.create_subscription(Bool, '/motion/abort', self._on_abort, 10,
                                 callback_group=io)
        self.create_subscription(Bool, '/motion/cancel', self._on_cancel, 10,
                                 callback_group=io)
        self.create_subscription(Point, '/gantry/pose', self._on_pose, 10,
                                 callback_group=io)
        # Same group as /motion/command, so only one move runs at a time
        self.create_subscription(String, '/motion/resume', self._resume_cb, 10)

        self.get_logger().info(
            f'Motion Planner ready — '
            f'a1=({self.origin_x}, {self.origin_y})mm, '
            f'sq={self.sq_x:.2f}x{self.sq_y:.2f}mm, speed={self.move_speed}mm/s, '
            f'safe_edge_x={self.edge_x}mm')

    def _on_params_changed(self, params):
        for p in params:
            if p.name == 'square_size_x_mm':
                self.sq_x = float(p.value)
            elif p.name == 'square_size_y_mm':
                self.sq_y = float(p.value)
            elif p.name == 'board_origin_x_mm':
                self.origin_x = float(p.value)
            elif p.name == 'board_origin_y_mm':
                self.origin_y = float(p.value)
            elif p.name == 'move_speed_mm_s':
                self.move_speed = float(p.value)
            elif p.name == 'board_edge_safe_x_mm':
                self.edge_x = float(p.value)
        self.get_logger().info(
            f'Params updated — a1=({self.origin_x}, {self.origin_y})mm, '
            f'sq={self.sq_x:.2f}x{self.sq_y:.2f}mm, speed={self.move_speed}mm/s, '
            f'safe_edge_x={self.edge_x}mm')
        return SetParametersResult(successful=True)

    # ─────────────────────────────────────────────────────────────────────
    # Command Handling
    # ─────────────────────────────────────────────────────────────────────

    def _on_abort(self, msg: Bool):
        """Receive abort signal from game_manager — stop gantry movement immediately.

        Also resets the graveyard slot counter: every /motion/abort publish
        site in game_manager_node (resign, declare_draw, new_game) is a
        game-ending-or-resetting moment, never a mid-game event — confirmed
        by checking every _abort_pub.publish() call site before wiring this
        in. Without this, GraveyardManager.reset() (defined, previously never
        called anywhere) meant back-to-back games in the same long-running
        process kept stacking into new rows instead of reclaiming slots."""
        if msg.data:
            self._stop_move()
            self._graveyard.reset()
            self.get_logger().warn('Motion abort requested — graveyard slots reset')

    def _on_cancel(self, msg: Bool):
        """Stop the current move without ending the game."""
        if msg.data:
            self._stop_move()

    def _stop_move(self):
        self._abort_requested = True
        handle = self._goal_handle
        if handle is not None:
            handle.cancel_goal_async()

    def _on_pose(self, msg: Point):
        self._pose = (msg.x, msg.y)

    def _command_cb(self, msg: String):
        """
        Receive 'UCI FEN' command and execute the appropriate move sequence.

        Format:  "e2e4 rnbqkbnr/pppppppp/.../RNBQKBNR w KQkq - 0 1"
        """
        self._abort_requested = False  # clear any stale abort from previous new-game
        parts = msg.data.strip().split(' ', 1)
        if len(parts) < 1 or len(parts[0]) < 4:
            self.get_logger().error(f'Invalid command format: {msg.data!r}')
            self._publish_done(False)
            return

        uci = parts[0]
        fen = parts[1] if len(parts) > 1 else chess.STARTING_FEN

        try:
            board = chess.Board(fen)
        except ValueError as e:
            self.get_logger().error(f'Invalid FEN in command: {e}')
            self._publish_done(False)
            return

        try:
            move = chess.Move.from_uci(uci)
        except ValueError:
            self.get_logger().error(f'Invalid UCI: {uci!r}')
            self._publish_done(False)
            return

        self.get_logger().info(f'Executing move: {uci}  ({board.fen().split(" ")[0]})')

        self._record = None
        self._run(lambda: self._execute_move((uci, fen), move, board))

    def _resume_cb(self, msg: String):
        """Finish a failed move. `changed` lists the squares that differ from
        the photo taken before it started."""
        self._abort_requested = False
        try:
            data = json.loads(msg.data)
            key = (data['uci'], data['fen'])
            move = chess.Move.from_uci(data['uci'])
            board = chess.Board(data['fen'])
            changed = {self._grid(chess.parse_square(n)) for n in data['changed']}
            scores = {self._grid(chess.parse_square(n)): float(v)
                      for n, v in data.get('scores', {}).items()}
        except (ValueError, KeyError, TypeError) as e:
            self.get_logger().error(f'Invalid resume command: {e}')
            self._publish_done(False)
            return

        record = self._record
        if record is None or record['key'] != key:
            if changed:
                self.get_logger().error(
                    'Pieces have moved, but there is no record of how far this '
                    'move got')
                self._publish_done(False)
                return
            self._run(lambda: self._execute_move(key, move, board))
            return

        index, pickup = resume_point(
            record['legs'], record['index'], record['loose'], changed, scores)
        self.get_logger().info(
            f'Resuming {data["uci"]} at leg {index + 1}/{len(record["legs"])}, '
            f'piece at {pickup if pickup else "its source square"}')
        self._run(lambda: self._run_legs(index, pickup))

    def _run(self, action):
        try:
            self._publish_done(action())
        except Exception as e:
            self.get_logger().error(f'Move execution failed: {e}')
            self._call_servo(self._servo_release)
            self._publish_done(False)

    # ─────────────────────────────────────────────────────────────────────
    # Move Planning: a move is a list of legs, one per piece dragged
    # ─────────────────────────────────────────────────────────────────────

    def _execute_move(self, key, move: chess.Move, board: chess.Board) -> bool:
        legs = self._plan_legs(move, board)
        self._record = {'key': key, 'legs': legs, 'index': 0, 'loose': None}
        return self._run_legs(0, None)

    def _plan_legs(self, move: chess.Move, board: chess.Board) -> List[Leg]:
        src, dst = move.from_square, move.to_square

        if board.is_castling(move):
            rank = chess.square_rank(src)
            files = (7, 5) if board.is_kingside_castling(move) else (0, 3)
            rook_from, rook_to = (chess.square(f, rank) for f in files)
            # The rook must route around the king where it ends up
            after_king = board.copy(stack=False)
            after_king.set_piece_at(dst, after_king.remove_piece_at(src))
            return [self._move_leg(src, dst, board),
                    self._move_leg(rook_from, rook_to, after_king)]

        captured = None
        if board.is_en_passant(move):
            # Same rank as the attacker, on the destination file
            captured = chess.square(chess.square_file(dst), chess.square_rank(src))
        elif board.is_capture(move):
            captured = dst
        if captured is None:
            return [self._move_leg(src, dst, board)]

        after = board.copy(stack=False)
        after.remove_piece_at(captured)
        others = frozenset(self._occupied(board, captured))
        if self.manual_captures:
            corner = shove_corner(self._grid(captured), self._occupied(board),
                                  self._grid(src), self._grid(dst))
            return [Leg('shove', self._grid(captured), corner, others),
                    self._move_leg(src, dst, after, (corner,))]
        return [Leg('graveyard', self._grid(captured),
                    self._to_grid(self._graveyard.get_next_slot()), others),
                self._move_leg(src, dst, after)]

    def _move_leg(self, src: chess.Square, dst: chess.Square,
                  board: chess.Board, aside=()) -> Leg:
        return Leg('move', self._grid(src), self._grid(dst),
                   frozenset(self._occupied(board, src, dst)), tuple(aside))

    # ─────────────────────────────────────────────────────────────────────
    # Leg Execution
    # ─────────────────────────────────────────────────────────────────────

    def _run_legs(self, first: int, pickup) -> bool:
        legs = self._record['legs']
        for index in range(first, len(legs)):
            self._record['index'] = index
            self._record['loose'] = pickup
            if not self._run_leg(legs[index], pickup):
                return False
            pickup = None
        return True

    def _run_leg(self, leg: Leg, pickup) -> bool:
        """Drag one piece. `pickup` is where it was left by a failed attempt."""
        start = leg.src if pickup is None else pickup
        if pickup is None:
            # The first point of the route is the piece itself
            route = self._route(leg, start)[1:]
        elif leg.kind == 'shove':
            route = [leg.dst]
        elif leg.kind == 'graveyard' and (start[0] > 7 or start[1] > 7.25):
            # Already off the board: straight on to the slot
            route = [leg.dst]
        else:
            route = self._route(leg, snap(start, leg.others))

        self.get_logger().info(f'  {leg.kind}: {start} → {leg.dst}')
        # Magnet down only once the carriage is under the piece
        if not self._gantry_move(*self._to_mm([start])[0]):
            return False
        return self._carry(self._to_mm(route))

    def _route(self, leg: Leg, start):
        """Points to drag the leg's piece through, starting at `start`."""
        if leg.kind == 'shove':
            return [start, leg.dst]

        if leg.kind == 'move':
            dst = (int(leg.dst[0]), int(leg.dst[1]))
            try:
                return route_to_square(start, dst, leg.others, leg.aside)
            except ValueError:
                # Boxed in by the pushed piece, which is coming off anyway
                self.get_logger().warn('No way around the pushed piece; it may be nudged')
                return route_to_square(start, dst, leg.others)

        # Graveyard: off the h-file edge, up the clear lane, left to the slot
        slot_x, slot_y = leg.dst
        if slot_y - 7 < 0.5:
            self.get_logger().warn(
                'Graveyard row is too close to rank 8: raise graveyard_origin_y_mm')
        route = route_off_right_edge(start, leg.others)
        exit_y = route[-1][1]
        # The lane must not be inside the board, whatever the calibration
        lane = max(self._to_grid((self.edge_x, 0.0))[0], 7.5)
        return route + [(lane, exit_y), (lane, slot_y), (slot_x, slot_y)]

    def _carry(self, waypoints: List[Tuple[float, float]]) -> bool:
        """Engage the magnet, drive through the waypoints, release."""
        if not self._call_servo(self._servo_engage):
            return False
        for x, y in waypoints:
            if not self._gantry_move(x, y):
                if self._pose is not None:
                    self._record['loose'] = self._to_grid(self._pose)
                self._call_servo(self._servo_release)
                return False
        self._call_servo(self._servo_release)
        return True

    @staticmethod
    def _grid(square: chess.Square) -> Tuple[int, int]:
        return chess.square_file(square), chess.square_rank(square)

    def _occupied(self, board: chess.Board, *ignore: chess.Square):
        return {self._grid(sq) for sq in board.piece_map() if sq not in ignore}

    def _to_mm(self, points) -> List[Tuple[float, float]]:
        return [(self.origin_x + f * self.sq_x,
                 self.origin_y + r * self.sq_y) for f, r in points]

    def _to_grid(self, point_mm) -> Tuple[float, float]:
        return ((point_mm[0] - self.origin_x) / self.sq_x,
                (point_mm[1] - self.origin_y) / self.sq_y)

    # ─────────────────────────────────────────────────────────────────────
    # Gantry Action Client
    # ─────────────────────────────────────────────────────────────────────

    def _gantry_move(
        self,
        x_mm: float,
        y_mm: float,
        speed: Optional[float] = None,
        timeout: float = 30.0,
    ) -> bool:
        if self._abort_requested:
            self.get_logger().warn('Move skipped — abort requested')
            return False
        if not self._gantry_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('/gantry/move action server not available')
            return False

        goal = MoveGantry.Goal()
        goal.target_x_mm   = float(x_mm)
        goal.target_y_mm   = float(y_mm)
        goal.speed_mm_s    = float(speed) if speed else self.move_speed
        goal.engage_magnet = False  # Servo service controls magnet separately

        goal_future = self._gantry_client.send_goal_async(
            goal, feedback_callback=self._feedback_cb)
        self._wait(goal_future, 10.0)

        goal_handle = goal_future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error(f'Gantry goal ({x_mm:.0f},{y_mm:.0f}) rejected')
            return False

        self._goal_handle = goal_handle
        if self._abort_requested:       # arrived while the goal was being sent
            goal_handle.cancel_goal_async()
        result_future = goal_handle.get_result_async()
        self._wait(result_future, timeout)
        self._goal_handle = None

        if result_future.result() is None:
            self.get_logger().error(f'Gantry move ({x_mm:.0f},{y_mm:.0f}) timed out')
            goal_handle.cancel_goal_async()
            return False

        result = result_future.result()
        success = result.status == GoalStatus.STATUS_SUCCEEDED
        if not success:
            self.get_logger().error(f'Gantry move failed: {result.result.message}')
        return success

    @staticmethod
    def _wait(future, timeout: float):
        """Block until another executor thread completes the future."""
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        done.wait(timeout)

    def _feedback_cb(self, feedback_msg):
        fb = feedback_msg.feedback
        self.get_logger().debug(
            f'  Gantry: {fb.percent_complete:.0f}%  '
            f'({fb.current_x_mm:.1f}, {fb.current_y_mm:.1f})mm')

    # ─────────────────────────────────────────────────────────────────────
    # Servo Helpers
    # ─────────────────────────────────────────────────────────────────────

    def _call_servo(self, client, timeout: float = 3.0) -> bool:
        if not client.wait_for_service(timeout_sec=timeout):
            self.get_logger().warn('Servo service not available')
            return False
        future = client.call_async(Trigger.Request())
        self._wait(future, timeout)
        result = future.result()
        if not result or not result.success:
            self.get_logger().warn(
                f'Servo call failed: {result.message if result else "no reply"}')
            return False
        return True

    # ─────────────────────────────────────────────────────────────────────
    # Publishing Helpers
    # ─────────────────────────────────────────────────────────────────────

    def _publish_done(self, success: bool):
        self._done_pub.publish(Bool(data=success))
        self.get_logger().info(f'Move {"complete" if success else "FAILED"}')


def main(args=None):
    rclpy.init(args=args)
    node = MotionPlannerNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
