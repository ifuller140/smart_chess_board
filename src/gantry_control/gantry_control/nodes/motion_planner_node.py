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

Topics:
  Subscribes: /motion/command   (String) — "UCI FEN" move command
  Subscribes: /motion/abort     (Bool)   — True to cancel in-progress move
  Publishes:  /motion/done      (Bool)   — True on success, False on failure

Action Client:
  /gantry/move (chess_interfaces/action/MoveGantry) — move gantry to XY

Service Clients:
  /servo/engage  (Trigger) — lower magnet to board
  /servo/release (Trigger) — raise magnet clear of board
"""

import threading
import time
from typing import List, Optional, Tuple

import chess
import rclpy
from action_msgs.msg import GoalStatus
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from chess_interfaces.action import MoveGantry
from gantry_control.routing import route_off_right_edge, shove_corner, route_to_square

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
            self._abort_requested = True
            self._graveyard.reset()
            self.get_logger().warn('Motion abort requested — graveyard slots reset')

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

        try:
            success = self._execute_move(move, board)
            self._publish_done(success)
        except Exception as e:
            self.get_logger().error(f'Move execution failed: {e}')
            self._call_servo(self._servo_release)
            self._publish_done(False)

    # ─────────────────────────────────────────────────────────────────────
    # Move Classification and Execution
    # ─────────────────────────────────────────────────────────────────────

    def _execute_move(self, move: chess.Move, board: chess.Board) -> bool:
        is_capture    = board.is_capture(move)
        is_castling   = board.is_castling(move)
        is_en_passant = board.is_en_passant(move)
        is_promotion  = move.promotion is not None

        self.get_logger().info(
            f'  capture={is_capture} castle={is_castling} '
            f'ep={is_en_passant} promo={is_promotion}')

        if is_castling:
            return self._execute_castling(move, board)

        if is_en_passant:
            return self._execute_en_passant(move, board)

        aside = ()
        if is_capture:
            if self.manual_captures:
                corner = self._shove_captured(
                    move.to_square, move.from_square, move.to_square, board)
                if corner is None:
                    return False
                aside = (corner,)
                board = board.copy(stack=False)
                board.remove_piece_at(move.to_square)
            elif not self._capture_piece_to_graveyard(move.to_square, board):
                return False

        ok = self._pick_and_place_square(move.from_square, move.to_square, board, aside)
        if not ok:
            return False

        return True

    # ─────────────────────────────────────────────────────────────────────
    # Special Move Implementations
    # ─────────────────────────────────────────────────────────────────────

    def _execute_castling(self, move: chess.Move, board: chess.Board) -> bool:
        king_from = move.from_square
        king_to   = move.to_square

        if board.is_kingside_castling(move):
            rook_from = chess.H1 if board.turn == chess.WHITE else chess.H8
            rook_to   = chess.F1 if board.turn == chess.WHITE else chess.F8
        else:
            rook_from = chess.A1 if board.turn == chess.WHITE else chess.A8
            rook_to   = chess.D1 if board.turn == chess.WHITE else chess.D8

        self.get_logger().info(
            f'Castling: King {chess.square_name(king_from)}→{chess.square_name(king_to)}, '
            f'Rook {chess.square_name(rook_from)}→{chess.square_name(rook_to)}')

        ok = self._pick_and_place_square(king_from, king_to, board)
        if not ok:
            return False

        # The rook must route around the king where it is now
        after_king = board.copy(stack=False)
        after_king.set_piece_at(king_to, after_king.remove_piece_at(king_from))
        return self._pick_and_place_square(rook_from, rook_to, after_king)

    def _execute_en_passant(self, move: chess.Move, board: chess.Board) -> bool:
        src = move.from_square
        dst = move.to_square

        # Captured pawn is on the same rank as the attacker, on the dest file
        src_rank    = chess.square_rank(src)
        dst_file    = chess.square_file(dst)
        captured_sq = chess.square(dst_file, src_rank)

        self.get_logger().info(
            f'En passant: {chess.square_name(src)}→{chess.square_name(dst)}, '
            f'capturing pawn at {chess.square_name(captured_sq)}')

        aside = ()
        if self.manual_captures:
            corner = self._shove_captured(captured_sq, src, dst, board)
            if corner is None:
                return False
            aside = (corner,)
        elif not self._capture_piece_to_graveyard(captured_sq, board):
            return False
        after_capture = board.copy(stack=False)
        after_capture.remove_piece_at(captured_sq)
        return self._pick_and_place_square(src, dst, after_capture, aside)

    # ─────────────────────────────────────────────────────────────────────
    # Graveyard Routing
    # ─────────────────────────────────────────────────────────────────────

    def _shove_captured(self, square: chess.Square, attacker: chess.Square,
                        dst: chess.Square, board: chess.Board):
        """Drag the captured piece into a corner of its square.

        Returns the corner in (file, rank) coordinates, or None on failure.
        """
        corner = shove_corner(self._grid(square), self._occupied(board),
                              self._grid(attacker), self._grid(dst))
        x, y = self._to_mm([corner])[0]
        self.get_logger().info(
            f'  Pushing piece on {chess.square_name(square)} aside to ({x:.0f},{y:.0f})')
        if not self._gantry_move(*self._square_to_mm(chess.square_name(square))):
            return None
        return corner if self._carry([(x, y)]) else None

    def _capture_piece_to_graveyard(
        self,
        square: chess.Square,
        board: chess.Board,
    ) -> bool:
        """
        Lift piece from `square` and carry it to the next graveyard slot.

        Routing (magnet engaged):
          1. Off the h-file edge of the board, around any pieces in the way
          2. Out to the clear lane at board_edge_safe_x
          3. Up the lane to the graveyard row
          4. Left along the row to the slot
        """
        slot_x, slot_y = self._graveyard.get_next_slot()
        src_x,  src_y  = self._square_to_mm(chess.square_name(square))

        self.get_logger().info(
            f'  Removing piece from {chess.square_name(square)} '
            f'to graveyard slot ({slot_x:.0f}, {slot_y:.0f})mm')

        rank8_y = self.origin_y + 7 * self.sq_y
        if slot_y - rank8_y < self.sq_y / 2.0:
            self.get_logger().warn(
                f'Graveyard row y={slot_y:.0f}mm is too close to rank 8 '
                f'(y={rank8_y:.0f}mm): raise graveyard_origin_y_mm')

        route = self._to_mm(route_off_right_edge(
            self._grid(square), self._occupied(board, square)))
        exit_y = route[-1][1]
        # The lane must not be inside the board, whatever the calibration
        lane_x = max(self.edge_x, self.origin_x + 7.5 * self.sq_x)
        route += [(lane_x, exit_y), (lane_x, slot_y), (slot_x, slot_y)]

        ok = self._gantry_move(src_x, src_y)
        if not ok:
            return False

        return self._carry(route[1:])

    # ─────────────────────────────────────────────────────────────────────
    # Standard Pick-and-Place with Corner Routing
    # ─────────────────────────────────────────────────────────────────────

    def _pick_and_place_square(
        self,
        src_sq: chess.Square,
        dst_sq: chess.Square,
        board: Optional[chess.Board] = None,
        aside=(),
    ) -> bool:
        """
        Pick piece from src_sq and place it on dst_sq.

        `board` is the position at the time of this pick-up; the route keeps
        clear of every other piece on it.
        """
        src_x, src_y = self._square_to_mm(chess.square_name(src_sq))
        dst_x, dst_y = self._square_to_mm(chess.square_name(dst_sq))

        self.get_logger().info(
            f'  Pick-and-place: {chess.square_name(src_sq)}({src_x:.0f},{src_y:.0f})'
            f' → {chess.square_name(dst_sq)}({dst_x:.0f},{dst_y:.0f})')

        ends = self._grid(src_sq), self._grid(dst_sq)
        others = self._occupied(board, src_sq, dst_sq)
        try:
            route = self._to_mm(route_to_square(*ends, others, aside))
        except ValueError:
            # Boxed in by the pushed piece, which is coming off anyway
            self.get_logger().warn('No way around the pushed piece; it may be nudged')
            route = self._to_mm(route_to_square(*ends, others))

        # Move to source square (magnet up, no routing needed)
        ok = self._gantry_move(src_x, src_y)
        if not ok:
            return False

        return self._carry(route[1:])

    def _carry(self, waypoints: List[Tuple[float, float]]) -> bool:
        """Engage the magnet, drive through the waypoints, release."""
        self._call_servo(self._servo_engage)
        for x, y in waypoints:
            if not self._gantry_move(x, y):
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

    # ─────────────────────────────────────────────────────────────────────
    # Coordinate Math
    # ─────────────────────────────────────────────────────────────────────

    def _square_to_mm(self, square: str) -> Tuple[float, float]:
        """
        Convert a chess square name (e.g. 'e4') to gantry XY in mm.

        Coordinate system (origin at bottom-left from player's view):
          +X = rightward toward h-file / X limit switch
          +Y = backward toward rank 8

        Formula:
          x = board_origin_x_mm + col_index * square_size_x_mm
          y = board_origin_y_mm + rank_index * square_size_y_mm
          where a=0, b=1, ..., h=7  and  rank1=0, rank8=7
        """
        col = COL_MAP.get(square[0].lower())
        row = int(square[1]) - 1
        if col is None or not (0 <= row <= 7):
            raise ValueError(f'Invalid square: {square!r}')
        x = self.origin_x + col * self.sq_x
        y = self.origin_y + row * self.sq_y
        return x, y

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

        result_future = goal_handle.get_result_async()
        self._wait(result_future, timeout)

        if result_future.result() is None:
            self.get_logger().error(f'Gantry move ({x_mm:.0f},{y_mm:.0f}) timed out')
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

    def _call_servo(self, client, timeout: float = 3.0):
        if not client.wait_for_service(timeout_sec=timeout):
            self.get_logger().warn('Servo service not available — skipping')
            return
        future = client.call_async(Trigger.Request())
        self._wait(future, timeout)
        result = future.result()
        if result and not result.success:
            self.get_logger().warn(f'Servo call: {result.message}')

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
