#!/usr/bin/env bash
# Knight demo: nudge two pieces aside, move the knight b1 -> c3 between them,
# put them back. Then the same in reverse, so it ends where it started.
#
# Setup: knight on b1, one piece on b2 and one on c2.
# Needs the full launch running and homed.
#
#   bash code/knight_demo.sh          # there and back
#   NUDGE=10 bash code/knight_demo.sh # push the two pieces further aside

NUDGE=${NUDGE:-8}     # mm each piece is pushed aside
SPEED=${SPEED:-20}    # mm/s

get() {
  ros2 param get /motion_planner_node "$1" 2>/dev/null | awk '/value is/ {print $NF}'
}
calc() { python3 -c "print(round($1, 1))"; }

OX=$(get board_origin_x_mm)
OY=$(get board_origin_y_mm)
SQ=$(get square_size_mm)
if [ -z "$OX" ] || [ -z "$OY" ] || [ -z "$SQ" ]; then
  echo "Can't read the board calibration. Is the full launch running?"
  exit 1
fi

BX=$(calc "$OX + $SQ")            # b file
CX=$(calc "$OX + 2 * $SQ")        # c file
MX=$(calc "$OX + 1.5 * $SQ")      # line between b and c
R2=$(calc "$OY + $SQ")            # rank 2
R3=$(calc "$OY + 2 * $SQ")        # rank 3
LOW=$(calc "$OY + 0.5 * $SQ")     # between ranks 1 and 2
HIGH=$(calc "$OY + 1.5 * $SQ")    # between ranks 2 and 3
LEFT=$(calc "$BX - $NUDGE")
RIGHT=$(calc "$CX + $NUDGE")

magnet() {   # engage | release
  ros2 service call "/servo/$1" std_srvs/srv/Trigger 2>/dev/null |
    grep -q 'success=True'
}

stop() {
  echo "STOPPED: $1"
  magnet release
  exit 1
}
trap 'stop "interrupted"' INT

to() {   # x y
  ros2 action send_goal /gantry/move chess_interfaces/action/MoveGantry \
    "{target_x_mm: $1, target_y_mm: $2, speed_mm_s: $SPEED}" 2>/dev/null |
    grep -q 'SUCCEEDED' || stop "gantry did not reach ($1, $2)"
}

drag() {   # x y [x y ...]: carry the piece at the first point along the rest
  to "$1" "$2"
  shift 2
  magnet engage || stop "magnet did not engage"
  while [ $# -ge 2 ]; do
    to "$1" "$2"
    shift 2
  done
  magnet release || stop "magnet did not release"
}

nudge_aside() {
  drag "$BX" "$R2" "$LEFT" "$R2"
  drag "$CX" "$R2" "$RIGHT" "$R2"
}

nudge_back() {
  drag "$LEFT" "$R2" "$BX" "$R2"
  drag "$RIGHT" "$R2" "$CX" "$R2"
}

magnet release || stop "servo not available"

echo "Knight b1 -> c3"
nudge_aside
drag "$BX" "$OY" "$MX" "$LOW" "$MX" "$HIGH" "$CX" "$R3"
nudge_back

sleep 2

echo "Knight c3 -> b1"
nudge_aside
drag "$CX" "$R3" "$MX" "$HIGH" "$MX" "$LOW" "$BX" "$OY"
nudge_back

echo "Done"
