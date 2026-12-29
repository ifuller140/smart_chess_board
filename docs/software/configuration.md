# Configuration Reference

> **All configuration files and parameters.**

---

## Configuration File Locations

| File | Package | Purpose |
|------|---------|---------|
| `pins.yaml` | chess_hw_interface | GPIO pin assignments |
| `cv_params.yaml` | chess_perception | Computer vision parameters |
| `board_map.yaml` | gantry_control | Square-to-coordinate mapping |

---

## pins.yaml

**Location**: `src/chess_hw_interface/config/pins.yaml`

GPIO pin configuration for all hardware interfaces.

```yaml
# GPIO Pin Configuration for Smart Chess Board
# Uses BCM numbering

stepper_driver:
  ros__parameters:
    motorA_dir_pin: 27
    motorA_step_pin: 22
    motorB_dir_pin: 6
    motorB_step_pin: 5
    motor_enable_pin: 17
    dir_setup_us: 50
    step_pulse_us: 100
    min_step_delay_ms: 5.0
    max_step_delay_ms: 50.0
    accel_ramp_steps: 40
    hold_torque_when_idle: true

servo_node:
  ros__parameters:
    servo_pin: 12                  # Hardware PWM capable pin
    engage_pwm: 2.5                # Duty cycle for magnet down
    release_pwm: 7.5               # Duty cycle for magnet up
    movement_time: 0.5             # Wait time after movement

limit_switch_node:
  ros__parameters:
    limit_switch_pins:
      x_min: 10                    # X-axis homing switch
      y_min: 9                     # Y-axis homing switch
      clock_hit: 15                # Clock/turn button
    debounce_ms: 20                # Debounce time

clock_display:
  ros__parameters:
    display1_pins: [0, 0, 0, 0]    # 7-segment display 1
    display2_pins: [0, 0, 0, 0]    # 7-segment display 2
```

<!-- USER_ATTENTION: Update pin assignments to match your actual wiring! -->

---

## cv_params.yaml

**Location**: `src/chess_perception/config/cv_params.yaml`

Computer vision tuning parameters.

```yaml
# Computer Vision Parameters

camera_node:
  ros__parameters:
    resolution: [640, 480]         # Width, Height
    camera_id: 0                   # /dev/video0
    fps: 30                        # Frames per second
    auto_exposure: true
    exposure_time: -1              # -1 for auto

board_detector_node:
  ros__parameters:
    # Canny edge detection
    canny_threshold1: 50
    canny_threshold2: 150
    # Hough line detection
    hough_rho: 1                   # Distance resolution (pixels)
    hough_theta: 0.0174            # ~1 degree in radians
    hough_threshold: 100           # Accumulator threshold
    hough_min_line_length: 50
    hough_max_line_gap: 10
    # Board detection
    min_board_size: 100            # Minimum board size (pixels)
    max_board_size: 600            # Maximum board size (pixels)

piece_detector_node:
  ros__parameters:
    detection_method: 'histogram'   # 'histogram' or 'blob'
    # For histogram detection
    empty_threshold: 0.3           # Occupancy threshold
    white_hue_range: [0, 30]       # HSV hue range for white pieces
    black_hue_range: [0, 180]      # HSV hue range for black pieces
    saturation_threshold: 40       # Min saturation for color detection
    # For blob detection
    min_blob_area: 100
    max_blob_area: 5000
```

<!-- USER_ATTENTION: Tune these parameters based on your lighting and camera setup -->

---

## board_map.yaml

**Location**: `src/gantry_control/config/board_map.yaml`

Maps chess square notation to physical X/Y coordinates.

```yaml
# Board Coordinate Mapping
# Coordinate system: origin (0,0) at bottom-left (player's perspective)
# +X = rightward toward h-file / X limit switch (right side)
# +Y = backward toward rank 8 / camera tower (away from player)

gantry_kinematics_node:
  ros__parameters:
    # Physical board parameters (calibrate after installation)
    square_size_x_mm: 25.0         # File-to-file spacing
    square_size_y_mm: 25.0         # Rank-to-rank spacing
    board_origin_x_mm: 20.0        # X of a1 center from origin (left margin)
    board_origin_y_mm: 20.0        # Y of a1 center from origin (front margin)
    x_max_mm: 290.0                # X travel distance to X limit switch
    
    # Calibration
    steps_per_mm: 5.0              # Full-step baseline (calibrate on hardware)
    
motion_planner_node:
  ros__parameters:
    # Coordinate formula:
    #   x = board_origin_x_mm + col_index * square_size_x_mm  (a=0, h=7)
    #   y = board_origin_y_mm + rank_index * square_size_y_mm (rank1=0, rank8=7)
    #
    # Estimated square centers (calibrate with gantry/square_nav test):
    #   a1: (20, 20)   h1: (195, 20)
    #   a8: (20, 195)  h8: (195, 195)
    
    square_size_x_mm: 25.0         # File-to-file spacing
    square_size_y_mm: 25.0         # Rank-to-rank spacing
    board_origin_x_mm: 20.0
    board_origin_y_mm: 20.0
    
    # Safe routing corridor: X right of h-file (outside board, used for capture routing)
    board_edge_safe_x_mm: 230.0
    
    # Graveyard: right of the board and above rank 8 (calibrate position)
    graveyard_origin_x_mm: 230.0   # X of first slot (right of h-file)
    graveyard_origin_y_mm: 215.0   # Y of graveyard row (above rank 8)
    graveyard_slot_spacing_mm: 22.0
    graveyard_cols: 8
    # Slots fill leftward (decreasing X) from graveyard_origin_x
    
    # Motion parameters
    move_speed_mm_s: 50.0          # Travel speed for piece moves
```

<!-- USER_ATTENTION: Calibrate board_origin_x/y_mm and x_max_mm with physical measurement.
Run gantry/square_nav test to verify square positions after calibration. -->

---

## Launch File Parameters

### full_system_launch.py

Parameters that can be passed at launch time:

```bash
ros2 launch src/launch/full_system_launch.py \
    use_sim:=false \
    debug:=false \
    log_level:=info
```

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `use_sim` | bool | false | Use simulation instead of real hardware |
| `debug` | bool | false | Enable debug logging |
| `log_level` | string | "info" | Log level (debug/info/warn/error) |
| `time_control` | int | 600 | Time control in seconds |

---

## Environment Variables

| Variable | Purpose | Default |
|----------|---------|---------|
| `GPIOZERO_PIN_FACTORY` | GPIO library backend | "rpigpio" |
| `STOCKFISH_PATH` | Path to Stockfish binary | "/usr/bin/stockfish" |
| `CHESS_LOG_LEVEL` | Application log level | "INFO" |

Set in your `.bashrc` or launch file:
```bash
export STOCKFISH_PATH="/usr/games/stockfish"
```

---

## Parameter Validation

Key constraints to verify:

| Parameter | Valid Range | Notes |
|-----------|-------------|-------|
| BCM pin numbers | 0-27 | Not all pins are GPIO |
| min_step_delay_ms | ≥2.0 | Lower values can reduce torque/reliability |
| engage_pwm | 0-100 | Percentage |
| debounce_ms | 10-100 | Too low = false triggers |
| steps_per_mm | ~5 (full-step) | Depends on pulley/belt and microstepping |

---

## Updating Configuration

1. Edit the YAML file
2. Rebuild the package (if file location changed)
3. Re-source the workspace
4. Re-launch nodes

```bash
# After editing config
colcon build --packages-select <package>
source install/setup.bash
ros2 launch src/launch/full_system_launch.py
```

---

*See [pinout.md](../hardware/pinout.md) for GPIO details.*
