#!/usr/bin/env python3
"""Quick test script for the Z-axis SG90 servo on GPIO 12 (BCM).

Uses pigpio (matches src/chess_hw_interface servo_node.py and
pins.yaml's servo_node parameters) instead of RPi.GPIO. This talks to
the pigpiod daemon over a socket, so the script itself does not need
to run as root.

Requires the pigpio daemon running on the Pi (see .agent/workflows/deploy.md):
    sudo systemctl enable --now pigpiod
"""

import sys
import time

import pigpio

Z_SERVO_PIN = 12

# Sweep range for interactive calibration (typical SG90 full travel)
MIN_PULSE = 500
MAX_PULSE = 2500


def angle_to_pulsewidth(degrees: float) -> int:
    """Convert 0-180° to a pigpio pulse width in microseconds."""
    return int(MIN_PULSE + (degrees / 180.0) * (MAX_PULSE - MIN_PULSE))


HELP = """
  <number>   go to that angle (0-180)
  + / -      angle +1 (down) / -1 (up)
  e / r      go to engage / release angle
  se / sr    use the current angle as engage / release
  h          toggle HOLD (keep signal on) / CUT (stop after 0.5s, like servo_node)
  p          toggle signal type: normal (like servo_node) / hardware PWM
  v <n>      move speed in degrees per second (0 = full speed)
  c [n]      n cycles release -> engage (default 5), pausing so you can check height
  q          quit
"""


def main():
    pi = pigpio.pi()
    if not pi.connected:
        print("Cannot connect to pigpiod. Start it with: sudo pigpiod")
        sys.exit(1)

    engage, release = 170.0, 135.0  # match pins.yaml
    angle = release
    hold = False
    hw_pwm = False
    speed = 0.0       # deg/s, 0 = jump straight there
    position = None   # last angle sent; unknown until the first move

    def send(deg):
        pulse = angle_to_pulsewidth(deg)
        if hw_pwm:
            pi.hardware_PWM(Z_SERVO_PIN, 50, pulse * 50)  # duty in millionths
        else:
            pi.set_servo_pulsewidth(Z_SERVO_PIN, pulse)

    def move(deg):
        nonlocal position
        if speed > 0 and position is not None:
            # One new target per 20ms servo frame
            steps = int(abs(deg - position) / speed / 0.02)
            for i in range(1, steps):
                send(position + (deg - position) * i / steps)
                time.sleep(0.02)
        send(deg)
        position = deg
        time.sleep(0.5)
        if not hold:
            pi.set_servo_pulsewidth(Z_SERVO_PIN, 0)

    try:
        pi.set_mode(Z_SERVO_PIN, pigpio.OUTPUT)
        move(angle)
        print(HELP)
        while True:
            mode = ("HOLD" if hold else "CUT") + (", HW PWM" if hw_pwm else "") + (f", {speed:g} deg/s" if speed else "")
            parts = input(f"[{angle:g} deg, {mode}, e={engage:g} r={release:g}]> ").split()
            if not parts:
                continue
            cmd = parts[0].lower()
            try:
                if cmd == "q":
                    break
                elif cmd == "h":
                    hold = not hold
                    move(angle)
                elif cmd == "p":
                    hw_pwm = not hw_pwm
                    move(angle)
                elif cmd == "v":
                    speed = max(0.0, float(parts[1])) if len(parts) > 1 else 0.0
                elif cmd == "se":
                    engage = angle
                elif cmd == "sr":
                    release = angle
                elif cmd == "c":
                    count = int(parts[1]) if len(parts) > 1 else 5
                    for i in range(count):
                        move(release)
                        time.sleep(0.5)
                        move(engage)
                        angle = engage
                        input(f"  cycle {i + 1}/{count}: check height, press Enter")
                else:
                    if cmd == "e":
                        target = engage
                    elif cmd == "r":
                        target = release
                    elif cmd in ("+", "-"):
                        target = angle + (1 if cmd == "+" else -1)
                    else:
                        target = float(cmd)
                    if not 0 <= target <= 180:
                        print("  Out of range (0-180)")
                        continue
                    angle = target
                    move(angle)
            except ValueError:
                print(HELP)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        print(f"\nengage={engage:g}  release={release:g}")
        pi.set_servo_pulsewidth(Z_SERVO_PIN, angle_to_pulsewidth(release))
        time.sleep(0.5)
        pi.set_servo_pulsewidth(Z_SERVO_PIN, 0)  # stop pulses to avoid jitter
        pi.stop()


if __name__ == "__main__":
    main()
