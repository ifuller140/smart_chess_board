#!/usr/bin/env bash
# Hardware Test Runner with proper ROS 2 environment
#
# Usage: ./run_hw_test.sh [args passed to test_runner.py]
# Example: ./run_hw_test.sh --category gantry --subtest limits
#
# Tests run as the current user and drive the hardware through the running ROS
# nodes, so no sudo is needed. (A root test process did not receive the clock
# button from nodes running as the normal user.)

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

echo "Sourcing ROS 2 humble underlay..."
source /opt/ros/humble/setup.bash

if [ -f install/setup.bash ]; then
    echo "Sourcing workspace overlay..."
    source install/setup.bash
else
    echo "WARNING: install/setup.bash not found. Did you run colcon build?"
    echo "Continuing with underlay only..."
fi

echo "Running hardware tests..."
echo ""

python3 -m chess_hw_interface.testing.test_runner "$@"

exit_code=$?
if [ $exit_code -eq 0 ]; then
    echo ""
    echo "✓ Tests completed successfully"
else
    echo ""
    echo "✗ Tests failed with exit code $exit_code"
fi

exit $exit_code
