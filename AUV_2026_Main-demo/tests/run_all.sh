#!/usr/bin/env bash
#
# Full test suite for the visual servoing work: the C firmware protocol tests
# (compiled and run natively) plus the Python control-stack tests.
#
#   ./tests/run_all.sh
#
set -uo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

BUILD_DIR="${TMPDIR:-/tmp}/auv_comm_tests"
mkdir -p "$BUILD_DIR"

status=0

echo "==> STM32 <-> Jetson protocol (C, native build)"
if gcc -std=c11 -Wall -Wextra \
        -I stm/auv_stm32f401/Core/Inc \
        tests/comm/test_comm_protocol.c \
        stm/auv_stm32f401/Core/Src/comm_protocol.c \
        -lm -o "$BUILD_DIR/test_comm"; then
    "$BUILD_DIR/test_comm" || status=1
else
    echo "  BUILD FAILED"
    status=1
fi

echo
echo "==> Control stack (Python)"
python3 -m pytest \
    tests/test_pid.py \
    tests/test_vision_telemetry.py \
    tests/test_thruster_allocator.py \
    tests/test_visual_servo.py \
    tests/test_cmd_mux_override.py \
    tests/test_vision_end_to_end.py \
    -q || status=1

echo
if [ "$status" -eq 0 ]; then
    echo "ALL TESTS PASSED"
else
    echo "TESTS FAILED"
fi
exit "$status"
