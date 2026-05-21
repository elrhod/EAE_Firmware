#!/usr/bin/env bash
# -----------------------------------------------------------------------------
# File   : launch.sh
# Author : Eduardo Rhod
# Date   : 2025-05
# Brief  : Build and run the cooling loop simulation.
#
# Usage:
#   ./launch.sh                         # default parameters
#   ./launch.sh --setpoint 55 --kp 3.0  # custom parameters
#   ./launch.sh --help                  # show available options
# -----------------------------------------------------------------------------

# guarantees that any call will result in the correct path
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "=== Building ==="
cmake -S "${SCRIPT_DIR}" -B "${SCRIPT_DIR}/build" -Wno-dev
cmake --build "${SCRIPT_DIR}/build" --parallel

echo ""
echo "=== Running ==="
"${SCRIPT_DIR}/build/cooling_loop" "$@"
