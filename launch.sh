#!/usr/bin/env bash
# -----------------------------------------------------------------------------
# File   : launch.sh
# Author : Eduardo Rhod
# Date   : 2025-05
# Brief  : Build and run the EAE cooling loop simulation.
#
# Usage:
#   ./launch.sh                                    # default parameters
#   ./launch.sh --setpoint 55 --kp 3.0            # custom parameters
#   ./launch.sh --help                             # show available options
#   ./launch.sh --test                             # build and run unit tests
# -----------------------------------------------------------------------------

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "=== Building ==="
cmake -S "${SCRIPT_DIR}" -B "${SCRIPT_DIR}/build" -Wno-dev
cmake --build "${SCRIPT_DIR}/build" --parallel

# Check if --test flag was passed
if [[ "${1:-}" == "--test" ]]; then
    echo ""
    echo "=== Running Tests ==="
    cd "${SCRIPT_DIR}/build" && ctest --output-on-failure
else
    echo ""
    echo "=== Running ==="
    "${SCRIPT_DIR}/build/cooling_loop" "$@"
fi
