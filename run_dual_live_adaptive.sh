#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
CONFIG_PATH="${1:-FoundationPose/config/dual_camera_mug_meat_can.yml}"

# Compatibility entry point: use independent camera workers, retaining two
# refinement iterations. The previous sequential four-object loop was ~4.55 Hz
# and could not supply three real observations in the robot's 0.30 s window.
exec bash "$SCRIPT_DIR/run_dual_live_parallel.sh" "$CONFIG_PATH"
