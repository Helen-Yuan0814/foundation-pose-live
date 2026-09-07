#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export FOUNDATIONPOSE_CPU_THREADS="${FOUNDATIONPOSE_CPU_THREADS:-1}"
# Limit competing CPU pools before NumPy/OpenCV/PyTorch are imported.
export OMP_NUM_THREADS="$FOUNDATIONPOSE_CPU_THREADS"
export MKL_NUM_THREADS="$FOUNDATIONPOSE_CPU_THREADS"
export OPENBLAS_NUM_THREADS="$FOUNDATIONPOSE_CPU_THREADS"
export NUMEXPR_NUM_THREADS="$FOUNDATIONPOSE_CPU_THREADS"
exec python "$SCRIPT_DIR/FoundationPose/interactive.py" "$@"
