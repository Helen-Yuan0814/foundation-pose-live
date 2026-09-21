#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
CONFIG_PATH="${1:-FoundationPose/config/dual_camera_mug_meat_can.yml}"

primary_pid=""
table_pid=""
ready_dir="$(mktemp -d /tmp/foundationpose-dual-ready.XXXXXX)"
primary_ready="$ready_dir/primary.ready"

cleanup() {
  trap - EXIT INT TERM
  for pid in "$primary_pid" "$table_pid"; do
    if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
      kill -INT "$pid" 2>/dev/null || true
    fi
  done
  for pid in "$primary_pid" "$table_pid"; do
    if [[ -n "$pid" ]]; then
      wait "$pid" 2>/dev/null || true
    fi
  done
}
trap cleanup EXIT INT TERM

# One process per camera avoids serializing all four object trackers in Python.
# GPU contention still affects throughput: measure fresh output before execution.
bash "$SCRIPT_DIR/run_live.sh" \
  --config "$CONFIG_PATH" \
  --camera_serial 024122061301 \
  --pose_output output/poses_primary.jsonl \
  --ready_file "$primary_ready" \
  --recovery_state_file "$ready_dir/primary.json" \
  --peer_recovery_state_file "$ready_dir/table.json" \
  --recovery_lock_file "$ready_dir/reselection.lock" \
  --enable_udp \
  --track_refine_iter 2 &
primary_pid=$!

# Start the second GPU process only after the primary masks are accepted and
# fresh tracking is confirmed. This keeps the four mask windows sequential and
# avoids initializing both CUDA models at the same time.
while kill -0 "$primary_pid" 2>/dev/null; do
  if [[ -f "$primary_ready" ]]; then
    break
  fi
  sleep 0.2
done
if ! kill -0 "$primary_pid" 2>/dev/null; then
  wait "$primary_pid"
  exit $?
fi

bash "$SCRIPT_DIR/run_live.sh" \
  --config "$CONFIG_PATH" \
  --camera_serial 810512060304 \
  --pose_output output/poses_table.jsonl \
  --recovery_state_file "$ready_dir/table.json" \
  --peer_recovery_state_file "$ready_dir/primary.json" \
  --recovery_lock_file "$ready_dir/reselection.lock" \
  --enable_udp \
  --track_refine_iter 2 &
table_pid=$!

set +e
wait -n "$primary_pid" "$table_pid"
status=$?
set -e
cleanup
exit "$status"
