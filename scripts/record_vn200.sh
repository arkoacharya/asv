#!/usr/bin/env bash
# Record everything the VN-200 publishes (MCAP, zstd) for replay and for the heading study
# (D-004 note: VN-200 yaw and magnetometer vs UM982 heading, thrusters off and on).
#
#   ./scripts/record_vn200.sh bench_static              # -> data/bags/<date>_<time>_bench_static/
#   ./scripts/record_vn200.sh thrusters_on /um982/heading   # extra topics are appended
#
# Needs the driver running (ros2 launch asv_bringup vn200.launch.py). Stop with Ctrl-C.
# Bags are git-ignored; note each kept run in data/bags.md and the PROJECT_MEMORY execution log.
set -euo pipefail

LABEL=${1:-vn200}
shift || true
REPO=$(cd "$(dirname "$0")/.." && pwd)
OUT="$REPO/data/bags/$(date +%Y-%m-%d_%H%M%S)_${LABEL}"
mkdir -p "$REPO/data/bags"

TOPICS=(
  /vn200/imu                # attitude incl. yaw (ENU), rates, specific force, 200 Hz
  /vn200/mag                # compensated magnetic field, 50 Hz
  /vn200/mag_uncompensated  # raw field, 50 Hz (for our own hard/soft-iron fit)
  /vn200/ins/fix
  /vn200/ins/velocity
  /vn200/gnss/fix
  /vn200/gnss/velocity
  /vn200/time_reference
  /vn200/pressure
  /vn200/temperature
  /vn200/status             # INS mode, yaw/pitch/roll sigmas, gravity check, clock
  /attitude_tf/roll_pitch
  /tf
  /tf_static
  /diagnostics
)

if ! ros2 topic list 2>/dev/null | grep -qx /vn200/imu; then
  echo "No /vn200/imu yet: start the driver first (ros2 launch asv_bringup vn200.launch.py)." >&2
  exit 1
fi

echo "Recording to $OUT"
exec ros2 bag record -s mcap --storage-preset-profile zstd_fast -o "$OUT" "${TOPICS[@]}" "$@"
