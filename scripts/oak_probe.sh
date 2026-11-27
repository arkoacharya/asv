#!/usr/bin/env bash
# Run oak_probe from the source tree in its venv: works before anything is built and
# needs no ROS. (After colcon build, `ros2 run oak_tools oak_probe` does the same.)
#   ./scripts/oak_probe.sh --list
#   ./scripts/oak_probe.sh --target-distance 5.0 --save /tmp/oak
set -euo pipefail
REPO=$(cd "$(dirname "$0")/.." && pwd)
VENV=/opt/asv/oak-venv
if [[ ! -x "$VENV/bin/python3" ]]; then
  echo "No $VENV yet: run  sudo ./scripts/setup_oak_host.sh" >&2
  exit 2
fi
export PYTHONPATH="$REPO/src/asv_drivers/oak_tools${PYTHONPATH:+:$PYTHONPATH}"
exec "$VENV/bin/python3" -m oak_tools.probe "$@"
