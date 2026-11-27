#!/usr/bin/env bash
# One-time host setup for the OAK-D LR (Ubuntu 24.04, Jetson or laptop). From the repo root:
#
#   sudo ./scripts/setup_oak_host.sh
#
# It: installs the udev rule (camera usable without root, USB autosuspend off for it);
# creates /opt/asv/oak-venv with depthai + numpy for oak_probe, so the system Python that
# ROS uses is left alone (Ubuntu 24.04 refuses system-wide pip installs, rightly);
# and shows what the host currently sees of the camera.
#
# The ROS driver itself (ros-jazzy-depthai-ros-driver-v3) comes from apt via rosdep:
#   rosdep install --from-paths src --ignore-src -y
set -euo pipefail

if [[ $EUID -ne 0 ]]; then
  echo "Run with sudo." >&2
  exit 1
fi
REPO=$(cd "$(dirname "$0")/.." && pwd)
RULE_SRC="$REPO/src/asv_bringup/udev/99-asv-oak.rules"
RULE=/etc/udev/rules.d/99-asv-oak.rules
VENV=/opt/asv/oak-venv
DEPTHAI_VERSION=${DEPTHAI_VERSION:-3.12.2}

echo "== udev rule"
install -m 0644 "$RULE_SRC" "$RULE"
udevadm control --reload-rules
udevadm trigger --subsystem-match=usb --attr-match=idVendor=03e7 || true
echo "installed $RULE"

echo "== probe environment ($VENV, depthai $DEPTHAI_VERSION)"
if ! python3 -c "import venv, ensurepip" 2>/dev/null; then
  apt-get update -q && apt-get install -y -q python3-venv
fi
if [[ ! -x "$VENV/bin/python3" ]]; then
  mkdir -p "$(dirname "$VENV")"
  python3 -m venv "$VENV"
fi
"$VENV/bin/pip" install -q --upgrade pip
"$VENV/bin/pip" install -q "depthai==$DEPTHAI_VERSION" numpy
"$VENV/bin/python3" -c "import depthai; print('depthai', depthai.__version__, 'in', '$VENV')"

echo "== what the host sees now"
if lsusb -d 03e7: >/dev/null 2>&1; then
  lsusb -d 03e7:
  # Negotiated speed of each Movidius device: 5000M = USB 3, 480M = USB 2 (bad cable or port)
  for d in /sys/bus/usb/devices/*; do
    if [[ -f "$d/idVendor" && "$(cat "$d/idVendor")" == "03e7" ]]; then
      echo "  $(basename "$d"): $(cat "$d/idProduct") at $(cat "$d/speed") Mbit/s, power/control=$(cat "$d/power/control" 2>/dev/null || echo n/a)"
    fi
  done
else
  echo "No OAK on USB right now (a PoE unit is found over the network by oak_probe --list)."
fi

cat <<EOF

Done. Next:
  unplug and replug the camera, then
  $REPO/scripts/oak_probe.sh --list
  $REPO/scripts/oak_probe.sh              # 20 s bench test, PASS/FAIL
EOF
