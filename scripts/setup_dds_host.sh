#!/usr/bin/env bash
# One-time host setup so ROS 2 carries full-size raw camera frames without losing them
# (Ubuntu 24.04, Jetson or laptop). From the repo root:
#
#   sudo ./scripts/setup_dds_host.sh
#
# It: raises the OS socket receive-buffer limit to 32 MB (now and at every boot);
# installs src/asv_bringup/config/cyclonedds.xml to /etc/asv/cyclonedds.xml; and makes
# your ~/.bashrc use Cyclone DDS (D-016) with that file. Then open a new terminal.
#
# Why (measured, T-110): a raw 1920x1200 frame is 6.9 MB. A normal user with Ubuntu's
# defaults received 3-7 of 30 frames/s on Fast DDS and 1.8 on Cyclone; with this setup 30.1.
# Safe to run again. Services started by systemd do not read ~/.bashrc: give them
# RMW_IMPLEMENTATION and CYCLONEDDS_URI in their unit file.
set -euo pipefail

if [[ $EUID -ne 0 ]]; then
  echo "Run with sudo." >&2
  exit 1
fi
REPO=$(cd "$(dirname "$0")/.." && pwd)
XML_SRC="$REPO/src/asv_bringup/config/cyclonedds.xml"
XML=/etc/asv/cyclonedds.xml
SYSCTL=/etc/sysctl.d/60-asv-dds.conf
RMEM=33554432                                   # 32 MB; core/transport.py warns below 16 MB
USER_NAME=${SUDO_USER:-root}
BASHRC=$(getent passwd "$USER_NAME" | cut -d: -f6)/.bashrc

echo "== OS socket buffer limit"
cat > "$SYSCTL" <<EOF
# ROS 2 / Cyclone DDS: room for full-size raw camera frames (asv scripts/setup_dds_host.sh)
net.core.rmem_max=$RMEM
EOF
sysctl -q -p "$SYSCTL"
echo "net.core.rmem_max = $(cat /proc/sys/net/core/rmem_max)  ($SYSCTL, applied at every boot)"

echo "== Cyclone DDS config"
install -D -m 0644 "$XML_SRC" "$XML"
echo "installed $XML"

echo "== environment in $BASHRC"
touch "$BASHRC"
add_line() {   # add $1 unless an identical line exists; warn about a different value for the same variable
  local line=$1 var=${1#export }; var=${var%%=*}
  if grep -qxF "$line" "$BASHRC"; then
    echo "already there: $line"
  else
    if grep -qE "^[[:space:]]*export[[:space:]]+$var=" "$BASHRC"; then
      echo "NOTE: $BASHRC already sets $var differently; the line added below wins (it comes later):"
      grep -nE "^[[:space:]]*export[[:space:]]+$var=" "$BASHRC" | sed 's/^/  /'
    fi
    echo "$line" >> "$BASHRC"
    echo "added: $line"
  fi
}
add_line 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp'
add_line "export CYCLONEDDS_URI=file://$XML"
chown "$USER_NAME": "$BASHRC" 2>/dev/null || true

if [[ -f /opt/ros/jazzy/setup.bash ]] && ! ls /opt/ros/jazzy/lib/librmw_cyclonedds_cpp.so >/dev/null 2>&1; then
  echo "WARNING: Cyclone DDS for ROS is not installed: sudo apt install ros-jazzy-rmw-cyclonedds-cpp"
fi

cat <<EOF

Done. Open a NEW terminal (or: source ~/.bashrc), then restart every ROS process, e.g.
  ros2 daemon stop
  ros2 launch asv_bringup oak.launch.py rgb:=raw viewer:=true
The viewer's Record panel shows a yellow note if this setup is not in effect.
EOF
