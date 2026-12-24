#!/usr/bin/env bash
# Everything needed to find why the OAK-D LR drops out (E-018), in one file to attach.
# From the repo root, on the Jetson:
#
#   ./scripts/oak_doctor.sh              # facts only, ~10 s (camera running or not)
#   ./scripts/oak_doctor.sh --soak 10    # also run the camera 10 min in the boat mode and time
#                                        # every crash and recovery (stop other camera launches first)
#
# Writes ~/oak_doctor_<time>.tgz: report.txt (versions, USB, DDS, ffmpeg, kernel log, crash dump
# summary, soak timeline), the soak's launch log and the crash dumps. Attach that one file.
# Needs no root; uses `sudo -n` only where it helps (kernel log), so a password is never asked.
set -uo pipefail

SOAK_MIN=0
if [[ ${1:-} == --soak ]]; then SOAK_MIN=${2:-10}; fi
REPO=$(cd "$(dirname "$0")/.." && pwd)
STAMP=$(date +%Y%m%d_%H%M%S)
OUT=$HOME/oak_doctor_$STAMP
mkdir -p "$OUT"
R=$OUT/report.txt
DUMPS=$HOME/.cache/depthai/crashdumps

h() { echo; echo "===== $*"; }

dumps_count() { find "$DUMPS" -name '*.tar.gz' 2>/dev/null | wc -l; }

{
  echo "oak_doctor $STAMP on $(hostname)"
  h "repo"; git -C "$REPO" log --oneline -1; git -C "$REPO" status -sb | head -1
  h "system"; head -1 /etc/nv_tegra_release 2>/dev/null; uname -r; nproc
  (nvpmodel -q 2>/dev/null || sudo -n nvpmodel -q 2>/dev/null) | head -2
  h "depthai and video packages"
  dpkg -l 2>/dev/null | awk '/depthai|ffmpeg-image-transport|^ii +ffmpeg |libusb-1.0/ {print $2, $3}'
  echo "-- apt history (depthai):"
  zgrep -h -E "^Start-Date|depthai" /var/log/apt/history.log* 2>/dev/null | grep -B1 depthai | grep -v '^--' | tail -12
  h "ROS transport"; echo "RMW=${RMW_IMPLEMENTATION:-unset} CYCLONEDDS_URI=${CYCLONEDDS_URI:-unset}"
  echo "net.core.rmem_max=$(cat /proc/sys/net/core/rmem_max)"
  h "ffmpeg"; "$REPO/scripts/setup_ffmpeg_host.sh" 2>&1 | grep -E "ffmpeg version|built with|PASS|FAIL|Installed"
  h "USB"; lsusb -t 2>/dev/null
  for d in /sys/bus/usb/devices/*; do
    [[ -f $d/idVendor && $(cat "$d/idVendor") == 03e7 ]] || continue
    echo "$(basename "$d"): 03e7:$(cat "$d/idProduct") $(cat "$d/product" 2>/dev/null) at $(cat "$d/speed") Mbit/s," \
         "power/control=$(cat "$d/power/control" 2>/dev/null) autosuspend=$(cat "$d/power/autosuspend" 2>/dev/null)"
  done
  echo "usbcore autosuspend default: $(cat /sys/module/usbcore/parameters/autosuspend) s"
  h "kernel log: USB events (last 60)"
  (sudo -n dmesg -T 2>/dev/null || journalctl -k -n 3000 --no-pager 2>/dev/null) \
    | grep -i -E "usb [0-9-]+(\.[0-9]+)*:|xhci|over-current|03e7|luxonis|reset .*speed" | tail -60
  h "crash dumps (summary)"; python3 "$REPO/scripts/oak_crash_summary.py" --dumps "$DUMPS"
} > "$R" 2>&1

if [[ $SOAK_MIN -gt 0 ]]; then
  if pgrep -f "component_runner.*depthai" >/dev/null; then
    echo "A camera launch is already running: stop it (Ctrl-C) and run the soak again." | tee -a "$R"
    SOAK_MIN=0
  fi
fi
if [[ $SOAK_MIN -gt 0 && ! -f $REPO/install/setup.bash ]]; then
  echo "No $REPO/install: build the workspace first (colcon build)." | tee -a "$R"
  SOAK_MIN=0
fi
if [[ $SOAK_MIN -gt 0 ]]; then
  # shellcheck disable=SC1091
  source "$REPO/install/setup.bash"
  before=$(dumps_count)
  echo "Soak: boat mode (rgb:=h265) for $SOAK_MIN min; leave the camera alone..."
  timeout -s INT -k 20 $((SOAK_MIN * 60)) ros2 launch asv_bringup oak.launch.py rgb:=h265 \
    > "$OUT/launch.log" 2>&1 &
  LPID=$!
  sleep 45
  top -b -n1 -o %CPU | head -15 > "$OUT/top.txt" 2>&1
  wait $LPID
  {
    h "soak: $SOAK_MIN min, boat mode"
    echo "new crash dumps during the soak: $(( $(dumps_count) - before ))"
    python3 "$REPO/scripts/oak_crash_summary.py" --no-dumps --log "$OUT/launch.log"
    echo "-- CPU 45 s in:"; cat "$OUT/top.txt"
  } >> "$R" 2>&1
fi

echo
awk '/== where it crashed/{f=1} f&&/^$/{exit} f' "$R"
awk '/===== soak/{f=1} f&&/^-- CPU/{exit} f' "$R"
[[ -d $DUMPS ]] && cp -r "$DUMPS" "$OUT/crashdumps"
tar czf "$OUT.tgz" -C "$HOME" "$(basename "$OUT")" && rm -rf "$OUT"
echo "Report: $OUT.tgz  <- attach this file"
