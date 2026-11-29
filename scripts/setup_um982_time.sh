#!/usr/bin/env bash
# GNSS time for the whole Jetson: chrony takes coarse time from the UM982 driver (SHM) and, once
# the PPS wire and its pps-gpio overlay are in place, the exact second from /dev/pps0.
#
#   sudo ./scripts/setup_um982_time.sh          # install/refresh; run again after PPS is wired
#
# Why this shape (docs/sensors/um982.md, "Time: PPS and chrony"):
#   * chrony, not systemd-timesyncd: timesyncd cannot use a reference clock;
#   * no gpsd: it would need the serial port our driver owns;
#   * SHM 0 is fed by um982_node with GNSS time once per second (a few ms of USB jitter); it
#     numbers the PPS pulses (PPS "lock GNSS") and is the time source on the water when there is
#     no PPS and no internet;
#   * the PPS line is added only when /dev/pps0 exists: chronyd refuses to start with a missing
#     refclock device.
set -euo pipefail

if [[ $EUID -ne 0 ]]; then
  echo "Run with sudo." >&2
  exit 1
fi
CONF_DIR=/etc/chrony/conf.d
CONF=$CONF_DIR/asv-um982.conf

if ! command -v chronyd >/dev/null 2>&1; then
  echo "== installing chrony (replaces systemd-timesyncd) and pps-tools"
  apt-get update
  apt-get install -y chrony pps-tools
elif ! command -v ppstest >/dev/null 2>&1; then
  apt-get install -y pps-tools
fi
if ! grep -qE '^\s*confdir\s+/etc/chrony/conf.d' /etc/chrony/chrony.conf; then
  echo "confdir /etc/chrony/conf.d" >> /etc/chrony/chrony.conf
  echo "== added 'confdir /etc/chrony/conf.d' to /etc/chrony/chrony.conf"
fi
mkdir -p "$CONF_DIR"

{
  echo "# Written by scripts/setup_um982_time.sh (T-103). Do not edit by hand; rerun the script."
  echo "# Coarse GNSS time from um982_node (chrony_shm_unit 0). perm=0666: the driver runs as a normal user."
  echo "refclock SHM 0:perm=0666 refid GNSS poll 3 precision 1e-2 offset 0.0 delay 0.2"
  if [[ -e /dev/pps0 ]]; then
    echo "# Exact second from the UM982 PPS (pps-gpio), numbered by the GNSS source above."
    echo "refclock PPS /dev/pps0 lock GNSS refid PPS poll 4 precision 1e-7 prefer"
  else
    echo "# PPS: /dev/pps0 not present yet (wire PPS + pps-gpio overlay, then rerun this script)."
  fi
} > "$CONF"
echo "== wrote $CONF:"
sed 's/^/     /' "$CONF"

systemctl enable --now chrony >/dev/null 2>&1 || true
systemctl restart chrony
sleep 2
echo "== chronyc sources (GNSS appears once um982_node runs; PPS gets '*' once selected):"
chronyc sources -v || true
if [[ -e /dev/pps0 ]]; then
  echo "== a few PPS pulses (Ctrl-C not needed):"
  timeout 3 ppstest /dev/pps0 || true
fi
