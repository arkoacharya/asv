#!/usr/bin/env bash
# GNSS time for the whole Jetson: chrony takes coarse time from the UM982 driver (SHM) and, once
# the PPS wire and its pps-gpio overlay are in place, the exact second from its pps-gpio device (found by name).
#
#   sudo ./scripts/setup_um982_time.sh          # install/refresh; run again after PPS is wired
#
# Why this shape (docs/sensors/um982.md, "Time: PPS and chrony"):
#   * chrony, not systemd-timesyncd: timesyncd cannot use a reference clock;
#   * no gpsd: it would need the serial port our driver owns;
#   * SHM 0 is fed by um982_node with GNSS time once per second (a few ms of USB jitter); it
#     numbers the PPS pulses (PPS "lock GNSS") and is the time source on the water when there is
#     no PPS and no internet;
#   * the PPS line is added only when the UM982 PPS device exists: chronyd refuses to start with a missing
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

# Which /dev/ppsN is the UM982's? Never assume pps0: the Orin Nano already has a PPS device of
# its own (seen 2026-11-29: /dev/pps0 with no wire attached). Ours is the pps-gpio node named
# "um982-pps" by scripts/setup_um982_pps.sh; PPS_DEV=/dev/ppsN overrides.
PPS_DEV="${PPS_DEV:-}"
if [[ -z "$PPS_DEV" ]]; then
  for d in /sys/class/pps/pps*; do
    [[ -e "$d/name" ]] || continue
    if grep -qi "um982" "$d/name"; then PPS_DEV="/dev/$(basename "$d")"; fi
  done
fi
echo "== PPS devices present:"
for d in /sys/class/pps/pps*; do
  [[ -e "$d/name" ]] && echo "     /dev/$(basename "$d"): $(cat "$d/name")"
done
echo "   UM982 PPS: ${PPS_DEV:-none yet}"

{
  echo "# Written by scripts/setup_um982_time.sh (T-103). Do not edit by hand; rerun the script."
  echo "# Coarse GNSS time from um982_node (chrony_shm_unit 0). perm=0666: the driver runs as a normal user."
  echo "refclock SHM 0:perm=0666 refid GNSS poll 3 precision 1e-2 offset 0.0 delay 0.2"
  if [[ -n "$PPS_DEV" && -e "$PPS_DEV" ]]; then
    echo "# Exact second from the UM982 PPS (pps-gpio), numbered by the GNSS source above."
    echo "refclock PPS $PPS_DEV lock GNSS refid PPS poll 4 precision 1e-7 prefer"
  else
    echo "# PPS: the UM982 pps-gpio device is not present yet (setup_um982_pps.sh, wire, reboot, rerun)."
  fi
} > "$CONF"
echo "== wrote $CONF:"
sed 's/^/     /' "$CONF"

systemctl enable --now chrony >/dev/null 2>&1 || true
systemctl restart chrony
sleep 2
echo "== chronyc sources (GNSS appears once um982_node runs; PPS gets '*' once selected):"
chronyc sources -v || true
if [[ -n "$PPS_DEV" && -e "$PPS_DEV" ]]; then
  echo "== a few PPS pulses from $PPS_DEV (Ctrl-C not needed):"
  timeout 3 ppstest "$PPS_DEV" || true
fi
