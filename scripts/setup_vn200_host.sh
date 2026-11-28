#!/usr/bin/env bash
# One-time host setup for the VN-200 (Ubuntu 24.04, Jetson or laptop). Run from the repo root:
#
#   sudo ./scripts/setup_vn200_host.sh                # if the VN-200 is the only USB-serial device
#   sudo ./scripts/setup_vn200_host.sh /dev/ttyUSB1   # otherwise name it (vn200_probe --scan tells you)
#
# It: adds you to 'dialout'; removes brltty (it hijacks USB-serial adapters on Ubuntu);
# installs a udev rule that names the adapter /dev/asv/vn200 by its serial number, keeps
# ModemManager off it and sets the FTDI latency timer to 1 ms.
set -euo pipefail

if [[ $EUID -ne 0 ]]; then
  echo "Run with sudo." >&2
  exit 1
fi
REPO=$(cd "$(dirname "$0")/.." && pwd)
TEMPLATE="$REPO/src/asv_bringup/udev/99-asv-vn200.rules.in"
RULE=/etc/udev/rules.d/99-asv-vn200.rules
USER_NAME=${SUDO_USER:-$USER}

echo "== serial port permissions for $USER_NAME"
usermod -aG dialout "$USER_NAME"

if dpkg -s brltty >/dev/null 2>&1; then
  echo "== removing brltty (claims USB-serial adapters)"
  apt-get remove -y brltty
fi

DEV=${1:-}
if [[ -z "$DEV" ]]; then
  shopt -s nullglob
  devs=(/dev/ttyUSB* /dev/ttyACM*)
  if (( ${#devs[@]} != 1 )); then
    echo "Found ${#devs[@]} USB serial devices (${devs[*]:-none})." >&2
    echo "Unplug the others or pass the VN-200's device, e.g. sudo $0 /dev/ttyUSB0" >&2
    exit 1
  fi
  DEV=${devs[0]}
fi

props=$(udevadm info --query=property --name="$DEV")
VENDOR=$(sed -n 's/^ID_VENDOR_ID=//p' <<<"$props")
PRODUCT=$(sed -n 's/^ID_MODEL_ID=//p' <<<"$props")
SERIAL=$(sed -n 's/^ID_SERIAL_SHORT=//p' <<<"$props")
if [[ -z "$VENDOR" || -z "$PRODUCT" ]]; then
  echo "$DEV is not a USB device; for a Jetson UART write the rule by hand (see docs/sensors/vn200.md)." >&2
  exit 1
fi
echo "== $DEV is USB $VENDOR:$PRODUCT serial '${SERIAL:-none}'"

# Other rules for the same adapter type (left over from earlier setups) can rename the device,
# widen its permissions (MODE:= even locks them) or grab every adapter of this type.
RULES_DIR=${RULES_DIR:-/etc/udev/rules.d}
conflicts=()
for f in "$RULES_DIR"/*.rules; do
  [[ -e "$f" && "$f" != "$RULE" ]] || continue
  if grep -qiE "idVendor\}==\"$VENDOR\"" "$f" && grep -qiE "idProduct\}==\"$PRODUCT\"" "$f"; then
    conflicts+=("$f")
  fi
done
if (( ${#conflicts[@]} )); then
  echo "WARNING: other udev rules also match USB $VENDOR:$PRODUCT and can override /dev/asv/vn200's"
  echo "         permissions or claim other adapters of this type:"
  for f in "${conflicts[@]}"; do
    echo "           $f: $(grep -iE "idVendor" "$f" | head -1)"
  done
  echo "         If nothing else uses them, move them aside:"
  echo "           sudo mkdir -p /etc/udev/rules.d.disabled && sudo mv <file> /etc/udev/rules.d.disabled/"
fi

sed -e "s/@VENDOR@/$VENDOR/" -e "s/@PRODUCT@/$PRODUCT/" -e "s/@SERIAL@/$SERIAL/" "$TEMPLATE" > "$RULE"
if [[ -z "$SERIAL" ]]; then
  echo "WARNING: this adapter has no serial number; the rule matches any $VENDOR:$PRODUCT device."
  sed -i 's/, ATTRS{serial}==""//' "$RULE"
fi
echo "== installed $RULE"

udevadm control --reload-rules
udevadm trigger --subsystem-match=tty --subsystem-match=usb-serial
sleep 1

if [[ -e /dev/asv/vn200 ]]; then
  real=$(readlink -f /dev/asv/vn200)
  lt="/sys/bus/usb-serial/devices/$(basename "$real")/latency_timer"
  echo "== /dev/asv/vn200 -> $real, latency timer: $( [[ -r $lt ]] && cat "$lt" || echo n/a ) ms"
else
  echo "/dev/asv/vn200 did not appear: unplug and replug the cable, then check 'ls -l /dev/asv'." >&2
fi
echo "Done. Log out and back in (or reboot) so the dialout group membership takes effect."
