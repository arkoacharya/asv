#!/usr/bin/env bash
# One-time host setup for the UM982 board on USB (Ubuntu 24.04, Jetson or laptop). From the repo root:
#
#   sudo ./scripts/setup_um982_host.sh                # if the UM982 is the only new USB-serial device
#   sudo ./scripts/setup_um982_host.sh /dev/ttyUSB1   # otherwise name it (um982_probe --scan tells you)
#
# It: adds you to 'dialout'; removes brltty (it hijacks USB-serial adapters on Ubuntu); installs a
# udev rule naming the board /dev/asv/um982 by the bridge's serial number, or by the physical USB
# port when the bridge has none (CH340); keeps ModemManager off it; and lists other udev rules that
# also match this bridge type (left-over rules grabbed every adapter of one chip type, T-101).
set -euo pipefail

if [[ $EUID -ne 0 ]]; then
  echo "Run with sudo." >&2
  exit 1
fi
REPO=$(cd "$(dirname "$0")/.." && pwd)
TEMPLATE="$REPO/src/asv_bringup/udev/99-asv-um982.rules.in"
RULE=/etc/udev/rules.d/99-asv-um982.rules
USER_NAME=${SUDO_USER:-${USER:-$(id -un)}}

echo "== serial port permissions for $USER_NAME"
usermod -aG dialout "$USER_NAME"

if dpkg -s brltty >/dev/null 2>&1; then
  echo "== removing brltty (claims USB-serial adapters)"
  apt-get remove -y brltty
fi

DEV=${1:-}
if [[ -z "$DEV" ]]; then
  shopt -s nullglob
  devs=()
  for d in /dev/ttyUSB* /dev/ttyACM*; do
    # Skip the VN-200 if it is already named.
    [[ -e /dev/asv/vn200 && "$(readlink -f /dev/asv/vn200)" == "$d" ]] && continue
    devs+=("$d")
  done
  if (( ${#devs[@]} != 1 )); then
    echo "Found ${#devs[@]} candidate USB serial devices (${devs[*]:-none})." >&2
    echo "Unplug the others or pass the UM982's device, e.g. sudo $0 /dev/ttyUSB1" >&2
    echo "(ros2 run um982_driver um982_probe --scan shows which one answers as a UM982)" >&2
    exit 1
  fi
  DEV=${devs[0]}
fi

props=$(udevadm info --query=property --name="$DEV")
VENDOR=$(sed -n 's/^ID_VENDOR_ID=//p' <<<"$props")
PRODUCT=$(sed -n 's/^ID_MODEL_ID=//p' <<<"$props")
SERIAL=$(sed -n 's/^ID_SERIAL_SHORT=//p' <<<"$props")
DRIVER=$(sed -n 's/^ID_USB_DRIVER=//p' <<<"$props")
PATH_ID=$(sed -n 's/^ID_PATH=//p' <<<"$props")
if [[ -z "$VENDOR" || -z "$PRODUCT" ]]; then
  echo "$DEV is not a USB device; for a Jetson UART write the rule by hand (docs/sensors/um982.md)." >&2
  exit 1
fi
echo "== $DEV is USB $VENDOR:$PRODUCT (driver ${DRIVER:-?}), serial '${SERIAL:-none}', path $PATH_ID"

# A serial number identifies this bridge wherever it is plugged in. CH340-type bridges have none
# (or a constant one), so fall back to the physical USB port: always plug the board in there.
if [[ -n "$SERIAL" && "$SERIAL" != "0000" && "$SERIAL" != "0001" ]]; then
  MATCH="ATTRS{serial}==\"$SERIAL\""
  echo "== matching by serial number"
else
  if [[ -z "$PATH_ID" ]]; then
    echo "No serial number and no USB path for $DEV: cannot write a rule that names only this board." >&2
    exit 1
  fi
  MATCH="ENV{ID_PATH}==\"$PATH_ID\""
  echo "== this bridge has no serial number: matching the USB port ($PATH_ID)."
  echo "   Always plug the UM982 into this same USB port (and hub port), or rerun this script."
fi

RULES_DIR=${RULES_DIR:-/etc/udev/rules.d}
conflicts=()
for f in "$RULES_DIR"/*.rules; do
  [[ -e "$f" && "$f" != "$RULE" ]] || continue
  if grep -qiE "idVendor\}==\"$VENDOR\"" "$f" && grep -qiE "idProduct\}==\"$PRODUCT\"" "$f"; then
    conflicts+=("$f")
  fi
done
if (( ${#conflicts[@]} )); then
  echo "WARNING: other udev rules also match USB $VENDOR:$PRODUCT and can rename this board, change its"
  echo "         permissions or claim it as another device:"
  for f in "${conflicts[@]}"; do
    echo "           $f: $(grep -iE "idVendor" "$f" | head -1)"
  done
  echo "         If nothing else uses them, move them aside:"
  echo "           sudo mkdir -p /etc/udev/rules.d.disabled && sudo mv <file> /etc/udev/rules.d.disabled/"
fi

sed -e "s/@VENDOR@/$VENDOR/" -e "s/@PRODUCT@/$PRODUCT/" -e "s|@MATCH@|$MATCH|" "$TEMPLATE" > "$RULE"
if [[ "$DRIVER" == "ftdi_sio" ]]; then
  echo 'ACTION=="add", SUBSYSTEM=="usb-serial", DRIVER=="ftdi_sio", ATTR{latency_timer}="1"' >> "$RULE"
fi
echo "== installed $RULE"

udevadm control --reload-rules
udevadm trigger --subsystem-match=tty --subsystem-match=usb-serial
sleep 1

if [[ -e /dev/asv/um982 ]]; then
  echo "== /dev/asv/um982 -> $(readlink -f /dev/asv/um982), $(stat -c '%A %U:%G' "$(readlink -f /dev/asv/um982)")"
else
  echo "/dev/asv/um982 did not appear: unplug and replug the cable, then check 'ls -l /dev/asv'." >&2
fi
if [[ -e /dev/asv/vn200 && "$(readlink -f /dev/asv/vn200)" == "$(readlink -f "$DEV")" ]]; then
  echo "ERROR: /dev/asv/vn200 now points at the UM982's device: a VN-200 rule matches this bridge too." >&2
fi
echo "Done. Log out and back in (or reboot) so the dialout group membership takes effect."
