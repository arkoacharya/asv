#!/usr/bin/env bash
# Host setup for the Pixhawk link (T-105) on the Jetson (Ubuntu 24.04 / JetPack 7). From the repo root:
#
#   sudo ./scripts/setup_pixhawk_host.sh              # dry run: what is there, what it would change
#   sudo ./scripts/setup_pixhawk_host.sh --install    # do it
#   sudo ./scripts/setup_pixhawk_host.sh --remove     # remove the network profile and udev rule
#        ./scripts/setup_pixhawk_host.sh --check      # no sudo: the link in ardupilot_link.yaml
#                                                     (usb: device, permissions, who holds it;
#                                                      eth: cable, address, ping, MAVLink on the port)
#        ./scripts/setup_pixhawk_host.sh --check-eth  # the Ethernet checks, whatever the link
#
# --install:
#   1. adds you to 'dialout' (USB / UART access)
#   2. pymavlink for your user (pixhawk_probe, pixhawk_sim); pip --user, because Ubuntu 24.04
#      refuses system-wide pip (PEP 668) and rosdep cannot install it cleanly
#   3. the GeographicLib geoid that MAVROS refuses to start without (needs internet once)
#   4. udev rule /dev/asv/pixhawk for the USB cable, if an ArduPilot board is plugged in
#   5. a NetworkManager profile "asv-boat-eth" on the wired port: static jetson_ip/netmask from
#      config/boat/ardupilot_link.yaml, NEVER the default route (Wi-Fi keeps the internet), no IPv6
#   6. opens UDP mavros_port on that interface if ufw is active
# Env: ETH_IFACE=<name> to pick the wired interface, FORCE=1 to take over an interface that
# currently has a default route.
set -euo pipefail

MODE=${1:---dry-run}
REPO=$(cd "$(dirname "$0")/.." && pwd)
LINK_YAML="${LINK_YAML:-$REPO/src/asv_bringup/config/boat/ardupilot_link.yaml}"
TEMPLATE="$REPO/src/asv_bringup/udev/99-asv-pixhawk.rules.in"
RULE=/etc/udev/rules.d/99-asv-pixhawk.rules
PROFILE=asv-boat-eth
USER_NAME=${SUDO_USER:-${USER:-$(id -un)}}

net() {  # net <key>: a value of the network section of ardupilot_link.yaml (one source of truth)
  python3 - "$LINK_YAML" "$1" <<'EOF'
import sys, yaml
print(yaml.safe_load(open(sys.argv[1]))['network'][sys.argv[2]])
EOF
}
lnk() {  # lnk <key> <default>: a value of the link section (C-020)
  python3 - "$LINK_YAML" "$1" "$2" <<'EOF'
import sys, yaml
print((yaml.safe_load(open(sys.argv[1])).get('link') or {}).get(sys.argv[2], sys.argv[3]))
EOF
}
JETSON_IP=$(net jetson_ip); PIXHAWK_IP=$(net pixhawk_ip); BITS=$(net netmask_bits); PORT=$(net mavros_port)
LINK_TYPE=$(lnk type eth); USB_DEV=$(lnk usb_device /dev/asv/pixhawk)
TOOLS_PORT=$(net tools_port)

say() { printf '%s\n' "$*"; }
run() { if [[ "$MODE" == "--install" || "$MODE" == "--remove" ]]; then say "  + $*"; "$@"; else say "  would run: $*"; fi; }

wired_iface() {
  if [[ -n "${ETH_IFACE:-}" ]]; then echo "$ETH_IFACE"; return; fi
  if command -v nmcli >/dev/null; then
    nmcli -t -f DEVICE,TYPE device status | awk -F: '$2=="ethernet"{print $1; exit}'
  else
    for d in /sys/class/net/*; do n=$(basename "$d"); [[ -e "$d/device" && ! -e "$d/wireless" ]] && { echo "$n"; return; }; done
  fi
}

check_usb() {
  say "== Pixhawk USB check ($USB_DEV; boat link: $LINK_TYPE)"
  if [[ ! -e "$USB_DEV" ]]; then
    say "  FAIL  $USB_DEV missing. Plugged in? Data-capable cable? Then: sudo $0 --install (writes the udev rule)"
    ls -l /dev/serial/by-id/ 2>/dev/null | sed 's/^/        /' | tail -n +2
    return 1
  fi
  local real; real=$(readlink -f "$USB_DEV")
  say "  PASS  $USB_DEV -> $real"
  local mode; mode=$(stat -c '%A %G' "$real")
  [[ "$mode" == *dialout* ]] && say "  PASS  $real $mode" || say "  WARN  $real $mode (expected group dialout)"
  if [[ -r "$real" && -w "$real" ]]; then say "  PASS  $(id -un) can read and write it"
  else say "  FAIL  $(id -un) cannot open it: in group dialout? (log out and in after --install)"; fi
  local p; p=$(udevadm info --query=property --name="$real" 2>/dev/null || true)
  if grep -q '^ID_MM_DEVICE_IGNORE=1' <<<"$p"; then say "  PASS  ModemManager told to leave it alone"
  elif systemctl is-active --quiet ModemManager 2>/dev/null; then say "  WARN  ModemManager runs and may probe the port (rule not applied? --install)"
  else say "  PASS  ModemManager not running"; fi
  local holders="" fd pid
  for fd in /proc/[0-9]*/fd/*; do
    [[ "$(readlink "$fd" 2>/dev/null)" == "$real" ]] || continue
    pid=${fd#/proc/}; pid=${pid%%/*}
    holders+="$(tr '\0' ' ' < /proc/$pid/cmdline 2>/dev/null | cut -c1-70) (pid $pid); "
  done
  if [[ -z "$holders" ]]; then say "  INFO  nobody holds it (MAVROS/relay not running): pixhawk_probe opens it directly"
  elif [[ "$holders" == *pixhawk_relay* || "$holders" == *pixhawk_tools.relay* || "$holders" == *mavros* ]]; then say "  PASS  held by $holders(the one reader; the probe goes through MAVROS)"
  else say "  WARN  held by $holders(not the relay or MAVROS: a second reader splits the bytes)"; fi
}

check() {
  if [[ "$LINK_TYPE" == "usb" ]]; then check_usb; return; fi
  local ifc; ifc=$(wired_iface)
  say "== Pixhawk link check (Jetson $JETSON_IP/$BITS, Pixhawk $PIXHAWK_IP, MAVROS port $PORT, tools port $TOOLS_PORT)"
  if [[ -z "$ifc" ]]; then say "  FAIL  no wired interface found (ETH_IFACE=...)"; return 1; fi
  local carrier; carrier=$(cat "/sys/class/net/$ifc/carrier" 2>/dev/null || echo 0)
  local speed; speed=$(cat "/sys/class/net/$ifc/speed" 2>/dev/null || echo "?")
  say "  $( [[ $carrier == 1 ]] && echo PASS || echo FAIL)  $ifc carrier=$carrier speed=${speed} Mb/s (expect 1 and 100: the Pixhawk PHY is 100BASE-TX)"
  if ip -4 -br addr show dev "$ifc" | grep -q "$JETSON_IP/$BITS"; then say "  PASS  $ifc has $JETSON_IP/$BITS"
  else say "  FAIL  $ifc lacks $JETSON_IP/$BITS: $(ip -4 -br addr show dev "$ifc" | awk '{print $3}')  (sudo $0 --install)"; fi
  local dr; dr=$(ip route show default dev "$ifc" 2>/dev/null || true)
  [[ -z "$dr" ]] && say "  PASS  no default route via $ifc" || say "  WARN  default route via $ifc: $dr (internet would try the boat network)"
  if [[ $carrier == 1 ]]; then
    if ping -c 3 -W 1 -I "$ifc" "$PIXHAWK_IP" >/dev/null 2>&1; then say "  PASS  ping $PIXHAWK_IP"
    else say "  FAIL  no ping reply from $PIXHAWK_IP (NET_ENABLE/NET_IPADDR on the Pixhawk? pixhawk_probe --transport usb)"; fi
  fi
  python3 - "$JETSON_IP" "$PORT" <<'EOF'
import socket, sys, time
ip, port = sys.argv[1], int(sys.argv[2])
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
try:
    s.bind((ip, port))
except OSError as e:
    import errno
    if e.errno == errno.EADDRNOTAVAIL:
        print('  FAIL  %s is not an address of this computer: the network profile is not up' % ip)
    else:
        print('  INFO  cannot listen on %s:%d (%s): MAVROS running? then use pixhawk_probe (tools port)' % (ip, port, e.strerror))
    sys.exit(0)
s.settimeout(0.5); n = 0; src = set(); t0 = time.time()
while time.time() - t0 < 3:
    try:
        d, a = s.recvfrom(2048)
    except socket.timeout:
        continue
    if d and d[0] in (0xFD, 0xFE):
        n += 1; src.add('%s:%d' % a)
print('  %s  %d MAVLink packets in 3 s on %s:%d%s' % ('PASS' if n else 'FAIL', n, ip, port,
      (' from ' + ', '.join(sorted(src))) if src else ' (NET_P1 set to send here? pixhawk_probe --transport usb)'))
EOF
}

if [[ "$MODE" == "--check" ]]; then check; exit 0; fi
if [[ "$MODE" == "--check-eth" ]]; then LINK_TYPE=eth; check; exit 0; fi
if [[ "$MODE" == "--check-usb" ]]; then check_usb; exit 0; fi
if [[ $EUID -ne 0 ]]; then echo "Run with sudo (or use --check)." >&2; exit 1; fi
case "$MODE" in --dry-run|--install|--remove) ;; *) echo "usage: sudo $0 [--install|--remove] | $0 --check|--check-usb|--check-eth" >&2; exit 2;; esac
[[ "$MODE" == "--dry-run" ]] && say "(dry run: nothing is changed; --install to apply)"

IFACE=$(wired_iface)

if [[ "$MODE" == "--remove" ]]; then
  nmcli -t -f NAME connection show | grep -qx "$PROFILE" && run nmcli connection delete "$PROFILE" || say "  no profile $PROFILE"
  [[ -f "$RULE" ]] && { run rm -f "$RULE"; run udevadm control --reload-rules; } || say "  no $RULE"
  exit 0
fi

say "== 1. serial permissions for $USER_NAME"
id -nG "$USER_NAME" | grep -qw dialout && say "  in dialout already" || run usermod -aG dialout "$USER_NAME"

say "== 2. pymavlink for $USER_NAME"
if sudo -u "$USER_NAME" python3 -c 'import pymavlink' 2>/dev/null; then
  say "  present: $(sudo -u "$USER_NAME" python3 -c 'import pymavlink; print(pymavlink.__version__)')"
else
  run sudo -u "$USER_NAME" -H python3 -m pip install --user --break-system-packages 'pymavlink>=2.4.40'
fi

say "== 3. GeographicLib geoid for MAVROS"
GEO=""
for d in /usr/share/GeographicLib/geoids /usr/local/share/GeographicLib/geoids; do
  [[ -f "$d/egm96-5.pgm" ]] && GEO="$d/egm96-5.pgm"
done
if [[ -n "$GEO" ]]; then say "  present: $GEO"
else
  S=""
  for c in /opt/ros/jazzy/lib/mavros/install_geographiclib_datasets.sh; do [[ -x "$c" ]] && S="$c"; done
  if [[ -n "$S" ]]; then run "$S"; else say "  MAVROS not installed yet: rosdep install --from-paths src --ignore-src -y, then rerun"; fi
fi

say "== 4. USB udev rule (/dev/asv/pixhawk)"
USBDEV=""
shopt -s nullglob
for d in /dev/ttyACM*; do
  p=$(udevadm info --query=property --name="$d")
  if grep -q '^ID_USB_INTERFACE_NUM=00' <<<"$p" && grep -qiE '^ID_(VENDOR|MODEL)=.*(ArduPilot|CUAV|Pixhawk|FMU|Holybro)' <<<"$p"; then
    USBDEV=$d; break
  fi
done
if [[ -z "$USBDEV" ]]; then
  say "  no ArduPilot board on USB now (fine: Ethernet is the boat link). Plug it in and rerun for the bench rule."
else
  p=$(udevadm info --query=property --name="$USBDEV")
  V=$(sed -n 's/^ID_VENDOR_ID=//p' <<<"$p"); P=$(sed -n 's/^ID_MODEL_ID=//p' <<<"$p"); SN=$(sed -n 's/^ID_SERIAL_SHORT=//p' <<<"$p")
  say "  $USBDEV: USB $V:$P serial ${SN:-none} ($(sed -n 's/^ID_MODEL=//p' <<<"$p"))"
  if [[ -z "$SN" ]]; then say "  no serial number: rule not written (name it by hand)";
  else
    if [[ "$MODE" == "--install" ]]; then
      sed -e "s/@VENDOR@/$V/" -e "s/@PRODUCT@/$P/" -e "s/@SERIAL@/$SN/" "$TEMPLATE" > "$RULE"
      udevadm control --reload-rules && udevadm trigger --subsystem-match=tty
      say "  + wrote $RULE"
    else say "  would write $RULE (vendor $V product $P serial $SN)"; fi
  fi
fi
systemctl is-active --quiet ModemManager 2>/dev/null && say "  note: ModemManager is running; the rule tells it to leave the Pixhawk alone"

say "== 5. Ethernet: $PROFILE on ${IFACE:-?} = $JETSON_IP/$BITS, no default route"
if [[ -z "$IFACE" ]]; then say "  no wired interface found: ETH_IFACE=<name> sudo $0 --install"; exit 1; fi
if ! command -v nmcli >/dev/null; then say "  NetworkManager (nmcli) not found: configure $IFACE by hand (docs/sensors/pixhawk.md)"; exit 1; fi
ACTIVE=$(nmcli -t -f GENERAL.CONNECTION device show "$IFACE" | cut -d: -f2-)
DEFROUTE=$(ip route show default dev "$IFACE" 2>/dev/null || true)
say "  $IFACE now: connection '${ACTIVE:-none}', $(ip -4 -br addr show dev "$IFACE" | awk '{print $3}' | tr '\n' ' ')"
if [[ -n "$DEFROUTE" && "$ACTIVE" != "$PROFILE" && "${FORCE:-0}" != "1" ]]; then
  say "  STOP: $IFACE carries the default route ($DEFROUTE). It is probably your internet."
  say "        Move internet to Wi-Fi first, or FORCE=1 to take the port anyway."
  exit 1
fi
if nmcli -t -f NAME connection show | grep -qx "$PROFILE"; then
  run nmcli connection modify "$PROFILE" connection.interface-name "$IFACE" ipv4.method manual \
      ipv4.addresses "$JETSON_IP/$BITS" ipv4.gateway "" ipv4.never-default yes ipv6.method disabled \
      connection.autoconnect yes connection.autoconnect-priority 100
else
  run nmcli connection add type ethernet ifname "$IFACE" con-name "$PROFILE" ipv4.method manual \
      ipv4.addresses "$JETSON_IP/$BITS" ipv4.never-default yes ipv6.method disabled \
      connection.autoconnect yes connection.autoconnect-priority 100
fi
if [[ "$(cat /sys/class/net/$IFACE/carrier 2>/dev/null || echo 0)" == 1 ]]; then
  run nmcli connection up "$PROFILE"
else
  say "  no cable on $IFACE now: the profile comes up by itself when the Pixhawk is connected"
fi

say "== 6. firewall"
if command -v ufw >/dev/null && ufw status | grep -q "Status: active"; then
  run ufw allow in on "$IFACE" from "$PIXHAWK_IP" to any port "$PORT" proto udp
else
  say "  ufw not active: nothing to open"
fi

say ""
say "Next: plug the Pixhawk's Ethernet port into $IFACE, then: ./scripts/setup_pixhawk_host.sh --check"
say "First time only (Pixhawk still factory): ros2 run pixhawk_tools pixhawk_probe --transport usb --apply-link-params --reboot"
