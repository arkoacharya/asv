#!/usr/bin/env bash
# UM982 PPS -> Jetson Orin Nano/NX dev kit header pin 7 (GPIO09, PAC.06) through the kernel's
# pps-gpio driver (T-103, D-019). Creates /dev/ppsN named "um982-pps"; setup_um982_time.sh then
# finds it by that name.
#
#   ./scripts/setup_um982_pps.sh             # dry run: checks, prints the overlay and the boot entry
#   sudo ./scripts/setup_um982_pps.sh --install
#   sudo ./scripts/setup_um982_pps.sh --verify   # after the reboot: what changed in the live tree
#   sudo ./scripts/setup_um982_pps.sh --remove   # back to the boot entry as it was
#
# What --install changes (nothing else):
#   * /boot/um982-pps.dtbo                   the overlay (compiled here with dtc)
#   * /boot/extlinux/extlinux.conf           a new entry "um982pps" = primary + FDT + OVERLAYS,
#                                            made the default; "primary" is left untouched as the
#                                            fallback (choose it on the serial console boot menu);
#                                            the original is copied to extlinux.conf.before-um982-pps
#
# Wiring (only with both boards unpowered): ELT0213 J1 pin 9 (PPS, 3.3 V) -> header pin 7;
# J1 pin 11 (GND) -> header pin 6 or 9. Nothing else. Never a 5 V signal on a header pin.
#
# Pin: from NVIDIA's Jetson.GPIO table for Orin NX/Nano (pin 7 = PAC.06, gpiochip0 line 144,
# matches this Jetson's gpioinfo) and the kernel binding TEGRA234_MAIN_GPIO(AC, 6) = 20*8+6 = 166.
#
# Test hooks (CI/sandbox): DT_DIR (default /proc/device-tree), BOOT_DIR (default /boot), DTC.
set -euo pipefail

MODE="${1:-}"
case "$MODE" in
  ""|--dry-run) MODE=dry ;;
  --install) MODE=install ;;
  --remove) MODE=remove ;;
  --verify) MODE=verify ;;
  *) echo "usage: $0 [--dry-run|--install|--verify|--remove]" >&2; exit 2 ;;
esac

DT_DIR="${DT_DIR:-/proc/device-tree}"
BOOT_DIR="${BOOT_DIR:-/boot}"
DTC="${DTC:-dtc}"
EXT="$BOOT_DIR/extlinux/extlinux.conf"
BACKUP="$EXT.before-um982-pps"
DTBO="$BOOT_DIR/um982-pps.dtbo"
LABEL="um982pps"
GPIO_SPEC=166          # TEGRA234_MAIN_GPIO(AC, 6): header pin 7
SNAP_DIR="${SNAP_DIR:-/var/backups/um982-pps}"
fail() { echo "ERROR: $*" >&2; exit 1; }
# PCIe, USB (with link speeds) and network devices: what a UPHY/lane difference would change.
hw_text() {
  { echo "# lspci"; lspci 2>/dev/null; echo "# lsusb -t"; lsusb -t 2>/dev/null | sed 's/, *Dev [0-9]*//;s/Port [0-9]*: *//'
    echo "# ip -br link"; ip -br link 2>/dev/null | awk '{print $1, $3}' | sort; } || true
}
# Live device tree as text, without the values that change on every boot.
dt_filter() {
  grep -vE '^\s*(phandle|linux,phandle|kaslr-seed|rng-seed|linux,initrd-(start|end)|linux,uefi-mmap-[a-z-]+|bootargs|nvidia,boot-.*)\s*=' || true
}
dt_text() { dtc -q -I fs -O dts "$DT_DIR" 2>/dev/null | dt_filter; }

if [[ "$MODE" != dry && $EUID -ne 0 && -z "${ALLOW_NONROOT:-}" ]]; then
  fail "--install/--remove need sudo"
fi

if [[ "$MODE" == verify ]]; then
  [[ -f "$SNAP_DIR/dt-before.dts" ]] || fail "no $SNAP_DIR/dt-before.dts (made by --install)"
  echo "== PPS devices:"; for d in /sys/class/pps/pps*; do [[ -e "$d/name" ]] && echo "     /dev/$(basename "$d"): $(cat "$d/name")"; done
  command -v gpioinfo >/dev/null && echo "== PAC.06: $(gpioinfo 2>/dev/null | grep -F '"PAC.06"' | sed 's/^\s*//')"
  command -v nvpmodel >/dev/null && echo "== power mode now: $(nvpmodel -q 2>/dev/null | head -1)  (before: $(cat "$SNAP_DIR/nvpmodel-before.txt" 2>/dev/null | head -1))"
  dt_text > "$SNAP_DIR/dt-after.dts"
  dt_filter < "$SNAP_DIR/dt-before.dts" > "$SNAP_DIR/dt-before.f" && mv "$SNAP_DIR/dt-before.f" "$SNAP_DIR/dt-before.dts"
  sort_ip() { awk '/^# ip -br link/{f=1; print; next} /^# /{f=0} !f' "$1"; awk '/^# ip -br link/{f=1; next} /^# /{f=0} f' "$1" | sort; }
  if [[ -f "$SNAP_DIR/hw-before.txt" ]]; then sort_ip "$SNAP_DIR/hw-before.txt" > "$SNAP_DIR/hw-before.s" && mv "$SNAP_DIR/hw-before.s" "$SNAP_DIR/hw-before.txt"; fi
  if command -v fdtget >/dev/null && [[ -f "$DTBO" ]]; then
    if fdtget -l "$DTBO" /fragment@1/__overlay__/chosen 2>/dev/null | grep -q odm-data; then
      echo "== installed overlay carries odm-data: yes"
    else
      echo "== installed overlay carries odm-data: no (installed by an older script, or none at install)"
    fi
  fi
  echo "== live device tree, before -> after (expected: only the um982-pps node):"
  diff -u "$SNAP_DIR/dt-before.dts" "$SNAP_DIR/dt-after.dts" | grep -E '^[+-]' | grep -vE '^(\+\+\+|---)' | head -80 || true
  if [[ -f "$SNAP_DIR/hw-before.txt" ]]; then
    hw_text > "$SNAP_DIR/hw-after.txt"; sort_ip "$SNAP_DIR/hw-after.txt" > "$SNAP_DIR/hw-after.s" && mv "$SNAP_DIR/hw-after.s" "$SNAP_DIR/hw-after.txt"
    if diff -q "$SNAP_DIR/hw-before.txt" "$SNAP_DIR/hw-after.txt" >/dev/null; then
      echo "== PCIe / USB / network devices: same as before"
    else
      echo "== PCIe / USB / network devices DIFFER (plug state? otherwise remove the entry):"
      diff "$SNAP_DIR/hw-before.txt" "$SNAP_DIR/hw-after.txt" | grep -E '^[<>]' | head -30
    fi
  fi
  n="$(diff "$SNAP_DIR/dt-before.dts" "$SNAP_DIR/dt-after.dts" | grep -cE '^[<>]' || true)"
  echo "== $n changed lines (full diff: diff $SNAP_DIR/dt-before.dts $SNAP_DIR/dt-after.dts)"
  exit 0
fi

if [[ "$MODE" == remove ]]; then
  [[ -f "$BACKUP" ]] || fail "no $BACKUP: nothing to restore"
  cp "$BACKUP" "$EXT"
  rm -f "$DTBO"
  echo "== restored $EXT from $BACKUP and removed $DTBO; reboot to take effect"
  exit 0
fi

# ---- checks: every one must pass before anything is written --------------------------------
model="$(tr -d '\0' < "$DT_DIR/model" 2>/dev/null || true)"
compat="$(tr '\0' '\n' < "$DT_DIR/compatible" 2>/dev/null | head -1 || true)"
echo "== board: ${model:-?}  (compatible: ${compat:-?})"
[[ "$model" == *"Orin Nano"* || "$model" == *"Orin NX"* ]] ||
  fail "this overlay is for the Orin Nano/NX dev kit header; this board is '$model'"
[[ "$compat" == nvidia,p3768-0000+p3767-* || "$compat" == nvidia,p3509-0000+p3767-* ]] ||
  fail "unexpected compatible '$compat' (pin 7 = PAC.06 is only checked for p3768/p3509 carriers)"
gsym="$(tr -d '\0' < "$DT_DIR/__symbols__/gpio" 2>/dev/null || true)"
[[ "$gsym" == "/bus@0/gpio@2200000" ]] ||
  fail "device tree has no __symbols__/gpio at /bus@0/gpio@2200000 (got '${gsym:-none}'): overlays cannot reference it"
command -v "$DTC" >/dev/null || fail "dtc missing: sudo apt install device-tree-compiler"
[[ -f "$EXT" ]] || fail "$EXT not found"
# The FDT line replaces the device tree the boot loader would otherwise use (OVERLAYS needs it),
# so it must be *this board's* tree: same first compatible as the running one. On the Super kit
# a non-super DTB would boot without the Super power modes (seen 2026-11-29: /boot/dtb held
# only ...-0005-nv.dtb while the running tree is ...-0005-super). FDT_FILE=/boot/... overrides.
command -v fdtget >/dev/null || fail "fdtget missing: sudo apt install device-tree-compiler"
dtb_compat() { fdtget -t s "$1" / compatible 2>/dev/null | awk '{print $1}'; }
if [[ -n "${FDT_FILE:-}" ]]; then
  cands=("$BOOT_DIR${FDT_FILE#/boot}")
else
  mapfile -t cands < <(find "$BOOT_DIR" -maxdepth 2 -name '*.dtb' 2>/dev/null | sort)
fi
match=()
echo "== device trees in $BOOT_DIR (first compatible):"
for f in "${cands[@]}"; do
  [[ -f "$f" ]] || continue
  c="$(dtb_compat "$f")"
  echo "     $f: ${c:-?}"
  [[ "$c" == "$compat" ]] && match+=("$f")
done
[[ ${#match[@]} -ge 1 ]] ||
  fail "no DTB in $BOOT_DIR has this board's compatible '$compat'; an FDT line with another tree would change the board's configuration (e.g. lose Super mode). Not installing."
[[ ${#match[@]} -eq 1 ]] ||
  fail "several DTBs match '$compat': ${match[*]}; choose one with FDT_FILE=/boot/..."
FDT="/boot${match[0]#"$BOOT_DIR"}"
grep -q "^LABEL $LABEL\$" "$EXT" && echo "   note: entry '$LABEL' already exists; it will be rewritten"
if [[ -e /sys/class/gpio ]] && command -v gpioinfo >/dev/null 2>&1; then
  pin_state="$(gpioinfo 2>/dev/null | grep -F '"PAC.06"' || true)"
  echo "== PAC.06 now: ${pin_state:-not listed}"
  if [[ "$pin_state" == *"[used]"* && "$pin_state" != *"um982-pps"* ]]; then
    fail "PAC.06 (header pin 7) is already used by something else"
  fi
fi

# Install from a boot *without* our entry: the live tree is then the boot loader's own, which is
# what --verify compares against and where odm-data is read from.
if [[ "$MODE" == install && -d "$DT_DIR/um982-pps" ]]; then
  fail "running with the um982pps entry already: sudo $0 --remove, reboot, then --install again"
fi

# odm-data: the boot loader adds this node (the board's UPHY/lane settings, from its flash
# config) to its own tree but not to an FDT from /boot (seen 2026-11-29: missing after the
# first install). Copy it into the overlay so the tree the kernel gets is the same as before.
ODM_FRAG=""
# Trailing slash: /proc/device-tree is a symlink, and find does not enter a symlinked start
# point without it (the first Jetson install found nothing because of this).
odm_dir="$(find "$DT_DIR/" -maxdepth 3 -type d -name odm-data 2>/dev/null | head -1 || true)"
if [[ -n "$odm_dir" ]]; then
  parent="${odm_dir#"$DT_DIR/"}"; parent="/${parent%odm-data}"; parent="${parent%/}"; parent="${parent:-/}"
  props=""
  for f in "$odm_dir"/*; do
    [[ -f "$f" ]] || continue
    n="$(basename "$f")"; [[ "$n" == name ]] && continue
    if [[ ! -s "$f" ]]; then props+=$'\t\t\t\t'"$n;"$'\n'
    else props+=$'\t\t\t\t'"$n = [$(od -An -tx1 -v "$f" | tr -s ' \n' ' ' | sed 's/^ //;s/ $//')];"$'\n'; fi
  done
  # Target "/" with the path spelled out as nested nodes: works whether or not the packaged
  # tree already has the parent (a missing target-path would make the whole overlay fail).
  open_n=""; close_n=""
  IFS=/ read -r -a parts <<<"${parent#/}"
  for part in "${parts[@]}"; do [[ -n "$part" ]] && { open_n+="$part { "; close_n+="}; "; }; done
  ODM_FRAG=$'\n\tfragment@1 {\n\t\ttarget-path = "/";\n\t\t__overlay__ {\n\t\t\t'"$open_n"$'odm-data {\n'"$props"$'\t\t\t}; '"$close_n"$'\n\t\t};\n\t};\n'
  echo "== odm-data found at ${parent%/}/odm-data: copied into the overlay"
else
  echo "   WARN: no odm-data node in the live tree ($DT_DIR): nothing to carry over"
fi

# ---- the overlay ---------------------------------------------------------------------------
read -r -d '' DTS <<EOF || true
/dts-v1/;
/plugin/;

/ {
	overlay-name = "UM982 PPS on header pin 7";
	compatible = "$compat";

	fragment@0 {
		target-path = "/";
		__overlay__ {
			um982-pps {
				compatible = "pps-gpio";
				gpios = <&gpio $GPIO_SPEC 0>;	/* PAC.06, active high: UM982 PPS rising edge */
				status = "okay";
			};
		};
	};
$ODM_FRAG};
EOF

# ---- the boot entry: a copy of "primary" plus FDT + OVERLAYS -------------------------------
primary="$(awk '/^LABEL /{p=($2=="primary")} p' "$EXT")"
[[ -n "$primary" ]] || fail "no 'LABEL primary' entry in $EXT"
grep -qE '^\s*(FDT|OVERLAYS)\s' <<<"$primary" &&
  fail "'primary' already has FDT/OVERLAYS (another overlay set up?): merge by hand"
entry="$(sed -e "s/^LABEL primary\$/LABEL $LABEL/" \
             -e 's/^\(\s*MENU LABEL\).*/\1 primary kernel + UM982 PPS (header pin 7)/' <<<"$primary" |
         sed -e '/^\s*$/d' -e '/^\s*#/d')"   # keys only: comments after the entry are not part of it
entry="$entry"$'\n'"      FDT $FDT"$'\n'"      OVERLAYS /boot/um982-pps.dtbo"

echo "== overlay source:"; sed 's/^/     /' <<<"$DTS"
echo "== new boot entry (made DEFAULT; 'primary' stays as the fallback):"; sed 's/^/     /' <<<"$entry"

tmp="$(mktemp -d)"; trap 'rm -rf "$tmp"' EXIT
printf '%s\n' "$DTS" > "$tmp/um982-pps.dts"
"$DTC" -@ -q -I dts -O dtb -o "$tmp/um982-pps.dtbo" "$tmp/um982-pps.dts" || fail "dtc could not compile the overlay"
echo "== overlay compiles ($(stat -c %s "$tmp/um982-pps.dtbo") bytes)"

if [[ "$MODE" == dry ]]; then
  echo "== dry run: nothing written. Install with: sudo $0 --install"
  exit 0
fi

# ---- install --------------------------------------------------------------------------------
[[ -f "$BACKUP" ]] || cp "$EXT" "$BACKUP"
mkdir -p "$SNAP_DIR"
if [[ ! -f "$SNAP_DIR/dt-before.dts" ]]; then   # the tree as booted without our entry
  dt_text > "$SNAP_DIR/dt-before.dts"
  command -v nvpmodel >/dev/null && nvpmodel -q > "$SNAP_DIR/nvpmodel-before.txt" 2>/dev/null || true
  echo "== saved the live device tree to $SNAP_DIR/dt-before.dts (for --verify)"
fi
hw_text > "$SNAP_DIR/hw-before.txt"   # devices as seen now (booted without our entry)
install -m 0644 "$tmp/um982-pps.dtbo" "$DTBO"
# Drop an earlier um982pps entry, append the new one, make it the default.
awk -v L="$LABEL" '/^LABEL /{skip=($2==L)} !skip' "$EXT" > "$tmp/ext"
printf '\n%s\n' "$entry" >> "$tmp/ext"
sed -i "s/^DEFAULT .*/DEFAULT $LABEL/" "$tmp/ext"
install -m 0644 "$tmp/ext" "$EXT"
echo "== installed $DTBO; $EXT now boots '$LABEL' (backup: $BACKUP)"
echo "   Reboot, then check:"
echo "     cat /sys/class/pps/pps*/name        # one of them: um982-pps"
echo "     gpioinfo | grep PAC.06              # used by um982-pps"
echo "     sudo $0 --verify                    # live tree diff + power mode vs before"
echo "   Undo: sudo $0 --remove && sudo reboot"
