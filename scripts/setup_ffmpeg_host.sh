#!/usr/bin/env bash
# Can this machine's ffmpeg make the viewer's / console's MP4s? Fix it if not (Ubuntu 24.04,
# JetPack 7.2). From the repo root:
#
#   ./scripts/setup_ffmpeg_host.sh             # check only (no root needed)
#   sudo ./scripts/setup_ffmpeg_host.sh --fix   # install a full build and hold it
#   sudo ./scripts/setup_ffmpeg_host.sh --undo  # release the hold
#
# Why: JetPack 7.2 pins NVIDIA's ffmpeg 7:8.0.1-nvidia1 (priority 600) over Ubuntu's, and that
# build is configured --disable-gpl --disable-swscale --disable-everything: no libx264, no
# pixel-format conversion, so every software encode fails (NVIDIA forum, JetPack 7 R39.2.1).
# The Orin Nano has no hardware encoder, so a software H.264 encoder is the only way to MP4.
# --fix tries, in order: NVIDIA's full build (version ending "-nvidia": libx264 + swscale +
# hardware decode), then Ubuntu's build; installs the first that passes the test below and
# `apt-mark hold`s it so an upgrade cannot bring the reduced build back.
#
# The test is the viewer's own: 4 raw BGR frames -> libx264 MP4 with exact colour conversion,
# then the index-first rewrite (asv_viewer/core/video.py).
set -uo pipefail

MODE=${1:-check}
FFMPEG=${FFMPEG:-ffmpeg}

test_ffmpeg() {   # 0 = can record; prints the reason otherwise
  local d out err
  d=$(mktemp -d) || return 2
  err=$(head -c $((64 * 48 * 3 * 4)) /dev/urandom | "$FFMPEG" -hide_banner -loglevel error -y \
      -f rawvideo -pix_fmt bgr24 -s 64x48 -framerate 10 -i - -vf 'pad=ceil(iw/2)*2:ceil(ih/2)*2' \
      -c:v libx264 -preset ultrafast -crf 18 -threads 1 -g 20 -pix_fmt yuv420p \
      -sws_flags accurate_rnd+full_chroma_int -movflags +frag_keyframe+empty_moov+default_base_moof \
      "$d/c.part.mp4" 2>&1 >/dev/null) \
    && err=$("$FFMPEG" -hide_banner -loglevel error -y -i "$d/c.part.mp4" -c copy -movflags +faststart \
      "$d/c.mp4" 2>&1 >/dev/null)
  local rc=$?
  [[ $rc -eq 0 && -s "$d/c.mp4" ]]; rc=$?
  rm -rf "$d"
  [[ $rc -eq 0 ]] && return 0
  echo "${err:-ffmpeg failed}" | grep -v '^\s*$' | tail -3 | sed 's/^/    /'
  return 1
}

report() {
  echo "== ffmpeg: $(command -v "$FFMPEG" || echo 'not installed')"
  command -v "$FFMPEG" >/dev/null && "$FFMPEG" -hide_banner -version 2>/dev/null | head -1
  if command -v "$FFMPEG" >/dev/null; then
    local conf; conf=$("$FFMPEG" -hide_banner -buildconf 2>/dev/null | tr -s ' ' '\n')
    for f in --disable-gpl --disable-swscale --disable-everything --enable-libx264; do
      grep -qx -- "$f" <<<"$conf" && echo "   built with $f"
    done
  fi
  if command -v apt-cache >/dev/null; then
    echo "== apt"
    apt-cache policy ffmpeg 2>/dev/null | sed -n '1,3p'
    echo "   available: $(apt-cache madison ffmpeg 2>/dev/null | awk -F'|' '{gsub(/ /,"",$2); printf "%s ", $2}')"
    apt-mark showhold 2>/dev/null | grep -qx ffmpeg && echo "   ffmpeg is on hold"
  fi
  echo "== recording test (what the viewer does)"
  if test_ffmpeg; then echo "PASS: this ffmpeg can record MP4"; return 0; fi
  echo "FAIL: this ffmpeg cannot record MP4 (see above)"; return 1
}

case "$MODE" in
  check|--check)
    report; exit $? ;;
  --undo)
    [[ $EUID -eq 0 ]] || { echo "Run with sudo." >&2; exit 1; }
    apt-mark unhold ffmpeg; exit $? ;;
  --fix)
    [[ $EUID -eq 0 ]] || { echo "Run with sudo." >&2; exit 1; }
    if report; then echo "Nothing to fix."; exit 0; fi
    echo; echo "== looking for a full build"
    apt-get update -q >/dev/null 2>&1 || echo "(apt-get update failed; using cached lists)"
    mapfile -t VERS < <(apt-cache madison ffmpeg | awk -F'|' '{gsub(/ /,"",$2); print $2}' | awk '!seen[$0]++')
    INSTALLED=$(dpkg-query -W -f='${Version}' ffmpeg 2>/dev/null || true)   # the one that failed
    CANDIDATES=()
    for v in "${VERS[@]}"; do [[ $v == *-nvidia && $v != "$INSTALLED" ]] && CANDIDATES+=("$v"); done  # full NVIDIA build
    for v in "${VERS[@]}"; do [[ $v == *ubuntu* && $v != "$INSTALLED" ]] && CANDIDATES+=("$v"); done  # Ubuntu's build
    echo "installed: ${INSTALLED:-none}; will try: ${CANDIDATES[*]:-nothing}"
    if [[ ${#CANDIDATES[@]} -eq 0 ]]; then
      echo "No full build in apt (available: ${VERS[*]:-none}). Paste this output to Claude." >&2; exit 1
    fi
    apt-mark unhold ffmpeg >/dev/null 2>&1 || true
    for v in "${CANDIDATES[@]}"; do
      echo "-- trying ffmpeg=$v"
      if ! apt-get install -y -q --allow-downgrades "ffmpeg=$v"; then
        echo "   apt could not install it"; continue
      fi
      if test_ffmpeg; then
        apt-mark hold ffmpeg >/dev/null
        echo; echo "PASS: ffmpeg $v records MP4; held (undo: sudo $0 --undo)."
        echo "Restart the viewer (and the console) so they test ffmpeg again."
        exit 0
      fi
      echo "   ffmpeg=$v failed the recording test"
    done
    echo "No candidate passed. Paste this output to Claude." >&2; exit 1 ;;
  *)
    sed -n '2,8p' "$0"; exit 2 ;;
esac
