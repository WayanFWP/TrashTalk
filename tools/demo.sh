#!/usr/bin/env bash
# One-command TrashTalk demo launcher.
#
# Starts the C++ FSM/web/shm owner plus the Python vision and audio workers,
# then stops every child when one exits or Ctrl+C is pressed. The robot idles
# and patrols until a phone connects through the web remote.
#
# Usage: tools/demo.sh [options]
#   --no-web             disable the web remote (idle only)
#   --no-vision          do not start vision_service.py
#   --no-audio           do not start audio_service.py
#   --mock               force mock hardware even if the serial device exists
#   --mock-audio         force the audio service mock backend
#   --preview            enable the OpenCV desktop preview (off by default)
#   --clip <path>        use a recorded clip for vision instead of the camera
#   --camera <index>     override the camera index
#   --port <port>        web remote port (default 8080)
#   --serial <device>    ESP32 serial device (default: serial.device in the config)
#   --config <path>      robot settings JSON (default config/robot_settings.json)
#   --check              print the resolved commands and exit
#   -h, --help           show this help
#
# Environment overrides: TRASHTALK_BIN, TRASHTALK_PY, SERIAL, PORT, CONFIG,
# AUDIO_DEVICE, AUDIO_BACKEND.

set -u

ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$ROOT"

BIN=${TRASHTALK_BIN:-$ROOT/build/trashtalk}
PY=${TRASHTALK_PY:-$ROOT/.env/bin/python}
PORT=${PORT:-8080}
SERIAL=${SERIAL:-}   # empty = use serial.device from the config file
CONFIG=${CONFIG:-config/robot_settings.json}
WEB=1
VISION=1
AUDIO=1
PREVIEW=0
USE_SERIAL=1
MOCK_AUDIO=0
VISION_CLIP=""
VISION_CAMERA=""
CHECK_ONLY=0

usage() {
  sed -n '2,/^$/p' "$0" | sed 's/^# \{0,1\}//'
}

while [ $# -gt 0 ]; do
  case "$1" in
    --no-web) WEB=0 ;;
    --no-vision) VISION=0 ;;
    --no-audio) AUDIO=0 ;;
    --mock) USE_SERIAL=0 ;;
    --mock-audio) MOCK_AUDIO=1 ;;
    --preview) PREVIEW=1 ;;
    --check) CHECK_ONLY=1 ;;
    --clip)
      [ $# -ge 2 ] || { echo "[DEMO] --clip needs a path" >&2; exit 2; }
      VISION_CLIP=$2; shift ;;
    --camera)
      [ $# -ge 2 ] || { echo "[DEMO] --camera needs an index" >&2; exit 2; }
      VISION_CAMERA=$2; shift ;;
    --port)
      [ $# -ge 2 ] || { echo "[DEMO] --port needs a value" >&2; exit 2; }
      PORT=$2; shift ;;
    --serial)
      [ $# -ge 2 ] || { echo "[DEMO] --serial needs a device" >&2; exit 2; }
      SERIAL=$2; shift ;;
    --config)
      [ $# -ge 2 ] || { echo "[DEMO] --config needs a path" >&2; exit 2; }
      CONFIG=$2; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "[DEMO] unknown option: $1 (try --help)" >&2; exit 2 ;;
  esac
  shift
done

if [ -z "$SERIAL" ]; then
  # --serial on the command line overrides the config, so read the calibrated device from it.
  SERIAL=$(sed 's,//.*,,; s,#.*,,' "$CONFIG" 2>/dev/null |
           sed -n 's/.*"device"[[:space:]]*:[[:space:]]*"\([^"]*\)".*/\1/p' | head -1)
  SERIAL=${SERIAL:-/dev/ttyUSB0}
fi

if [ ! -x "$BIN" ]; then
  echo "[DEMO] missing executable: $BIN" >&2
  echo "[DEMO] build it first; see the Build section in README.md" >&2
  exit 1
fi

if [ ! -x "$PY" ]; then
  if command -v python3 >/dev/null 2>&1; then
    echo "[DEMO] $PY not found; using python3 (OpenCV may be unavailable)" >&2
    PY=python3
  else
    echo "[DEMO] no Python interpreter found" >&2
    exit 1
  fi
fi

CPP_CMD=("$BIN" --config "$CONFIG" --shm)
if [ "$WEB" -eq 1 ]; then
  CPP_CMD+=(--web --port "$PORT")
fi
if [ "$USE_SERIAL" -eq 1 ]; then
  if [ -e "$SERIAL" ]; then
    CPP_CMD+=(--serial "$SERIAL")
  else
    echo "[DEMO] $SERIAL not found; using mock hardware" >&2
  fi
fi

VISION_CMD=("$PY" python/vision_service.py --shm)
[ "$PREVIEW" -eq 0 ] && VISION_CMD+=(--no-preview)
[ -n "$VISION_CLIP" ] && VISION_CMD+=(--clip "$VISION_CLIP")
[ -n "$VISION_CAMERA" ] && VISION_CMD+=(--camera "$VISION_CAMERA")

AUDIO_CMD=("$PY" python/audio_service.py)
if [ "$MOCK_AUDIO" -eq 1 ]; then
  AUDIO_CMD+=(--backend mock)
else
  [ -n "${AUDIO_BACKEND:-}" ] && AUDIO_CMD+=(--backend "$AUDIO_BACKEND")
fi
[ -n "${AUDIO_DEVICE:-}" ] && AUDIO_CMD+=(--device "$AUDIO_DEVICE")

print_cmd() {
  printf '[DEMO]   '
  printf '%q ' "$@"
  printf '\n'
}

if [ "$CHECK_ONLY" -eq 1 ]; then
  print_cmd "${CPP_CMD[@]}"
  [ "$VISION" -eq 1 ] && print_cmd "${VISION_CMD[@]}"
  [ "$AUDIO" -eq 1 ] && print_cmd "${AUDIO_CMD[@]}"
  exit 0
fi

# When launched from a background SSH job or CI, stdin is closed/not a TTY.
# Keep the C++ console reader open with a FIFO so it does not exit on EOF.
CPP_STDIN=/dev/stdin
DEMO_TMP=""
DEMO_FIFO=""
if [ ! -t 0 ]; then
  DEMO_TMP=$(mktemp -d "${TMPDIR:-/tmp}/trashtalk-demo.XXXXXX") || exit 1
  DEMO_FIFO="$DEMO_TMP/stdin"
  mkfifo "$DEMO_FIFO" || exit 1
  exec 9<>"$DEMO_FIFO"
  CPP_STDIN=$DEMO_FIFO
fi

PIDS=()
cleanup() {
  trap - EXIT INT TERM
  if [ ${#PIDS[@]} -gt 0 ]; then
    kill "${PIDS[@]}" 2>/dev/null || true
    wait "${PIDS[@]}" 2>/dev/null || true
  fi
  exec 9>&- 2>/dev/null || true
  [ -n "$DEMO_FIFO" ] && unlink "$DEMO_FIFO" 2>/dev/null || true
  [ -n "$DEMO_TMP" ] && rmdir "$DEMO_TMP" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "[DEMO] starting TrashTalk"
print_cmd "${CPP_CMD[@]}"
"${CPP_CMD[@]}" <"$CPP_STDIN" &
PIDS+=("$!")

if [ "$VISION" -eq 1 ]; then
  print_cmd "${VISION_CMD[@]}"
  "${VISION_CMD[@]}" &
  PIDS+=("$!")
fi

if [ "$AUDIO" -eq 1 ]; then
  print_cmd "${AUDIO_CMD[@]}"
  "${AUDIO_CMD[@]}" &
  PIDS+=("$!")
fi

echo "[DEMO] running (Ctrl+C stops every worker)"
if wait -n; then
  STATUS=0
else
  STATUS=$?
fi
echo "[DEMO] a worker exited (status $STATUS); stopping the rest"
exit "$STATUS"
