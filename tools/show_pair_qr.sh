#!/bin/sh
# Phase 1.5 helper: print LAN pair URLs (and a QR when qrencode exists).
# QR generation stays out of the FSM (PRD section 5.5).
#
# Usage: tools/show_pair_qr.sh [port] [pair_token]
#   - port defaults to 8080
#   - token defaults to a paste prompt (the server prints a fresh one at launch)
PORT=${1:-8080}
TOKEN=${2:-}
SCAN=""

if command -v ip >/dev/null 2>&1; then
  # global-scope IPv4 addresses only; drop the loopback interface
  SCAN=$(ip -o -4 addr show scope global 2>/dev/null | awk '{print $4}' | cut -d/ -f1)
elif command -v ifconfig >/dev/null 2>&1; then
  SCAN=$(ifconfig 2>/dev/null | grep -o 'inet [0-9.]*' | awk '{print $2}' | grep -v '^127\.')
fi
if [ -z "$SCAN" ]; then
  echo "no LAN address found (need iproute2 or ifconfig)" >&2
  exit 1
fi

if [ -z "$TOKEN" ]; then
  printf 'Paste the pair token printed by ./build/trashtalk --web: '
  read -r TOKEN
fi
[ -z "$TOKEN" ] && exit 1

for IP in $SCAN; do
  URL="http://${IP}:${PORT}/?pair=${TOKEN}"
  printf '%s\n' "$URL"
  if command -v qrencode >/dev/null 2>&1; then
    qrencode -t ANSIUTF8 "$URL"
  else
    echo 'No QR: qrencode is not installed.'
    echo 'Install it (example: Arch: pacman -S qrencode | Debian/Ubuntu: apt install qrencode | Fedora: dnf install qrencode)'
    echo 'The URL above still works in any phone browser.'
  fi
done
