#!/usr/bin/env bash
# Run on the laptop: install or update the bridge on the Pi 5 (ssh alias wall_street_pi5).
set -euo pipefail
pi=${WALLSTREET_PI:-wall_street_pi5}
here=$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")
if ssh "$pi" "ss -Htn state established '( sport = :8765 )' | grep -q ."; then
  echo "A panel is connected to the robot. Disconnect it first." >&2; exit 1
fi
ssh "$pi" 'mkdir -p pi_bridge/backup && cd pi_bridge && for f in *.py; do [ ! -f "$f" ] || cp -p "$f" "backup/$f.$(date +%Y%m%d_%H%M%S)"; done'
scp -q "$here"/{pi_bridge.py,wall_tracker.py,pi_bridge.service} "$here/../test_rig/70-wallstreet-teensy.rules" "$pi:pi_bridge/"
# The Pi's sudo password comes from a popup and goes straight to sudo; it is never stored or shown.
root_steps='set -e
  cd "$(getent passwd "$SUDO_USER" | cut -d: -f6)"
  need=; python3 -c "import serial" 2>/dev/null || need="python3-serial"
  command -v teensy_loader_cli >/dev/null || need="$need teensy-loader-cli"
  [ -z "$need" ] || { apt-get update -qq; DEBIAN_FRONTEND=noninteractive apt-get install -y -qq $need >/dev/null; }
  usermod -aG dialout,plugdev "$SUDO_USER"
  install -m 644 pi_bridge/70-wallstreet-teensy.rules /etc/udev/rules.d/
  udevadm control --reload
  install -m 644 pi_bridge/pi_bridge.service /etc/systemd/system/
  systemctl daemon-reload
  systemctl enable pi_bridge 2>/dev/null
  systemctl restart pi_bridge; sleep 3
  systemctl is-active pi_bridge; journalctl -u pi_bridge -n 3 --no-pager -o cat'
env -i HOME="$HOME" PATH=/usr/bin:/bin DISPLAY="${DISPLAY:-}" WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-}" XAUTHORITY="${XAUTHORITY:-}" XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}" DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-}" \
  zenity --password --title="Pi 5 (mecharm) sudo password" |
  ssh "$pi" "sudo -k -S -p '' bash -c $(printf %q "$root_steps")"
