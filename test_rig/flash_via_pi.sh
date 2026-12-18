#!/usr/bin/env bash
# Run on the laptop: build the firmware here and flash the Teensy through the Pi 5's USB.
set -euo pipefail
pi=${WALLSTREET_PI:-wall_street_pi5}
here=$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")
build=${WALLSTREET_BUILD_DIR:-"${XDG_CACHE_HOME:-$HOME/.cache}/wallstreet-teensy"}
bash "$here/flash_teensy.sh" build
scp -q "$build/.pio/build/teensy40/firmware.hex" "$here/flash_on_pi.py" "$pi:pi_bridge/"
# Password popup; it goes straight to sudo on the Pi and is never stored or shown.
env -i HOME="$HOME" PATH=/usr/bin:/bin DISPLAY="${DISPLAY:-}" WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-}" XAUTHORITY="${XAUTHORITY:-}" XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}" DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-}" \
  zenity --password --title="Pi 5 (mecharm) sudo password" |
  ssh "$pi" "sudo -k -S -p '' python3 pi_bridge/flash_on_pi.py pi_bridge/firmware.hex"
