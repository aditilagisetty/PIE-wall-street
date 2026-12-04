#!/usr/bin/env bash
set -euo pipefail

script_dir=$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")
pio_bin=${PIO_BIN:-"$HOME/.platformio/penv/bin/pio"}
build_dir=${WALLSTREET_BUILD_DIR:-"${XDG_CACHE_HOME:-$HOME/.cache}/wallstreet-teensy"}
action=${1:-upload}

mkdir -p "$build_dir/src"
printf '#include <Arduino.h>\n' > "$build_dir/src/main.cpp"
cat "$script_dir/test_rig.ino" >> "$build_dir/src/main.cpp"
cat > "$build_dir/platformio.ini" <<'EOF'
[env:teensy40]
platform = teensy
board = teensy40
framework = arduino
lib_deps = https://github.com/tdk-invn-oss/motion.arduino.ICM45686.git
upload_protocol = teensy-cli
EOF

case "$action" in
  build) "$pio_bin" run -d "$build_dir" ;;
  upload) "$pio_bin" run -d "$build_dir" -t upload ;;
  *) echo "usage: $0 [build|upload]" >&2; exit 2 ;;
esac
